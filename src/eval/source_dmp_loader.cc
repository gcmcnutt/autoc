// 030 M3 — Source M1 dmp loader (FR-001).
//
// Implements loadSourceDmp() + filterCrashedSourceScenarios() +
// filterByScenarioIndex() per data-model.md §1. See header for contract.

#include "autoc/eval/source_dmp_loader.h"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include <cereal/archives/binary.hpp>
#include <cereal/types/string.hpp>
#include <cereal/types/vector.hpp>

#include <aws/s3/S3Client.h>

#include "autoc/util/s3_run_selector.h"  // 035 FR-P09 — shared S3 dmp I/O
#include "autoc/util/zstd_io.h"          // 046 FR-005a — transparent local/srctraj zstd

#include "autoc/eval/aircraft_state.h"
#include "autoc/rpc/protocol.h"
#include "autoc/util/config.h"

namespace {

// Pull cereal binary into an EvalResults from any std::istream.
EvalResults readEvalResultsFromStream(std::istream& in) {
    EvalResults results;
    cereal::BinaryInputArchive ia(in);
    ia(results);
    return results;
}

// Read raw file bytes and transparently inflate zstd frames (magic or .zst suffix).
std::string readLocalInflatedBytes(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) {
        throw std::runtime_error(
            "loadSourceDmp: could not open local file: " + path);
    }
    std::ostringstream oss;
    oss << in.rdbuf();
    std::string raw = oss.str();
    if (autoc::isZstdMagic(raw) || autoc::isZstdKey(path)) {
        return autoc::zstdDecompress(raw);
    }
    return raw;
}

// Read raw file bytes (WITHOUT inflating) and return both raw bytes and inflated bytes.
std::string readSourceRawAndInflated(const std::string& path_or_key,
                                     std::string& outRawBytes,
                                     std::string& originDesc) {
    if (std::filesystem::exists(path_or_key)) {
        originDesc = "local file " + path_or_key;
        std::ifstream in(path_or_key, std::ios::binary);
        if (!in.is_open()) {
            throw std::runtime_error(
                "loadSourceDmp: could not open local file: " + path_or_key);
        }
        std::ostringstream oss;
        oss << in.rdbuf();
        outRawBytes = oss.str();
        if (autoc::isZstdMagic(outRawBytes) || autoc::isZstdKey(path_or_key)) {
            return autoc::zstdDecompress(outRawBytes);
        }
        return outRawBytes;
    }
    auto s3_client = ConfigManager::getS3Client();
    if (!s3_client) {
        throw std::runtime_error(
            "loadSourceDmp: file not found locally and no S3 client available: " + path_or_key);
    }
    std::string bucket = ConfigManager::getConfig().trackerSourceBucket;
    std::string s3_key = path_or_key;
    if (path_or_key.rfind("s3://", 0) == 0) {
        const std::string rest = path_or_key.substr(5);
        const size_t slash = rest.find('/');
        if (slash != std::string::npos) {
            bucket = rest.substr(0, slash);
            s3_key = rest.substr(slash + 1);
        }
    }
    originDesc = "s3://" + bucket + "/" + s3_key;
    outRawBytes = autoc::s3GetDmpBlob(*s3_client, bucket, s3_key);
    if (autoc::isZstdMagic(outRawBytes)) {
        return autoc::zstdDecompress(outRawBytes);
    }
    return outRawBytes;
}

// Read raw inflated bytes from either a local file or S3 (via cache-through s3GetDmpBlob).
std::string readSourceBlob(const std::string& path_or_key, std::string& originDesc) {
    std::string rawUnused;
    return readSourceRawAndInflated(path_or_key, rawUnused, originDesc);
}

// Local-file load path — used for offline-deterministic test fixtures
// and operator dev iteration. Transparently inflates .dmp.zst; cereal version
// mismatch surfaces as std::runtime_error (Constitution V).
EvalResults loadFromLocalFile(const std::string& path) {
    const std::string inflated = readLocalInflatedBytes(path);
    try {
        std::istringstream iss(inflated, std::ios::binary);
        return readEvalResultsFromStream(iss);
    } catch (const std::exception& e) {
        throw std::runtime_error(
            "loadSourceDmp: cereal load failed for local file " + path +
            ": " + e.what() +
            "\n  (Constitution V: a version-mismatch error is the prompt for an"
            " explicit operator decision — re-run training to produce an"
            " upgraded artifact, or export a .srctraj.zst source library.)");
    }
}

// S3 load path — production (supports s3://bucket/key URIs and explicit bucketOverride).
EvalResults loadFromS3(const std::string& path_or_key, const std::string& bucketOverride) {
    auto s3_client = ConfigManager::getS3Client();
    if (!s3_client) {
        throw std::runtime_error(
            "loadEvalResultsDmp: no S3 client available. ConfigManager not"
            " initialized? Aws::InitAPI() not called?");
    }
    std::string bucket = !bucketOverride.empty()
        ? bucketOverride
        : ConfigManager::getConfig().trackerSourceBucket;
    std::string s3_key = path_or_key;
    if (path_or_key.rfind("s3://", 0) == 0) {
        const std::string rest = path_or_key.substr(5);
        const size_t slash = rest.find('/');
        if (slash != std::string::npos) {
            bucket = rest.substr(0, slash);
            s3_key = rest.substr(slash + 1);
        }
    }
    std::string body = autoc::s3GetDmpBlob(*s3_client, bucket, s3_key);
    if (autoc::isZstdMagic(body)) {
        body = autoc::zstdDecompress(body);
    }
    try {
        std::istringstream iss(body, std::ios::binary);
        return readEvalResultsFromStream(iss);
    } catch (const std::exception& e) {
        throw std::runtime_error(
            "loadEvalResultsDmp: cereal load failed for s3://" + bucket + "/" +
            s3_key + ": " + e.what() +
            "\n  (Constitution V loud-fail: see local-file equivalent for the"
            " operator-decision prompt.)");
    }
}

SourceTickSample fromAircraftState(const AircraftState& s) {
    SourceTickSample t;
    t.simTimeMsec = static_cast<double>(s.getSimTimeMsec());
    t.position = s.getPosition();
    t.orientation = s.getOrientation();
    t.velocity = s.getVelocity();
    return t;
}

bool contains(const std::vector<int>& xs, int v) {
    return std::find(xs.begin(), xs.end(), v) != xs.end();
}

}  // namespace

bool isSourceTrajectoryLibraryBlob(const std::string& rawBytes) {
    if (rawBytes.size() < sizeof(uint32_t)) return false;
    uint32_t magic = 0;
    std::memcpy(&magic, rawBytes.data(), sizeof(uint32_t));
    return magic == SourceTrajectoryLibrary::kMagic;
}

SourceTrajectoryLibrary extractSourceTrajectoryLibrary(
    const EvalResults& source, const std::string& sourceRunKey) {
    const size_t scenarioCount = source.tickList.size();
    if (scenarioCount == 0) {
        throw std::runtime_error(
            "extractSourceTrajectoryLibrary: source dmp has empty tickList: " + sourceRunKey);
    }
    if (source.scenarioList.size() != scenarioCount) {
        throw std::runtime_error(
            "extractSourceTrajectoryLibrary: source dmp inconsistent — tickList has " +
            std::to_string(scenarioCount) +
            " entries but scenarioList has " +
            std::to_string(source.scenarioList.size()));
    }

    SourceTrajectoryLibrary lib;
    lib.formatVersion = SourceTrajectoryLibrary::kFormatVersion;
    lib.effectiveMasterSeed = source.effectiveMasterSeed;
    lib.sourceRunKey = sourceRunKey;
    lib.runConfig = source.runConfig;
    lib.trajectories.reserve(scenarioCount);
    for (size_t i = 0; i < scenarioCount; ++i) {
        SourceScenarioTrajectory traj;
        traj.sourceScenarioIndex = static_cast<int>(i);
        traj.variation = source.scenarioList[i];
        const ScenarioTicks& scenarioTicks = source.tickList[i];
        traj.samples.reserve(scenarioTicks.ticks.size() + 1);
        traj.samples.push_back(fromAircraftState(scenarioTicks.initialState));
        for (const auto& tick : scenarioTicks.ticks) {
            traj.samples.push_back(fromAircraftState(tick.state));
        }
        lib.trajectories.push_back(std::move(traj));
    }
    return lib;
}

std::string serializeSourceTrajectoryLibrary(const SourceTrajectoryLibrary& lib) {
    std::ostringstream oss(std::ios::binary);
    const uint32_t magic = SourceTrajectoryLibrary::kMagic;
    oss.write(reinterpret_cast<const char*>(&magic), sizeof(magic));
    {
        cereal::BinaryOutputArchive oa(oss);
        oa(lib);
    }
    return oss.str();
}

SourceTrajectoryLibrary deserializeSourceTrajectoryLibrary(const std::string& rawBytes) {
    if (!isSourceTrajectoryLibraryBlob(rawBytes)) {
        throw std::runtime_error(
            "deserializeSourceTrajectoryLibrary: missing SRCT magic header");
    }
    std::istringstream iss(rawBytes.substr(sizeof(uint32_t)), std::ios::binary);
    SourceTrajectoryLibrary lib;
    cereal::BinaryInputArchive ia(iss);
    ia(lib);
    if (lib.formatVersion != SourceTrajectoryLibrary::kFormatVersion) {
        throw std::runtime_error(
            "deserializeSourceTrajectoryLibrary: version mismatch — artifact v" +
            std::to_string(lib.formatVersion) + " != reader v" +
            std::to_string(SourceTrajectoryLibrary::kFormatVersion) +
            " (Constitution V fail-loud)");
    }
    if (lib.trajectories.empty()) {
        throw std::runtime_error(
            "deserializeSourceTrajectoryLibrary: archive has 0 trajectories");
    }
    return lib;
}

void saveSourceTrajectoryLibraryFile(const std::string& path,
                                     const SourceTrajectoryLibrary& lib) {
    const std::string payload = serializeSourceTrajectoryLibrary(lib);
    const std::string diskBytes = autoc::isZstdKey(path)
        ? autoc::zstdCompress(payload)
        : payload;
    const auto parent = std::filesystem::path(path).parent_path();
    if (!parent.empty()) {
        std::filesystem::create_directories(parent);
    }
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
        throw std::runtime_error(
            "saveSourceTrajectoryLibraryFile: could not open for write: " + path);
    }
    out.write(diskBytes.data(), static_cast<std::streamsize>(diskBytes.size()));
    if (!out.good()) {
        throw std::runtime_error(
            "saveSourceTrajectoryLibraryFile: write failed: " + path);
    }
}

EvalResults loadEvalResultsDmp(const std::string& path_or_key,
                               const std::string& bucketOverride) {
    return std::filesystem::exists(path_or_key)
               ? loadFromLocalFile(path_or_key)
               : loadFromS3(path_or_key, bucketOverride);
}

std::vector<SourceScenarioTrajectory> loadSourceDmpWithRawBytes(
    const std::string& path_or_key,
    std::string& outRawBytes,
    std::string& outSourceRunKey) {
    std::string originDesc;
    const std::string blob = readSourceRawAndInflated(path_or_key, outRawBytes, originDesc);

    // 046 FR-005a — topology-independent SourceTrajectoryLibrary (.srctraj[.zst]).
    if (isSourceTrajectoryLibraryBlob(blob)) {
        try {
            SourceTrajectoryLibrary lib = deserializeSourceTrajectoryLibrary(blob);
            outSourceRunKey = lib.sourceRunKey.empty() ? path_or_key : lib.sourceRunKey;
            return lib.trajectories;
        } catch (const std::exception& e) {
            throw std::runtime_error(
                "loadSourceDmp: failed to load SourceTrajectoryLibrary from " +
                originDesc + ": " + e.what());
        }
    }

    // Current-layout EvalResults .dmp[.zst].
    try {
        std::istringstream iss(blob, std::ios::binary);
        EvalResults source = readEvalResultsFromStream(iss);
        outSourceRunKey = path_or_key;
        return extractSourceTrajectoryLibrary(source, path_or_key).trajectories;
    } catch (const std::exception& e) {
        throw std::runtime_error(
            "loadSourceDmp: cereal load failed for " + originDesc + ": " + e.what() +
            "\n  (Constitution V: if this M1 dmp uses a prior NN input layout, export it"
            " to a topology-independent .srctraj.zst library with extract-source-traj.)");
    }
}

std::vector<SourceScenarioTrajectory> loadSourceDmp(
    const std::string& path_or_key) {
    std::string rawUnused;
    std::string keyUnused;
    return loadSourceDmpWithRawBytes(path_or_key, rawUnused, keyUnused);
}

std::vector<SourceScenarioTrajectory> filterCrashedSourceScenarios(
    const std::vector<SourceScenarioTrajectory>& trajectories,
    const std::vector<CrashReason>& crashReasons) {

    // Tolerate a missing/short crashReasonList (older dmps, partial
    // captures) — index out-of-range is treated as "not crashed", matching
    // the optimistic interpretation: only filter what we can prove crashed.
    std::vector<SourceScenarioTrajectory> kept;
    kept.reserve(trajectories.size());
    for (const auto& traj : trajectories) {
        const int idx = traj.sourceScenarioIndex;
        const bool indexInRange =
            idx >= 0 && static_cast<size_t>(idx) < crashReasons.size();
        if (indexInRange && isCrash(crashReasons[idx])) {
            continue;  // skip Boot/Sim/Eval-crashed source scenarios
        }
        kept.push_back(traj);
    }
    return kept;
}

std::vector<SourceScenarioTrajectory> filterByScenarioIndex(
    const std::vector<SourceScenarioTrajectory>& trajectories,
    const std::vector<int>& pathSubset,
    const std::vector<int>& windSubset) {

    const bool allPaths = pathSubset.empty();
    const bool allWinds = windSubset.empty();
    if (allPaths && allWinds) return trajectories;  // identity case

    std::vector<SourceScenarioTrajectory> kept;
    kept.reserve(trajectories.size());
    for (const auto& traj : trajectories) {
        const int p = traj.variation.pathVariantIndex;
        const int w = traj.variation.windVariantIndex;
        const bool pathOK = allPaths || contains(pathSubset, p);
        const bool windOK = allWinds || contains(windSubset, w);
        if (pathOK && windOK) kept.push_back(traj);
    }
    return kept;
}
