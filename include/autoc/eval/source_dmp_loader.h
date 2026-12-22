#pragma once

// 030 M3 — Source M1 dmp loader (FR-001).
//
// Loads a prior pathgen-mode training run's S3 dmp directly into autoc
// memory at startup; per-scenario target trajectories are then distributed
// to workers analogous to how pathgen distributes path geometry today.
// No separate playback-library file format — the source dmp IS the library
// (revision 2026-05-04). See plan.md M3 + data-model.md §1.

#include <string>
#include <vector>

#include "autoc/eval/source_trajectory.h"
#include "autoc/rpc/protocol.h"  // CrashReason, EvalResults

// 046 FR-005a — Topology-independent M2 source trajectory archive (.srctraj.zst).
// Carries ONLY pose + kinematics + ScenarioMetadata + RecordedRunConfig (zero
// NNInputs/NNOutputs), so M1 input-layout bumps (e.g. Layout v4 -> v5) never
// orphan pinned M1 source libraries. Fail-loud on magic or formatVersion mismatch
// (Constitution III & V).
struct SourceTrajectoryLibrary {
    static constexpr uint32_t kMagic = 0x54435253u;  // "SRCT" little-endian
    static constexpr uint32_t kFormatVersion = 1u;

    uint32_t formatVersion = kFormatVersion;
    uint64_t effectiveMasterSeed = 0;
    std::string sourceRunKey;
    RecordedRunConfig runConfig;
    std::vector<SourceScenarioTrajectory> trajectories;

    template <class Archive>
    void serialize(Archive& ar) {
        ar(formatVersion, effectiveMasterSeed, sourceRunKey, runConfig, trajectories);
    }
};

// Extract a topology-independent SourceTrajectoryLibrary from a loaded EvalResults.
SourceTrajectoryLibrary extractSourceTrajectoryLibrary(
    const EvalResults& source, const std::string& sourceRunKey);

// Serialize / deserialize SourceTrajectoryLibrary with leading "SRCT" magic header.
// Deserialize fail-louds on bad magic or formatVersion != kFormatVersion.
std::string serializeSourceTrajectoryLibrary(const SourceTrajectoryLibrary& lib);
SourceTrajectoryLibrary deserializeSourceTrajectoryLibrary(const std::string& rawBytes);

// Write a SourceTrajectoryLibrary to a local file (zstd-compressed if path ends ".zst").
void saveSourceTrajectoryLibraryFile(const std::string& path,
                                     const SourceTrajectoryLibrary& lib);

// True if inflated raw bytes start with the SourceTrajectoryLibrary "SRCT" magic.
bool isSourceTrajectoryLibraryBlob(const std::string& rawBytes);

// Load a source M1 trajectory library from a local file or S3 key.
// Accepts both topology-independent .srctraj[.zst] archives (046 FR-005a) and
// current-layout EvalResults .dmp[.zst] files (transparently inflating zstd on
// both local and S3 cache-through s3GetDmpBlob paths).
std::vector<SourceScenarioTrajectory> loadSourceDmp(
    const std::string& path_or_key);

// 047 FR-018 — load a source M1 trajectory library and also return the exact
// raw file/object bytes (for SHA-256 source_library_id provenance) and the
// resolved sourceRunKey. Accepts local files, "s3://bucket/key", or bare keys
// resolved against ConfigManager::getConfig().trackerSourceBucket.
std::vector<SourceScenarioTrajectory> loadSourceDmpWithRawBytes(
    const std::string& path_or_key,
    std::string& outRawBytes,
    std::string& outSourceRunKey);

// 030 M8b / 046 — Lower-level: load the raw EvalResults from S3 / local path
// (transparently inflating .dmp.zst) without the SourceScenarioTrajectory
// transformation. If `path_or_key` starts with "s3://bucket/key", that bucket
// and key are used directly; otherwise `bucketOverride` (when non-empty, e.g.
// cfg.s3Bucket in tracker_dmp_inspect) overrides cfg.trackerSourceBucket.
EvalResults loadEvalResultsDmp(const std::string& path_or_key,
                               const std::string& bucketOverride = "");

// Filter out source scenarios where the source aircraft terminally
// crashed mid-scenario (CrashReason::Boot/Sim/Eval per protocol.h
// isCrash()). Per FR-013 v1 default — skip rather than truncate.
//
// `crashReasons` parallels `trajectories`: crashReasons[i] applies to
// the source scenario at the same index. Source-side TimeLimit and
// RabbitComplete are NOT crashes — those scenarios are preserved.
//
// Returns a new vector with crashed entries omitted; original vector
// is not modified.
std::vector<SourceScenarioTrajectory> filterCrashedSourceScenarios(
    const std::vector<SourceScenarioTrajectory>& trajectories,
    const std::vector<CrashReason>& crashReasons);

// Cross-product subset filter per FR-011 (autoc-tracker.ini
// TrackerPathSubset × TrackerWindSubset). Keeps scenarios where
// variation.pathVariantIndex ∈ pathSubset AND
// variation.windVariantIndex ∈ windSubset.
//
// An empty subset on either axis means "all" — i.e., no filter on that
// axis. Both empty = identity. Default smoke slice
// (pathSubset = {0..5}, windSubset = {0..19}) yields 120 scenarios from
// the 245-294-scenario source dmps.
std::vector<SourceScenarioTrajectory> filterByScenarioIndex(
    const std::vector<SourceScenarioTrajectory>& trajectories,
    const std::vector<int>& pathSubset,
    const std::vector<int>& windSubset);
