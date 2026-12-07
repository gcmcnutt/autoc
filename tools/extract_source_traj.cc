// 046 FR-005a — extract-source-traj: export any current-layout M1 EvalResults
// (.dmp[.zst], local or S3) into a topology-independent SourceTrajectoryLibrary
// (.srctraj.zst) carrying ONLY trajectories, ScenarioMetadata, and RecordedRunConfig
// (zero NNInputs/NNOutputs).
//
// Usage:
//   extract-source-traj <local-dmp | s3://bucket/key> -o <out.srctraj.zst> [-i autoc.ini] [--s3-upload s3://bucket/key]

#include <aws/core/Aws.h>
#include <aws/s3/S3Client.h>

#include <cereal/archives/binary.hpp>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "autoc/eval/source_dmp_loader.h"
#include "autoc/util/config.h"
#include "autoc/util/s3_run_selector.h"
#include "autoc/util/zstd_io.h"

namespace {

bool parseS3Uri(const std::string& uri, std::string& bucket, std::string& key) {
    const std::string scheme = "s3://";
    if (uri.rfind(scheme, 0) != 0) return false;
    const std::string rest = uri.substr(scheme.size());
    const auto slash = rest.find('/');
    if (slash == std::string::npos || slash + 1 >= rest.size()) return false;
    bucket = rest.substr(0, slash);
    key = rest.substr(slash + 1);
    return true;
}

void usage(const char* prog) {
    std::cerr << "Usage: " << prog
              << " <local-dmp | s3://bucket/key> -o <out.srctraj.zst>"
              << " [-i autoc.ini] [--s3-upload s3://bucket/key] [--allow-s3-fetch]\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string input;
    std::string output;
    std::string configFile = "autoc.ini";
    std::string s3UploadUri;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "-o") == 0 && i + 1 < argc) {
            output = argv[++i];
        } else if (std::strcmp(argv[i], "-i") == 0 && i + 1 < argc) {
            configFile = argv[++i];
        } else if (std::strcmp(argv[i], "--s3-upload") == 0 && i + 1 < argc) {
            s3UploadUri = argv[++i];
        } else if (std::strcmp(argv[i], "--allow-s3-fetch") == 0) {
            autoc::setDmpCacheAllowS3Fetch(true);
        } else if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            usage(argv[0]);
            return 0;
        } else if (argv[i][0] != '-' && input.empty()) {
            input = argv[i];
        } else {
            usage(argv[0]);
            return 1;
        }
    }
    if (input.empty() || output.empty()) {
        usage(argv[0]);
        return 1;
    }

    struct AwsGuard {
        Aws::SDKOptions opts;
        bool active = false;
        void init() { if (!active) { Aws::InitAPI(opts); active = true; } }
        ~AwsGuard() { if (active) { Aws::ShutdownAPI(opts); active = false; } }
    } aws;

    try {
        EvalResults source;
        std::string inBucket, inKey;
        if (parseS3Uri(input, inBucket, inKey)) {
            ConfigManager::initialize(configFile, std::cerr);
            aws.init();
            auto s3 = ConfigManager::getS3Client();
            if (!s3) throw std::runtime_error("no S3 client available");
            std::string blob = autoc::s3GetDmpBlob(*s3, inBucket, inKey);
            if (autoc::isZstdMagic(blob)) blob = autoc::zstdDecompress(blob);
            std::istringstream iss(blob, std::ios::binary);
            cereal::BinaryInputArchive ia(iss);
            ia(source);
        } else {
            source = loadEvalResultsDmp(input);
        }

        SourceTrajectoryLibrary lib = extractSourceTrajectoryLibrary(source, input);
        saveSourceTrajectoryLibraryFile(output, lib);

        size_t totalSamples = 0;
        for (const auto& tr : lib.trajectories) totalSamples += tr.samples.size();
        std::cout << "extract-source-traj: wrote " << output
                  << " (" << lib.trajectories.size() << " scenarios, "
                  << totalSamples << " total samples, masterSeed="
                  << lib.effectiveMasterSeed << ", v" << lib.formatVersion << ")\n";

        if (!s3UploadUri.empty()) {
            std::string upBucket, upKey;
            if (!parseS3Uri(s3UploadUri, upBucket, upKey)) {
                throw std::runtime_error("invalid --s3-upload URI: " + s3UploadUri);
            }
            if (!aws.active) {
                ConfigManager::initialize(configFile, std::cerr);
                aws.init();
            }
            auto s3 = ConfigManager::getS3Client();
            if (!s3) throw std::runtime_error("no S3 client for upload");
            const std::string rawBlob = serializeSourceTrajectoryLibrary(lib);
            autoc::s3PutDmpBlob(*s3, upBucket, upKey, rawBlob);
            std::cout << "extract-source-traj: uploaded & cached s3://"
                      << upBucket << "/" << upKey << "\n";
        }
    } catch (const std::exception& e) {
        std::cerr << "extract-source-traj ERROR: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
