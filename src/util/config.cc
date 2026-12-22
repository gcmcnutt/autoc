#include "autoc/util/config.h"
#include "autoc/eval/aircraft_state.h"   // 037 T001 -- SIM_TIME_STEP_MSEC (cadence master)
#include "autoc/eval/signal_model.h"     // 046 US3 -- parseTrackerSignalMode / parseSignalHoldMode
#include "autoc/nn/nn_inputs.h"          // 045 F-07 -- kAccelScale_g
#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <cstdlib>
#include <unordered_set>
#include <INIReader.h>
#include <ini.h>                        // 041 T006 -- INI_MAX_LINE, ini_parse

static_assert(static_cast<gp_scalar>(0.386) == autoc::eval::kBeaconMountY,
              "AutocConfig beaconLeftMountY/beaconRightMountY defaults must match kBeaconMountY");

#include <aws/core/Aws.h>
#include <aws/s3/S3Client.h>
#include <aws/core/auth/AWSCredentialsProvider.h>
#include <aws/core/client/ClientConfiguration.h>

// Static member definitions
AutocConfig* ConfigManager::config = nullptr;
bool ConfigManager::initialized = false;

namespace {
// 034 FR-010 — type-dispatched ini read used by the AUTOC_CONFIG_FIELDS macro
// expansion. Byte-identical to the prior hand-written reader calls:
// int / unsigned short → GetInteger, double → GetReal, std::string → Get.
template <typename T> T readIniField(INIReader& r, const char* key, const T& def);
template <> bool readIniField<bool>(INIReader& r, const char* key, const bool& def) {
    return r.GetBoolean("", key, def);
}
template <> int readIniField<int>(INIReader& r, const char* key, const int& def) {
    return static_cast<int>(r.GetInteger("", key, def));
}
template <> int64_t readIniField<int64_t>(INIReader& r, const char* key, const int64_t& def) {
    // inih GetInteger parses via strtol → returns long (64-bit here), so a
    // pasted-back effectiveMasterSeed up to LONG_MAX round-trips losslessly.
    return static_cast<int64_t>(r.GetInteger("", key, static_cast<long>(def)));
}
template <> unsigned short readIniField<unsigned short>(INIReader& r, const char* key, const unsigned short& def) {
    return static_cast<unsigned short>(r.GetInteger("", key, def));
}
template <> double readIniField<double>(INIReader& r, const char* key, const double& def) {
    return r.GetReal("", key, def);
}
template <> std::string readIniField<std::string>(INIReader& r, const char* key, const std::string& def) {
    return r.Get("", key, def);
}
}  // namespace

// 041 T006 -- inih already knows exactly which line it choked on; the old
// message threw that away. The failure this replaces was silent enough to cost
// a bisect: an over-length line (the pre-T005 cap was 200 bytes) got split, the
// tail parsed as a nameless token, and the operator saw only the file name.
void reportIniParseError(const std::string& filename, int error, std::ostream& out) {
    out << "FATAL ERROR: Cannot parse '" << filename << "'";

    if (error == -1) {
        out << ": could not be opened for reading." << std::endl;
        return;
    }
    if (error == -2) {
        out << ": out of memory while parsing." << std::endl;
        return;
    }

    out << ": line " << error;

    // Echo the offending line. Best-effort -- if the file has become unreadable
    // between the parse and here, the line number alone is still the diagnosis.
    std::ifstream in(filename);
    std::string line;
    bool found = false;
    for (int n = 1; std::getline(in, line); ++n) {
        if (n == error) {
            found = true;
            break;
        }
    }
    if (found) {
        out << ": " << line;
    }
    out << std::endl;

    out << "  inih reports the FIRST bad line; later ones may exist. Common causes:" << std::endl
        << "    - line longer than INI_MAX_LINE (" << INI_MAX_LINE << " bytes) -- it gets split, "
        << "and the tail parses as a nameless token. NOTE: inih counts each split"
        << " chunk as its own line, so for this cause the real culprit is the line"
        << " ABOVE the one reported" << std::endl
        << "    - a 'key = value' pair missing its '='" << std::endl
        << "    - an unclosed or stray '[' section header" << std::endl;
    if (found && line.size() >= static_cast<std::size_t>(INI_MAX_LINE)) {
        out << "  ^ this line is " << line.size() << " bytes, at or over the "
            << INI_MAX_LINE << "-byte cap -- that is almost certainly the cause." << std::endl;
    }
}

namespace {
std::string toLowerCopy(const char* s) {
    std::string out(s ? s : "");
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return out;
}

struct UnknownKeyScanCtx {
    const std::unordered_set<std::string>* knownKeys;
    std::vector<std::string>* unknowns;
};

int unknownKeyHandler(void* user, const char* section, const char* name, const char* /*value*/) {
    if (!name) return 1;
    auto* ctx = static_cast<UnknownKeyScanCtx*>(user);
    const std::string sec(section ? section : "");
    const std::string lowerKey = toLowerCopy(name);
    if (!sec.empty()) {
        ctx->unknowns->push_back("[" + sec + "] " + std::string(name));
    } else if (ctx->knownKeys->find(lowerKey) == ctx->knownKeys->end()) {
        ctx->unknowns->push_back(std::string(name));
    }
    return 1;
}
}  // namespace

std::vector<std::string> findUnknownIniKeys(const std::string& filename) {
    static const std::unordered_set<std::string> kKnownKeys = []() {
        std::unordered_set<std::string> keys;
#define X(type, field, key) keys.insert(toLowerCopy(key));
        AUTOC_CONFIG_FIELDS(X)
#undef X
        return keys;
    }();

    std::vector<std::string> unknowns;
    UnknownKeyScanCtx ctx{&kKnownKeys, &unknowns};
    ini_parse(filename.c_str(), unknownKeyHandler, &ctx);
    return unknowns;
}

bool accelScaleGValid(double accelScaleG) {
    return std::isfinite(accelScaleG) &&
           std::abs(accelScaleG - static_cast<double>(kAccelScale_g)) <= 1e-6;
}

bool simParityConfigValid(int computeLatencyMsec,
                          double computeLatencyJitterSigmaMsec,
                          double craftGyroBiasSigmaDps,
                          double craftCompassYawSigmaDeg) {
    return computeLatencyMsec >= 0 && computeLatencyMsec <= 45 &&
           std::isfinite(computeLatencyJitterSigmaMsec) && computeLatencyJitterSigmaMsec >= 0.0 &&
           std::isfinite(craftGyroBiasSigmaDps) && craftGyroBiasSigmaDps >= 0.0 &&
           std::isfinite(craftCompassYawSigmaDeg) && craftCompassYawSigmaDeg >= 0.0;
}

bool phase0dConfigValid(const AutocConfig& cfg) {
    return std::isfinite(cfg.fitDistScaleBehind) && cfg.fitDistScaleBehind > 0.0 &&
           std::isfinite(cfg.fitDistScaleAhead) && cfg.fitDistScaleAhead > 0.0 &&
           std::isfinite(cfg.fitConeAngleDeg) && cfg.fitConeAngleDeg > 0.0 &&
           std::isfinite(cfg.fitCoreRadius) && cfg.fitCoreRadius >= 0.0 &&
           std::isfinite(cfg.fitApexOffset) && cfg.fitApexOffset > 0.0 &&
           std::isfinite(cfg.fitGoalAlong) && cfg.fitGoalAlong <= 0.0 &&
           std::isfinite(cfg.fitCoreAngleDeg) && cfg.fitCoreAngleDeg >= 0.0 && cfg.fitCoreAngleDeg <= 180.0 &&
           std::isfinite(cfg.fitStreakDecayRatio) && cfg.fitStreakDecayRatio >= 0.0 &&
           std::isfinite(cfg.controlEffortSlewTau) && cfg.controlEffortSlewTau >= 0.0 &&
           std::isfinite(cfg.inavRcExpo) && cfg.inavRcExpo >= 0.0 && cfg.inavRcExpo <= 100.0 &&
           std::isfinite(cfg.lexicographicElitismBand) && cfg.lexicographicElitismBand >= 0.0 && cfg.lexicographicElitismBand <= 1.0 &&
           std::isfinite(cfg.lexicaseScoreEpsScale) && cfg.lexicaseScoreEpsScale > 0.0 &&
           std::isfinite(cfg.nnWeightDecay) && cfg.nnWeightDecay >= 0.0 && cfg.nnWeightDecay < 1.0;
}

bool trackerCameraAndSignalConfigValid(const AutocConfig& cfg, std::string* errOut) {
    auto fail = [&](const std::string& msg) {
        if (errOut) *errOut = msg;
        return false;
    };
    if (cfg.cameraCount != 1) {
        return fail("CameraCount = " + std::to_string(cfg.cameraCount) +
                    " invalid; 046 supports single-camera (CameraCount = 1) only");
    }
    if (!std::isfinite(cfg.cameraMaxHalfAngleDeg) ||
        cfg.cameraMaxHalfAngleDeg <= 0.0 || cfg.cameraMaxHalfAngleDeg > 90.0) {
        return fail("CameraMaxHalfAngleDeg = " + std::to_string(cfg.cameraMaxHalfAngleDeg) +
                    " invalid; must be in (0, 90]");
    }
    autoc::eval::TrackerSignalMode parsedMode;
    if (!autoc::eval::parseTrackerSignalMode(cfg.trackerSignalMode, parsedMode)) {
        return fail("TrackerSignalMode = '" + cfg.trackerSignalMode +
                    "' invalid or missing; Mode = tracker requires explicit PERFECT or REALISTIC");
    }
    autoc::eval::SignalHoldMode parsedHold;
    if (!autoc::eval::parseSignalHoldMode(cfg.signalHoldMode, parsedHold)) {
        return fail("SignalHoldMode = '" + cfg.signalHoldMode +
                    "' invalid; must be SENTINEL or EXPANDING_CONE");
    }
    if (!std::isfinite(cfg.signalQFixThreshold) ||
        cfg.signalQFixThreshold < 0.0 || cfg.signalQFixThreshold > 1.0) {
        return fail("SignalQFixThreshold must be in [0, 1]");
    }
    if (!std::isfinite(cfg.signalRateKneeDps) || cfg.signalRateKneeDps <= 0.0 ||
        !std::isfinite(cfg.signalRateMaxDps) || cfg.signalRateMaxDps <= cfg.signalRateKneeDps) {
        return fail("SignalRateKneeDps > 0 and SignalRateMaxDps > SignalRateKneeDps required");
    }
    if (!std::isfinite(cfg.signalTerrainPenaltyDb) || cfg.signalTerrainPenaltyDb < 0.0) {
        return fail("SignalTerrainPenaltyDb must be >= 0");
    }
    return true;
}

void ConfigManager::initialize(const std::string& filename, std::ostream& out) {
    if (initialized) {
        return;
    }

    std::ifstream configFile(filename);
    if (!configFile.good()) {
        out << "FATAL ERROR: Configuration file '" << filename << "' not found!" << std::endl;
        exit(1);
    }
    configFile.close();

    INIReader reader(filename);
    if (reader.ParseError() != 0) {
        reportIniParseError(filename, reader.ParseError(), out);
        exit(1);
    }

    // 045 config hygiene — fail-loud on unknown or typo'd .ini keys (BACKLOG.md:589).
    const std::vector<std::string> unknownKeys = findUnknownIniKeys(filename);
    if (!unknownKeys.empty()) {
        out << "FATAL ERROR: Unknown configuration key(s) in '" << filename << "':";
        for (const auto& k : unknownKeys) {
            out << " " << k;
        }
        out << std::endl
            << "  Every key must be declared in AUTOC_CONFIG_FIELDS (include/autoc/util/config.h)."
            << std::endl;
        exit(1);
    }

    config = new AutocConfig();

    // 034 FR-010 — parse every field from the single-source AUTOC_CONFIG_FIELDS
    // macro (config.h). Byte-identical to the prior hand-written reader calls;
    // adding a knob to the macro auto-parses here AND auto-prints in autoc.cc.
    // Field-specific validation (CepGateThreshold range, Mode enum) stays below.
#define X(type, field, key) config->field = readIniField<type>(reader, key, config->field);
    AUTOC_CONFIG_FIELDS(X)
#undef X

    // === 045 F-07 — AccelScaleG compile-time coherence ====================
    // evaluator.cc divides body specific force by compile-time kAccelScale_g.
    // Changing AccelScaleG in .ini without changing kAccelScale_g would silently
    // corrupt RecordedRunConfig and analytics while the NN stays on 8.0 g.
    if (!accelScaleGValid(config->accelScaleG)) {
        out << "FATAL ERROR: AccelScaleG = " << config->accelScaleG
            << " != kAccelScale_g = " << kAccelScale_g
            << ". The .ini accel scale and compiled NN constant (nn_inputs.h) must agree."
            << std::endl;
        exit(1);
    }

    // === 037 T001 -- control-loop cadence coherence =====================
    // ControlIntervalMsec defaults to 100 like every other knob (a missing key
    // is fine -- it is auto-printed, so not a silent fallback). It MUST equal
    // SIM_TIME_STEP_MSEC, the compile-time constant every autoc tick-denominated
    // term keys off (closing rate, accumulators, history); SIM_TIME_STEP_MSEC
    // stays the master because it sizes compile-time arrays / static_asserts.
    // To retrain at a new rate, change SIM_TIME_STEP_MSEC AND ControlIntervalMsec
    // together; this assert catches setting one without the other. Per
    // contracts/cadence-config.md + research.md R6.
    if (config->controlIntervalMsec != SIM_TIME_STEP_MSEC) {
        out << "FATAL ERROR: ControlIntervalMsec = " << config->controlIntervalMsec
            << " != SIM_TIME_STEP_MSEC = " << SIM_TIME_STEP_MSEC
            << ". The .ini cadence and the compiled tick constant must agree "
            << "(change both together when retraining at a new rate). Per "
            << "contracts/cadence-config.md." << std::endl;
        exit(1);
    }

    // === 044 FR-011 — EvalVariationScale: -1 or [0, 1] ====================
    if (!evalVariationScaleValid(config->evalVariationScale)) {
        out << "FATAL ERROR: EvalVariationScale = " << config->evalVariationScale
            << " is invalid; use -1 (the weights file's stored variation_scale) "
            << "or a strength in [0, 1]. Per specs/044-m1-craft-history/"
            << "contracts/config-keys.md." << std::endl;
        exit(1);
    }

    // === 045 parity upgrade — latency/jitter/gyro-bias/compass-yaw ========
    if (!simParityConfigValid(config->computeLatencyMsec,
                              config->computeLatencyJitterSigmaMsec,
                              config->craftGyroBiasSigmaDps,
                              config->craftCompassYawSigmaDeg)) {
        out << "FATAL ERROR: Invalid 045 parity parameters: "
            << "ComputeLatencyMsec=" << config->computeLatencyMsec
            << " (must be in [0, 45]), "
            << "ComputeLatencyJitterSigmaMsec=" << config->computeLatencyJitterSigmaMsec
            << ", CraftGyroBiasSigmaDps=" << config->craftGyroBiasSigmaDps
            << ", CraftCompassYawSigmaDeg=" << config->craftCompassYawSigmaDeg
            << " (all sigmas must be finite >= 0)." << std::endl;
        exit(1);
    }

    // === 045 Phase 0d — objective / effort / elitism / weight-decay =======
    if (!phase0dConfigValid(*config)) {
        out << "FATAL ERROR: Invalid 045 Phase 0d parameters: "
            << "FitDistScaleBehind=" << config->fitDistScaleBehind << " (> 0)"
            << ", FitDistScaleAhead=" << config->fitDistScaleAhead << " (> 0)"
            << ", FitConeAngleDeg=" << config->fitConeAngleDeg << " (> 0)"
            << ", FitCoreRadius=" << config->fitCoreRadius
            << ", FitApexOffset=" << config->fitApexOffset << " (must be > 0)"
            << ", FitGoalAlong=" << config->fitGoalAlong << " (must be <= 0)"
            << ", FitCoreAngleDeg=" << config->fitCoreAngleDeg << " (must be in [0, 180])"
            << ", FitStreakDecayRatio=" << config->fitStreakDecayRatio
            << ", ControlEffortSlewTau=" << config->controlEffortSlewTau
            << ", InavRcExpo=" << config->inavRcExpo << " (must be in [0, 100])"
            << ", LexicographicElitismBand=" << config->lexicographicElitismBand << " (must be in [0, 1])"
            << ", LexicaseScoreEpsScale=" << config->lexicaseScoreEpsScale << " (must be > 0)"
            << ", NNWeightDecay=" << config->nnWeightDecay << " (must be in [0, 1))."
            << std::endl;
        exit(1);
    }

    // === 032 PHASE 1 — CepGateThreshold range validation ===============
    // (Parsed above via the macro; loud-fail on out-of-range here.)
    if (config->cepGateThreshold < 0.0 || config->cepGateThreshold > 2.0) {
        out << "FATAL ERROR: CepGateThreshold = "
            << config->cepGateThreshold
            << " is out of range [0.0, 2.0]. Defaults to 1.25 (matches "
            << "kCepSentinelThreshold). Per specs/032-tracker-nn-enhancements"
            << "/contracts/ini_schema.md." << std::endl;
        exit(1);
    }

    // === Mode validation (loud-fail per FR-011 mutual-exclusion) =======
    // Pathgen-mode: anything goes; tracker-* fields are inert defaults.
    // Tracker-mode: TrackerSourceRun is required; loud-fail if missing.
    // Strict mutual-exclusion of pathgen-only fields in tracker mode is
    // soft for v1 (warn on misconfig rather than reject) — the inih
    // reader doesn't expose "was this key in the file vs defaulted",
    // and most pathgen fields (RabbitSpeed*, Selection*, Demetic*) are
    // shared across modes anyway.
    if (config->mode != "pathgen" && config->mode != "tracker") {
        out << "FATAL ERROR: Mode = '" << config->mode
            << "' invalid; must be 'pathgen' or 'tracker'" << std::endl;
        exit(1);
    }
    if (config->mode == "tracker" && config->trackerSourceRun.empty()) {
        out << "FATAL ERROR: Mode = tracker requires TrackerSourceRun "
            << "(S3 key '<run-id>/gen<N>.dmp[.zst]' or local path)"
            << std::endl;
        exit(1);
    }
    // 035: source bucket is explicit (M2 source = an M1 run in autoc-m1, distinct
    // from s3Bucket=autoc-m2 output). No silent fallback to s3Bucket.
    if (config->mode == "tracker" && config->trackerSourceBucket.empty()) {
        out << "FATAL ERROR: Mode = tracker requires TrackerSourceBucket "
            << "(bucket holding TrackerSourceRun, e.g. autoc-m1; no s3Bucket fallback)"
            << std::endl;
        exit(1);
    }
    if (config->mode == "tracker") {
        std::string err;
        if (!trackerCameraAndSignalConfigValid(*config, &err)) {
            out << "FATAL ERROR: " << err << std::endl;
            exit(1);
        }
        if (config->trackerSignalMode == "REALISTIC" &&
            !config->signalLayerSnrQuality &&
            !config->signalLayerAcquisition &&
            !config->signalLayerRateSmear &&
            !config->signalLayerBackdropClutter) {
            out << "WARNING: TrackerSignalMode = REALISTIC with all four SignalLayer* = 0 "
                << "(equivalent to PERFECT except emission-darkness gate)" << std::endl;
        }
    }

    // Print S3 configuration
    if (config->s3Profile != "default") {
        out << "S3 Configuration: Using MinIO S3 (profile: " << config->s3Profile << ", bucket: " << config->s3Bucket << ")" << std::endl;
    } else {
        out << "S3 Configuration: Using AWS S3 (profile: " << config->s3Profile << ", bucket: " << config->s3Bucket << ")" << std::endl;
    }

    initialized = true;
}

AutocConfig& ConfigManager::getConfig() {
    if (!initialized) {
        std::cerr << "Error: ConfigManager not initialized. Call ConfigManager::initialize() first." << std::endl;
        static AutocConfig defaultConfig;
        return defaultConfig;
    }
    return *config;
}

bool ConfigManager::isInitialized() {
    return initialized;
}

std::shared_ptr<Aws::S3::S3Client> ConfigManager::getS3Client() {
    if (!initialized) {
        std::cerr << "Error: ConfigManager not initialized. Call ConfigManager::initialize() first." << std::endl;
        return nullptr;
    }

    const AutocConfig& cfg = getConfig();

    Aws::Client::ClientConfiguration clientConfig;
    Aws::Client::AWSAuthV4Signer::PayloadSigningPolicy policy = Aws::Client::AWSAuthV4Signer::PayloadSigningPolicy::RequestDependent;

    if (cfg.s3Profile != "default") {
        clientConfig.endpointOverride = "http://localhost:9000";
        clientConfig.scheme = Aws::Http::Scheme::HTTP;
        clientConfig.verifySSL = false;
        policy = Aws::Client::AWSAuthV4Signer::PayloadSigningPolicy::Never;
    }

    auto credentialsProvider = Aws::MakeShared<Aws::Auth::ProfileConfigFileAWSCredentialsProvider>(
        "CredentialsProvider", cfg.s3Profile.c_str());

    return Aws::MakeShared<Aws::S3::S3Client>("S3Client",
        credentialsProvider,
        clientConfig,
        policy,
        false
    );
}
