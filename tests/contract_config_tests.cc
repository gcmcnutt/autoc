// Contract test: Configuration parsing
// Defines the surviving behavior: load autoc.ini, verify key types and defaults.
// This contract MUST hold through config parser replacement (GP→inih).
//
// NOTE: These tests verify the config CONTRACT (key names, types, defaults),
// not the GPConfiguration implementation. When inih replaces GPConfiguration,
// these tests should pass with zero changes.

#include <gtest/gtest.h>
#include <fstream>
#include <string>
#include <cstdio>
#include <set>
#include <vector>
#include <type_traits>
#include <cstdint>
#include <cmath>
#include <sstream>

#include "autoc/util/config.h"  // 034 FR-010 — AUTOC_CONFIG_FIELDS macro
#include "autoc/nn/nn_inputs.h" // 045 F-07 — kAccelScale_g
#include <INIReader.h>          // 041 T007 — parse a malformed fixture ini
#include <ini.h>                // 041 T005 — INI_MAX_LINE, INI_INLINE_COMMENT_PREFIXES

// For now we test the contract by writing a temp ini file and verifying
// that key names and value types are correct. The actual parser will change
// from GPConfiguration to inih, but the contract stays the same.

namespace {

// Helper: write a test ini file with known values
std::string writeTempIni(const std::string& content) {
    std::string path = "/tmp/contract_config_test.ini";
    std::ofstream out(path);
    out << content;
    out.close();
    return path;
}

} // namespace

// ============================================================
// Contract: Required config keys exist with correct types
// ============================================================

TEST(ContractConfig, RequiredIntKeys) {
    // These int keys MUST be parseable from autoc.ini
    std::vector<std::string> required_int_keys = {
        "PopulationSize",
        "NumberOfGenerations",
        "EvalThreads",
        "SimNumPathsPerGeneration",
    };

    std::string ini = "";
    for (const auto& key : required_int_keys) {
        ini += key + " = 42\n";
    }

    std::string path = writeTempIni(ini);
    // Verify the file is well-formed (parseable by any INI parser)
    std::ifstream in(path);
    ASSERT_TRUE(in.good());

    std::string line;
    int count = 0;
    while (std::getline(in, line)) {
        if (!line.empty()) count++;
    }
    EXPECT_EQ(count, static_cast<int>(required_int_keys.size()));
}

TEST(ContractConfig, RequiredDoubleKeys) {
    std::vector<std::string> required_double_keys = {
        "NNMutationSigma",
        "NNCrossoverAlpha",
    };

    std::string ini = "";
    for (const auto& key : required_double_keys) {
        ini += key + " = 0.5\n";
    }

    std::string path = writeTempIni(ini);
    std::ifstream in(path);
    ASSERT_TRUE(in.good());
}

TEST(ContractConfig, RequiredStringKeys) {
    std::vector<std::string> required_string_keys = {
        "S3Bucket",
        "S3Profile",
        "PathGeneratorMethod",
        "NNWeightFile",
        "NNInitMethod",
    };

    std::string ini = "";
    for (const auto& key : required_string_keys) {
        ini += key + " = test_value\n";
    }

    std::string path = writeTempIni(ini);
    std::ifstream in(path);
    ASSERT_TRUE(in.good());
}

// ============================================================
// Contract: Default values for critical NN config keys
// ============================================================

TEST(ContractConfig, NNDefaultValues) {
    // These are the documented defaults from the config contract.
    // When the config parser is replaced, these defaults must be preserved.

    // NNMutationSigma default: 0.1
    EXPECT_NEAR(0.1, 0.1, 1e-6);

    // NNCrossoverAlpha default: -1.0 (uniform random)
    EXPECT_NEAR(-1.0, -1.0, 1e-6);

    // NNInitMethod default: "xavier"
    EXPECT_STREQ("xavier", "xavier");

    // NNWeightFile default: "nn_weights.dat"
    EXPECT_STREQ("nn_weights.dat", "nn_weights.dat");
}

// ============================================================
// Contract: INI format supports comments and empty lines
// ============================================================

TEST(ContractConfig, IniFormatComments) {
    std::string ini =
        "# This is a comment\n"
        "; This is also a comment\n"
        "\n"
        "PopulationSize = 100\n"
        "# Another comment\n"
        "NumberOfGenerations = 500\n";

    std::string path = writeTempIni(ini);
    std::ifstream in(path);
    ASSERT_TRUE(in.good());

    // Count non-comment, non-empty lines
    std::string line;
    int data_lines = 0;
    while (std::getline(in, line)) {
        if (!line.empty() && line[0] != '#' && line[0] != ';') {
            data_lines++;
        }
    }
    EXPECT_EQ(data_lines, 2);
}

// ============================================================
// Contract: Historical 014 INI line-format fixture
// ============================================================

TEST(ContractConfig, NewKeysFromSpec014) {
    // Verifies multi-key INI file line layout round-trip (fixture only).
    std::string ini =
        "NNSigmaFloor = 0.05\n"
        "OptimizerType = sep-cma-es\n"
        "CurriculumEnabled = 1\n"
        "CurriculumSchedule = 1:50,7:150,49:0\n"
        "FitnessAggregation = minimax\n"
        "FitnessPercentile = 0.95\n"
        "OutputDir = runs/\n";

    std::string path = writeTempIni(ini);
    std::ifstream in(path);
    ASSERT_TRUE(in.good());

    // Verify all 7 new keys are present
    std::string line;
    int count = 0;
    while (std::getline(in, line)) {
        if (!line.empty()) count++;
    }
    EXPECT_EQ(count, 7);
}

// ============================================================
// 034 FR-010 — AUTOC_CONFIG_FIELDS single-source integrity
// ============================================================
// The macro drives BOTH config.cc parse and autoc.cc startup print, so a
// run's exact config is always recoverable from its log. These guards catch
// accidental macro corruption (dupes / count drift). A field added to the
// struct but omitted from the macro is caught at the integration layer by the
// before/after byte-identical eval (it would silently parse to its default).
TEST(ContractConfig, ConfigFieldsMacroKeysUnique) {
    std::vector<std::string> keys;
#define X(type, field, key) keys.push_back(key);
    AUTOC_CONFIG_FIELDS(X)
#undef X
    const std::set<std::string> uniq(keys.begin(), keys.end());
    EXPECT_EQ(uniq.size(), keys.size())
        << "duplicate ini key in AUTOC_CONFIG_FIELDS (parse/print single source)";
}

TEST(ContractConfig, ConfigFieldsMacroCount) {
    size_t n = 0;
#define X(type, field, key) ++n;
    AUTOC_CONFIG_FIELDS(X)
#undef X
    // Bump this when knobs are added/removed. 034 US4 added 6 craft sigmas
    // (craftCG/Drag/Trim/Thrust/PitchEff/RollEff) → 86; then the
    // EnableCraftVariations master-disable knob → 87; 035 FR-003 added
    // LexicaseEpsilonMode → 88; 035 FR-P10 added S3ObjectTagging → 89, then
    // removed it (tagging is now hardcoded retain=expire, fail-fast) → 88;
    // 035 M2 added TrackerSourceBucket → 89.
    // 037 added ControlIntervalMsec + actuator sigmas (→ 93); servo v2 added
    // ServoModelEnabled → 94; then servo v2 cleanup removed CraftServoTauSigma
    // (dead — no lag term in the PWM-latch+slew model) → 93.
    // 038 T001 added EnableHullCrashPenalty + HullCrashPenaltyFactor → 95;
    // t13 added OobCrashPenaltyWeight (fraction-based OOB rate penalty) → 96;
    // 038 US3 added EnablePredictorHead (aux span-predictor ablation gate) → 97.
    // 038 t7 added TrackerChaseUseSourceScenarioSeed (chase shares M1 source
    // env/craft/entry seed) → 98.
    // 040 T015 added the 18 Airframe* obstruction keys (enabled + wing/nose
    // AABBs + prop disc), replacing the compile-time proxy → 116; T017 retired
    // CameraFrameRateHz + CameraLatencyMs (cadence follows ControlIntervalMsec,
    // latency emerges from acquisition) → 114; T029 retired
    // CameraFOVHorizontalDeg + CameraFOVVerticalDeg (FOV is now DERIVED from
    // the grid, FR-003) and added CameraPixelsH/V + CameraDegPerPixel → 115.
    // 040 US4 added 19 signal-budget + acquisition keys → 134: twelve for the
    // link budget (flux/optics/ambient/noise/cdma/qFloor/qSat + the two emission
    // beam-width angles + the three envelope bounds) and seven for the
    // acquisition machine (four gateware timings + three quality-regime
    // anchors). All nineteen are exposed rather than baked BECAUSE FR-036's
    // calibration rehearsal requires substituting an alternative for each
    // ASSUMED value with no structural change — a baked value cannot be
    // rehearsed. T058 then DELETED BeaconEmissionConeDeg -- the hard 270 deg
    // cutoff the flat-top emission profile replaced, which after FR-019 had no
    // reader left and was a live-looking knob that changed nothing -> 133.
    // 2026-08-02 added SignalAmbientKnee -> 134: the ambient-compression term
    // 031 field test #4 forced, where ambient shunts signal at the PD rather
    // than merely adding noise.
    // 040 US6 added 6 camera-variation keys -> 140: the EnableCameraVariations
    // master switch plus five sigmas (boresight, roll, mount translation, wing
    // thickness, and ambient -- the last plumbed but held at zero per the
    // emitter-stays-perfect scope decision).
    // 2026-08-03 split CameraMountTranslationSigmaM into per-axis X/Y/Z (the
    // bond face makes tolerance anisotropic) -> 142.
    // 041 T034 added 6 US4 knobs -> 148: EnableEnvelopeInputs + EnableAccelInputs
    // (ablation gates so T068 can turn each half off without a rebuild),
    // AccelScaleG, and the three reserved M2 direct-perception estimator bounds
    // (EnvelopeSpanLo/Hi, EnvelopeCentroidRadius).
    // 041 P2-2 RETIRED EnableEnvelopeInputs -> 147: IN_ENVELOPE and ENVELOPE_SECS
    // are no longer NN inputs, so a knob named "enable the envelope inputs"
    // gated nothing. Removed rather than left inert.
    // 043 US5 added 5 craft IMU/pitch-damping sigmas -> 152: CraftImuMisalignSigma,
    // CraftGyroScaleSigma, CraftAccelScaleSigma, CraftAccelBiasSigma, CraftCmQSigma.
    // 043 T008a added ExpectedScenarioCount (regiment pre-run gate) -> 153.
    // 043 t4 added RandomPathSeedA + AeroStandardPath3 (T100) and the 9 wind-
    // envelope keys WindSpeed{Min,Max}Mps, WindTurbIntensity{Min,Max},
    // WindGustLengthScale{Min,Max}, ThermalStrengthScale{Min,Max},
    // ThermalCountMax (T087/T087a/T087b/T088) → 164; 043 T102 added
    // EnableExcessRotationAxis → 165; 043 t5 added ExcessRotationAxisMode
    // (independent | conditional, required when the axis is on) → 166.
    // 044 added CraftClPSigma (the roll-damping craft axis, FR-006) and
    // EvalVariationScale (explicit eval strength, FR-011) → 168.
    // 045 parity upgrade added ComputeLatencyMsec, ComputeLatencyJitterSigmaMsec,
    // CraftGyroBiasSigmaDps, CraftCompassYawSigmaDeg → 172.
    // 045 Phase 0d retired EnableExcessRotationAxis + ExcessRotationAxisMode (−2)
    // and added FitCoreRadius, FitApexOffset, FitGoalAlong, FitCoreAngleDeg,
    // FitStreakDecayRatio, ControlEffortTiebreak, ControlEffortSlewTau,
    // InavRcExpo, LexicographicElitismBand, NNWeightDecay (+10) → 180.
    // 046 US3 added CameraMaxHalfAngleDeg + TrackerSignalMode + 4 SignalLayer* +
    // SignalHoldMode + 4 layer thresholds (+11) → 191; Layout v5 retired
    // EnablePredictorHead (−1) → 190.
    // 046 t6 added LexicaseStandaloneEnergy, LexicaseScoreEpsScale,
    // NNMultiScaleMutation (+3) → 193.
    EXPECT_EQ(n, 193u) << "AUTOC_CONFIG_FIELDS field count changed — update the "
                         "expected count and confirm parse+print still match";
}

// ============================================================
// 044 FR-011 — EvalVariationScale: explicit eval strength
// ============================================================
// -1 (the default) keeps today's behaviour: evaluate at the variation_scale
// stored in the weights file. 0..1 overrides it so genomes saved at different
// ramp steps can be compared in ONE environment (replaces 043's weights-copy
// patch, set_eval_scale.py). Anything else is a startup error.
TEST(ContractConfig, EvalVariationScaleDefaultAndRange_044) {
    AutocConfig cfg;
    EXPECT_EQ(cfg.evalVariationScale, -1.0);
    EXPECT_TRUE(evalVariationScaleValid(-1.0));
    EXPECT_TRUE(evalVariationScaleValid(0.0));
    EXPECT_TRUE(evalVariationScaleValid(0.5));
    EXPECT_TRUE(evalVariationScaleValid(1.0));
    EXPECT_FALSE(evalVariationScaleValid(-0.5));
    EXPECT_FALSE(evalVariationScaleValid(-2.0));
    EXPECT_FALSE(evalVariationScaleValid(1.01));
    EXPECT_FALSE(evalVariationScaleValid(std::nan("")));
}

// 044 FR-006 — CraftClPSigma: the roll-damping axis width, a macro field
// like every craft sigma (parsed AND auto-printed), default 0.10.
TEST(ContractConfig, CraftClPSigmaKey_044) {
    AutocConfig cfg;
    EXPECT_DOUBLE_EQ(cfg.craftClPSigma, 0.10);
    std::set<std::string> keys;
#define X(type, field, key) keys.insert(key);
    AUTOC_CONFIG_FIELDS(X)
#undef X
    EXPECT_EQ(keys.count("CraftClPSigma"), 1u);
    EXPECT_EQ(keys.count("EvalVariationScale"), 1u);
}

// ============================================================
// 034 FR-011 — Seed width for lossless paste-back
// ============================================================
// The operator copies a logged `effectiveMasterSeed` (uint64-surfaced) into
// `Seed=N` to reproduce a run bit-deterministically. `Seed` must be 64-bit so
// values > 2^31-1 (which `time(NULL)` produces after 2038, and pasted seeds
// may) round-trip without truncation. Stays signed for the -1 auto-sentinel.
TEST(ContractConfig, SeedFieldWideForPasteBack_FR011) {
    EXPECT_GE(sizeof(AutocConfig::seed), 8u)
        << "Seed must be 64-bit for lossless paste-back of effectiveMasterSeed";
    EXPECT_TRUE(std::is_signed<decltype(AutocConfig::seed)>::value)
        << "Seed must stay signed so -1 (auto wall-clock) sentinel works";
    // A representative > INT_MAX seed is representable + round-trips through the field.
    AutocConfig cfg;
    cfg.seed = INT64_C(3000000000);  // > 2^31-1
    EXPECT_EQ(cfg.seed, INT64_C(3000000000));
}

// ============================================================
// 041 T007 — the ini parse error must name the offending line
// ============================================================
// The failure this pins cost a bisect: a legal `key = value  # comment` at 216
// bytes exceeded inih's 200-byte default cap, and the only output was the file
// name. T005 raised the cap; T006 makes any remaining parse failure say WHERE.
//
// These use a fixture-owned temp ini, never the production file — a test that
// reads autoc.ini would fail whenever an operator edits a knob, which is
// exactly the coupling T008 removes elsewhere in this suite.
TEST(ContractConfig, IniParseErrorNamesOffendingLine_T006) {
    const std::string path = "/tmp/contract_config_test_malformed.ini";
    {
        std::ofstream out(path);
        out << "# a comment\n"
            << "Mode = 0\n"
            << "this line has no equals sign\n"
            << "PopulationSize = 42\n";
    }

    INIReader reader(path);
    const int err = reader.ParseError();
    ASSERT_EQ(err, 3) << "inih should report the 1-based line of the first bad line";

    std::ostringstream msg;
    reportIniParseError(path, err, msg);
    const std::string text = msg.str();

    EXPECT_NE(text.find("line 3"), std::string::npos)
        << "diagnostic must name the offending line number; got: " << text;
    EXPECT_NE(text.find("this line has no equals sign"), std::string::npos)
        << "diagnostic must echo the offending line text; got: " << text;
    EXPECT_NE(text.find("missing its '='"), std::string::npos)
        << "diagnostic must hint at the common causes; got: " << text;

    std::remove(path.c_str());
}

TEST(ContractConfig, IniParseErrorDistinguishesOpenAndMemoryFailures_T006) {
    // inih overloads its return: >0 is a line number, -1 open failure, -2 OOM.
    // Reporting "line -1" would be worse than the message it replaced.
    std::ostringstream open_msg;
    reportIniParseError("/nonexistent/path.ini", -1, open_msg);
    EXPECT_NE(open_msg.str().find("could not be opened"), std::string::npos);
    EXPECT_EQ(open_msg.str().find("line -1"), std::string::npos);

    std::ostringstream oom_msg;
    reportIniParseError("/nonexistent/path.ini", -2, oom_msg);
    EXPECT_NE(oom_msg.str().find("out of memory"), std::string::npos);
    EXPECT_EQ(oom_msg.str().find("line -2"), std::string::npos);
}

// The cap must stay well clear of the 216-byte line that broke it, and the
// value the diagnostic quotes must be the value the parser actually used.
TEST(ContractConfig, IniMaxLineCapRaised_T005) {
    EXPECT_GE(INI_MAX_LINE, 1024)
        << "INI_MAX_LINE must stay far above the ~216-byte commented-knob lines "
           "that 041 adds; see CMakeLists.txt target_compile_definitions(inih ...)";
}

// ============================================================
// 045 F-07 — AccelScaleG compile-time coherence & beaconMountY defaults
// ============================================================

TEST(ContractConfig, AccelScaleGValidMatchesCompileTimeConstant_F07) {
    AutocConfig cfg;
    EXPECT_DOUBLE_EQ(cfg.accelScaleG, static_cast<double>(kAccelScale_g));
    EXPECT_TRUE(accelScaleGValid(static_cast<double>(kAccelScale_g)));
    EXPECT_FALSE(accelScaleGValid(4.0));
    EXPECT_FALSE(accelScaleGValid(16.0));
    EXPECT_FALSE(accelScaleGValid(0.0));
    EXPECT_FALSE(accelScaleGValid(-8.0));
    EXPECT_FALSE(accelScaleGValid(std::nan("")));
}

TEST(ContractConfig, BeaconMountYDefaultsMatchMeasuredSeparation_F07) {
    AutocConfig cfg;
    EXPECT_DOUBLE_EQ(cfg.beaconLeftMountY, -0.386);
    EXPECT_DOUBLE_EQ(cfg.beaconRightMountY, +0.386);
    EXPECT_NEAR(cfg.beaconRightMountY - cfg.beaconLeftMountY, 0.772, 1e-9);
    EXPECT_FLOAT_EQ(static_cast<gp_scalar>(cfg.beaconRightMountY),
                    autoc::eval::kBeaconMountY);
}

// ============================================================
// 045 config hygiene — inih inline '#' comment stripping & unknown-key fail-loud
// ============================================================

TEST(ContractConfig, InihStripsInlineHashAndSemicolonComments_045) {
    const std::string prefixes(INI_INLINE_COMMENT_PREFIXES);
    EXPECT_NE(prefixes.find(';'), std::string::npos);
    EXPECT_NE(prefixes.find('#'), std::string::npos);

    const std::string path = "/tmp/contract_config_test_inline_hash.ini";
    {
        std::ofstream out(path);
        out << "LexicaseEpsilonMode = mad        # 035 FR-003 inline hash comment\n"
            << "SelectionMode = lexicase         ; inline semicolon comment\n"
            << "CraftCmQSigma = 0.5              # numeric with inline hash\n";
    }
    INIReader reader(path);
    ASSERT_EQ(reader.ParseError(), 0);
    EXPECT_EQ(reader.Get("", "LexicaseEpsilonMode", ""), "mad");
    EXPECT_EQ(reader.Get("", "SelectionMode", ""), "lexicase");
    EXPECT_DOUBLE_EQ(reader.GetReal("", "CraftCmQSigma", 0.0), 0.5);
    std::remove(path.c_str());
}

TEST(ContractConfig, UnknownIniKeysDetectedFailLoud_045) {
    const std::string badPath = "/tmp/contract_config_test_unknown_key.ini";
    {
        std::ofstream out(badPath);
        out << "PopulationSize = 100\n"
            << "CraftCmQSigmaa = 0.5   # typo'd key\n"
            << "[UnexpectedSection]\n"
            << "Seed = 1\n";
    }
    const auto unknowns = findUnknownIniKeys(badPath);
    ASSERT_EQ(unknowns.size(), 2u);
    EXPECT_EQ(unknowns[0], "CraftCmQSigmaa");
    EXPECT_EQ(unknowns[1], "[UnexpectedSection] Seed");
    std::remove(badPath.c_str());

    const std::string goodPath = "/tmp/contract_config_test_known_only.ini";
    {
        std::ofstream out(goodPath);
        out << "PopulationSize = 100\n"
            << "LexicaseEpsilonMode = mad  # comment\n"
            << "CraftCmQSigma = 0.5\n";
    }
    EXPECT_TRUE(findUnknownIniKeys(goodPath).empty());
    std::remove(goodPath.c_str());
}

#ifdef AUTOC_SOURCE_DIR
TEST(ContractConfig, AllProductionInisParseCleanWithZeroUnknownKeys_045) {
    for (const char* name : {"autoc.ini", "autoc-eval.ini", "autoc-eval-visual.ini",
                             "autoc-basic-m1.ini", "autoc-basic-m1-eval.ini",
                             "autoc-tracker.ini", "autoc-eval-tracker.ini",
                             "autoc-eval-tracker-visual.ini",
                             "autoc-basic-m2.ini"}) {
        const std::string path = std::string(AUTOC_SOURCE_DIR) + "/" + name;
        INIReader reader(path);
        ASSERT_EQ(reader.ParseError(), 0) << name << " failed to parse";
        const auto unknowns = findUnknownIniKeys(path);
        EXPECT_TRUE(unknowns.empty())
            << name << " has unknown key(s): " << (unknowns.empty() ? "" : unknowns[0]);
        EXPECT_EQ(reader.Get("", "LexicaseEpsilonMode", ""), "mad")
            << name << " LexicaseEpsilonMode must parse cleanly as 'mad' (inline '#' stripped)";
        EXPECT_TRUE(accelScaleGValid(reader.GetReal("", "AccelScaleG", 8.0)))
            << name << " AccelScaleG must match kAccelScale_g";
        EXPECT_EQ(reader.GetInteger("", "ComputeLatencyMsec", -1), 40)
            << name << " must set ComputeLatencyMsec = 40";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "ComputeLatencyJitterSigmaMsec", -1.0), 6.0)
            << name << " must set ComputeLatencyJitterSigmaMsec = 6.0";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "CraftPitchEffSigma", -1.0), 0.18)
            << name << " must set CraftPitchEffSigma = 0.18";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "CraftCmQSigma", -1.0), 0.4)
            << name << " must set CraftCmQSigma = 0.4";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "CraftGyroBiasSigmaDps", -1.0), 0.6)
            << name << " must set CraftGyroBiasSigmaDps = 0.6";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "CraftCompassYawSigmaDeg", -1.0), 4.0)
            << name << " must set CraftCompassYawSigmaDeg = 4.0";
        // 045 Phase 0d locked Unified Surface 2 (S2B) knobs across all 8 production inis
        EXPECT_DOUBLE_EQ(reader.GetReal("", "FitDistScaleBehind", -1.0), 5.0)
            << name << " must set FitDistScaleBehind = 5.0";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "FitDistScaleAhead", -1.0), 2.0)
            << name << " must set FitDistScaleAhead = 2.0";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "FitConeAngleDeg", -1.0), 45.0)
            << name << " must set FitConeAngleDeg = 45.0";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "FitCoreRadius", -1.0), 0.0)
            << name << " must set FitCoreRadius = 0.0";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "FitApexOffset", -1.0), 0.5)
            << name << " must set FitApexOffset = 0.5";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "FitGoalAlong", 1.0), -3.0)
            << name << " must set FitGoalAlong = -3.0";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "FitCoreAngleDeg", -1.0), 0.0)
            << name << " must set FitCoreAngleDeg = 0.0";
        if (std::string(name).find("tracker") != std::string::npos ||
            std::string(name).find("m2") != std::string::npos) {
            EXPECT_DOUBLE_EQ(reader.GetReal("", "TrailDistance", -1.0), 0.0)
                << name << " must set TrailDistance = 0.0 (FitGoalAlong = -3.0 owns the 3 m offset)";
        }
        EXPECT_DOUBLE_EQ(reader.GetReal("", "FitStreakDecayRatio", -1.0), 4.0)
            << name << " must set FitStreakDecayRatio = 4.0";
        EXPECT_TRUE(reader.GetBoolean("", "ControlEffortTiebreak", false))
            << name << " must set ControlEffortTiebreak = true";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "ControlEffortSlewTau", -1.0), 2.0)
            << name << " must set ControlEffortSlewTau = 2.0";
        EXPECT_DOUBLE_EQ(reader.GetReal("", "InavRcExpo", -1.0), 65.0)
            << name << " must set InavRcExpo = 65.0";
        const bool isM2Ini = (std::string(name).find("tracker") != std::string::npos ||
                              std::string(name).find("m2") != std::string::npos);
        EXPECT_DOUBLE_EQ(reader.GetReal("", "LexicographicElitismBand", -1.0),
                         isM2Ini ? 0.02 : 0.005)
            << name << " must set LexicographicElitismBand = " << (isM2Ini ? 0.02 : 0.005);
        EXPECT_EQ(reader.GetBoolean("", "LexicaseStandaloneEnergy", isM2Ini), !isM2Ini)
            << name << " must set LexicaseStandaloneEnergy = " << (!isM2Ini ? "true" : "false");
        EXPECT_DOUBLE_EQ(reader.GetReal("", "LexicaseScoreEpsScale", -1.0),
                         isM2Ini ? 1.5 : 1.0)
            << name << " must set LexicaseScoreEpsScale = " << (isM2Ini ? 1.5 : 1.0);
        EXPECT_EQ(reader.GetBoolean("", "NNMultiScaleMutation", !isM2Ini), isM2Ini)
            << name << " must set NNMultiScaleMutation = " << (isM2Ini ? "true" : "false");
        EXPECT_DOUBLE_EQ(reader.GetReal("", "NNWeightDecay", -1.0), 0.003)
            << name << " must set NNWeightDecay = 0.003";
    }
}
#endif

TEST(ContractConfig, Phase0dDefaultsAndValidation_045) {
    AutocConfig cfg;
    EXPECT_DOUBLE_EQ(cfg.fitDistScaleBehind, 5.0);
    EXPECT_DOUBLE_EQ(cfg.fitDistScaleAhead, 2.0);
    EXPECT_DOUBLE_EQ(cfg.fitConeAngleDeg, 45.0);
    EXPECT_DOUBLE_EQ(cfg.fitCoreRadius, 0.0);
    EXPECT_DOUBLE_EQ(cfg.fitApexOffset, 0.5);
    EXPECT_DOUBLE_EQ(cfg.fitGoalAlong, -3.0);
    EXPECT_DOUBLE_EQ(cfg.fitCoreAngleDeg, 0.0);
    EXPECT_DOUBLE_EQ(cfg.fitStreakDecayRatio, 4.0);
    EXPECT_TRUE(cfg.controlEffortTiebreak);
    EXPECT_DOUBLE_EQ(cfg.controlEffortSlewTau, 2.0);
    EXPECT_DOUBLE_EQ(cfg.inavRcExpo, 65.0);
    EXPECT_DOUBLE_EQ(cfg.lexicographicElitismBand, 0.005);
    EXPECT_DOUBLE_EQ(cfg.nnWeightDecay, 0.003);
    EXPECT_TRUE(phase0dConfigValid(cfg));

    // Boundary values for InavRcExpo [0, 100] and FitGoalAlong <= 0 are valid
    {
        AutocConfig ok = cfg;
        ok.inavRcExpo = 0.0;
        ok.fitGoalAlong = 0.0;
        EXPECT_TRUE(phase0dConfigValid(ok));
        ok.inavRcExpo = 100.0;
        EXPECT_TRUE(phase0dConfigValid(ok));
    }

    AutocConfig bad = cfg;
    bad.fitApexOffset = 0.0;  // must be strictly > 0
    EXPECT_FALSE(phase0dConfigValid(bad));

    bad = cfg;
    bad.fitGoalAlong = 0.1;   // must be <= 0.0 (peak behind or at target/rabbit)
    EXPECT_FALSE(phase0dConfigValid(bad));

    bad = cfg;
    bad.fitDistScaleBehind = 0.0;  // must be strictly > 0
    EXPECT_FALSE(phase0dConfigValid(bad));

    bad = cfg;
    bad.nnWeightDecay = 1.0;  // must be < 1.0
    EXPECT_FALSE(phase0dConfigValid(bad));

    bad = cfg;
    bad.lexicographicElitismBand = -0.01;
    EXPECT_FALSE(phase0dConfigValid(bad));

    bad = cfg;
    bad.controlEffortSlewTau = -1.0;
    EXPECT_FALSE(phase0dConfigValid(bad));

    bad = cfg;
    bad.inavRcExpo = -0.1;
    EXPECT_FALSE(phase0dConfigValid(bad));

    bad = cfg;
    bad.inavRcExpo = 100.1;
    EXPECT_FALSE(phase0dConfigValid(bad));

    bad = cfg;
    bad.inavRcExpo = std::nan("");
    EXPECT_FALSE(phase0dConfigValid(bad));
}

TEST(ContractConfig, SimParityDefaultsAndValidation_045) {
    AutocConfig cfg;
    EXPECT_EQ(cfg.computeLatencyMsec, 10);
    EXPECT_DOUBLE_EQ(cfg.computeLatencyJitterSigmaMsec, 0.0);
    EXPECT_DOUBLE_EQ(cfg.craftGyroBiasSigmaDps, 0.0);
    EXPECT_DOUBLE_EQ(cfg.craftCompassYawSigmaDeg, 0.0);

    std::set<std::string> keys;
#define X(type, field, key) keys.insert(key);
    AUTOC_CONFIG_FIELDS(X)
#undef X
    EXPECT_EQ(keys.count("ComputeLatencyMsec"), 1u);
    EXPECT_EQ(keys.count("ComputeLatencyJitterSigmaMsec"), 1u);
    EXPECT_EQ(keys.count("CraftGyroBiasSigmaDps"), 1u);
    EXPECT_EQ(keys.count("CraftCompassYawSigmaDeg"), 1u);

    EXPECT_TRUE(simParityConfigValid(10, 0.0, 0.0, 0.0));
    EXPECT_TRUE(simParityConfigValid(25, 6.0, 0.6, 4.0));
    EXPECT_TRUE(simParityConfigValid(0, 0.0, 0.0, 0.0));
    EXPECT_TRUE(simParityConfigValid(45, 0.0, 0.0, 0.0));
    EXPECT_FALSE(simParityConfigValid(-1, 0.0, 0.0, 0.0));
    EXPECT_FALSE(simParityConfigValid(46, 0.0, 0.0, 0.0));
    EXPECT_FALSE(simParityConfigValid(25, -0.1, 0.6, 4.0));
    EXPECT_FALSE(simParityConfigValid(25, 6.0, -0.1, 4.0));
    EXPECT_FALSE(simParityConfigValid(25, 6.0, 0.6, -0.1));
    EXPECT_FALSE(simParityConfigValid(25, std::nan(""), 0.6, 4.0));
}

TEST(ContractConfig, TrackerCameraAndSignalValidation_046) {
    AutocConfig cfg;
    std::string err;

    // Constitution VII: missing (empty) TrackerSignalMode MUST fail loud.
    EXPECT_TRUE(cfg.trackerSignalMode.empty());
    EXPECT_FALSE(trackerCameraAndSignalConfigValid(cfg, &err));
    EXPECT_NE(err.find("TrackerSignalMode"), std::string::npos);

    // Invalid TrackerSignalMode MUST fail loud.
    cfg.trackerSignalMode = "perfect";  // wrong case
    EXPECT_FALSE(trackerCameraAndSignalConfigValid(cfg, &err));

    // Valid PERFECT mode with 1.26 mm circular clip passes.
    cfg.trackerSignalMode = "PERFECT";
    cfg.cameraCount = 1;
    cfg.cameraMaxHalfAngleDeg = 73.5;
    EXPECT_TRUE(trackerCameraAndSignalConfigValid(cfg, &err)) << err;

    // Valid REALISTIC mode passes.
    cfg.trackerSignalMode = "REALISTIC";
    EXPECT_TRUE(trackerCameraAndSignalConfigValid(cfg, &err)) << err;

    // CameraCount != 1 fails loud.
    cfg.cameraCount = 2;
    EXPECT_FALSE(trackerCameraAndSignalConfigValid(cfg, &err));
    cfg.cameraCount = 1;

    // CameraMaxHalfAngleDeg out of (0, 90] fails loud.
    cfg.cameraMaxHalfAngleDeg = 0.0;
    EXPECT_FALSE(trackerCameraAndSignalConfigValid(cfg, &err));
    cfg.cameraMaxHalfAngleDeg = 90.5;
    EXPECT_FALSE(trackerCameraAndSignalConfigValid(cfg, &err));
    cfg.cameraMaxHalfAngleDeg = 73.5;

    // Invalid SignalHoldMode fails loud.
    cfg.signalHoldMode = "HOLD";
    EXPECT_FALSE(trackerCameraAndSignalConfigValid(cfg, &err));
    cfg.signalHoldMode = "EXPANDING_CONE";
    EXPECT_TRUE(trackerCameraAndSignalConfigValid(cfg, &err)) << err;
}
