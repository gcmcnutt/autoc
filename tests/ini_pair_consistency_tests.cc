// 041 — training/eval ini agreement on INPUT- and FITNESS-affecting knobs.
//
// WHY THIS EXISTS. The eval-vs-training bitwise gate compares a re-evaluated
// genome's fitness against its stored training fitness. That comparison is only
// meaningful if the eval ini presents the SAME policy inputs and the SAME
// objective as the training ini. When it does not, the gate fails — and it
// fails looking exactly like a code regression, which is the expensive way to
// discover an ini typo.
//
// 041/045 makes this sharper: EnableAccelInputs / AccelScaleG change the NN
// INPUT VECTOR itself, and 043/044 craft + wind-envelope + entry-dither knobs
// change the simulated physics and environment. A mismatch there evaluates a
// different policy or aircraft.
//
// ⚠️ HOW THIS DIFFERS FROM THE PINS T008 REMOVED. T008 stripped assertions on
// production VALUES (`FitStreakThreshold == 0.5`) because an operator retuning a
// knob would fail a test for a reason unrelated to correctness. This asserts a
// RELATIONSHIP — that two files agree — which stays true under any retune, as
// long as both files are edited. It cannot fire spuriously on a deliberate
// change; it fires on a half-applied one.
//
// ⚠️ SCENARIO SHAPE IS DELIBERATELY NOT CHECKED for every pair. autoc-eval.ini
// was repointed on 2026-07-10 to 7 random paths for novel-geometry
// generalization, so it MUST differ from autoc.ini in path count and generator.
// Only the shape-matched repro pair is held to that.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "autoc/eval/pathgen_core.h"

namespace {

// Minimal ini scan: `Key = value  # comment`. Deliberately not INIReader —
// this test is about what the FILES say, and going through the parser would
// fold in defaults for absent keys, which is precisely what it must detect.
// Resolve against the repo root baked in at configure time. The ALL target
// runs test binaries from the build dir while ctest can run them from
// anywhere, so a relative path would pass in one harness and fail in the other
// — and "cannot open" would read as a missing ini rather than a wrong cwd.
#ifndef AUTOC_SOURCE_DIR
#error "AUTOC_SOURCE_DIR must be defined by the build (see CMakeLists.txt)"
#endif

std::string repoPath(const std::string& rel) {
    return std::string(AUTOC_SOURCE_DIR) + "/" + rel;
}

std::map<std::string, std::string> readKeys(const std::string& relPath) {
    const std::string path = repoPath(relPath);
    std::map<std::string, std::string> out;
    std::ifstream in(path);
    EXPECT_TRUE(in.is_open()) << "cannot open " << path;
    std::string line;
    while (std::getline(in, line)) {
        const size_t hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        const size_t semi = line.find(';');
        if (semi != std::string::npos) line = line.substr(0, semi);
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;

        std::string key = line.substr(0, eq);
        std::string val = line.substr(eq + 1);
        auto trim = [](std::string& s) {
            const size_t b = s.find_first_not_of(" \t\r\n");
            const size_t e = s.find_last_not_of(" \t\r\n");
            s = (b == std::string::npos) ? std::string() : s.substr(b, e - b + 1);
        };
        trim(key);
        trim(val);
        if (key.empty() || val.empty()) continue;
        out[key] = val;
    }
    return out;
}

// Knobs that change the NN input vector, objective, or simulated aircraft/env.
// A difference in any of these makes a training/eval comparison meaningless.
const std::vector<std::string> kInputAndObjectiveKeys = {
    // 041 US4 — these change the INPUT VECTOR itself.
    "EnableAccelInputs", "AccelScaleG",
    // The objective's geometry & selection parity.
    "FitDistScaleBehind", "FitDistScaleAhead", "FitConeAngleDeg",
    "FitCoreRadius", "FitApexOffset", "FitGoalAlong", "FitCoreAngleDeg",
    "FitStreakThreshold", "FitStreakRampSec", "FitStreakMultiplierMax",
    "FitStreakDecayRatio",
    "ControlEffortTiebreak", "ControlEffortSlewTau", "InavRcExpo",
    "LexicographicElitismBand", "NNWeightDecay",
    "LexicaseEpsilonMode", "OobCrashPenaltyWeight", "HullCrashPenaltyFactor",
    "VariationRampStep",
    // Cadence + actuation + 045 compute latency/jitter: change what the policy experiences per tick.
    "ControlIntervalMsec", "ComputeLatencyMsec", "ComputeLatencyJitterSigmaMsec", "ServoModelEnabled",
    // 043 t4 wind envelope + 045 entry position dither.
    "WindDirectionSigma",
    "WindSpeedMinMps", "WindSpeedMaxMps",
    "WindTurbIntensityMin", "WindTurbIntensityMax",
    "WindGustLengthScaleMin", "WindGustLengthScaleMax",
    "ThermalStrengthScaleMin", "ThermalStrengthScaleMax", "ThermalCountMax",
    "EntryPositionRadiusSigma", "EntryPositionAltSigma",
    // 043 US5 / 044 / 045 / 047 craft IMU, gyro-bias, compass-yaw, drag & damping variation axes.
    "CraftDragSigma",
    "CraftImuMisalignSigma", "CraftGyroScaleSigma",
    "CraftAccelScaleSigma", "CraftAccelBiasSigma",
    "CraftCmQSigma", "CraftClPSigma",
    "CraftGyroBiasSigmaDps", "CraftCompassYawSigmaDeg",
    // 047 US2 achievable M1 target speed envelope parity.
    "RabbitSpeedNominal", "RabbitSpeedSigma", "RabbitSpeedMin", "RabbitSpeedMax",
    // 043 T100 M1 path-3 switch (present in M1 full pairs, absent in basic/tracker).
    "AeroStandardPath3",
    // 046 Layout v5: EnablePredictorHead retired; TrailDistance present in tracker pairs.
    "TrailDistance",
    // 041 T041f + 046 US3 — camera GEOMETRY + signal mode (present in tracker pairs, absent in M1).
    "CameraPixelsH", "CameraPixelsV", "CameraDegPerPixel",
    "CameraMaxHalfAngleDeg", "CameraDetectionRangeM", "TrackerSignalMode",
};

// Additionally required of a BITWISE-REPRO pair: the scenario set itself.
const std::vector<std::string> kScenarioShapeKeys = {
    "SimNumPathsPerGeneration", "PathGeneratorMethod", "RandomPathSeedB",
};

void expectAgreement(const std::string& trainPath, const std::string& evalPath,
                     const std::vector<std::string>& keys, const char* why) {
    const auto train = readKeys(trainPath);
    const auto eval = readKeys(evalPath);

    for (const auto& key : keys) {
        const auto t = train.find(key);
        const auto e = eval.find(key);
        const bool inTrain = (t != train.end());
        const bool inEval = (e != eval.end());

        // Present in one and absent in the other is the SILENT case: the absent
        // side falls back to a compiled default that may happen to match today
        // and stop matching after any default change. Both or neither.
        ASSERT_EQ(inTrain, inEval)
            << key << " is declared in only one of " << trainPath << " / "
            << evalPath << " — declare it in both, or neither. " << why;
        if (!inTrain) continue;

        EXPECT_EQ(t->second, e->second)
            << key << " differs: " << trainPath << " has '" << t->second
            << "', " << evalPath << " has '" << e->second << "'. " << why;
    }
}

const char* kInputWhy =
    "These change the NN input vector or the objective, so an eval run would "
    "score a different policy against a different target and the bitwise gate "
    "would fail looking like a code regression.";

}  // namespace

// ---------------------------------------------------------------------------
// The bitwise-repro pair — held to BOTH key sets.
// ---------------------------------------------------------------------------

TEST(IniPairConsistency, BasicM1TrainingAndEvalAgreeOnInputsAndObjective) {
    expectAgreement("autoc-basic-m1.ini", "autoc-basic-m1-eval.ini",
                    kInputAndObjectiveKeys, kInputWhy);
}

TEST(IniPairConsistency, BasicM1TrainingAndEvalAgreeOnScenarioShape) {
    // This is the pair the determinism check actually runs on, so its scenario
    // set must match too — not just its inputs.
    expectAgreement("autoc-basic-m1.ini", "autoc-basic-m1-eval.ini",
                    kScenarioShapeKeys,
                    "This is the BITWISE-REPRO pair; a different scenario set "
                    "cannot reproduce a stored fitness.");
}

// ---------------------------------------------------------------------------
// The generalization pairs — inputs/objective only, shape deliberately free.
// ---------------------------------------------------------------------------

TEST(IniPairConsistency, M1TrainingAndEvalAgreeOnInputsAndObjective) {
    // autoc-eval.ini runs NOVEL geometry on purpose (2026-07-10), so its path
    // count and generator differ from autoc.ini by design and are NOT checked.
    // The inputs and the objective still must match: otherwise "generalizes
    // worse" and "was scored differently" are indistinguishable.
    expectAgreement("autoc.ini", "autoc-eval.ini",
                    kInputAndObjectiveKeys, kInputWhy);
}

TEST(IniPairConsistency, M1VisualEvalAgreesOnInputsAndObjective) {
    expectAgreement("autoc.ini", "autoc-eval-visual.ini",
                    kInputAndObjectiveKeys, kInputWhy);
}

TEST(IniPairConsistency, M2TrackerTrainingAndEvalAgreeOnInputsAndObjective) {
    expectAgreement("autoc-tracker.ini", "autoc-eval-tracker.ini",
                    kInputAndObjectiveKeys, kInputWhy);
}

TEST(IniPairConsistency, M2TrackerVisualEvalAgreesOnInputsAndObjective) {
    expectAgreement("autoc-tracker.ini", "autoc-eval-tracker-visual.ini",
                    kInputAndObjectiveKeys, kInputWhy);
}

// ---------------------------------------------------------------------------
// M2's estimator thresholds — tracker inis only.
// ---------------------------------------------------------------------------

TEST(IniPairConsistency, M2EstimatorThresholdsAgreeAcrossTrackerInis) {
    const std::vector<std::string> kEstimator = {
        "EnvelopeSpanLo", "EnvelopeSpanHi", "EnvelopeCentroidRadius",
    };
    const char* why =
        "The M2 IN_ENVELOPE flag is an ESTIMATE produced from these thresholds, "
        "so a mismatch changes an input the policy reads.";
    expectAgreement("autoc-tracker.ini", "autoc-eval-tracker.ini", kEstimator, why);
    expectAgreement("autoc-tracker.ini", "autoc-eval-tracker-visual.ini", kEstimator, why);
}

// ---------------------------------------------------------------------------
// 047 US2 (FR-008, FR-009): autoc.ini RabbitSpeedNominal MUST match the
// single shared kDefaultRabbitSpeedMps constant consumed by Xiao flight code.
// ---------------------------------------------------------------------------

TEST(IniPairConsistency, M1RabbitSpeedNominalMatchesSharedCodeConstant_047) {
    const auto keys = readKeys("autoc.ini");
    ASSERT_TRUE(keys.count("RabbitSpeedNominal"));
    ASSERT_TRUE(keys.count("RabbitSpeedSigma"));
    ASSERT_TRUE(keys.count("RabbitSpeedMin"));
    ASSERT_TRUE(keys.count("RabbitSpeedMax"));

    const double nom   = std::stod(keys.at("RabbitSpeedNominal"));
    const double sigma = std::stod(keys.at("RabbitSpeedSigma"));
    const double lo    = std::stod(keys.at("RabbitSpeedMin"));
    const double hi    = std::stod(keys.at("RabbitSpeedMax"));

    EXPECT_NEAR(nom, static_cast<double>(kDefaultRabbitSpeedMps), 1e-6)
        << "autoc.ini RabbitSpeedNominal must equal shared kDefaultRabbitSpeedMps (FR-009)";
    EXPECT_GT(sigma, 0.0);
    EXPECT_LT(lo, nom);
    EXPECT_GT(hi, nom);
    EXPECT_GE(lo, 9.0);
    EXPECT_LE(hi, 19.0);
}
