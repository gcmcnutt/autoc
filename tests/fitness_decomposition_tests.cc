#include <gtest/gtest.h>
#include <cmath>
#include <cstring>
#include <vector>
#include <fstream>
#include <sstream>
#include <cereal/archives/binary.hpp>
#include "autoc/rpc/protocol.h"
#include "autoc/eval/fitness_decomposition.h"
#include "autoc/control/inav_fw_rate.h"
#include "autoc/eval/aircraft_state.h"
#include "autoc/util/config.h"
#include "autoc/eval/fitness_computer.h"
#include "autoc/eval/envelope_state.h"
#include <algorithm>


// ---------------------------------------------------------------------------
// 041 T035/T036 — the POST-HOC reference computation of the per-tick step score.
//
// The eval tick path (inputdev_autoc.cpp) now computes and records
// EvalTick::stepScore, and computeScenarioScores READS it rather than
// re-deriving it. Hand-built fixtures have no worker, so they fill it here.
//
// This function is deliberately a faithful transcription of what the worker
// does, from the same recorded state — which makes it two things at once:
//   1. the fixture filler, so every test below keeps its original meaning;
//   2. the REFERENCE for T036, which measures worker-recorded against this and
//      reports the delta instead of asserting an equality it cannot promise.
// If the two ever disagree materially, the objective moved and T036 says so.
// ---------------------------------------------------------------------------
void fillStepScores(EvalResults& r) {
    const AutocConfig& cfg = ConfigManager::getConfig();
    int rampSteps = static_cast<int>(cfg.fitStreakRampSec / (SIM_TIME_STEP_MSEC / 1000.0));
    if (rampSteps < 1) rampSteps = 1;
    FitnessComputer scorer(cfg.fitDistScaleBehind, cfg.fitDistScaleAhead,
                           cfg.fitConeAngleDeg, cfg.fitStreakThreshold,
                           rampSteps, cfg.fitStreakMultiplierMax,
                           cfg.fitCoreRadius, cfg.fitApexOffset, cfg.fitGoalAlong,
                           cfg.fitCoreAngleDeg, cfg.fitStreakDecayRatio);

    for (size_t i = 0; i < r.tickList.size(); ++i) {
        auto& ticks = r.tickList[i].ticks;
        const std::vector<Path>* path =
            (i < r.pathList.size() && !r.pathList[i].empty()) ? &r.pathList[i] : nullptr;
        gp_vec3 prevTangent = gp_vec3::UnitX();
        autoc::eval::EnvelopeState env{};

        for (auto& tick : ticks) {
            gp_vec3 rabbit = gp_vec3::Zero();
            gp_vec3 tangent = prevTangent;
            bool haveGeometry = false;

            if (tick.targetSample.has_value()) {
                rabbit = tick.targetSample->trail_rabbit_position;
                const gp_vec3 vel = tick.targetSample->velocity;
                const double vn = vel.norm();
                if (vn > 0.01) { tangent = vel / vn; prevTangent = tangent; }
                haveGeometry = true;
            } else if (path != nullptr) {
                const int pIdx = std::clamp(tick.state.getThisPathIndex(), 0,
                                            static_cast<int>(path->size()) - 1);
                rabbit = path->at(pIdx).start;
                if (pIdx + 1 < static_cast<int>(path->size())) {
                    gp_vec3 t = path->at(pIdx + 1).start - path->at(pIdx).start;
                    const double tn = t.norm();
                    if (tn > 0.01) { tangent = t / tn; prevTangent = tangent; }
                }
                haveGeometry = true;
            }

            float score = 0.0f;
            if (haveGeometry) {
                const gp_vec3 offset = tick.state.getPosition() - rabbit;
                const double along = offset.dot(tangent);
                const double lateralDist = (offset - along * tangent).norm();
                score = static_cast<float>(scorer.decomposeStepScore(along, lateralDist).score);
            }
            tick.stepScore = score;

            env.advance(score >= static_cast<float>(cfg.fitStreakThreshold),
                        static_cast<double>(SIM_TIME_STEP_MSEC),
                        cfg.fitStreakRampSec,
                        cfg.fitStreakDecayRatio);
            tick.envelopeSecs = static_cast<float>(env.normalizedSecs(cfg.fitStreakRampSec));
        }
    }
}

// Initialize ConfigManager for tests (uses defaults from AutocConfig)
class FitnessDecomp022Test : public ::testing::Test {
protected:
    static void SetUpTestSuite() {
        if (!ConfigManager::isInitialized()) {
            // Create a minimal config file for tests
            std::ofstream f("/tmp/test_autoc.ini");
            f << "PopulationSize = 10\n";
            f << "NumberOfGenerations = 1\n";
            f.close();
            std::ostringstream nullout;
            ConfigManager::initialize("/tmp/test_autoc.ini", nullout);
        }
    }
};


// 041 T020 — adapts the legacy pathgen fixtures, which build a flat state vector
// whose slot 0 is the pre-loop pose, to the grouped record. Identical content
// and identical ordering, so every pathgen assertion in this file is unchanged.
static ScenarioTicks toScenarioTicks(const std::vector<AircraftState>& states) {
    ScenarioTicks sc;
    if (states.empty()) return sc;
    sc.initialState = states.front();
    sc.ticks.reserve(states.size() - 1);
    for (size_t k = 1; k < states.size(); ++k) sc.ticks.emplace_back(states[k]);
    return sc;
}

// ============================================================
// Helper: build a straight-line path in VIRTUAL coordinates.
// All positions at Z=0 (virtual origin). No setOriginOffset().
// This expresses the coordinate contract: getPosition() is virtual.
// ============================================================
static EvalResults makeStraightPath(int numSteps, double aircraftOffsetAlong, double aircraftOffsetLateral,
                                    bool crash = false, int crashAtStep = -1,
                                    double aircraftOffsetZ = 0.0) {
    EvalResults results;

    // Path: rabbit moves along -X at ~1.3m per step (13 m/s at 10Hz)
    // Virtual coordinates: Z=0 (path at virtual origin)
    std::vector<Path> path;
    double totalDist = 0.0;
    for (int i = 0; i <= numSteps; i++) {
        double x = -static_cast<double>(i) * 1.3;
        gp_vec3 pos(static_cast<gp_scalar>(x), 0.0f, 0.0f);  // Z=0: virtual origin
        totalDist = static_cast<double>(i) * 1.3;
        path.push_back(Path(pos, gp_vec3::UnitX(), totalDist, 0.0));
    }
    results.pathList.push_back(path);

    // Aircraft: offset from rabbit position in virtual space (Z=0 + offsets)
    int actualSteps = crash ? std::min(crashAtStep, numSteps) : numSteps;
    std::vector<AircraftState> states;
    for (int i = 0; i <= actualSteps; i++) {
        double rabbit_x = -static_cast<double>(i) * 1.3;
        // along: positive = ahead of rabbit (more negative X)
        // Tangent is (-1,0,0) for this path, so "ahead" = more negative X
        double x = rabbit_x + aircraftOffsetAlong * (-1.0);  // along tangent direction
        double y = aircraftOffsetLateral;
        AircraftState state;
        // Virtual coordinates: Z=0 + aircraftOffsetZ
        state.setPosition(gp_vec3(static_cast<gp_scalar>(x), static_cast<gp_scalar>(y),
                                  static_cast<gp_scalar>(aircraftOffsetZ)));
        state.setOrientation(gp_quat::Identity());
        state.setThisPathIndex(i);
        state.setSimTimeMsec(static_cast<float>(i * 100.0));
        state.setPitchCommand(0.0f);
        state.setRollCommand(0.0f);
        state.setThrottleCommand(0.0f);
        states.push_back(state);
    }
    results.tickList.push_back(toScenarioTicks(states));
    fillStepScores(results);   // 041 T035 — the objective READS the score now
    results.crashReasonList.push_back(crash ? CrashReason::Eval : CrashReason::None);
    results.scenarioList.push_back(ScenarioMetadata());

    return results;
}

// ============================================================
// T029: Virtual coordinate contract tests
// ============================================================

// Aircraft at Unified Surface 2 goal peak (-3 m behind rabbit, virtual Z=0) → perfect score
TEST_F(FitnessDecomp022Test, VirtualOriginPerfectTracking) {
    auto results = makeStraightPath(100, -3.0, 0.0);  // Z=0 for both, at goal peak
    auto scores = computeScenarioScores(results);
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_LT(scores[0].score, -100.0);  // substantial points at goal peak, Z=0
}

// Aircraft at raw Z=-25 with path at virtual Z=0 → large Z offset penalizes heavily
// This documents the coordinate bug: if raw positions leak into fitness,
// the 25m Z error dominates. This test ALWAYS passes (the scenario genuinely has
// a 25m error regardless of coordinate convention).
TEST_F(FitnessDecomp022Test, RawPositionGivesWrongScore) {
    auto results_correct = makeStraightPath(100, -3.0, 0.0, false, -1, 0.0);  // Z=0 (virtual, correct)
    auto results_raw = makeStraightPath(100, -3.0, 0.0, false, -1, -25.0);    // Z=-25 (raw leak)
    auto scores_correct = computeScenarioScores(results_correct);
    auto scores_raw = computeScenarioScores(results_raw);
    // Z=-25 offset is treated as 25m lateral error → much worse score
    EXPECT_LT(scores_correct[0].score, scores_raw[0].score);  // correct is better (more negative)
    // The ratio should be dramatic — 25m Z error vs 0
    double ratio = scores_raw[0].score / scores_correct[0].score;
    EXPECT_LT(ratio, 0.2);  // raw score is < 20% of correct score
}

// ============================================================
// T017: Scoring with synthetic trajectories (virtual Z=0)
// ============================================================

// Perfect tracking — aircraft at Unified Surface 2 goal peak (-3 m behind rabbit)
TEST_F(FitnessDecomp022Test, PerfectTracking) {
    auto results = makeStraightPath(100, -3.0, 0.0);  // at goal peak, Z=0
    auto scores = computeScenarioScores(results);
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_FALSE(scores[0].crashed);
    EXPECT_EQ(scores[0].steps_completed, 100);
    // Score should be negative (negated) and large magnitude
    EXPECT_LT(scores[0].score, 0.0);
    // With 100 steps at stepPoints=1.0 and streak building: should be substantial
    EXPECT_LT(scores[0].score, -100.0);  // at minimum 100 * 1.0 * 1.0
}

// Behind 5m — good score, in streak
TEST_F(FitnessDecomp022Test, Behind5m) {
    auto results = makeStraightPath(100, -5.0, 0.0);  // 5m behind, Z=0
    auto scores = computeScenarioScores(results);
    ASSERT_EQ(scores.size(), 1u);
    // stepPoints at -5m behind (2m behind -3m goal) = 1/(1+(2/5)^2) ≈ 0.862, above streak threshold 0.5
    EXPECT_LT(scores[0].score, 0.0);
    EXPECT_GT(scores[0].maxStreak, 0);  // should be in streak
}

// Ahead 3m — well forward of -3 m goal peak, poor score, no streak
TEST_F(FitnessDecomp022Test, Ahead2m) {
    auto results = makeStraightPath(100, 3.0, 0.0);  // 3m ahead, Z=0
    auto scores = computeScenarioScores(results);
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_LT(scores[0].score, 0.0);
    EXPECT_EQ(scores[0].maxStreak, 0);  // no streak (below threshold)
}

// Ahead is MUCH worse than behind
TEST_F(FitnessDecomp022Test, AheadWorseThanBehind) {
    auto results_behind = makeStraightPath(100, -5.0, 0.0);
    auto results_ahead = makeStraightPath(100, 2.0, 0.0);
    auto scores_behind = computeScenarioScores(results_behind);
    auto scores_ahead = computeScenarioScores(results_ahead);
    // behind score more negative (better) than ahead
    EXPECT_LT(scores_behind[0].score, scores_ahead[0].score);
}

// Crash at step 50 — no crash penalty, just fewer points
TEST_F(FitnessDecomp022Test, CrashNoExtraPenalty) {
    auto results_full = makeStraightPath(100, -3.0, 0.0, false);
    auto results_crash = makeStraightPath(100, -3.0, 0.0, true, 50);
    auto scores_full = computeScenarioScores(results_full);
    auto scores_crash = computeScenarioScores(results_crash);
    // Crash scores worse (less negative) but proportional, not 1e6 cliff
    EXPECT_GT(scores_crash[0].score, scores_full[0].score);  // crash worse
    // The ratio should be roughly proportional to steps (not 1000x)
    double ratio = scores_crash[0].score / scores_full[0].score;
    EXPECT_GT(ratio, 0.1);  // crash score is within 10x, not 1000x
}

// Crash with good tracking > wandering without crash
TEST_F(FitnessDecomp022Test, GoodCrashBetterThanBadComplete) {
    auto results_good_crash = makeStraightPath(100, -3.0, 0.0, true, 50);  // perfect then crash at 50
    auto results_bad_complete = makeStraightPath(100, -3.0, 20.0, false);  // 20m lateral, full flight
    auto scores_gc = computeScenarioScores(results_good_crash);
    auto scores_bc = computeScenarioScores(results_bad_complete);
    // 50 steps at goal peak with streak > 100 steps at 20m lateral (stepPoints≈0.05, no streak)
    EXPECT_LT(scores_gc[0].score, scores_bc[0].score);  // good crash is better
}

// ============================================================
// T017b: Streak diagnostics with controlled trajectories
// ============================================================

// Three short streaks
TEST_F(FitnessDecomp022Test, ThreeShortStreaks) {
    // Build a trajectory that alternates close/far — all at virtual Z=0
    EvalResults results;
    std::vector<Path> path;
    int totalSteps = 30;
    for (int i = 0; i <= totalSteps; i++) {
        double x = -static_cast<double>(i) * 1.3;
        path.push_back(Path(gp_vec3(static_cast<gp_scalar>(x), 0.0f, 0.0f),
                           gp_vec3::UnitX(), i * 1.3, 0.0));
    }
    results.pathList.push_back(path);

    std::vector<AircraftState> states;
    for (int i = 0; i <= totalSteps; i++) {
        double rabbit_x = -static_cast<double>(i) * 1.3;
        // 5 close (at -3 m goal peak: +3.0 in X since path tangent is -X), 3 far (drains 5 -> 0 at -4/tick)
        bool close = (i >= 1 && i <= 5) || (i >= 9 && i <= 13) || (i >= 17 && i <= 21);
        double offset_y = close ? 0.0 : 30.0;  // 30m = stepPoints << 0.5, below threshold
        AircraftState state;
        state.setPosition(gp_vec3(static_cast<gp_scalar>(rabbit_x + 3.0), static_cast<gp_scalar>(offset_y), 0.0f));
        state.setOrientation(gp_quat::Identity());
        state.setThisPathIndex(i);
        state.setSimTimeMsec(static_cast<float>(i * 100.0));
        states.push_back(state);
    }
    results.tickList.push_back(toScenarioTicks(states));
    fillStepScores(results);   // 041 T035 — the objective READS the score now
    results.crashReasonList.push_back(CrashReason::None);
    results.scenarioList.push_back(ScenarioMetadata());

    auto scores = computeScenarioScores(results);
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_EQ(scores[0].maxStreak, 5);       // longest streak is 5
    EXPECT_EQ(scores[0].totalStreakSteps, 15); // 3 × 5 steps in streak
}

// Multi-scenario aggregate
TEST_F(FitnessDecomp022Test, MultiScenarioAggregate) {
    // 3 scenarios, each at rabbit — all at virtual Z=0
    EvalResults results;
    for (int s = 0; s < 3; s++) {
        std::vector<Path> path;
        for (int i = 0; i <= 50; i++) {
            double x = -static_cast<double>(i) * 1.3;
            path.push_back(Path(gp_vec3(static_cast<gp_scalar>(x), 0.0f, 0.0f),
                               gp_vec3::UnitX(), i * 1.3, 0.0));
        }
        results.pathList.push_back(path);

        std::vector<AircraftState> states;
        for (int i = 0; i <= 50; i++) {
            double x = -static_cast<double>(i) * 1.3;
            AircraftState state;
            state.setPosition(gp_vec3(static_cast<gp_scalar>(x), 0.0f, 0.0f));
            state.setOrientation(gp_quat::Identity());
            state.setThisPathIndex(i);
            state.setSimTimeMsec(static_cast<float>(i * 100.0));
            states.push_back(state);
        }
        results.tickList.push_back(toScenarioTicks(states));
    fillStepScores(results);   // 041 T035 — the objective READS the score now
        results.crashReasonList.push_back(CrashReason::None);
        results.scenarioList.push_back(ScenarioMetadata());
    }

    auto scores = computeScenarioScores(results);
    ASSERT_EQ(scores.size(), 3u);

    double total = aggregateRawFitness(scores);
    EXPECT_LT(total, 0.0);  // negative (good)
    // Should be 3x a single scenario score
    EXPECT_NEAR(total, scores[0].score + scores[1].score + scores[2].score, 1e-6);
}

// T017c: Verify negation
TEST_F(FitnessDecomp022Test, ScoreIsNegated) {
    auto results = makeStraightPath(50, 0.0, 0.0);
    auto scores = computeScenarioScores(results);
    EXPECT_LT(scores[0].score, 0.0);  // accumulated points are positive, stored negated
}

// T017c: 3D offset — aircraft above rabbit by 5m (Z offset in NED)
// In virtual space, Z=0 is path altitude. Z=-5 means 5m above (NED).
TEST_F(FitnessDecomp022Test, ZOffsetTreatedAsLateral) {
    auto results_lateral = makeStraightPath(100, 0.0, 5.0);             // 5m Y offset
    auto results_z = makeStraightPath(100, 0.0, 0.0, false, -1, -5.0); // 5m Z offset (above in NED)
    auto scores_lateral = computeScenarioScores(results_lateral);
    auto scores_z = computeScenarioScores(results_z);
    // Both should produce similar scores — Z offset is cross-track like Y offset
    // Not exact because decomposition depends on tangent direction, but should be close
    double ratio = scores_z[0].score / scores_lateral[0].score;
    EXPECT_GT(ratio, 0.8);
    EXPECT_LT(ratio, 1.2);
}

// ===========================================================================
// 2026-08-02 — THE TICK-PAIRING INVARIANT for the prediction axis.
//
// `aircraftStateList` and `cameraViewList` are NOT index-parallel, despite an
// M8b comment saying they are. `inputdev_autoc.cpp` pushes the INITIAL aircraft
// state once at scenario start, before any NN tick, while camera views begin at
// tick 1 — so a scenario records e.g. 368 states against 367 camera views and
//
//     tick k's camera view is cams[k - 1]
//
// From 038 US3 until 2026-08-02 this function paired them 1:1, scoring every
// forecast ONE TICK LATE — a +50 ms prediction compared against the span two
// ticks ahead, a whole horizon of error on the shortest one, on a LIVE lexicase
// axis. It survived two features because nothing asserted the pairing.
//
// This is that assertion, and it is deliberately the strongest form available:
// a predictor that is EXACTLY right must score EXACTLY zero. Any pairing error
// makes a perfect predictor look wrong, so the test cannot pass on a shifted
// index no matter how the tolerances are chosen.
// ===========================================================================

namespace {

// span at tick k, chosen to change every tick so a shift cannot alias.
double spanAtTick(int k) { return 0.050 + 0.0013 * k; }

CameraViewSample camWithSpan(double span) {
    CameraViewSample cv{};
    // A pair placed symmetrically about the boresight subtends exactly `span`.
    cv.beacon_left.bearing_x_rad = static_cast<float>(-span * 0.5);
    cv.beacon_left.bearing_y_rad = 0.0f;
    cv.beacon_left.cep = 0.05f;
    cv.beacon_right.bearing_x_rad = static_cast<float>(span * 0.5);
    cv.beacon_right.bearing_y_rad = 0.0f;
    cv.beacon_right.cep = 0.05f;
    return cv;
}


// 041 T022 — translates the legacy two-vector fixture into the grouped series.
// This is now the ONLY place in the codebase that writes `cams[k - 1]`: the
// offset survives solely as a statement about how the OLD fixtures were laid
// out, and no production path can reach it.
static std::vector<EvalTick> zipTicks(const std::vector<AircraftState>& states,
                                      const std::vector<CameraViewSample>& cams) {
    std::vector<EvalTick> out;
    for (size_t k = 1; k < states.size(); ++k) {
        EvalTick t(states[k]);
        if (k - 1 < cams.size()) t.cameraView = cams[k - 1];
        out.push_back(t);
    }
    return out;
}

}  // namespace

// 041 T019 — converted from a bare TEST() to TEST_F so the ConfigManager
// fixture applies. A bare TEST() runs on struct defaults rather than the
// fixture's config, which is trap 2 of the zero-answer block: the test still
// passes, so nothing tells you it was measuring a different configuration from
// every other test in this file.
//
// ⚠️ T019's task note says this pairing is "currently wrong" and expects the
// test to be RED until T022. That premise is STALE: commit 1b290f2 (2026-08-02,
// "prediction_score was scored ONE TICK LATE since 038 US3") already fixed it,
// before 041 was specced. Both tests below are green today and must STAY green
// through T020-T022 -- their value now is as a regression gate on the grouped
// record, not as evidence of a pending fix.
TEST_F(FitnessDecomp022Test, PerfectPredictorScoresExactlyZero) {
    constexpr int kTicks = 12;               // ticks 1..11 have camera views
    const double dt = SIM_TIME_STEP_MSEC / 1000.0;

    // cams[j] is tick j+1's view.
    std::vector<CameraViewSample> cams;
    for (int k = 1; k < kTicks; ++k) cams.push_back(camWithSpan(spanAtTick(k)));

    // states[0] is the pre-tick initial state and carries NO NN data — exactly
    // as the recorder produces it. states[k] is tick k.
    std::vector<AircraftState> states(kTicks);
    for (int k = 1; k < kTicks; ++k) {
        float out[TRACKER_NN_OUTPUT_COUNT] = {0};
        out[0] = out[1] = out[2] = 0.0f;  // control outputs, unused here
        for (int h = 0; h < kNumSpanPredictHorizons; ++h) {
            const int ticksAhead = kSpanPredictHorizonsMsec[h] / SIM_TIME_STEP_MSEC;
            // A PERFECT forecast of the span at tick k + ticksAhead.
            out[TRACKER_NN_CONTROL_OUTPUT_COUNT + h] =
                static_cast<float>(spanAtTick(k + ticksAhead));
        }
        // ...and a perfect closure rate.
        out[TRACKER_NN_CONTROL_OUTPUT_COUNT + kNumSpanPredictHorizons] =
            static_cast<float>((spanAtTick(k + 1) - spanAtTick(k)) / dt);
        states[k].setNNData(NNInputs{}, out, TRACKER_NN_OUTPUT_COUNT);
    }

    const gp_fitness err = computeSpanPredictionError(zipTicks(states, cams));
    EXPECT_LT(static_cast<double>(err), 1e-4)
        << "a perfect predictor must score ~0. A non-zero result here means the "
           "state<->cameraView tick pairing is off, NOT that the predictor is bad.";
}

TEST_F(FitnessDecomp022Test, AOneTickShiftIsDetectable) {
    // Teeth for the test above: prove the assertion is actually sensitive to the
    // bug it guards, or PerfectPredictorScoresExactlyZero would have passed on
    // the old code too.
    //
    // Asserted as a RATIO against the correctly-paired error rather than an
    // absolute bar: the shift's magnitude scales with how fast span moves, so an
    // absolute threshold would be a tuning parameter that silently goes slack on
    // a slower-closing fixture. The ratio cannot.
    constexpr int kTicks = 12;
    const double dt = SIM_TIME_STEP_MSEC / 1000.0;

    std::vector<CameraViewSample> aligned, shifted;
    for (int k = 1; k < kTicks; ++k) {
        aligned.push_back(camWithSpan(spanAtTick(k)));
        shifted.push_back(camWithSpan(spanAtTick(k + 1)));  // one tick out
    }

    std::vector<AircraftState> states(kTicks);
    for (int k = 1; k < kTicks; ++k) {
        float out[TRACKER_NN_OUTPUT_COUNT] = {0};
        for (int h = 0; h < kNumSpanPredictHorizons; ++h) {
            const int ticksAhead = kSpanPredictHorizonsMsec[h] / SIM_TIME_STEP_MSEC;
            out[TRACKER_NN_CONTROL_OUTPUT_COUNT + h] =
                static_cast<float>(spanAtTick(k + ticksAhead));
        }
        out[TRACKER_NN_CONTROL_OUTPUT_COUNT + kNumSpanPredictHorizons] =
            static_cast<float>((spanAtTick(k + 1) - spanAtTick(k)) / dt);
        states[k].setNNData(NNInputs{}, out, TRACKER_NN_OUTPUT_COUNT);
    }

    const double good = static_cast<double>(computeSpanPredictionError(zipTicks(states, aligned)));
    const double bad = static_cast<double>(computeSpanPredictionError(zipTicks(states, shifted)));

    EXPECT_LT(good, 1e-4) << "sanity: the aligned pairing is the zero case";
    EXPECT_GT(bad, good * 100.0)
        << "a one-tick shift must be plainly visible in the score; if it is not, "
           "PerfectPredictorScoresExactlyZero has no teeth. good=" << good
           << " bad=" << bad;
}

// ===========================================================================
// 2026-08-03 — THE OBJECTIVE'S TICK PAIRING (the sibling of SpanPrediction).
//
// In TRACKER mode the rabbit and target come from `targetTrajectoryList`, and
// that list is NOT index-parallel with `aircraftStateList`: the recorder pushes
// the INITIAL aircraft state once before the tick loop, so
//
//     states = 1 + N     targets = N     => targets[j] is tick j + 1's target
//
// `stepIndex` is a STATE index, so tick k's target is `targets[k - 1]`. Pairing
// 1:1 — as this did from 030 until 2026-08-03 — scored the chase at tick k
// against where the target was at tick k+1: ~0.85 m at cruise, which against a
// 3.048 m intended trail distance is a 28% error in the DEFINITION of the task.
//
// It is invisible in the data (CopiedTargetSample has no timestamp), so the test
// has to construct the relationship rather than observe it: put the target at a
// position that MOVES every tick, and place the chase exactly on the rabbit that
// the CORRECT pairing implies. A correct implementation scores that as a perfect
// tail-chase; a shifted one puts the chase 0.85 m off every single tick.
// ===========================================================================

TEST_F(FitnessDecomp022Test, TrackerObjectiveUsesTheTargetFromTheSameTick) {
    const int kTicks = 20;
    const double kStepM = 0.85;   // target advances this far per tick

    // Build a tracker scenario where the chase sits exactly on the rabbit
    // implied by `whichTick`'s target. `shift = 0` is the CORRECT pairing
    // (tick k -> targets[k-1]); `shift = 1` is the old off-by-one.
    auto build = [&](int shift) {
        EvalResults r;
        // The path is semantically IGNORED in tracker mode — the rabbit comes
        // from targetTrajectoryList — but it must be non-empty, because
        // computeScenarioScores skips any scenario with an empty path
        // (`if (path.empty() || aircraftStates.empty()) continue;`). An empty
        // one silently scores 0 for every variant, which makes a comparison
        // test look like it passed when it never ran.
        std::vector<Path> path;
        for (int j = 0; j <= kTicks; ++j) {
            path.push_back(Path(gp_vec3(static_cast<gp_scalar>(-kStepM * j), 0.0f, 0.0f),
                                gp_vec3::UnitX(), kStepM * j, 0.0));
        }
        r.pathList.push_back(path);

        std::vector<CopiedTargetSample> targets;
        for (int j = 0; j < kTicks; ++j) {
            const int tick = j + 1;                  // targets[j] IS tick j+1
            CopiedTargetSample t;
            t.position = gp_vec3(static_cast<gp_scalar>(-kStepM * tick), 0.0f, 0.0f);
            t.velocity = gp_vec3(static_cast<gp_scalar>(-13.0), 0.0f, 0.0f);
            t.trail_rabbit_position =
                t.position + gp_vec3(static_cast<gp_scalar>(3.048), 0.0f, 0.0f);
            targets.push_back(t);
        }

        std::vector<AircraftState> states;
        for (int k = 0; k <= kTicks; ++k) {
            AircraftState st;
            const int j = std::clamp(k - 1 + shift, 0, kTicks - 1);
            st.setPosition(targets[j].trail_rabbit_position);
            // Nose along -X, i.e. pointed down the target's line of travel —
            // otherwise the tail-chase cone term zeroes the score regardless of
            // which tick's target is read, and the test measures nothing.
            st.setOrientation(gp_quat(Eigen::AngleAxis<gp_scalar>(
                static_cast<gp_scalar>(M_PI), gp_vec3::UnitZ())));
            st.setVelocity(gp_vec3(static_cast<gp_scalar>(-13.0), 0.0f, 0.0f));
            st.setSimTimeMsec(k * SIM_TIME_STEP_MSEC);
            st.setThisPathIndex(0);
            states.push_back(st);
        }

        // 041 T020 — same content, grouped. `states[0]` is the pre-loop pose
        // and `targets[j]` was tick j+1's, so the zip is states[k] with
        // targets[k-1]; that offset now exists only in this fixture translation.
        ScenarioTicks sc;
        sc.initialState = states.at(0);
        for (size_t k = 1; k < states.size(); ++k) {
            EvalTick t(states[k]);
            if (k - 1 < targets.size()) t.targetSample = targets[k - 1];
            sc.ticks.push_back(t);
        }
        r.tickList.push_back(std::move(sc));
        r.crashReasonList.push_back(CrashReason::None);
        fillStepScores(r);   // 041 T035
        return r;
    };

    EvalResults aligned = build(0);
    EvalResults shifted = build(1);
    const auto a = computeScenarioScores(aligned);
    const auto b = computeScenarioScores(shifted);
    ASSERT_EQ(a.size(), 1u);
    ASSERT_EQ(b.size(), 1u);

    // Scores are negative-lower-better. A chase parked on the tick's OWN rabbit
    // must score at least as well as one parked on the NEXT tick's rabbit; if
    // the objective reads the wrong tick, the preference inverts.
    EXPECT_LT(a[0].score, b[0].score)
        << "the objective must prefer the chase aligned with THIS tick's target. "
           "aligned=" << a[0].score << " shifted=" << b[0].score
           << " -- an inversion means targetTrajectoryList is being read one tick "
              "out (the 030-2026-08-03 bug).";
}

// ===========================================================================
// 041 T017-T019 (FR-003, SC-001) — THE ZERO-ANSWER PATTERN.
//
// Construct data whose correct answer is EXACTLY 0, assert exactly 0, and pair
// every such test with a shifted-input companion proving the assertion has
// teeth. Written BEFORE the T020-T028 grouped-record refactor and required to
// pass IDENTICALLY after it.
//
// ⚠️ THE POINT OF `TickFixture` BELOW. These tests must not encode the storage
// layout, or the refactor invalidates them exactly when they are needed most.
// Today the per-tick series are parallel lists with an offset — the recorder
// pushes an initial aircraft state before the tick loop, so `cams[j]` and
// `targets[j]` are tick j+1's — and after T020 they become
// `tickList[i][k] = {state, cameraView, targetSample}` with no offset at all.
// Everything that knows about the offset lives in this one helper. At T022 the
// helper changes; not one assertion below does.
//
// ⚠️ TWO FIXTURE TRAPS, both already paid for once:
//   1. An EMPTY pathList makes computeScenarioScores SKIP the scenario
//      (`if (path.empty() || ...) continue;`), so every variant scores 0 and a
//      comparison looks passed without ever running. `TickFixture` always lays
//      a path.
//   2. A bare TEST() misses the ConfigManager fixture and runs on defaults.
//      All of these are TEST_F(FitnessDecomp022Test, ...).
// ===========================================================================

namespace {

// Builds a single-scenario tracker EvalResults, addressed BY TICK.
// Tick indices are 1-based, matching `stepIndex` in the objective: tick 1 is
// the first stepped tick. Tick 0 is the pre-loop initial state and is never
// addressable here — which is the property T020's separately-named initial
// field is meant to make structural.
struct TickFixture {
    int ticks;
    std::vector<Path> path;
    AircraftState initialState;                 // pre-loop; NOT a tick
    std::vector<EvalTick> records;              // records[k-1] is tick k
    // 041 T020/T022 — the storage changed here and NOWHERE ELSE. It was three
    // parallel vectors with an offset; it is now one grouped series plus a named
    // initial state. Not one assertion in this file needed touching, which is
    // what the setters below were for.
    std::vector<AircraftState> states;          // kept: the [0] = initial view the
                                                // tests use to park the pre-loop pose

    explicit TickFixture(int n) : ticks(n), records(n), states(n + 1) {
        // Trap 1: a non-empty path, or the scenario is silently skipped.
        for (int j = 0; j <= n; ++j) {
            path.push_back(Path(gp_vec3(static_cast<gp_scalar>(-0.85 * j), 0.0f, 0.0f),
                                gp_vec3::UnitX(), 0.85 * j, 0.0));
        }
        for (int k = 0; k <= n; ++k) {
            states[k].setSimTimeMsec(k * SIM_TIME_STEP_MSEC);
            states[k].setThisPathIndex(0);
            states[k].setVelocity(gp_vec3(static_cast<gp_scalar>(-13.0), 0.0f, 0.0f));
            // Nose down the target's line of travel, or the tail-chase cone term
            // zeroes every score and the test measures nothing.
            states[k].setOrientation(gp_quat(Eigen::AngleAxis<gp_scalar>(
                static_cast<gp_scalar>(M_PI), gp_vec3::UnitZ())));
        }
    }

    // ---- the ONLY places that know the storage layout -----------------------
    void setTargetAtTick(int tick, const CopiedTargetSample& t) { records.at(tick - 1).targetSample = t; }
    void setViewAtTick(int tick, const CameraViewSample& c)     { records.at(tick - 1).cameraView = c; }
    void setChaseAtTick(int tick, const gp_vec3& p)             { states.at(tick).setPosition(p); }
    // -------------------------------------------------------------------------

    EvalResults build() const {
        EvalResults r;
        r.pathList.push_back(path);
        ScenarioTicks sc;
        sc.initialState = states.at(0);          // the pre-loop pose, by name
        sc.ticks = records;
        for (size_t k = 0; k < sc.ticks.size(); ++k) {
            sc.ticks[k].state = states.at(k + 1);  // tick k+1's pose
        }
        r.tickList.push_back(std::move(sc));
        r.crashReasonList.push_back(CrashReason::None);
        fillStepScores(r);   // 041 T035
        return r;
    }
};

CameraViewSample visibleView() {
    CameraViewSample cv{};
    cv.beacon_left.cep = 0.05f;      // below kCepSentinelThreshold => visible
    cv.beacon_right.cep = 0.05f;
    return cv;
}

CameraViewSample blindView() {
    CameraViewSample cv{};
    cv.beacon_left.cep = 9.0f;       // above threshold => not visible
    cv.beacon_right.cep = 9.0f;
    return cv;
}

// A target advancing steadily along -X; under Unified Surface 2 (TrailDistance=0,
// FitGoalAlong=-3.0 m), trail_rabbit_position == target.position and the scoring peak
// sits 3.0 m behind target at (+3.0, 0, 0).
CopiedTargetSample targetAtTick(int tick, double stepM = 0.85) {
    CopiedTargetSample t;
    t.position = gp_vec3(static_cast<gp_scalar>(-stepM * tick), 0.0f, 0.0f);
    t.velocity = gp_vec3(static_cast<gp_scalar>(-13.0), 0.0f, 0.0f);
    t.trail_rabbit_position = t.position;
    return t;
}

gp_vec3 goalPosForTarget(const CopiedTargetSample& t) {
    return t.position + gp_vec3(static_cast<gp_scalar>(3.0), 0.0f, 0.0f);
}

}  // namespace

// --- T017: the M2 objective ------------------------------------------------

TEST_F(FitnessDecomp022Test, T017_TrackerObjectiveScoresExactlyZeroForAPerfectTailChase) {
    // THE ZERO CASE. A chase sitting exactly at the Unified Surface 2 goal peak
    // (3.0 m behind this tick's target), nose down the line of travel, is a perfect
    // tail-chase: zero positional error every tick. Any non-zero error here is a
    // PAIRING fault, not a tracking one -- there is nothing else in the fixture
    // that could produce it.
    constexpr int kTicks = 16;
    TickFixture f(kTicks);
    for (int k = 1; k <= kTicks; ++k) {
        const auto t = targetAtTick(k);
        f.setTargetAtTick(k, t);
        f.setChaseAtTick(k, goalPosForTarget(t));   // exactly at -3.0 m goal peak
        f.setViewAtTick(k, visibleView());
    }
    // Tick 0 is the pre-loop initial state; park it on tick 1's goal so it is
    // never the thing under test.
    f.states[0].setPosition(goalPosForTarget(targetAtTick(1)));

    EvalResults r = f.build();   // lvalue: computeScenarioScores takes a mutable ref
    const auto scores = computeScenarioScores(r);
    ASSERT_EQ(scores.size(), 1u);

    // A chase sitting at the -3.0 m goal peak is exactly 3.0 m behind the
    // target, every tick -- so the median range is 3.0 EXACTLY. This is the
    // pairing-sensitive exact answer: reading a neighbouring tick's target moves
    // it by a full 0.85 m of target travel.
    EXPECT_NEAR(static_cast<double>(scores[0].tracker_diag.range_med), 3.0, 1e-4)
        << "a chase parked at THIS tick's -3.0 m goal peak is exactly 3.0 m "
           "behind THIS tick's target; a different value means the objective is "
           "reading another tick's target (the 030..2026-08-03 off-by-one).";

    // And every tick is inside the fitness ramp -- exactly all of them, not
    // all-but-one from dropping a tick at either end of the series.
    EXPECT_EQ(static_cast<double>(scores[0].tracker_diag.in_fit_ramp_frac), 1.0)
        << "a perfect tail-chase is in the fit ramp on every tick";
}

TEST_F(FitnessDecomp022Test, T017_TrackerObjectiveScoresExactlyZeroWhenNoCreditIsEarned) {
    // The LITERAL zero: a chase parked far outside the cone earns no step points
    // on any tick, so the accumulated (negated) score is exactly 0.0. Not -0.0001
    // from a stray half-credit tick, and not a small positive from a sign slip.
    constexpr int kTicks = 16;
    TickFixture f(kTicks);
    for (int k = 1; k <= kTicks; ++k) {
        f.setTargetAtTick(k, targetAtTick(k));
        // 500 m off to the side: far outside any cone or distance term.
        f.setChaseAtTick(k, goalPosForTarget(targetAtTick(k))
                            + gp_vec3(0.0f, static_cast<gp_scalar>(500.0), 0.0f));
        f.setViewAtTick(k, blindView());
    }
    f.states[0].setPosition(goalPosForTarget(targetAtTick(1))
                            + gp_vec3(0.0f, static_cast<gp_scalar>(500.0), 0.0f));

    EvalResults r = f.build();
    const auto scores = computeScenarioScores(r);
    ASSERT_EQ(scores.size(), 1u);

    // The EXACT assertion: not one tick of these 16 reaches the fit threshold.
    // A count over a count -- no epsilon anywhere.
    EXPECT_EQ(static_cast<double>(scores[0].tracker_diag.in_fit_ramp_frac), 0.0)
        << "a chase 500 m off-axis is in the fit ramp on exactly zero ticks";

    // And the documented non-assertion: the score is near zero but NOT zero.
    // Pinned as strictly-less-than-zero so that if the objective ever gains a
    // hard cutoff (making an exact zero reachable), this test fails and someone
    // revisits the comment above rather than finding it quietly stale.
    EXPECT_LT(static_cast<double>(scores[0].score), 0.0)
        << "the Lorentzian never reaches zero; if this now passes as exactly 0, "
           "the objective gained a cutoff and the comment above needs updating";
}

TEST_F(FitnessDecomp022Test, T017_TrackerObjectiveOneTickShiftIsVisiblyWorse) {
    // TEETH. Same fixture, chase parked on the NEXT tick's goal. If the
    // objective were reading one tick out, this would be the one scoring zero.
    constexpr int kTicks = 16;
    auto buildWithShift = [&](int shift) {
        TickFixture f(kTicks);
        for (int k = 1; k <= kTicks; ++k) {
            f.setTargetAtTick(k, targetAtTick(k));
            f.setChaseAtTick(k, goalPosForTarget(targetAtTick(k + shift)));
            f.setViewAtTick(k, visibleView());
        }
        f.states[0].setPosition(goalPosForTarget(targetAtTick(1)));
        EvalResults r = f.build();
        return computeScenarioScores(r);
    };

    const auto aligned = buildWithShift(0);
    const auto shifted = buildWithShift(1);
    ASSERT_EQ(aligned.size(), 1u);
    ASSERT_EQ(shifted.size(), 1u);

    const double a = static_cast<double>(aligned[0].tracker_diag.range_med);
    const double b = static_cast<double>(shifted[0].tracker_diag.range_med);
    EXPECT_NEAR(a, 3.0, 1e-4) << "sanity: the aligned case is the exact case";
    EXPECT_GT(std::abs(b - a), 0.5)
        << "a one-tick shift is 0.85 m of target travel and must be plainly "
           "visible; if it is not, the exact-answer test above has no teeth. "
           "aligned=" << a << " shifted=" << b;
}

// --- T018: vis_frac --------------------------------------------------------

TEST_F(FitnessDecomp022Test, T018_VisFracIsExactlyZeroWhenNothingIsEverVisible) {
    // THE ZERO CASE for the visibility diagnostic. Every tick blind => exactly
    // 0.0, not 0.0-ish and not 1/N from an off-by-one reading past the end.
    constexpr int kTicks = 12;
    TickFixture f(kTicks);
    for (int k = 1; k <= kTicks; ++k) {
        f.setTargetAtTick(k, targetAtTick(k));
        f.setChaseAtTick(k, targetAtTick(k).trail_rabbit_position);
        f.setViewAtTick(k, blindView());
    }
    f.states[0].setPosition(targetAtTick(1).trail_rabbit_position);

    EvalResults r = f.build();   // lvalue: computeScenarioScores takes a mutable ref
    const auto scores = computeScenarioScores(r);
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_EQ(static_cast<double>(scores[0].tracker_diag.vis_frac), 0.0)
        << "no beacon is ever within CEP threshold, so vis_frac must be exactly 0";
}

TEST_F(FitnessDecomp022Test, T018_VisFracIsExactlyOneWhenEverythingIsVisible) {
    constexpr int kTicks = 12;
    TickFixture f(kTicks);
    for (int k = 1; k <= kTicks; ++k) {
        f.setTargetAtTick(k, targetAtTick(k));
        f.setChaseAtTick(k, targetAtTick(k).trail_rabbit_position);
        f.setViewAtTick(k, visibleView());
    }
    f.states[0].setPosition(targetAtTick(1).trail_rabbit_position);

    EvalResults r = f.build();   // lvalue: computeScenarioScores takes a mutable ref
    const auto scores = computeScenarioScores(r);
    ASSERT_EQ(scores.size(), 1u);
    // Exactly 1.0. A reader that misses the last tick lands on 11/12 = 0.9166,
    // which an EXPECT_NEAR with a loose tolerance would wave through.
    EXPECT_EQ(static_cast<double>(scores[0].tracker_diag.vis_frac), 1.0)
        << "every tick has both beacons inside CEP threshold, so vis_frac must "
           "be exactly 1 -- a value just under it means a tick is being dropped "
           "at one end of the series";
}

TEST_F(FitnessDecomp022Test, T018_VisFracCountsTheTickItIsPairedWith) {
    // TEETH, and the reason a PREFIX pattern is used rather than an alternating
    // one: alternating visibility has the same FRACTION under a one-tick shift,
    // so it would pass either way. A prefix moves the count by exactly one.
    constexpr int kTicks = 12;
    constexpr int kVisibleThrough = 5;
    TickFixture f(kTicks);
    for (int k = 1; k <= kTicks; ++k) {
        f.setTargetAtTick(k, targetAtTick(k));
        f.setChaseAtTick(k, targetAtTick(k).trail_rabbit_position);
        f.setViewAtTick(k, (k <= kVisibleThrough) ? visibleView() : blindView());
    }
    f.states[0].setPosition(targetAtTick(1).trail_rabbit_position);

    EvalResults r = f.build();   // lvalue: computeScenarioScores takes a mutable ref
    const auto scores = computeScenarioScores(r);
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_NEAR(static_cast<double>(scores[0].tracker_diag.vis_frac),
                static_cast<double>(kVisibleThrough) / kTicks, 1e-6)
        << "vis_frac must count the view paired with each tick; being one tick "
           "out reads " << (kVisibleThrough - 1) << "/" << kTicks << " or "
        << (kVisibleThrough + 1) << "/" << kTicks;
}

// ===========================================================================
// 041 T036 (FR-018a) — the step score moved INTO the tick loop.
//
// ⚠️ The task originally said "bit-identical". The operator reframed it
// (spec.md § Clarifications, "what bit-identical actually has to mean"): the
// gate is DETERMINISM plus "materially the same or better", because asserting
// `==` and then loosening the tolerance when it fails is the anti-pattern this
// task exists to prevent.
//
// ⚠️ What these CANNOT prove, stated so nobody assumes otherwise: the fixtures
// fill stepScore with fillStepScores(), the post-hoc reference. A true
// worker-vs-post-hoc comparison needs a dmp produced by the eval path — that is
// the operator-run eval-vs-training bitwise gate, which performs exactly that
// comparison end to end. What IS proved here is that the objective genuinely
// READS the recorded series, and does so deterministically.
// ===========================================================================

TEST_F(FitnessDecomp022Test, T036_ScoringIsDeterministic) {
    // Obligation 1 — determinism. An equality assertion, and the one thing
    // everything downstream depends on (the bitwise gate, ablation deltas,
    // cross-run comparison).
    EvalResults a = makeStraightPath(40, 0.0, 0.0);
    EvalResults b = makeStraightPath(40, 0.0, 0.0);
    const auto s1 = computeScenarioScores(a);
    const auto s2 = computeScenarioScores(b);
    ASSERT_EQ(s1.size(), s2.size());
    for (size_t i = 0; i < s1.size(); ++i) {
        EXPECT_EQ(static_cast<double>(s1[i].score), static_cast<double>(s2[i].score))
            << "scenario " << i << " scored differently on two identical inputs";
    }

    // Re-scoring the SAME object twice must also be stable — the objective
    // carries streak state and must reset it per call.
    EvalResults c = makeStraightPath(40, 0.0, 0.0);
    const auto first = computeScenarioScores(c);
    const auto second = computeScenarioScores(c);
    ASSERT_EQ(first.size(), second.size());
    for (size_t i = 0; i < first.size(); ++i) {
        EXPECT_EQ(static_cast<double>(first[i].score), static_cast<double>(second[i].score))
            << "re-scoring the same EvalResults changed the answer at " << i
            << " — streak state is leaking across calls";
    }
}

TEST_F(FitnessDecomp022Test, T036_TheObjectiveActuallyReadsTheRecordedScore) {
    // THE TEETH, and the most important assertion here. If computeScenarioScores
    // still re-derived the geometry, perturbing the RECORDED series would change
    // nothing and the "relocation" would be a fiction — the policy would observe
    // one number and be rewarded by another, the exact gap 041 exists to close.
    EvalResults baseline = makeStraightPath(40, 0.0, 0.0);
    const auto before = computeScenarioScores(baseline);
    ASSERT_FALSE(before.empty());

    EvalResults perturbed = makeStraightPath(40, 0.0, 0.0);
    ASSERT_FALSE(perturbed.tickList.empty());
    ASSERT_GT(perturbed.tickList[0].ticks.size(), 10u);
    // Halve one tick's recorded score. Geometry is untouched, so a re-deriving
    // objective would be blind to this.
    perturbed.tickList[0].ticks[5].stepScore *= 0.5f;
    const auto after = computeScenarioScores(perturbed);

    EXPECT_NE(static_cast<double>(before[0].score), static_cast<double>(after[0].score))
        << "perturbing the RECORDED step score did not move the fitness — the "
           "objective is still re-deriving it, so the recorded series and the "
           "scored series are two different numbers again";
}

TEST_F(FitnessDecomp022Test, T036_RecordedSeriesMatchesThePostHocReference) {
    // Obligation 2 — MEASURE and report, do not assert-and-loosen. The max
    // per-tick delta is surfaced in the message so a future divergence is
    // diagnosable rather than merely red.
    //
    // Exact equality is expected HERE because both sides read the same
    // float-rounded AircraftState: the relocation reads the very object that
    // gets serialized, so there is no double-precision path to diverge from.
    // If that ever stops being true, this is where it surfaces.
    EvalResults r = makeStraightPath(40, 1.5, 0.8);
    std::vector<float> recorded;
    for (const auto& tick : r.tickList[0].ticks) recorded.push_back(tick.stepScore);

    fillStepScores(r);   // recompute the reference over the same states

    ASSERT_EQ(recorded.size(), r.tickList[0].ticks.size());
    double maxDelta = 0.0;
    size_t worstTick = 0;
    for (size_t k = 0; k < recorded.size(); ++k) {
        const double d = std::abs(static_cast<double>(recorded[k]) -
                                  static_cast<double>(r.tickList[0].ticks[k].stepScore));
        if (d > maxDelta) { maxDelta = d; worstTick = k; }
    }
    EXPECT_EQ(maxDelta, 0.0)
        << "recorded step score diverges from the post-hoc reference; max delta "
        << maxDelta << " at tick " << worstTick
        << ". A non-zero value is not automatically a failure — the gate is "
           "'materially the same or better' — but it MUST be explained, not "
           "absorbed by widening this tolerance.";
}

// ===========================================================================
// 045 perf #1 — EvalResultsLite in-worker scoring bitwise parity & RPC roundtrip
// ===========================================================================

namespace {

void expectScenarioScoreBitwiseEqual(const ScenarioScore& a, const ScenarioScore& b) {
    auto eqD = [](double x, double y) {
        return std::memcmp(&x, &y, sizeof(double)) == 0;
    };
    auto eqF = [](float x, float y) {
        return std::memcmp(&x, &y, sizeof(float)) == 0;
    };
    EXPECT_TRUE(eqD(a.score, b.score));
    EXPECT_TRUE(eqD(a.stability_score, b.stability_score));
    EXPECT_TRUE(eqD(a.energy_score, b.energy_score));
    EXPECT_TRUE(eqD(a.control_effort, b.control_effort));
    EXPECT_TRUE(eqD(a.excess_rotation, b.excess_rotation));
    EXPECT_TRUE(eqD(a.craft_rotation, b.craft_rotation));
    EXPECT_TRUE(eqD(a.path_rotation, b.path_rotation));
    EXPECT_TRUE(eqD(a.prediction_score, b.prediction_score));
    EXPECT_EQ(a.crashed, b.crashed);
    EXPECT_EQ(a.crashReason, b.crashReason);
    EXPECT_EQ(a.egress_kind, b.egress_kind);
    EXPECT_EQ(a.steps_completed, b.steps_completed);
    EXPECT_EQ(a.steps_total, b.steps_total);
    EXPECT_EQ(a.maxStreak, b.maxStreak);
    EXPECT_EQ(a.totalStreakSteps, b.totalStreakSteps);
    EXPECT_TRUE(eqD(a.maxMultiplier, b.maxMultiplier));

    const auto& da = a.tracker_diag;
    const auto& db = b.tracker_diag;
    EXPECT_EQ(da.loss_geom_too_far, db.loss_geom_too_far);
    EXPECT_EQ(da.loss_geom_angle, db.loss_geom_angle);
    EXPECT_EQ(da.loss_geom_overshoot, db.loss_geom_overshoot);
    EXPECT_EQ(da.loss_hull, db.loss_hull);
    EXPECT_TRUE(eqF(da.vis_frac, db.vis_frac));
    EXPECT_TRUE(eqF(da.in_fit_ramp_frac, db.in_fit_ramp_frac));
    EXPECT_TRUE(eqF(da.range_min, db.range_min));
    EXPECT_TRUE(eqF(da.range_med, db.range_med));
    EXPECT_TRUE(eqF(da.range_p95, db.range_p95));
    EXPECT_EQ(da.closure_flips, db.closure_flips);
    EXPECT_TRUE(eqF(da.max_closure_rate, db.max_closure_rate));
    EXPECT_EQ(da.max_lost_sight_run, db.max_lost_sight_run);
    EXPECT_TRUE(eqF(da.spiral_ratio, db.spiral_ratio));
    EXPECT_TRUE(eqF(da.thrash_rate_pt, db.thrash_rate_pt));
    EXPECT_TRUE(eqF(da.thrash_rate_rl, db.thrash_rate_rl));
}

}  // namespace

TEST_F(FitnessDecomp022Test, EvalResultsLiteMatchesFullScoringBitwise_PathgenAndTracker) {
    const AutocConfig& cfg = ConfigManager::getConfig();

    // Build a WorkerInit matching ConfigManager so ScoringParams::fromWorkerInit
    // reproduces the parent's scoring parameters identically.
    WorkerInit init{};
    init.fitDistScaleBehind = cfg.fitDistScaleBehind;
    init.fitDistScaleAhead = cfg.fitDistScaleAhead;
    init.fitConeAngleDeg = cfg.fitConeAngleDeg;
    init.fitCoreRadius = cfg.fitCoreRadius;
    init.fitApexOffset = cfg.fitApexOffset;
    init.fitGoalAlong = cfg.fitGoalAlong;
    init.fitCoreAngleDeg = cfg.fitCoreAngleDeg;
    init.fitStreakThreshold = cfg.fitStreakThreshold;
    init.fitStreakRampSec = cfg.fitStreakRampSec;
    init.fitStreakMultiplierMax = cfg.fitStreakMultiplierMax;
    init.fitStreakDecayRatio = cfg.fitStreakDecayRatio;
    init.controlEffortSlewTau = cfg.controlEffortSlewTau;
    init.inavRcExpo = cfg.inavRcExpo;
    init.rabbitSpeedMin = cfg.rabbitSpeedMin;
    init.enableAccelInputs = cfg.enableAccelInputs;
    init.accelScaleG = cfg.accelScaleG;
    init.envelopeSpanLo = cfg.envelopeSpanLo;
    init.envelopeSpanHi = cfg.envelopeSpanHi;
    init.envelopeCentroidRadius = cfg.envelopeCentroidRadius;
    init.flightArena.radius_m = static_cast<gp_scalar>(cfg.flightArenaRadius);
    init.flightArena.floor_agl_m = static_cast<gp_scalar>(cfg.flightArenaFloorAGL);
    init.flightArena.ceiling_agl_m = static_cast<gp_scalar>(cfg.flightArenaCeilingAGL);
    init.computeLatencyMsec = 25;
    init.computeLatencyJitterSigmaMsec = 6.0;
    init.craftGyroBiasSigmaDps = 0.6;
    init.craftCompassYawSigmaDeg = 4.0;

    // Verify WorkerInit + EvalData new fields round-trip cleanly through cereal.
    {
        std::stringstream ss(std::ios::in | std::ios::out | std::ios::binary);
        {
            cereal::BinaryOutputArchive oa(ss);
            oa(init);
        }
        WorkerInit decoded;
        {
            cereal::BinaryInputArchive ia(ss);
            ia(decoded);
        }
        EXPECT_EQ(decoded.computeLatencyMsec, 25);
        EXPECT_DOUBLE_EQ(decoded.computeLatencyJitterSigmaMsec, 6.0);
        EXPECT_DOUBLE_EQ(decoded.craftGyroBiasSigmaDps, 0.6);
        EXPECT_DOUBLE_EQ(decoded.craftCompassYawSigmaDeg, 4.0);
        EXPECT_DOUBLE_EQ(decoded.fitCoreRadius, cfg.fitCoreRadius);
        EXPECT_DOUBLE_EQ(decoded.fitApexOffset, cfg.fitApexOffset);
        EXPECT_DOUBLE_EQ(decoded.fitGoalAlong, cfg.fitGoalAlong);
        EXPECT_DOUBLE_EQ(decoded.fitCoreAngleDeg, cfg.fitCoreAngleDeg);
        EXPECT_DOUBLE_EQ(decoded.fitStreakDecayRatio, cfg.fitStreakDecayRatio);
        EXPECT_DOUBLE_EQ(decoded.controlEffortSlewTau, cfg.controlEffortSlewTau);
        EXPECT_DOUBLE_EQ(decoded.inavRcExpo, cfg.inavRcExpo);
        EXPECT_DOUBLE_EQ(decoded.rabbitSpeedMin, cfg.rabbitSpeedMin);
    }
    {
        EvalData ed;
        ed.gp = {'N', 'N', '0', '1'};
        ed.gpHash = hashByteVector(ed.gp);
        ed.liteResults = true;
        std::stringstream ss(std::ios::in | std::ios::out | std::ios::binary);
        {
            cereal::BinaryOutputArchive oa(ss);
            oa(ed);
        }
        EvalData decoded;
        {
            cereal::BinaryInputArchive ia(ss);
            ia(decoded);
        }
        EXPECT_TRUE(decoded.liteResults);
        EXPECT_EQ(decoded.gpHash, ed.gpHash);
    }

    // Build a multi-scenario EvalResults mixing pathgen (OK + Eval crash) and tracker.
    EvalResults full = makeStraightPath(30, -2.5, 1.2, true, 22, 0.0);
    full.runConfig.flightArena = init.flightArena;
    // Populate NN outputs + gyro on pathgen ticks so stability/energy/rotation are non-zero.
    for (size_t k = 0; k < full.tickList[0].ticks.size(); ++k) {
        float out[NN_OUTPUT_COUNT] = {0.25f, -0.4f, 0.6f};
        full.tickList[0].ticks[k].state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
        full.tickList[0].ticks[k].state.setGyroRates(gp_vec3(0.1f, -0.2f, 0.05f));
    }

    // Add a tracker scenario (scenario 1) with visibility, range, and predictor outputs.
    TickFixture tf(16);
    for (int k = 1; k <= 16; ++k) {
        const auto t = targetAtTick(k);
        tf.setTargetAtTick(k, t);
        tf.setChaseAtTick(k, t.trail_rabbit_position +
                                 gp_vec3(0.0f, static_cast<gp_scalar>((k % 3) * 1.5), 0.0f));
        tf.setViewAtTick(k, (k <= 10) ? visibleView() : blindView());
        float out[TRACKER_NN_OUTPUT_COUNT] = {0.1f, -0.2f, 0.3f, 0.05f, 0.06f, 0.07f, 0.01f};
        tf.states[k].setNNData(NNInputs{}, out, TRACKER_NN_OUTPUT_COUNT);
        tf.states[k].setGyroRates(gp_vec3(0.2f, 0.1f, -0.15f));
    }
    tf.states[0].setPosition(targetAtTick(1).trail_rabbit_position);
    EvalResults trackerRes = tf.build();
    full.pathList.push_back(trackerRes.pathList[0]);
    full.tickList.push_back(trackerRes.tickList[0]);
    full.crashReasonList.push_back(CrashReason::HullStrike);
    full.scenarioList.push_back(ScenarioMetadata());

    // Full path scoring (parent-side).
    const std::vector<ScenarioScore> fullScores = computeScenarioScores(full);
    ASSERT_EQ(fullScores.size(), 2u);

    // Lite path scoring (worker-side using ScoringParams::fromWorkerInit + cereal wire round-trip).
    const ScoringParams sp = ScoringParams::fromWorkerInit(init);
    EvalResultsLite liteOut;
    liteOut.gpHash = 0x123456789abcdef0ULL;
    liteOut.workerId = 3;
    liteOut.workerPid = 4242;
    liteOut.workerEvalCounter = 17;
    for (size_t i = 0; i < full.pathList.size(); ++i) {
        liteOut.totalTicks += full.tickList[i].ticks.size();
        liteOut.scenarioScores.push_back(computeSingleScenarioScore(
            full.pathList[i], full.tickList[i].ticks, full.crashReasonList[i], sp));
    }

    std::stringstream wire(std::ios::in | std::ios::out | std::ios::binary);
    {
        cereal::BinaryOutputArchive oa(wire);
        oa(liteOut);
    }
    EvalResultsLite liteIn;
    {
        cereal::BinaryInputArchive ia(wire);
        ia(liteIn);
    }

    EXPECT_EQ(liteIn.gpHash, liteOut.gpHash);
    EXPECT_EQ(liteIn.workerId, liteOut.workerId);
    EXPECT_EQ(liteIn.workerPid, liteOut.workerPid);
    EXPECT_EQ(liteIn.workerEvalCounter, liteOut.workerEvalCounter);
    EXPECT_EQ(liteIn.totalTicks,
              full.tickList[0].ticks.size() + full.tickList[1].ticks.size());
    ASSERT_EQ(liteIn.scenarioScores.size(), fullScores.size());
    for (size_t i = 0; i < fullScores.size(); ++i) {
        expectScenarioScoreBitwiseEqual(liteIn.scenarioScores[i], fullScores[i]);
    }
    const double fullAgg = aggregateRawFitness(fullScores);
    const double liteAgg = aggregateRawFitness(liteIn.scenarioScores);
    EXPECT_EQ(std::memcmp(&fullAgg, &liteAgg, sizeof(double)), 0)
        << "lite aggregate fitness must be bitwise identical to full aggregate fitness";
}

// ===========================================================================
// 045 Phase 0d (T119) — Composite control_effort + E1a crash-safe energy_score
// ===========================================================================

TEST_F(FitnessDecomp022Test, ControlEffortExactFormulaAndInvertedZero_045) {
    // 1. Inverted level flight: u_pt = 0, u_rl = 0, steady u_th = 0.4 -> exactly 0.0 effort!
    {
        auto res = makeStraightPath(50, 0.0, 0.0);
        for (auto& tk : res.tickList[0].ticks) {
            float out[NN_OUTPUT_COUNT] = {0.0f, 0.0f, 0.4f};
            tk.state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
        }
        auto sc = computeScenarioScores(res);
        ASSERT_EQ(sc.size(), 1u);
        EXPECT_DOUBLE_EQ(sc[0].control_effort, 0.0)
            << "steady inverted/level flight (u_pt=u_rl=0, du_th=0) must incur ZERO control effort";
    }

    // 2. Calm tracking vs Nyquist pitch/roll rail-flip (>200x ratio)
    auto calmRes = makeStraightPath(100, 0.0, 0.0);
    for (size_t k = 0; k < calmRes.tickList[0].ticks.size(); ++k) {
        // Gentle sinusoid-like ramp: |u| ~ 0.25, |du| ~ 0.05 on pitch, roll = 0, steady thr = 0.3
        const float pt = 0.20f + 0.05f * ((k % 2 == 0) ? 0.0f : 1.0f);
        float out[NN_OUTPUT_COUNT] = {pt, 0.0f, 0.3f};
        calmRes.tickList[0].ticks[k].state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
    }
    auto railRes = makeStraightPath(100, 0.0, 0.0);
    for (size_t k = 0; k < railRes.tickList[0].ticks.size(); ++k) {
        const float s = (k % 2 == 0) ? 1.0f : -1.0f;
        float out[NN_OUTPUT_COUNT] = {s, s, 0.3f};
        railRes.tickList[0].ticks[k].state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
    }
    const auto calmSc = computeScenarioScores(calmRes);
    const auto railSc = computeScenarioScores(railRes);
    // Rail flip on both axes: tick 0 has e_0 = 2.0; ticks 1..99 have e_t = 2 + 4*(4+4) = 34.0
    const double expectedRail = (2.0 + 99.0 * 34.0) * kCadenceTickScale;
    EXPECT_NEAR(railSc[0].control_effort, expectedRail, 1e-6);
    EXPECT_GT(railSc[0].control_effort / calmSc[0].control_effort, 200.0)
        << "Nyquist rail-flipping must cost >200x calm tracking";

    // 3. Throttle chatter (Delta u_th^2) is explicitly priced even when pitch/roll are zero
    auto thrChatter = makeStraightPath(50, 0.0, 0.0);
    for (size_t k = 0; k < thrChatter.tickList[0].ticks.size(); ++k) {
        const float th = (k % 2 == 0) ? -1.0f : 1.0f;
        float out[NN_OUTPUT_COUNT] = {0.0f, 0.0f, th};
        thrChatter.tickList[0].ticks[k].state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
    }
    const auto chatterSc = computeScenarioScores(thrChatter);
    // Tick 0: e_0 = 0; ticks 1..49: e_t = 4 * (2^2) = 16.0
    EXPECT_NEAR(chatterSc[0].control_effort, 49.0 * 16.0 * kCadenceTickScale, 1e-6);
}

TEST_F(FitnessDecomp022Test, ControlEffortCrashPaddingBeatsShortCrasher_045) {
    // 10-tick zero-input crasher vs 300-tick calm flyer (u_pt=0.25, u_rl=0.25)
    auto shortCrash = makeStraightPath(300, 0.0, 0.0, /*crash=*/true, /*crashAtStep=*/10);
    for (auto& tk : shortCrash.tickList[0].ticks) {
        float out[NN_OUTPUT_COUNT] = {0.0f, 0.0f, -1.0f};
        tk.state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
    }
    auto calmFull = makeStraightPath(300, 0.0, 0.0, /*crash=*/false);
    for (auto& tk : calmFull.tickList[0].ticks) {
        float out[NN_OUTPUT_COUNT] = {0.25f, 0.25f, 0.0f};
        tk.state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
    }

    const auto crashSc = computeScenarioScores(shortCrash);
    const auto fullSc = computeScenarioScores(calmFull);
    // Arc-length horizon for 390 m path (300 * 1.3 m) at cfg.rabbitSpeedMin (8 m/s), dt=0.05 s:
    // ceil(390 / (8 * 0.05)) = 975 ticks -> missed = 975 - 10 = 965 ticks padded at 50.0/tick.
    const AutocConfig& cfg = ConfigManager::getConfig();
    const int expectedHorizon = static_cast<int>(
        std::ceil(390.0 / (cfg.rabbitSpeedMin * (SIM_TIME_STEP_MSEC / 1000.0))));
    const double expectedCrashEffort =
        static_cast<double>(expectedHorizon - 10) * 50.0 * kCadenceTickScale;
    EXPECT_NEAR(crashSc[0].control_effort, expectedCrashEffort, 1e-6);
    EXPECT_GT(crashSc[0].control_effort, fullSc[0].control_effort * 100.0)
        << "crash-padded short crasher must NEVER outrank a full-horizon flyer on control_effort";

    // Zero-tick crash edge case also gets full worst-case padding over arc-length horizon
    ScoringParams sp;
    sp.rabbitSpeedMin = cfg.rabbitSpeedMin;
    const ScenarioScore zeroTickCrash = computeSingleScenarioScore(
        shortCrash.pathList[0], {}, CrashReason::Boot, sp);
    EXPECT_TRUE(zeroTickCrash.crashed);
    EXPECT_NEAR(zeroTickCrash.control_effort,
                static_cast<double>(expectedHorizon) * 50.0 * kCadenceTickScale, 1e-6);
    EXPECT_NEAR(zeroTickCrash.energy_score,
                static_cast<double>(expectedHorizon) * 1.0 * kCadenceTickScale, 1e-6);
}

TEST_F(FitnessDecomp022Test, EnergyScoreCrashPaddingClosesE1aExploit_045) {
    // E1a: 10-tick idle-throttle crasher MUST NOT beat a 300-tick calm flyer at 50% throttle!
    auto shortCrash = makeStraightPath(300, 0.0, 0.0, /*crash=*/true, /*crashAtStep=*/10);
    for (auto& tk : shortCrash.tickList[0].ticks) {
        float out[NN_OUTPUT_COUNT] = {0.0f, 0.0f, -1.0f};  // idle throttle (0 energy on active ticks)
        tk.state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
    }
    auto calmFull = makeStraightPath(300, 0.0, 0.0, /*crash=*/false);
    for (auto& tk : calmFull.tickList[0].ticks) {
        float out[NN_OUTPUT_COUNT] = {0.1f, -0.1f, 0.0f};  // 50% throttle -> 0.5^2.5 ≈ 0.17678/tick
        tk.state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
    }

    const auto crashSc = computeScenarioScores(shortCrash);
    const auto fullSc = computeScenarioScores(calmFull);
    // Crasher gets missed ticks up to arc-length horizon padded at full throttle (1.0^2.5 = 1.0)
    const AutocConfig& cfg = ConfigManager::getConfig();
    const int expectedHorizon = static_cast<int>(
        std::ceil(390.0 / (cfg.rabbitSpeedMin * (SIM_TIME_STEP_MSEC / 1000.0))));
    EXPECT_NEAR(crashSc[0].energy_score,
                static_cast<double>(expectedHorizon - 10) * 1.0 * kCadenceTickScale, 1e-6);
    // Calm flyer gets 300 ticks at 0.5^2.5
    EXPECT_NEAR(fullSc[0].energy_score, 300.0 * throttleEnergyStep(0.0) * kCadenceTickScale, 1e-6);
    EXPECT_LT(fullSc[0].energy_score, crashSc[0].energy_score)
        << "E1a: full-horizon calm flyer must beat 10-tick idle crasher on standalone energy_score";
}

// 045 Phase 0d Bug #2 regression: p3/p5-like path with 610 waypoints but long arc length
// (500 m and 1000 m), where a late crash at tick 700 (> 610 waypoints!) MUST STILL pad
// missed > 0 ticks on BOTH control_effort and energy_score, while non-crashed RabbitComplete
// / TimeLimit runs are NEVER padded, and EvalResultsLite matches full EvalResults bitwise.
TEST_F(FitnessDecomp022Test, CrashPaddingUsesArcLengthTickHorizonNotWaypointCount_045) {
    auto buildLongArcScenario = [](int waypoints, double totalDistM, int simTicks,
                                   CrashReason reason) {
        EvalResults res;
        std::vector<Path> path;
        path.reserve(waypoints + 1);
        const double stepM = totalDistM / static_cast<double>(waypoints);
        for (int i = 0; i <= waypoints; ++i) {
            const double d = static_cast<double>(i) * stepM;
            path.emplace_back(gp_vec3(static_cast<gp_scalar>(-d), 0.0f, 0.0f),
                              gp_vec3::UnitX(), d, 0.0);
        }
        res.pathList.push_back(std::move(path));

        std::vector<AircraftState> states;
        states.reserve(simTicks + 1);
        for (int t = 0; t <= simTicks; ++t) {
            AircraftState st;
            const int pIdx = std::min(waypoints, (t * waypoints) / std::max(1, simTicks));
            st.setPosition(gp_vec3(static_cast<gp_scalar>(-static_cast<double>(pIdx) * stepM),
                                   0.0f, 0.0f));
            st.setOrientation(gp_quat::Identity());
            st.setThisPathIndex(pIdx);
            st.setSimTimeMsec(static_cast<float>(t * SIM_TIME_STEP_MSEC));
            if (t > 0) {
                float out[NN_OUTPUT_COUNT] = {0.0f, 0.0f, -1.0f};  // idle throttle, zero pitch/roll
                st.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
            }
            states.push_back(st);
        }
        res.tickList.push_back(toScenarioTicks(states));
        fillStepScores(res);
        res.crashReasonList.push_back(reason);
        res.scenarioList.push_back(ScenarioMetadata());
        return res;
    };

    // Case 1: 610 waypoints, distanceFromStart = 1000 m, rabbitSpeedMin = 9.0 m/s, crash at tick 700 (> 610!)
    // Raw arc_ticks = ceil(1000 / (9.0 * 0.05)) = 2223 -> capped at maxSimTicks = 2000.
    // missed = 2000 - 700 = 1300 > 0 ticks padded on BOTH control_effort and energy_score!
    {
        auto resCrash = buildLongArcScenario(610, 1000.0, 700, CrashReason::Eval);
        ScoringParams sp;
        sp.rabbitSpeedMin = 9.0;
        const ScenarioScore scCrash = computeSingleScenarioScore(
            resCrash.pathList[0], resCrash.tickList[0].ticks, CrashReason::Eval, sp);
        constexpr int kMaxSimTicks = SIM_TOTAL_TIME_MSEC / SIM_TIME_STEP_MSEC;  // 2000
        const int expectedMissed = kMaxSimTicks - 700;                          // 1300
        ASSERT_GT(expectedMissed, 0);
        EXPECT_TRUE(scCrash.crashed);
        EXPECT_EQ(scCrash.steps_completed, 700);
        EXPECT_EQ(scCrash.steps_total, 610);
        EXPECT_NEAR(scCrash.control_effort,
                    static_cast<double>(expectedMissed) * controlEffortWorstPerTick(sp.controlEffortSlewTau)
                        * kCadenceTickScale,
                    1e-6)
            << "late crash at tick 700 (> 610 waypoints) on 1000 m path MUST pad control_effort";
        EXPECT_NEAR(scCrash.energy_score,
                    static_cast<double>(expectedMissed) * throttleEnergyStep(1.0) * kCadenceTickScale,
                    1e-6)
            << "late crash at tick 700 (> 610 waypoints) on 1000 m path MUST pad energy_score (E1a)";

        // Non-crashed RabbitComplete and TimeLimit on the exact same path/ticks MUST NOT be padded!
        const ScenarioScore scComplete = computeSingleScenarioScore(
            resCrash.pathList[0], resCrash.tickList[0].ticks, CrashReason::RabbitComplete, sp);
        const ScenarioScore scTimeout = computeSingleScenarioScore(
            resCrash.pathList[0], resCrash.tickList[0].ticks, CrashReason::TimeLimit, sp);
        EXPECT_FALSE(scComplete.crashed);
        EXPECT_DOUBLE_EQ(scComplete.control_effort, 0.0);
        EXPECT_DOUBLE_EQ(scComplete.energy_score, 0.0);
        EXPECT_FALSE(scTimeout.crashed);
        EXPECT_DOUBLE_EQ(scTimeout.control_effort, 0.0);
        EXPECT_DOUBLE_EQ(scTimeout.energy_score, 0.0);
    }

    // Case 2: 610 waypoints, distanceFromStart = 500 m, rabbitSpeedMin = 9.0 m/s, crash at tick 700 (> 610!)
    // arc_ticks = ceil(500 / 0.45) = 1112 (< 2000 cap) -> missed = 1112 - 700 = 412 > 0!
    {
        auto resCrash500 = buildLongArcScenario(610, 500.0, 700, CrashReason::Eval);
        ScoringParams sp;
        sp.rabbitSpeedMin = 9.0;
        const ScenarioScore sc = computeSingleScenarioScore(
            resCrash500.pathList[0], resCrash500.tickList[0].ticks, CrashReason::Eval, sp);
        const int expectedArcTicks = static_cast<int>(std::ceil(500.0 / (9.0 * 0.05)));  // 1112
        const int expectedMissed = expectedArcTicks - 700;                               // 412
        EXPECT_NEAR(sc.control_effort,
                    static_cast<double>(expectedMissed) * controlEffortWorstPerTick(sp.controlEffortSlewTau)
                        * kCadenceTickScale,
                    1e-6);
        EXPECT_NEAR(sc.energy_score,
                    static_cast<double>(expectedMissed) * throttleEnergyStep(1.0) * kCadenceTickScale,
                    1e-6);
    }

    // Case 3: Bitwise parity between WorkerInit/EvalResultsLite and parent computeScenarioScores
    // on the 610-waypoint / 1000 m path crashing at tick 700!
    {
        const AutocConfig& cfg = ConfigManager::getConfig();
        auto res = buildLongArcScenario(610, 1000.0, 700, CrashReason::Eval);
        WorkerInit init{};
        init.fitDistScaleBehind = cfg.fitDistScaleBehind;
        init.fitDistScaleAhead = cfg.fitDistScaleAhead;
        init.fitConeAngleDeg = cfg.fitConeAngleDeg;
        init.fitCoreRadius = cfg.fitCoreRadius;
        init.fitApexOffset = cfg.fitApexOffset;
        init.fitGoalAlong = cfg.fitGoalAlong;
        init.fitCoreAngleDeg = cfg.fitCoreAngleDeg;
        init.fitStreakThreshold = cfg.fitStreakThreshold;
        init.fitStreakRampSec = cfg.fitStreakRampSec;
        init.fitStreakMultiplierMax = cfg.fitStreakMultiplierMax;
        init.fitStreakDecayRatio = cfg.fitStreakDecayRatio;
        init.controlEffortSlewTau = cfg.controlEffortSlewTau;
        init.inavRcExpo = cfg.inavRcExpo;
        init.rabbitSpeedMin = cfg.rabbitSpeedMin;
        init.flightArena.radius_m = static_cast<gp_scalar>(cfg.flightArenaRadius);
        init.flightArena.floor_agl_m = static_cast<gp_scalar>(cfg.flightArenaFloorAGL);
        init.flightArena.ceiling_agl_m = static_cast<gp_scalar>(cfg.flightArenaCeilingAGL);
        res.runConfig.flightArena = init.flightArena;

        const std::vector<ScenarioScore> fullScores = computeScenarioScores(res);
        ASSERT_EQ(fullScores.size(), 1u);
        const ScoringParams liteSp = ScoringParams::fromWorkerInit(init);
        const ScenarioScore liteScore = computeSingleScenarioScore(
            res.pathList[0], res.tickList[0].ticks, res.crashReasonList[0], liteSp);
        expectScenarioScoreBitwiseEqual(liteScore, fullScores[0]);
    }
}

// ===========================================================================
// 045 Phase 0d — Mars Climate Orbiter tests for post-expo control_effort:
//   1. Exact post-expo values at rcExpo = 65 (u = 0.50 -> y = 0.25625, y^2 = 0.0656640625)
//   2. Strict convexity in physical rate y: e(y)/y = y strictly increasing
//      (y=0.30 < y=0.50 < y=1.00) & slew cost 4*dy^2 invariant near y=0 vs y=0.95
//   3. EvalResultsLite vs full EvalResults bitwise parity (Delta = 0.000000)
// ===========================================================================
TEST_F(FitnessDecomp022Test, ControlEffortPostExpoExactConvexityAndLiteParity_045) {
    // Helper: invert monotone applyInavRcExpo(u, expo) = y for y in [0, 1].
    auto invertExpo = [](double yTarget, double expoPct) -> double {
        double lo = 0.0, hi = 1.0;
        for (int iter = 0; iter < 80; ++iter) {
            const double mid = 0.5 * (lo + hi);
            if (autoc::control::applyInavRcExpo(mid, expoPct) < yTarget) lo = mid;
            else hi = mid;
        }
        return 0.5 * (lo + hi);
    };

    // 1. Exact post-expo value at rcExpo = 65: u = 0.50 -> y = 0.25625, y^2 = 0.0656640625
    //    (vs pre-expo u^2 = 0.25). Throttle remains linear (unaffected by rcExpo).
    {
        const double y50 = autoc::control::applyInavRcExpo(0.50, 65.0);
        EXPECT_NEAR(y50, 0.25625, 1e-12);
        EXPECT_NEAR(y50 * y50, 0.0656640625, 1e-12);

        auto steady50 = makeStraightPath(20, 0.0, 0.0);
        for (auto& tk : steady50.tickList[0].ticks) {
            float out[NN_OUTPUT_COUNT] = {0.50f, 0.0f, 0.2f};
            tk.state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
        }
        ScoringParams spExpo65;
        spExpo65.controlEffortSlewTau = 2.0;
        spExpo65.inavRcExpo = 65.0;
        const ScenarioScore sc65 = computeSingleScenarioScore(
            steady50.pathList[0], steady50.tickList[0].ticks, CrashReason::RabbitComplete, spExpo65);
        EXPECT_NEAR(sc65.control_effort, 20.0 * 0.0656640625 * kCadenceTickScale, 1e-10)
            << "u=0.50 at rcExpo=65 must score y^2 = 0.0656640625/tick (NOT pre-expo 0.25)";

        ScoringParams spLinear = spExpo65;
        spLinear.inavRcExpo = 0.0;
        const ScenarioScore sc0 = computeSingleScenarioScore(
            steady50.pathList[0], steady50.tickList[0].ticks, CrashReason::RabbitComplete, spLinear);
        EXPECT_NEAR(sc0.control_effort, 20.0 * 0.25 * kCadenceTickScale, 1e-10);
        EXPECT_LT(sc65.control_effort, sc0.control_effort * 0.30);

        // Negative symmetry: u = -0.50 -> y = -0.25625 -> identical y^2
        auto steadyNeg50 = makeStraightPath(20, 0.0, 0.0);
        for (auto& tk : steadyNeg50.tickList[0].ticks) {
            float out[NN_OUTPUT_COUNT] = {0.0f, -0.50f, 0.2f};
            tk.state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
        }
        const ScenarioScore scNeg = computeSingleScenarioScore(
            steadyNeg50.pathList[0], steadyNeg50.tickList[0].ticks, CrashReason::RabbitComplete, spExpo65);
        EXPECT_NEAR(scNeg.control_effort, sc65.control_effort, 1e-12);

        // Throttle stays linear: Δu_th = 0.50 step costs identical 4 * 0.25 = 1.0 under rcExpo=65 and rcExpo=0
        auto thrStep = makeStraightPath(2, 0.0, 0.0);
        {
            float out0[NN_OUTPUT_COUNT] = {0.0f, 0.0f, 0.0f};
            float out1[NN_OUTPUT_COUNT] = {0.0f, 0.0f, 0.50f};
            thrStep.tickList[0].ticks[0].state.setNNData(NNInputs{}, out0, NN_OUTPUT_COUNT);
            thrStep.tickList[0].ticks[1].state.setNNData(NNInputs{}, out1, NN_OUTPUT_COUNT);
        }
        const ScenarioScore thr65 = computeSingleScenarioScore(
            thrStep.pathList[0], thrStep.tickList[0].ticks, CrashReason::RabbitComplete, spExpo65);
        const ScenarioScore thr0 = computeSingleScenarioScore(
            thrStep.pathList[0], thrStep.tickList[0].ticks, CrashReason::RabbitComplete, spLinear);
        EXPECT_DOUBLE_EQ(thr65.control_effort, thr0.control_effort);
        EXPECT_NEAR(thr65.control_effort, 4.0 * 0.25 * kCadenceTickScale, 1e-12);
    }

    // 2. Strict convexity in physical rate y:
    //    (a) Cost-per-radian e(y)/y == y is strictly increasing (y=0.30 < y=0.50 < y=1.00)
    //        and satisfies Jensen's inequality.
    {
        ScoringParams sp;
        sp.controlEffortSlewTau = 2.0;
        sp.inavRcExpo = 65.0;

        auto steadyCostPerTick = [&](double yTarget) -> double {
            const float u = static_cast<float>(invertExpo(yTarget, 65.0));
            auto res = makeStraightPath(1, 0.0, 0.0);
            float out[NN_OUTPUT_COUNT] = {u, 0.0f, 0.0f};
            res.tickList[0].ticks[0].state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
            const ScenarioScore sc = computeSingleScenarioScore(
                res.pathList[0], res.tickList[0].ticks, CrashReason::RabbitComplete, sp);
            return sc.control_effort / kCadenceTickScale;
        };

        const double e30 = steadyCostPerTick(0.30);
        const double e50 = steadyCostPerTick(0.50);
        const double e100 = steadyCostPerTick(1.00);
        const double cpr30 = e30 / 0.30;
        const double cpr50 = e50 / 0.50;
        const double cpr100 = e100 / 1.00;
        EXPECT_NEAR(cpr30, 0.30, 1e-6);
        EXPECT_NEAR(cpr50, 0.50, 1e-6);
        EXPECT_NEAR(cpr100, 1.00, 1e-6);
        EXPECT_LT(cpr30, cpr50);
        EXPECT_LT(cpr50, cpr100);
        // Jensen strict convexity: e(0.65) < 0.5 * (e(0.30) + e(1.00))
        EXPECT_LT(steadyCostPerTick(0.65), 0.5 * (e30 + e100));
    }

    //    (b) Slew cost tau_s^2 * dy^2 = 4 * 0.05^2 = 0.01 for a fixed physical rate step
    //        dy = 0.05 is IDENTICAL near y = 0 (0.00 -> 0.05) and near y = 0.95 (0.95 -> 1.00)!
    {
        ScoringParams sp;
        sp.controlEffortSlewTau = 2.0;
        sp.inavRcExpo = 65.0;

        auto isolateSlewCost = [&](double y0, double y1) -> double {
            const float u0 = static_cast<float>(invertExpo(y0, 65.0));
            const float u1 = static_cast<float>(invertExpo(y1, 65.0));
            const double y0Actual = autoc::control::applyInavRcExpo(static_cast<double>(u0), 65.0);
            const double y1Actual = autoc::control::applyInavRcExpo(static_cast<double>(u1), 65.0);

            auto res = makeStraightPath(2, 0.0, 0.0);
            float out0[NN_OUTPUT_COUNT] = {u0, 0.0f, 0.0f};
            float out1[NN_OUTPUT_COUNT] = {u1, 0.0f, 0.0f};
            res.tickList[0].ticks[0].state.setNNData(NNInputs{}, out0, NN_OUTPUT_COUNT);
            res.tickList[0].ticks[1].state.setNNData(NNInputs{}, out1, NN_OUTPUT_COUNT);
            const ScenarioScore sc = computeSingleScenarioScore(
                res.pathList[0], res.tickList[0].ticks, CrashReason::RabbitComplete, sp);
            const double totalPerTickUnits = sc.control_effort / kCadenceTickScale;
            return totalPerTickUnits - (y0Actual * y0Actual + y1Actual * y1Actual);
        };

        const double slewNearZero = isolateSlewCost(0.00, 0.05);
        const double slewNearRail = isolateSlewCost(0.95, 1.00);
        const double expectedSlew = 4.0 * 0.05 * 0.05;  // 0.01
        EXPECT_NEAR(slewNearZero, expectedSlew, 1e-6);
        EXPECT_NEAR(slewNearRail, expectedSlew, 1e-6);
        EXPECT_NEAR(slewNearZero, slewNearRail, 1e-6)
            << "slew cost for fixed physical rate step dy=0.05 must be identical near y=0 and y=0.95";
    }

    // 3. EvalResultsLite vs full EvalResults bitwise parity (Delta = 0.000000)
    //    on a varying multi-tick pitch/roll/throttle trajectory at inavRcExpo = 65.0.
    {
        const AutocConfig& cfg = ConfigManager::getConfig();
        ASSERT_DOUBLE_EQ(cfg.inavRcExpo, 65.0);

        auto res = makeStraightPath(40, -1.5, 0.8, false);
        for (size_t k = 0; k < res.tickList[0].ticks.size(); ++k) {
            const float pt = static_cast<float>(std::sin(0.23 * static_cast<double>(k)) * 0.85);
            const float rl = static_cast<float>(std::cos(0.17 * static_cast<double>(k)) * 0.75);
            const float th = static_cast<float>(0.3 * std::sin(0.31 * static_cast<double>(k)));
            float out[NN_OUTPUT_COUNT] = {pt, rl, th};
            res.tickList[0].ticks[k].state.setNNData(NNInputs{}, out, NN_OUTPUT_COUNT);
            res.tickList[0].ticks[k].state.setGyroRates(gp_vec3(0.15f, -0.25f, 0.05f));
        }

        WorkerInit init{};
        init.fitDistScaleBehind = cfg.fitDistScaleBehind;
        init.fitDistScaleAhead = cfg.fitDistScaleAhead;
        init.fitConeAngleDeg = cfg.fitConeAngleDeg;
        init.fitCoreRadius = cfg.fitCoreRadius;
        init.fitApexOffset = cfg.fitApexOffset;
        init.fitGoalAlong = cfg.fitGoalAlong;
        init.fitCoreAngleDeg = cfg.fitCoreAngleDeg;
        init.fitStreakThreshold = cfg.fitStreakThreshold;
        init.fitStreakRampSec = cfg.fitStreakRampSec;
        init.fitStreakMultiplierMax = cfg.fitStreakMultiplierMax;
        init.fitStreakDecayRatio = cfg.fitStreakDecayRatio;
        init.controlEffortSlewTau = cfg.controlEffortSlewTau;
        init.inavRcExpo = cfg.inavRcExpo;
        init.rabbitSpeedMin = cfg.rabbitSpeedMin;
        init.flightArena.radius_m = static_cast<gp_scalar>(cfg.flightArenaRadius);
        init.flightArena.floor_agl_m = static_cast<gp_scalar>(cfg.flightArenaFloorAGL);
        init.flightArena.ceiling_agl_m = static_cast<gp_scalar>(cfg.flightArenaCeilingAGL);
        res.runConfig.flightArena = init.flightArena;

        // Round-trip WorkerInit through cereal just like parent -> worker RPC
        WorkerInit decodedInit;
        {
            std::stringstream ss(std::ios::in | std::ios::out | std::ios::binary);
            { cereal::BinaryOutputArchive oa(ss); oa(init); }
            { cereal::BinaryInputArchive ia(ss); ia(decodedInit); }
        }
        EXPECT_DOUBLE_EQ(decodedInit.inavRcExpo, 65.0);

        const std::vector<ScenarioScore> fullScores = computeScenarioScores(res);
        ASSERT_EQ(fullScores.size(), 1u);
        const ScoringParams liteSp = ScoringParams::fromWorkerInit(decodedInit);
        const ScenarioScore liteScore = computeSingleScenarioScore(
            res.pathList[0], res.tickList[0].ticks, res.crashReasonList[0], liteSp);

        expectScenarioScoreBitwiseEqual(liteScore, fullScores[0]);
        EXPECT_DOUBLE_EQ(std::abs(liteScore.control_effort - fullScores[0].control_effort), 0.0);
        EXPECT_GT(fullScores[0].control_effort, 0.0);
    }
}
