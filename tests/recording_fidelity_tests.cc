// 041 T042 / T044a — recording-fidelity properties.
//
// ⚠️ BOTH IMPLEMENTATIONS PREDATE 041. They landed together at 038 P0-D
// (commit e6108cc: "P0-D-1 exact simTimeMsec stamp + P0-D-3 wind recording"),
// so these are REGRESSION GUARDS on behaviour that already works, not tests
// driving new code. 041's task text described both as outstanding; that text
// was stale, and this file is where that gets pinned so the next reader does
// not re-derive the same conclusion.
//
// ⚠️ HONEST SCOPE. Both properties are ultimately worker-side effects, and no
// unit test constructs a crrcsim FDM. What is provable here:
//   T042  — a non-zero wind survives the AircraftState serialization round
//           trip, so a recorded wind reaches the dmp intact.
//   T044a — the stamping ARITHMETIC yields exact cadence multiples, which is
//           the property the old truncation violated.
// What is NOT provable here, and is closed elsewhere:
//   T042  — "a run in wind records non-zero wind" end to end → T061 smoke
//           inspection of a real dmp.
//   T044a — that SimStateHandler itself is wired to this arithmetic → the
//           fail-loud gap check in crrcsim_tracker_helper.cpp::initScenario,
//           which throws at scenario start on any spacing mismatch.
// Saying so in the file is the point: a test whose limits are unstated reads
// as broader coverage than it has.

#include <gtest/gtest.h>

#include <cmath>
#include <sstream>

#include <cereal/archives/binary.hpp>

#include "autoc/eval/aircraft_state.h"
// gp_vec3 / gp_quat cereal handlers are free functions declared in protocol.h,
// so an AircraftState round trip does not compile without it.
#include "autoc/rpc/protocol.h"
#include "autoc/types.h"

namespace {

// ---------------------------------------------------------------------------
// T042 — realized wind is recorded, not silently zero
// ---------------------------------------------------------------------------

TEST(RecordingFidelity, NonZeroWindSurvivesSerialization_T042) {
    AircraftState st{0,
                     20.0f,
                     gp_vec3(20.0f, 0.0f, 0.0f),
                     gp_quat::Identity(),
                     gp_vec3::Zero(),
                     0.0f,
                     0.0f,
                     0.0f,
                     0};

    // A gusty NED wind with all three components distinct and non-zero, so a
    // component swap or a partial write cannot pass.
    const gp_vec3 wind(3.5f, -2.25f, 0.75f);
    st.setWindVelocity(wind);
    ASSERT_NE(st.getWindVelocity(), gp_vec3::Zero());

    std::stringstream ss;
    {
        cereal::BinaryOutputArchive out(ss);
        out(st);
    }

    AircraftState round{0, 0.0f, gp_vec3::Zero(), gp_quat::Identity(),
                        gp_vec3::Zero(), 0.0f, 0.0f, 0.0f, 0};
    {
        cereal::BinaryInputArchive in(ss);
        in(round);
    }

    // The regression this guards: the field was serialized but never SET for
    // several releases, so every dmp carried zeros and nothing said so. A
    // zero here is indistinguishable from "no wind was blowing", which is
    // exactly why it went unnoticed.
    EXPECT_EQ(round.getWindVelocity(), wind);
    EXPECT_NE(round.getWindVelocity(), gp_vec3::Zero());
}

// ---------------------------------------------------------------------------
// 041 P2-4 — the new observations survive the round trip, and EVERY emitted
// slot reads back
// ---------------------------------------------------------------------------

// ⛔ Es, the boundary closure rate and the score gradient are recorded on the
// state SEPARATELY from the NN slots that carry them, and this test is what
// makes that separation worth its bytes. Three reasons they are not redundant:
// an ablation mask zeroes the slot by design, SCORE_GRAD's slot is a saturating
// tanh so its magnitude does not survive it, and Ps must be differenced from a
// true Es rather than a de-normalized slot.
TEST(RecordingFidelity, NewCraftObservationsSurviveSerialization_P2_4) {
    AircraftState st{0, 20.0f, gp_vec3(20.0f, 0.0f, 0.0f), gp_quat::Identity(),
                     gp_vec3::Zero(), 0.0f, 0.0f, 0.0f, 0};

    // Distinct, non-round, all-different values so a field swap or a partial
    // write cannot pass — the same discipline as the wind test above.
    const gp_scalar es = static_cast<gp_scalar>(73.125);
    const gp_scalar bclr = static_cast<gp_scalar>(-4.75);
    const gp_vec3 grad(0.375f, -0.125f, 0.0625f);
    st.setSpecificEnergy(es);
    st.setBoundaryClosureRate(bclr);
    st.setScoreGradBody(grad);

    std::stringstream ss;
    { cereal::BinaryOutputArchive out(ss); out(st); }
    AircraftState round{0, 0.0f, gp_vec3::Zero(), gp_quat::Identity(),
                        gp_vec3::Zero(), 0.0f, 0.0f, 0.0f, 0};
    { cereal::BinaryInputArchive in(ss); in(round); }

    EXPECT_EQ(round.getSpecificEnergy(), es);
    EXPECT_EQ(round.getBoundaryClosureRate(), bclr);
    EXPECT_EQ(round.getScoreGradBody(), grad);

    // ⚠️ And a NEGATIVE closure rate must survive as negative. The sign is the
    // whole content of that slot (+ = toward the wall), and a sign lost in
    // serialization would train the policy to fly into the boundary while every
    // plot looked reasonable.
    EXPECT_LT(round.getBoundaryClosureRate(), 0.0);
}

// Every NN slot of BOTH modes reads back — the property the full-vector CSV
// emission in dmp_dump depends on. dmp_dump walks the struct as a flat float
// array and labels it from the metadata table; if serialization dropped or
// reordered even one slot, every column after it would be mislabelled and every
// value would still look plausible.
TEST(RecordingFidelity, EveryNNSlotSurvivesSerializationInBothModes_P2_4) {
    for (bool tracker : {false, true}) {
        AircraftState st{0, 20.0f, gp_vec3(20.0f, 0.0f, 0.0f), gp_quat::Identity(),
                         gp_vec3::Zero(), 0.0f, 0.0f, 0.0f, 0};

        // Fill every slot with its own index + 1, so a shift by ONE is visible
        // (a fill of all-ones would survive any permutation).
        const int n = tracker ? static_cast<int>(TrackerInput::COUNT)
                              : static_cast<int>(PathgenInput::COUNT);
        if (tracker) {
            TrackerInputs in{};
            float* raw = reinterpret_cast<float*>(&in);
            for (int i = 0; i < n; ++i) raw[i] = static_cast<float>(i + 1);
            float outs[TRACKER_NN_OUTPUT_COUNT];
            for (int i = 0; i < TRACKER_NN_OUTPUT_COUNT; ++i) outs[i] = 0.5f * (i + 1);
            st.setNNData(in, outs, TRACKER_NN_OUTPUT_COUNT);
        } else {
            NNInputs in{};
            float* raw = reinterpret_cast<float*>(&in);
            for (int i = 0; i < n; ++i) raw[i] = static_cast<float>(i + 1);
            float outs[NN_OUTPUT_COUNT];
            for (int i = 0; i < NN_OUTPUT_COUNT; ++i) outs[i] = 0.5f * (i + 1);
            st.setNNData(in, outs, NN_OUTPUT_COUNT);
        }

        std::stringstream ss;
        { cereal::BinaryOutputArchive out(ss); out(st); }
        AircraftState round{0, 0.0f, gp_vec3::Zero(), gp_quat::Identity(),
                            gp_vec3::Zero(), 0.0f, 0.0f, 0.0f, 0};
        { cereal::BinaryInputArchive in(ss); in(round); }

        const float* back = tracker
            ? reinterpret_cast<const float*>(&round.getTrackerInputs())
            : reinterpret_cast<const float*>(&round.getNNInputs());
        for (int i = 0; i < n; ++i) {
            EXPECT_FLOAT_EQ(back[i], static_cast<float>(i + 1))
                << (tracker ? "tracker" : "pathgen") << " slot " << i
                << " did not read back — a shifted or dropped slot mislabels "
                   "every column after it in the dmp CSV";
        }
    }
}

// ---------------------------------------------------------------------------
// T044a — the sim clock stamps exact cadence multiples
// ---------------------------------------------------------------------------

// Transcription of SimStateHandler::getSimulationTimeSinceReset()'s arithmetic.
// Kept as a local copy deliberately: crrcsim is a separate build target that
// autoc's test binaries do not link, and the value under test is the CHOICE of
// rounding over truncation, which transcribes faithfully.
unsigned long stampRounded(long sim_steps, double dt) {
    return static_cast<unsigned long>(std::llround(sim_steps * dt * 1000.0));
}
unsigned long stampTruncated(long sim_steps, double dt) {
    return static_cast<unsigned long>(sim_steps * dt * 1000.0);
}

TEST(RecordingFidelity, SimClockStampsExactCadenceMultiples_T044a) {
    constexpr double kDt = 0.005;              // 5 ms physics step
    constexpr int kStepsPerControlTick = 10;   // → 50 ms control cadence
    constexpr unsigned long kCadenceMsec = 50;

    unsigned long prev = stampRounded(0, kDt);
    EXPECT_EQ(prev, 0u);

    for (int tick = 1; tick <= 400; ++tick) {   // 20 s at 20 Hz
        const long steps = static_cast<long>(tick) * kStepsPerControlTick;
        const unsigned long now = stampRounded(steps, kDt);

        EXPECT_EQ(now, static_cast<unsigned long>(tick) * kCadenceMsec)
            << "tick " << tick;
        EXPECT_EQ(now - prev, kCadenceMsec)
            << "gap at tick " << tick << " must be exactly the control cadence";
        prev = now;
    }
}

TEST(RecordingFidelity, TruncationWouldHaveJittered_T044a2) {
    // The teeth. Without this, the test above would pass under EITHER stamping
    // rule for all we know, and would not be guarding anything.
    //
    // Global::dt = 0.005 is not exactly representable in binary, so
    // steps*dt*1000 lands a hair below the integer often enough that plain
    // truncation drops a millisecond — the documented 49/50/51 ms jitter.
    constexpr double kDt = 0.005;
    int jitterCount = 0;
    for (int tick = 1; tick <= 400; ++tick) {
        const long steps = static_cast<long>(tick) * 10;
        if (stampTruncated(steps, kDt) != stampRounded(steps, kDt)) ++jitterCount;
    }

    EXPECT_GT(jitterCount, 0)
        << "truncation and rounding agreed everywhere, so this platform cannot "
           "reproduce the 038 P0-D-1 jitter and the test above proves less than "
           "it appears to — investigate before trusting it";
}

// ---------------------------------------------------------------------------
// T043 — the dmp is SELF-DESCRIBING: a drifted ini cannot change what a
// recorded run replays as.
// ---------------------------------------------------------------------------

TEST(RecordingFidelity, RecordedRunConfigSurvivesAndIncludes041Knobs_T043) {
    // Values deliberately unlike any shipped ini, so a reader that silently
    // reached for ConfigManager instead would produce visibly different
    // numbers rather than coincidentally-equal ones.
    RecordedRunConfig rc;
    rc.fitDistScaleBehind     = 11.5;
    rc.fitDistScaleAhead      = 1.25;
    rc.fitConeAngleDeg        = 33.0;
    rc.fitStreakThreshold     = 0.625;
    rc.fitStreakRampSec       = 7.5;
    rc.fitStreakMultiplierMax = 9.0;
    rc.simTimeStepMsec        = 50;
    rc.cadenceTickScale       = 0.5;
    rc.enableHullCrashPenalty = 1;
    rc.hullCrashPenaltyFactor = 2.5;
    rc.oobCrashPenaltyWeight  = 0.125;
    // 041 T043 — the knobs that say whether ACCEL_* / envelope were POPULATED
    // or ABLATED. Set enableAccelInputs = 0 on purpose: "ablated" is the state
    // that is indistinguishable from "broken" if it is not recorded.
    rc.enableAccelInputs      = 0;
    rc.accelScaleG            = 8.0;
    rc.envelopeSpanLo         = 0.02;
    rc.envelopeSpanHi         = 0.35;
    rc.envelopeCentroidRadius = 0.5;
    // 041 P2-4 — the arena the run was flown in. Deliberately NOT the shipped
    // defaults, so a round trip that quietly reconstructed defaults instead of
    // reading the record would fail here.
    rc.flightArena.radius_m      = 66.5f;
    rc.flightArena.floor_agl_m   = 17.25f;
    rc.flightArena.ceiling_agl_m = 88.75f;
    // 045 Phase 0d (v7) — all 10 provenance fields set to non-default values so
    // any silent fallback to defaults fails immediately.
    rc.fitCoreRadius            = 1.25;
    rc.fitApexOffset            = 0.75;
    rc.fitGoalAlong             = -4.25;
    rc.fitCoreAngleDeg          = 12.5;
    rc.fitStreakDecayRatio      = 3.5;
    rc.inavRcExpo               = 55.0;
    rc.controlEffortTiebreak    = false;
    rc.controlEffortSlewTau     = 2.75;
    rc.lexicographicElitismBand = 0.0125;
    rc.nnWeightDecay            = 0.0075;

    std::stringstream ss(std::ios::in | std::ios::out | std::ios::binary);
    {
        cereal::BinaryOutputArchive out(ss);
        out(rc);
    }
    RecordedRunConfig back;
    {
        cereal::BinaryInputArchive in(ss);
        in(back);
    }

    EXPECT_DOUBLE_EQ(back.fitDistScaleBehind, rc.fitDistScaleBehind);
    EXPECT_DOUBLE_EQ(back.fitDistScaleAhead, rc.fitDistScaleAhead);
    EXPECT_DOUBLE_EQ(back.fitConeAngleDeg, rc.fitConeAngleDeg);
    EXPECT_DOUBLE_EQ(back.fitStreakThreshold, rc.fitStreakThreshold);
    EXPECT_DOUBLE_EQ(back.fitStreakRampSec, rc.fitStreakRampSec);
    EXPECT_DOUBLE_EQ(back.fitStreakMultiplierMax, rc.fitStreakMultiplierMax);
    EXPECT_EQ(back.simTimeStepMsec, rc.simTimeStepMsec);
    EXPECT_DOUBLE_EQ(back.cadenceTickScale, rc.cadenceTickScale);
    EXPECT_EQ(back.enableHullCrashPenalty, rc.enableHullCrashPenalty);
    EXPECT_DOUBLE_EQ(back.hullCrashPenaltyFactor, rc.hullCrashPenaltyFactor);
    EXPECT_DOUBLE_EQ(back.oobCrashPenaltyWeight, rc.oobCrashPenaltyWeight);
    // ⛔ The arena moved three times in one day. A dmp that cannot name its own
    // containment volume can neither recompute Es (datum = the FLOOR) nor tell
    // a tight deck from a policy baited onto it.
    EXPECT_FLOAT_EQ(back.flightArena.radius_m, 66.5f);
    EXPECT_FLOAT_EQ(back.flightArena.floor_agl_m, 17.25f);
    EXPECT_FLOAT_EQ(back.flightArena.ceiling_agl_m, 88.75f);

    // The 041 tail — the part a stale reader would silently drop.
    EXPECT_EQ(back.enableAccelInputs, 0)
        << "an ablated accel channel must be RECORDED as ablated; otherwise a "
           "zeroed column cannot be told apart from a broken one";
    EXPECT_DOUBLE_EQ(back.accelScaleG, 8.0);
    EXPECT_DOUBLE_EQ(back.envelopeSpanLo, 0.02);
    EXPECT_DOUBLE_EQ(back.envelopeSpanHi, 0.35);
    EXPECT_DOUBLE_EQ(back.envelopeCentroidRadius, 0.5);

    // 045 Phase 0d (v7) provenance tail — all 10 fields round-trip cleanly.
    EXPECT_DOUBLE_EQ(back.fitCoreRadius, 1.25);
    EXPECT_DOUBLE_EQ(back.fitApexOffset, 0.75);
    EXPECT_DOUBLE_EQ(back.fitGoalAlong, -4.25);
    EXPECT_DOUBLE_EQ(back.fitCoreAngleDeg, 12.5);
    EXPECT_DOUBLE_EQ(back.fitStreakDecayRatio, 3.5);
    EXPECT_DOUBLE_EQ(back.inavRcExpo, 55.0);
    EXPECT_EQ(back.controlEffortTiebreak, false);
    EXPECT_DOUBLE_EQ(back.controlEffortSlewTau, 2.75);
    EXPECT_DOUBLE_EQ(back.lexicographicElitismBand, 0.0125);
    EXPECT_DOUBLE_EQ(back.nnWeightDecay, 0.0075);

    // Full EvalResults v7 archive round-trip carrying the same provenance.
    EvalResults evOut;
    evOut.runConfig = rc;
    std::stringstream evStream(std::ios::in | std::ios::out | std::ios::binary);
    {
        cereal::BinaryOutputArchive oa(evStream);
        oa(evOut);
    }
    EvalResults evIn;
    {
        cereal::BinaryInputArchive ia(evStream);
        ia(evIn);
    }
    EXPECT_DOUBLE_EQ(evIn.runConfig.fitCoreRadius, 1.25);
    EXPECT_DOUBLE_EQ(evIn.runConfig.fitApexOffset, 0.75);
    EXPECT_DOUBLE_EQ(evIn.runConfig.fitGoalAlong, -4.25);
    EXPECT_DOUBLE_EQ(evIn.runConfig.fitCoreAngleDeg, 12.5);
    EXPECT_DOUBLE_EQ(evIn.runConfig.fitStreakDecayRatio, 3.5);
    EXPECT_DOUBLE_EQ(evIn.runConfig.inavRcExpo, 55.0);
    EXPECT_EQ(evIn.runConfig.controlEffortTiebreak, false);
    EXPECT_DOUBLE_EQ(evIn.runConfig.controlEffortSlewTau, 2.75);
    EXPECT_DOUBLE_EQ(evIn.runConfig.lexicographicElitismBand, 0.0125);
    EXPECT_DOUBLE_EQ(evIn.runConfig.nnWeightDecay, 0.0075);
}

TEST(RecordingFidelity, RecordedConfigIsIndependentOfTheLiveIni_T043) {
    // The property in one assertion: a run's numbers travel WITH the run.
    //
    // ⚠️ Scope, stated because it is easy to overclaim: this pins that the
    // recorded block is a standalone carrier. That the READERS prefer it is
    // enforced structurally rather than here — dmp_dump.cc:655-660 reads
    // `results.runConfig` with no ConfigManager fallback at all, and 041 T043
    // closed renderer.cc's last live-ini read (:4651, the HUD multiplier
    // ceiling). A reader cannot "fall back" to a path that no longer exists.
    EvalResults r;
    r.runConfig.fitStreakMultiplierMax = 9.0;
    r.runConfig.fitStreakRampSec = 7.5;

    // Whatever any ini says, these are the run's own numbers.
    EXPECT_DOUBLE_EQ(r.runConfig.fitStreakMultiplierMax, 9.0);
    EXPECT_DOUBLE_EQ(r.runConfig.fitStreakRampSec, 7.5);

    // A default-constructed block is ZERO, not a plausible-looking default.
    // That matters: a zeroed cone read as if it were real would score a whole
    // run against nonsense, so zero has to be obviously wrong rather than
    // quietly wrong.
    const RecordedRunConfig fresh;
    EXPECT_DOUBLE_EQ(fresh.fitConeAngleDeg, 0.0);
    EXPECT_DOUBLE_EQ(fresh.accelScaleG, 0.0);
}

}  // namespace
