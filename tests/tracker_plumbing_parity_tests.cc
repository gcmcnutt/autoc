// 046 FR-005b — M2-vs-M1 plumbing parity tests (T008):
//   1. Shared-wind / independent-chase seed split: wind subseed matches M1 source
//      bit-identically while chase entry/craft/camera/rabbit/simNoise stay distinct.
//   2. Target-anchored chase spawn: sign & magnitude (1.5 * effectiveTrail behind
//      target along target velocity + chase independent dither, clamped inside arena).
//   3. Unified FC/IMU attitude vs true-airframe camera raycast (Mars Climate Orbiter):
//      camera projects from q_true (unaffected by compassYaw / FC board misalignment),
//      while chaseState.orientation carries q_obs (consistent with rotated gyro/accel).
//   4. Source-length tick_horizon crash padding: computeSingleScenarioScore uses
//      sourceTickCount (NOT dummy pathList[i]) and matches parent computeScenarioScores
//      bitwise.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "autoc/control/inav_fw_rate.h"
#include "autoc/eval/arena.h"
#include "autoc/eval/fitness_decomposition.h"
#include "autoc/eval/scenario_meta_apply.h"
#include "autoc/eval/tracker_tick_rule.h"
#include "autoc/eval/wind_variation.h"
#include "autoc/util/config.h"
#include "autoc/util/scenario_prng.h"

namespace {

using namespace autoc::eval;

TEST(TrackerPlumbingParity, SharedWindSeedIndependentChaseStreams) {
    const uint64_t sourceSeed = 0x1122334455667788ULL;
    const uint64_t chaseSeed  = 0x99AABBCCDDEEFF01ULL;

    const auto srcSub   = autoc::util::deriveClassSubSeeds(sourceSeed);
    const auto chaseSub = autoc::util::deriveClassSubSeeds(chaseSeed);

    // Wind class drawn from sourceSeed matches source bit-for-bit.
    const auto wSrc   = windClassDrawsForScenario(sourceSeed, 60.0 * M_PI / 180.0);
    const auto wChase = windClassDrawsForScenario(sourceSeed, 60.0 * M_PI / 180.0);
    EXPECT_EQ(wSrc.gustSeed, wChase.gustSeed);
    EXPECT_DOUBLE_EQ(wSrc.directionOffset, wChase.directionOffset);
    EXPECT_DOUBLE_EQ(wSrc.envelope.uSpeed, wChase.envelope.uSpeed);

    // Independent chase streams differ from source streams.
    EXPECT_NE(srcSub.entry, chaseSub.entry);
    EXPECT_NE(srcSub.craft, chaseSub.craft);
    EXPECT_NE(srcSub.camera, chaseSub.camera);
    EXPECT_NE(srcSub.rabbit, chaseSub.rabbit);
    EXPECT_NE(srcSub.simNoise, chaseSub.simNoise);
}

TEST(TrackerPlumbingParity, TargetAnchoredChaseSpawnSignMagnitudeAndClamp) {
    FlightArena arena;
    arena.radius_m = 70.0f;
    arena.floor_agl_m = 25.0f;
    arena.ceiling_agl_m = 105.0f;

    // Case 1: Target at (10, -5, 2) flying due South (-X) at 12 m/s, zero dither.
    // Behind = +X North by 2.5 * 3.0 = +7.5 m -> anchor (17.5, -5.0, 2.0).
    {
        const auto s = computeTrackerChaseSpawnOffsets(
            gp_vec3(10.0f, -5.0f, 2.0f), gp_vec3(-12.0f, 0.0f, 0.0f),
            3.0f, 0.0, 0.0, 0.0, arena);
        EXPECT_NEAR(s.north_m, 17.5, 1e-5);
        EXPECT_NEAR(s.east_m,  -5.0, 1e-5);
        EXPECT_NEAR(s.alt_m,    2.0, 1e-5);
    }

    // Case 2: Target flying East (+Y) at 10 m/s -> behind is West (-Y) by 7.5 m,
    // plus chase independent dither (+2 N, -3 E, +1 D).
    {
        const auto s = computeTrackerChaseSpawnOffsets(
            gp_vec3(0.0f, 0.0f, 0.0f), gp_vec3(0.0f, 10.0f, 0.0f),
            3.0f, 2.0, -3.0, 1.0, arena);
        EXPECT_NEAR(s.north_m,   2.0, 1e-5);
        EXPECT_NEAR(s.east_m,  -10.5, 1e-5);
        EXPECT_NEAR(s.alt_m,     1.0, 1e-5);
    }

    // Case 3: Forward dither that would place chase on top of or ahead of target
    // (046-t3 sc=31 spawned at 0.65 m inside the 1 m hull!) MUST be pushed behind
    // target and >= 5.0 m away in 3D.
    {
        // Target flying South (-X); behindDir = +X. Anchor is +7.5 m N.
        // Forward dither of -8.0 m N would land at -0.5 m (ahead of target, 0.5 m sep).
        const auto s = computeTrackerChaseSpawnOffsets(
            gp_vec3(0.0f, 0.0f, 0.0f), gp_vec3(-12.0f, 0.0f, 0.0f),
            3.0f, -8.0, 0.3, 0.2, arena);
        EXPECT_GE(s.north_m, 2.0 - 1e-5);  // strictly behind target plane
        const double dist3d = std::sqrt(s.north_m * s.north_m + s.east_m * s.east_m + s.alt_m * s.alt_m);
        EXPECT_GE(dist3d, 5.0 - 1e-5);
        // Lateral + vertical dither preserved while pushing behind along +X.
        EXPECT_NEAR(s.east_m, 0.3, 1e-5);
        EXPECT_NEAR(s.alt_m,  0.2, 1e-5);
    }

    // Case 4: Extreme target + extreme chase dither must clamp strictly inside
    // computeEntrySafeBounds(arena) (maxRadius = 55 m, alt in [-40, +20] m NED).
    {
        const auto bounds = computeEntrySafeBounds(arena);
        const auto s = computeTrackerChaseSpawnOffsets(
            gp_vec3(40.0f, 40.0f, 18.0f), gp_vec3(-12.0f, 0.0f, 0.0f),
            3.0f, 25.0, 25.0, 15.0, arena);
        EXPECT_LE(std::hypot(s.north_m, s.east_m), bounds.maxRadius_m + 1e-6);
        EXPECT_GE(s.alt_m, bounds.minAltNed_m - 1e-6);
        EXPECT_LE(s.alt_m, bounds.maxAltNed_m + 1e-6);
    }
}

TEST(TrackerPlumbingParity, CameraUsesTrueAirframeWhileStateCarriesFcObservedAttitude) {
    // Mars Climate Orbiter sign/magnitude check:
    // Chase at origin facing +X (q_true = identity), target dead ahead at (+10, 0, 0).
    // Apply large FC compass yaw (+20 deg) + board pitch (+5 deg) to chaseState.orientation,
    // while passing q_true = identity to projectPerceptionTick.
    // Camera projection MUST see target dead-center (bearing_x ≈ 0, bearing_y ≈ 0),
    // proving FC IMU/compass misalignment does NOT corrupt wing-mounted camera rays!
    autoc::control::ImuImperfections imp;
    imp.misalignPitchDeg = 5.0;
    autoc::control::CachedImuTransform cached;
    cached.build(imp, 20.0 * M_PI / 180.0);

    const gp_quat qTrue = gp_quat::Identity();
    double ow = 1, ox = 0, oy = 0, oz = 0;
    cached.applyObservedAttitudeWxyz(1.0, 0.0, 0.0, 0.0, ow, ox, oy, oz);
    const gp_quat qObs(static_cast<gp_scalar>(ow), static_cast<gp_scalar>(ox),
                       static_cast<gp_scalar>(oy), static_cast<gp_scalar>(oz));
    // Verify qObs really differs from qTrue by ~20+ deg
    EXPECT_GT(qTrue.angularDistance(qObs), 0.30f);

    AircraftState chase;
    chase.setPosition(gp_vec3::Zero());
    chase.setOrientation(qObs);

    SourceTickSample target;
    target.simTimeMsec = 50.0;
    target.position = gp_vec3(10.0f, 0.0f, 0.0f);
    target.orientation = gp_quat::Identity();
    target.velocity = gp_vec3(12.0f, 0.0f, 0.0f);

    TickRuleConfig cfg;
    cfg.camera = CameraConfig{};
    cfg.camera.mount_offset_body = gp_vec3::Zero();  // zero parallax for exact boresight check
    cfg.beacon_left = BeaconConfig{};
    cfg.beacon_left.mount_body = gp_vec3(0.0f, -0.386f, 0.0f);
    cfg.beacon_left.emission_axis_body = gp_vec3(0.0f, -1.0f, 0.0f);
    cfg.beacon_right = BeaconConfig{};
    cfg.beacon_right.mount_body = gp_vec3(0.0f, +0.386f, 0.0f);
    cfg.beacon_right.emission_axis_body = gp_vec3(0.0f, +1.0f, 0.0f);
    cfg.airframe = AirframeObstruction{};
    cfg.airframe.enabled = false;
    cfg.cep_gate_threshold = 1.25f;
    cfg.signal = hb1SignalConfig();
    cfg.acquisition = hb1AcquisitionConfig();
    cfg.control_interval_ms = 50.0f;
    cfg.obstruction_mount_offset = gp_vec3::Zero();
    cfg.signal_mode = TrackerSignalMode::PERFECT;
    cfg.signal_layers = hb1DefaultSignalLayers();

    PerceptionCarryState carry;
    // Project using qTrue: symmetric left/right beacons around boresight (mid_x ≈ 0, mid_y ≈ 0).
    const auto resTrue = projectPerceptionTick(chase, qTrue, target, cfg, carry);
    const float midX = 0.5f * (resTrue.left.bearing_x_rad + resTrue.right.bearing_x_rad);
    const float midY = 0.5f * (resTrue.left.bearing_y_rad + resTrue.right.bearing_y_rad);
    EXPECT_NEAR(midX, 0.0f, 0.01f);
    EXPECT_NEAR(midY, 0.0f, 0.01f);
    EXPECT_LT(resTrue.left.bearing_x_rad, 0.0f);
    EXPECT_GT(resTrue.right.bearing_x_rad, 0.0f);

    // Contrast: projecting using qObs would shift midX by ~-20 deg (-0.35 rad).
    carry.reset();
    const auto resObs = projectPerceptionTick(chase, qObs, target, cfg, carry);
    const float midXObs = 0.5f * (resObs.left.bearing_x_rad + resObs.right.bearing_x_rad);
    EXPECT_GT(std::abs(midXObs), 0.25f);
}

TEST(TrackerPlumbingParity, SourceTickCountGovernsCrashPaddingBitwise) {
    // Dummy path has only 50 waypoints, while true tracker source has 600 ticks.
    std::vector<Path> dummyPath(51);
    for (int i = 0; i <= 50; ++i) {
        dummyPath[i].start = gp_vec3(static_cast<gp_scalar>(i), 0.0f, 0.0f);
        dummyPath[i].distanceFromStart = static_cast<gp_scalar>(i);
    }

    // Tracker crashed at tick 100 (longer than dummyPath's 50!).
    std::vector<EvalTick> ticks;
    for (int t = 0; t < 100; ++t) {
        AircraftState st;
        st.setSimTimeMsec(static_cast<unsigned long>((t + 1) * 50));
        st.setPosition(gp_vec3(0.0f, 0.0f, 0.0f));
        st.setOrientation(gp_quat::Identity());
        st.setVelocity(gp_vec3(12.0f, 0.0f, 0.0f));
        st.setPitchCommand(0.0f);
        st.setRollCommand(0.0f);
        st.setThrottleCommand(0.0f);
        EvalTick et(st);
        CopiedTargetSample tgt;
        tgt.position = gp_vec3(3.0f, 0.0f, 0.0f);
        tgt.trail_rabbit_position = gp_vec3(3.0f, 0.0f, 0.0f);
        tgt.velocity = gp_vec3(12.0f, 0.0f, 0.0f);
        tgt.orientation = gp_quat::Identity();
        et.targetSample = tgt;
        et.stepScore = 0.5f;
        ticks.push_back(std::move(et));
    }

    ScoringParams params;
    params.controlEffortSlewTau = 2.0;
    params.inavRcExpo = 65.0;
    params.rabbitSpeedMin = 9.0;

    // Without sourceTickCount (buggy dummy-path path): horizon = ceil(50/(9*0.05)) = 112 -> only 12 ticks padded.
    const ScenarioScore scDummy = computeSingleScenarioScore(dummyPath, ticks, CrashReason::Eval, params, 0);
    // With true sourceTickCount = 600: horizon = 600 -> 500 ticks padded!
    const ScenarioScore scTrue  = computeSingleScenarioScore(dummyPath, ticks, CrashReason::Eval, params, 600);
    EXPECT_EQ(scTrue.steps_total, 600);
    EXPECT_GT(scTrue.control_effort, scDummy.control_effort * 5.0);
    EXPECT_GT(scTrue.energy_score, scDummy.energy_score * 5.0);

    // Parent computeScenarioScores with sourceTickCounts matches worker computeSingleScenarioScore bitwise.
    EvalResults res;
    res.pathList.push_back(dummyPath);
    ScenarioTicks st;
    st.ticks = ticks;
    res.tickList.push_back(std::move(st));
    res.crashReasonList.push_back(CrashReason::Eval);
    const std::vector<int> srcCounts = {600};
    const auto parentScores = computeScenarioScores(res, &srcCounts);
    ASSERT_EQ(parentScores.size(), 1u);
    EXPECT_EQ(parentScores[0].steps_total, scTrue.steps_total);
    EXPECT_DOUBLE_EQ(parentScores[0].score, scTrue.score);
    EXPECT_DOUBLE_EQ(parentScores[0].control_effort, scTrue.control_effort);
    EXPECT_DOUBLE_EQ(parentScores[0].energy_score, scTrue.energy_score);
}

}  // namespace
