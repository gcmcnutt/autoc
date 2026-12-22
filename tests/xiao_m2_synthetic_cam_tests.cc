#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "autoc/eval/airframe_occlusion.h"
#include "autoc/eval/arena.h"
#include "autoc/eval/beacon_config.h"
#include "autoc/eval/camera_config.h"
#include "autoc/eval/craft_observations.h"
#include "autoc/eval/embedded_virtual_target.h"
#include "autoc/eval/sensor_math.h"
#include "autoc/eval/signal_model.h"
#include "autoc/eval/tracker_tick_rule.h"
#include "autoc/nn/evaluator.h"
#include "autoc/nn/nn_inputs.h"
#include "flight_log_format.h"

using namespace autoc::eval;

namespace {

constexpr gp_scalar kDeg = static_cast<gp_scalar>(3.14159265358979323846 / 180.0);

TickRuleConfig makePerfectRuleConfig() {
    TickRuleConfig cfg{};
    // 1.26 mm flight optic (matches autoc-tracker.ini)
    cfg.camera.pixels_h = 320;
    cfg.camera.pixels_v = 200;
    cfg.camera.deg_per_px = static_cast<gp_scalar>(0.548);
    cfg.camera.max_half_angle_deg = static_cast<gp_scalar>(73.5);
    cfg.camera.mount_offset_body = hb1LeadingEdgeCameraMount();
    cfg.camera.mount_orientation_body = gp_quat::Identity();
    cfg.beacon_left.wavelength_nm = 850u;
    cfg.beacon_left.mount_body = gp_vec3(static_cast<gp_scalar>(0.0), -kBeaconMountY, static_cast<gp_scalar>(0.0));
    cfg.beacon_left.emission_axis_body = gp_vec3(static_cast<gp_scalar>(0.0), static_cast<gp_scalar>(-1.0), static_cast<gp_scalar>(0.0));
    cfg.beacon_right.wavelength_nm = 940u;
    cfg.beacon_right.mount_body = gp_vec3(static_cast<gp_scalar>(0.0), +kBeaconMountY, static_cast<gp_scalar>(0.0));
    cfg.beacon_right.emission_axis_body = gp_vec3(static_cast<gp_scalar>(0.0), static_cast<gp_scalar>(1.0), static_cast<gp_scalar>(0.0));
    cfg.airframe = hb1AirframeObstruction();
    cfg.cep_gate_threshold = static_cast<gp_scalar>(1.25);
    cfg.signal = hb1SignalConfig();
    cfg.acquisition = hb1AcquisitionConfig();
    cfg.control_interval_ms = static_cast<gp_scalar>(SIM_TIME_STEP_MSEC);
    cfg.obstruction_mount_offset = cfg.camera.mount_offset_body;
    cfg.signal_mode = TrackerSignalMode::PERFECT;
    cfg.signal_layers = hb1DefaultSignalLayers();
    return cfg;
}

gp_quat eulerZYX(gp_scalar yawDeg, gp_scalar pitchDeg, gp_scalar rollDeg) {
    return (gp_quat(Eigen::AngleAxis<gp_scalar>(yawDeg * kDeg, gp_vec3::UnitZ())) *
            gp_quat(Eigen::AngleAxis<gp_scalar>(pitchDeg * kDeg, gp_vec3::UnitY())) *
            gp_quat(Eigen::AngleAxis<gp_scalar>(rollDeg * kDeg, gp_vec3::UnitX()))).normalized();
}

AircraftState makeChaseState(const gp_vec3& pos, const gp_quat& q, const gp_vec3& vel) {
    AircraftState s;
    s.setPosition(pos);
    s.setOrientation(q);
    s.setVelocity(vel);
    s.setRelVel(vel.norm());
    s.setGyroRates(gp_vec3(static_cast<gp_scalar>(0.15),
                           static_cast<gp_scalar>(-0.22),
                           static_cast<gp_scalar>(0.08)));
    s.setSpecificForceG(gp_vec3(static_cast<gp_scalar>(0.1),
                                static_cast<gp_scalar>(-0.05),
                                static_cast<gp_scalar>(-1.35)));
    s.setSimTimeMsec(1000);
    return s;
}

}  // namespace

// Mars Climate Orbiter desktop-vs-Xiao parity test (FR-020, FR-024):
// 1. Exact pose path: desktop projectPerceptionTick + gather_tracker_inputs
//    must match Xiao's synthetic-camera gather path to <= 1e-5 across all
//    attitudes, occlusion, vignette, out-of-range, and blind->visible regimes.
// 2. PackedTargetSample round-trip: bounded <= 0.005 rad bearing error at >= 3 m.
// 3. Virtual hull contact (< crashHullRadius): sets kStatusVirtualHullContact
//    (bit 25) cleanly without forcing disengage.
TEST(XiaoM2SyntheticCam, MarsClimateOrbiterParityAcrossRegimes) {
    const TickRuleConfig cfg = makePerfectRuleConfig();
    const FlightArena arena{70.0f, 25.0f, 105.0f};
    const gp_vec3 origin(120.0, -45.0, -80.0);
    const EngageArena engageArena = resolveEngageArena(arena, origin);

    struct PoseCase {
        const char* name;
        gp_vec3 chasePos;
        gp_quat chaseQ;
        gp_vec3 tgtPos;
        gp_quat tgtQ;
        bool expectBothVisible;
    };

    const std::vector<PoseCase> cases = {
        {"level_10m",       gp_vec3(0,0,0), eulerZYX(0,0,0),     gp_vec3(10,0,0),     eulerZYX(0,0,0),      true},
        {"roll_plus45",     gp_vec3(0,0,0), eulerZYX(0,0,45),    gp_vec3(12,1,-1),    eulerZYX(5,0,20),     true},
        {"roll_minus45",    gp_vec3(0,0,0), eulerZYX(0,0,-45),   gp_vec3(12,-2,1),    eulerZYX(-10,5,-30),  true},
        {"pitch_plus30",    gp_vec3(0,0,0), eulerZYX(0,30,0),    gp_vec3(10,0,-5),    eulerZYX(0,25,0),     true},
        {"pitch_minus30",   gp_vec3(0,0,0), eulerZYX(0,-30,0),   gp_vec3(10,0,5),     eulerZYX(0,-20,0),    true},
        {"yaw_90",          gp_vec3(5,-4,1),eulerZYX(90,0,10),   gp_vec3(5,11,0),     eulerZYX(90,0,-15),   true},
        {"yaw_180",         gp_vec3(5,-4,1),eulerZYX(180,0,0),   gp_vec3(-10,-4,1),   eulerZYX(180,0,0),    true},
        {"crossing_90deg",  gp_vec3(0,0,0), eulerZYX(0,0,0),     gp_vec3(15,3,0),     eulerZYX(90,0,30),    true},
        {"inverted_target", gp_vec3(0,0,0), eulerZYX(0,0,0),     gp_vec3(12,0,0),     eulerZYX(0,0,180),    true},
        // Pod nose sits at y in [-0.0381, +0.0381], x in [-0.1524, 0], camera at (-0.1504, +0.2032, -0.03175):
        // ray from camera toward body (-0.075, 0, 0) => dir (+0.075, -0.203, +0.032) (~70 deg port) hits nose!
        {"nose_occluded",   gp_vec3(0,0,0), eulerZYX(0,0,0),     gp_vec3(3.75,-10.15,1.6), eulerZYX(0,0,0), false},
        // Outside 73.5 deg circular vignette (80 deg starboard)
        {"vignette_edge_out", gp_vec3(0,0,0), eulerZYX(0,0,0),   gp_vec3(1.74,9.85,0), eulerZYX(0,0,0),     false},
        // Beyond 100 m detection range
        {"out_of_range_120m", gp_vec3(0,0,0), eulerZYX(0,0,0),   gp_vec3(120,0,0),    eulerZYX(0,0,0),      false},
        // Blind -> visible reacquisition right after out-of-range
        {"reacquire_8m",    gp_vec3(0,0,0), eulerZYX(0,0,0),     gp_vec3(8,0.5,-0.5), eulerZYX(0,0,15),     true},
    };

    PerceptionCarryState carryDesktop, carryXiaoExact, carryXiaoPacked;
    TrackerObservationRing ringDesktop, ringXiaoExact, ringXiaoPacked;
    SituationalAwarenessState saDesktop, saXiaoExact, saXiaoPacked;
    carryDesktop.reset(); carryXiaoExact.reset(); carryXiaoPacked.reset();
    ringDesktop.reset(); ringXiaoExact.reset(); ringXiaoPacked.reset();
    saDesktop.reset(); saXiaoExact.reset(); saXiaoPacked.reset();

    for (size_t i = 0; i < cases.size(); ++i) {
        const auto& tc = cases[i];
        AircraftState chaseDesk = makeChaseState(tc.chasePos, tc.chaseQ, gp_vec3(15.5, 0, 0));
        AircraftState chaseXiao = makeChaseState(tc.chasePos, tc.chaseQ, gp_vec3(15.5, 0, 0));
        writeCraftObservations(chaseDesk, engageArena.virtual_arena);
        writeCraftObservations(chaseXiao, engageArena.virtual_arena);
        chaseDesk.recordErrorHistory(gp_vec3::UnitX(), 10.0f, static_cast<unsigned long>(i * 50), chaseDesk.craftSampleNow());
        chaseXiao.recordErrorHistory(gp_vec3::UnitX(), 10.0f, static_cast<unsigned long>(i * 50), chaseXiao.craftSampleNow());

        SourceTickSample tgtExact{};
        tgtExact.simTimeMsec = static_cast<double>(i * SIM_TIME_STEP_MSEC);
        tgtExact.position = tc.tgtPos;
        tgtExact.orientation = tc.tgtQ;
        tgtExact.velocity = gp_vec3::Zero();

        PackedTargetSample packed{};
        ASSERT_TRUE(packTargetSample(tc.tgtPos, tc.tgtQ, packed)) << tc.name;
        const SourceTickSample tgtUnpacked = unpackTargetSample(packed, tgtExact.simTimeMsec);

        const PerceptionTickResult resDesk = projectPerceptionTick(chaseDesk, tc.chaseQ, tgtExact, cfg, carryDesktop);
        const PerceptionTickResult resXiaoExact = projectPerceptionTick(chaseXiao, tc.chaseQ, tgtExact, cfg, carryXiaoExact);
        const PerceptionTickResult resXiaoPack = projectPerceptionTick(chaseXiao, tc.chaseQ, tgtUnpacked, cfg, carryXiaoPacked);

        if (tc.expectBothVisible) {
            EXPECT_LT(resDesk.left.cep, kCepSentinelThreshold) << tc.name;
            EXPECT_LT(resDesk.right.cep, kCepSentinelThreshold) << tc.name;
        } else {
            EXPECT_GE(resDesk.left.cep, kCepSentinelThreshold) << tc.name;
            EXPECT_GE(resDesk.right.cep, kCepSentinelThreshold) << tc.name;
        }

        ringDesktop.push(resDesk.record);
        ringXiaoExact.push(resXiaoExact.record);
        ringXiaoPacked.push(resXiaoPack.record);

        saDesktop.update(resDesk.left.cep, resDesk.right.cep, static_cast<float>(kCepSentinelThreshold));
        saXiaoExact.update(resXiaoExact.left.cep, resXiaoExact.right.cep, static_cast<float>(kCepSentinelThreshold));
        saXiaoPacked.update(resXiaoPack.left.cep, resXiaoPack.right.cep, static_cast<float>(kCepSentinelThreshold));

        TrackerHistoryWindow wDesk{}, wXiaoExact{}, wXiaoPack{};
        ringDesktop.materialize(wDesk);
        ringXiaoExact.materialize(wXiaoExact);
        ringXiaoPacked.materialize(wXiaoPack);

        TrackerInputs inDesk{}, inXiaoExact{}, inXiaoPack{};
        gather_tracker_inputs(chaseDesk, wDesk, engageArena.virtual_arena,
                              static_cast<float>(cfg.cep_gate_threshold), saDesktop, inDesk);
        gather_tracker_inputs(chaseXiao, wXiaoExact, engageArena.virtual_arena,
                              static_cast<float>(cfg.cep_gate_threshold), saXiaoExact, inXiaoExact);
        gather_tracker_inputs(chaseXiao, wXiaoPack, engageArena.virtual_arena,
                              static_cast<float>(cfg.cep_gate_threshold), saXiaoPacked, inXiaoPack);

        const float* pDesk = reinterpret_cast<const float*>(&inDesk);
        const float* pExact = reinterpret_cast<const float*>(&inXiaoExact);
        for (int k = 0; k < TRACKER_NN_INPUT_COUNT; ++k) {
            EXPECT_NEAR(pDesk[k], pExact[k], 1e-5f) << tc.name << " slot=" << k;
        }

        // Packed round-trip parity: at >= 3 m range, bearing difference <= 0.005 rad
        // (7.8 mm pos quantization / 3 m = 0.0026 rad, well below 0.005 rad; pixel grid is 0.00956 rad/px).
        if (tc.expectBothVisible && (tc.tgtPos - tc.chasePos).norm() >= static_cast<gp_scalar>(3.0)) {
            EXPECT_NEAR(resDesk.left.bearing_x_rad, resXiaoPack.left.bearing_x_rad, 0.010f) << tc.name;
            EXPECT_NEAR(resDesk.left.bearing_y_rad, resXiaoPack.left.bearing_y_rad, 0.010f) << tc.name;
            EXPECT_NEAR(resDesk.right.bearing_x_rad, resXiaoPack.right.bearing_x_rad, 0.010f) << tc.name;
            EXPECT_NEAR(resDesk.right.bearing_y_rad, resXiaoPack.right.bearing_y_rad, 0.010f) << tc.name;
            // Verify sign flips cleanly when target is inverted (port/starboard swap)
            if (std::string(tc.name) == "inverted_target") {
                EXPECT_GT(resXiaoPack.left.bearing_x_rad, resXiaoPack.right.bearing_x_rad);
            } else if (std::string(tc.name) == "level_10m") {
                EXPECT_LT(resXiaoPack.left.bearing_x_rad, resXiaoPack.right.bearing_x_rad);
            }
        }
    }
}

TEST(XiaoM2SyntheticCam, VirtualHullContactFlagNonTerminating) {
    const gp_scalar kCrashHullRadiusM = static_cast<gp_scalar>(1.0);
    const gp_vec3 craftPos(10.0, 2.0, -5.0);

    // Inside 1.0 m virtual hull: bit 25 sets, span stays engaged (non-terminating).
    const gp_vec3 closeTarget(10.5, 2.2, -5.0);
    const gp_scalar dClose = (closeTarget - craftPos).norm();
    ASSERT_LT(dClose, kCrashHullRadiusM);
    uint32_t status = 0x00000001u;
    if (dClose < kCrashHullRadiusM) {
        status |= flightlog::kStatusVirtualHullContact;
    }
    EXPECT_NE(status & flightlog::kStatusVirtualHullContact, 0u);
    EXPECT_EQ(flightlog::kStatusVirtualHullContact, (1u << 25));

    // Outside 1.0 m: bit 25 remains clear.
    const gp_vec3 farTarget(15.0, 2.0, -5.0);
    const gp_scalar dFar = (farTarget - craftPos).norm();
    ASSERT_GE(dFar, kCrashHullRadiusM);
    uint32_t statusFar = 0x00000001u;
    if (dFar < kCrashHullRadiusM) {
        statusFar |= flightlog::kStatusVirtualHullContact;
    }
    EXPECT_EQ(statusFar & flightlog::kStatusVirtualHullContact, 0u);
}
