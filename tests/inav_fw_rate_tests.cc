// 043 US2 — contract tests for the modelled INAV fixed-wing ACRO rate loop
// (include/autoc/control/inav_fw_rate.h). Maps to contracts/inav-fw-rate-loop.md
// tests 1-6 + the cascade-ratio test (T033a). Pure-core tests: no crrcsim FDM.
//
// ⛔ ACRO = rate control. NONE of these tests reference attitude — the core has
// no attitude input, which is itself the FR-019a guarantee (test T030).
//
// The closed-loop tests (T028/T029) drive a deliberately trivial first-order
// rate plant: the surface output produces a steady rate through plantGain, with
// a lag tau. plantGain = 1/kFF so the feed-forward term alone reaches the
// commanded rate (which is how kFF is tuned) — P/I then null the residual.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "autoc/control/inav_fw_rate.h"

using autoc::control::InavFwRateGains;
using autoc::control::InavFwRateState;
using autoc::control::inavFwRateStep;
using autoc::control::inavFwRateSigma;
using autoc::control::inavFwRateDamping;
using autoc::control::applyInavRcExpo;
using autoc::control::pitchGainsDefault;

namespace {
constexpr double kInnerDt = 0.005;   // 200 Hz FDM substep (baseline.md T003)

// Trivial first-order rate plant. Steady rate = out * plantGain, reached with
// time constant tau. `disturbanceDps` is a constant rate bias (a mis-trim).
struct ToyPlant {
    double gyro = 0.0;
    double plantGain;
    double tau;
    double disturbanceDps;
    double step(double out, double dt) {
        const double steady = out * plantGain + disturbanceDps;
        gyro += (steady - gyro) * (dt / tau);
        return gyro;
    }
};

// Run the closed loop for `seconds` and return the final achieved rate (deg/s).
double runClosedLoop(const InavFwRateGains& g, double command, ToyPlant plant,
                     double seconds, double* riseTimeSec = nullptr,
                     double riseTarget = 0.0) {
    InavFwRateState s;
    double t = 0.0;
    bool rose = false;
    const int steps = static_cast<int>(seconds / kInnerDt);
    for (int i = 0; i < steps; ++i) {
        const double out = inavFwRateStep(g, s, kInnerDt, command, plant.gyro);
        const double gyro = plant.step(out, kInnerDt);
        t += kInnerDt;
        if (riseTimeSec && !rose && riseTarget != 0.0 &&
            std::abs(gyro) >= 0.9 * std::abs(riseTarget)) {
            *riseTimeSec = t; rose = true;
        }
    }
    return plant.gyro;
}
}  // namespace

// T028 — steady state: a constant rate setpoint ⇒ achieved rate converges to it,
// with a rise time consistent with the gains (contract test 1).
TEST(InavFwRate, ConstantSetpointConverges) {
    InavFwRateGains g;                       // roll
    const double command = 88.0 / g.maxRate; // rateTarget = 88 deg/s
    ToyPlant plant{0.0, 1.0 / g.kFF, 0.10, 0.0};
    double rise = 0.0;
    const double achieved = runClosedLoop(g, command, plant, 3.0, &rise, 88.0);
    EXPECT_NEAR(achieved, 88.0, 88.0 * 0.05);      // within 5% of setpoint
    EXPECT_GT(rise, 0.0);
    EXPECT_LT(rise, 1.0);                           // sub-second rise at this lag
}

// T029 — SC-012: zero command on a mis-trimmed craft ⇒ body rate settles to ZERO
// and stays. The constant trim disturbance is rejected by P+I (contract test 2).
TEST(InavFwRate, ZeroCommandMisTrimSettlesToZero) {
    InavFwRateGains g;                       // roll
    ToyPlant plant{0.0, 1.0 / g.kFF, 0.10, 8.0};   // +8 deg/s trim bias
    const double achieved = runClosedLoop(g, 0.0, plant, 6.0);
    EXPECT_NEAR(achieved, 0.0, 1.0);               // settles to ~0 despite the bias
}

// T030 — ⛔ NO self-levelling (FR-019a, SC-012 converse), core level: the loop
// has no attitude input, so its output is a function of (command, gyroRate)
// ONLY. Zero command + zero rate ⇒ zero output, from any attitude — there is
// nothing for the output to correlate with bank sign. (The full +30°/−30°
// sign-correlation sweep is a SIM test, T043.)
TEST(InavFwRate, NoAttitudeTermNoSelfLevelling) {
    InavFwRateGains g;
    InavFwRateState s;
    // Zero command, zero rate → zero output (no restoring term exists).
    const double out = inavFwRateStep(g, s, kInnerDt, 0.0, 0.0);
    EXPECT_NEAR(out, 0.0, 1e-9);
    // Bank-independence by construction: two "different attitudes" with the same
    // command+gyro produce identical output — the core cannot see bank.
    InavFwRateState s1, s2;
    const double a = inavFwRateStep(g, s1, kInnerDt, 0.0, 5.0);
    const double b = inavFwRateStep(g, s2, kInnerDt, 0.0, 5.0);
    EXPECT_EQ(a, b);
}

// T031 — attenuation curve matches exp(−r²/2σ²) at r ∈ {0, σ, 2σ}, with
// σ = 61.15 °/s roll (360 °/s) and 40.77 °/s pitch (240 °/s, matched with
// xiao/inav-hb1.cfg pitch_rate = 24 and hb1_streamer.xml).
TEST(InavFwRate, AttenuationCurveMatchesGaussian) {
    InavFwRateGains roll;                         // maxRate 360 -> sigma 61.15
    InavFwRateGains pitch = pitchGainsDefault();  // maxRate 240 -> sigma 40.77
    EXPECT_DOUBLE_EQ(pitch.maxRate, 240.0);
    EXPECT_NEAR(inavFwRateSigma(roll), 61.15, 0.2);
    EXPECT_NEAR(inavFwRateSigma(pitch), 40.77, 0.2);

    for (const auto& g : {roll, pitch}) {
        const double sigma = inavFwRateSigma(g);
        EXPECT_NEAR(inavFwRateDamping(g, 0.0), 1.0, 1e-9);
        EXPECT_NEAR(inavFwRateDamping(g, sigma), std::exp(-0.5), 1e-6);
        EXPECT_NEAR(inavFwRateDamping(g, 2.0 * sigma), std::exp(-2.0), 1e-6);
    }
}

// T032 — FF dominance: 88 °/s roll setpoint at ZERO error yields ≈142 of the
// ±500 budget (FF alone: 88 × 1.613; contract test 5).
TEST(InavFwRate, FeedForwardDominatesAtZeroError) {
    InavFwRateGains g;                       // roll
    InavFwRateState s;
    const double command = 88.0 / g.maxRate;
    // gyroRate == rateTarget ⇒ rateError 0 ⇒ P=I=0, and constant gyro ⇒ D=0.
    inavFwRateStep(g, s, kInnerDt, command, 88.0);       // prime
    const double out = inavFwRateStep(g, s, kInnerDt, command, 88.0);
    EXPECT_NEAR(out, 88.0 * g.kFF, 1.0);                 // ≈ 141.9
    EXPECT_NEAR(out, 142.0, 2.0);
}

// T033 — I-term lock: a large setpoint step with large error freezes I
// accumulation while locked (contract test 6).
TEST(InavFwRate, ItermLockFreezesAccumulation) {
    InavFwRateGains g;                       // roll
    InavFwRateState s;
    // command 1.0 ⇒ rateTarget 360 (high); gyro 0 ⇒ error 360 (large) ⇒ locked.
    for (int i = 0; i < 50; ++i) {           // 250 ms, well within lockTimeMaxMs
        inavFwRateStep(g, s, kInnerDt, 1.0, 0.0);
        EXPECT_EQ(s.integrator, 0.0) << "I must not accumulate while locked";
    }
    // Release: low target (0.05 ⇒ 18 °/s < 0.2·360) + small error, held past the
    // lock window ⇒ I unlocks and accumulates.
    for (int i = 0; i < 200; ++i) inavFwRateStep(g, s, kInnerDt, 0.05, 10.0);
    EXPECT_NE(s.integrator, 0.0) << "I must accumulate once unlocked";
}

// ---------------------------------------------------------------------------
// T043 — all-attitude zero-command sweep (FR-019, SC-014 part 1). The model
// standing ALONE (no autoc): across the attitude sphere, zero command must
// (a) null any body rate at any attitude, and (b) ⛔ NOT self-level. Per
// contract #3 the discriminator is SIGN CORRELATION, not stability: an ANGLE
// loop drives bank toward 0 (restoring correlated with bank sign); ACRO's
// residual drift is uncorrelated. We CONTRAST the ACRO core against a simulated
// ANGLE outer loop (attitude→rate command into the same core) to prove the test
// can tell them apart — otherwise "bank held" would pass trivially.
// ---------------------------------------------------------------------------
namespace {
// Minimal rigid-body roll/pitch model. Surface → angular accel (+ damping);
// body rate → attitude via kinematics. ⭐ A bank produces NO roll-restoring
// moment — a fixed wing does not self-right, which is exactly what ACRO must
// preserve. Sign convention matches the crrcsim FDM: +aileron→+p, −elevator→+q.
struct AttitudePlant {
    double phiDeg, thetaDeg, p, q;               // attitude (deg), body rates (deg/s)
    double kRoll = 1200.0, kPitch = 1200.0;      // surface(±0.5) → accel (deg/s²)
    double dampP = 3.0, dampQ = 3.0;             // aero rate damping (1/s)
    void step(double aileron, double elevator, double dt) {
        p += (kRoll * aileron - dampP * p) * dt;
        q += (-kPitch * elevator - dampQ * q) * dt;
        phiDeg   += p * dt;
        thetaDeg += q * dt;
    }
};

// Run one attitude for `seconds`. If kLevelPerDeg>0, an ANGLE outer loop feeds a
// bank-proportional rate command into the core (the self-levelling we must NOT
// have). Returns final (phi, theta, p, q).
struct SweepResult { double phi, theta, p, q; };
SweepResult runAttitude(const InavFwRateGains& gr, const InavFwRateGains& gp,
                        AttitudePlant plant, double p0, double q0, double seconds,
                        double kLevelPerDeg) {
    plant.p = p0; plant.q = q0;
    InavFwRateState sr, sp;
    const int steps = static_cast<int>(seconds / kInnerDt);
    for (int i = 0; i < steps; ++i) {
        // ACRO: zero command. ANGLE ref: command = −kLevel·angle (restoring).
        const double rollCmd  = std::clamp(-kLevelPerDeg * plant.phiDeg, -1.0, 1.0);
        const double pitchCmd = std::clamp(-kLevelPerDeg * plant.thetaDeg, -1.0, 1.0);
        const double outR = inavFwRateStep(gr, sr, kInnerDt, rollCmd, plant.p);
        const double outP = inavFwRateStep(gp, sp, kInnerDt, pitchCmd, plant.q);
        plant.step(outR / gr.pidSumLimit * 0.5, -outP / gp.pidSumLimit * 0.5, kInnerDt);
    }
    return {plant.phiDeg, plant.thetaDeg, plant.p, plant.q};
}
}  // namespace

TEST(InavFwRate, AllAttitudeZeroCommandSweep) {
    const InavFwRateGains gr;                       // roll
    const InavFwRateGains gp = pitchGainsDefault(); // pitch
    const double banks[]  = {-60, -45, -30, -15, 15, 30, 45, 60};
    const double pitches[] = {-30, -15, 15, 30};

    double acroRestoreSum = 0.0, angleRestoreSum = 0.0;
    int n = 0;
    double signCorrNum = 0.0;  // Σ sign(phi0)·(phi0−phiFinal) — >0 means restoring
    for (double phi0 : banks) {
        for (double th0 : pitches) {
            AttitudePlant plant{phi0, th0, 0, 0};
            // (a) rate-nulling: start with a 20 °/s disturbance on both axes.
            const SweepResult acro = runAttitude(gr, gp, plant, 20.0, 20.0, 3.0, 0.0);
            EXPECT_LT(std::abs(acro.p), 2.0) << "ACRO must null roll rate at phi0=" << phi0;
            EXPECT_LT(std::abs(acro.q), 2.0) << "ACRO must null pitch rate at phi0=" << phi0;
            // (b) no self-levelling: bank is HELD (residual drift small), and the
            // residual is NOT sign-correlated with the initial bank.
            const double acroRestore = (std::abs(phi0) - std::abs(acro.phi)) / std::abs(phi0);
            acroRestoreSum += acroRestore;
            signCorrNum += (phi0 > 0 ? 1.0 : -1.0) * (phi0 - acro.phi);

            // ANGLE contrast (same plant + core, plus a self-levelling command):
            // it DOES restore — proving the sweep discriminates.
            const SweepResult ang = runAttitude(gr, gp, plant, 20.0, 20.0, 3.0, 0.05);
            angleRestoreSum += (std::abs(phi0) - std::abs(ang.phi)) / std::abs(phi0);
            ++n;
        }
    }
    const double acroRestore = acroRestoreSum / n;
    const double angleRestore = angleRestoreSum / n;
    // ⛔ ACRO barely changes bank (no attitude reference); ANGLE drives it to ~0.
    EXPECT_LT(acroRestore, 0.15) << "ACRO must NOT self-level (mean restore fraction)";
    EXPECT_GT(angleRestore, 0.80) << "ANGLE reference MUST restore — else the test is blind";
    EXPECT_GT(angleRestore, acroRestore + 0.6) << "the two modes must be clearly separable";
    // The ACRO residual is not a sign-correlated restoring trend (contract #3).
    EXPECT_LT(std::abs(signCorrNum) / n, 3.0) << "ACRO drift must be ~uncorrelated with bank sign";
}

// T033a — ⭐ the cascade RATIOS are right, not just the constants (FR-011). A
// model with correct gains but a wrong rate oscillates where the aircraft does
// not. Assert the as-run cadence/filter ratios against the contract + baseline.
TEST(InavFwRate, CascadeRatiosMatchContract) {
    // Inner PID cadence 200 Hz (5 ms, baseline.md T003) : outer control 20 Hz
    // (50 ms) : servo command frame 50 Hz (20 ms).
    const double innerDt = 0.005, outerDt = 0.050, servoFrame = 0.020;
    EXPECT_NEAR(outerDt / innerDt, 10.0, 1e-9);          // inner is 10× the outer
    EXPECT_NEAR(servoFrame / innerDt, 4.0, 1e-9);        // servo frame is 4 substeps

    // Gyro-filter corner (25 Hz) relative to the inner cadence (200 Hz): well
    // below Nyquist (100 Hz), so the PT1 is resolved, and its per-step gain is a
    // proper fraction — not degenerate.
    InavFwRateGains g;
    EXPECT_LT(g.gyroLpfHz, 0.5 / innerDt);               // 25 < 100 Hz Nyquist
    EXPECT_GT(g.gyroLpfHz, g.dtermLpfHz);                // P corner above D corner
    const double gg = autoc::control::pt1Gain(innerDt, g.gyroLpfHz);
    EXPECT_GT(gg, 0.0);
    EXPECT_LT(gg, 1.0);
    EXPECT_NEAR(gg, innerDt / (innerDt + 1.0 / (2.0 * M_PI * g.gyroLpfHz)), 1e-12);
}

// ============================================================================
// 045 F-10 — Upstream 25 Hz gyro PT1 (before P, I, D); setpoint NOT filtered.
// ============================================================================

TEST(InavFwRate, SetpointStepNotLowPassFilteredOnP_F10) {
    InavFwRateGains g;
    g.kI = 0.0;
    g.kD = 0.0;
    g.kFF = 0.0;
    g.gyroLpfHz = 25.0;

    InavFwRateState s;
    EXPECT_DOUBLE_EQ(inavFwRateStep(g, s, kInnerDt, 0.0, 0.0), 0.0);

    // Step command to 0.05 (rateTarget = +18 deg/s) while gyro stays 0:
    // P must respond immediately without PT1 attenuation.
    const double cmd = 0.05;
    const double rateTarget = cmd * g.maxRate;
    const double aP = inavFwRateDamping(g, rateTarget);
    const double expectedP = rateTarget * g.kP * aP;
    const double out = inavFwRateStep(g, s, kInnerDt, cmd, 0.0);
    EXPECT_NEAR(out, expectedP, 1e-9)
        << "Setpoint step must NOT be attenuated by gyro_main_lpf_hz";
}

TEST(InavFwRate, GyroStepFilteredUpstreamOfPID_F10) {
    const double gg = autoc::control::pt1Gain(kInnerDt, 25.0);
    ASSERT_GT(gg, 0.40);
    ASSERT_LT(gg, 0.50);
    const double stepGyro = 100.0;  // +100 deg/s step
    const double expectedFiltered = stepGyro * gg;

    // P-only: rateError = 0 - filteredGyro -> negative P opposing +gyro
    {
        InavFwRateGains g;
        g.kI = 0.0; g.kD = 0.0; g.kFF = 0.0; g.gyroLpfHz = 25.0;
        InavFwRateState s;
        inavFwRateStep(g, s, kInnerDt, 0.0, 0.0);
        const double out = inavFwRateStep(g, s, kInnerDt, 0.0, stepGyro);
        EXPECT_NEAR(s.gyroPt1, expectedFiltered, 1e-9);
        EXPECT_NEAR(out, -expectedFiltered * g.kP, 1e-9);
    }

    // I-only: accumulates rateError = 0 - filteredGyro
    {
        InavFwRateGains g;
        g.kP = 0.0; g.kD = 0.0; g.kFF = 0.0; g.gyroLpfHz = 25.0;
        g.engageThresholdPct = 100.0;  // keep I unlocked
        InavFwRateState s;
        inavFwRateStep(g, s, kInnerDt, 0.0, 0.0);
        inavFwRateStep(g, s, kInnerDt, 0.0, stepGyro);
        EXPECT_NEAR(s.integrator, -expectedFiltered * g.kI * kInnerDt, 1e-9);
    }

    // D-only (dterm PT2 bypassed via dtermLpfHz=0): sees filtered gyro delta,
    // attenuated by gg relative to raw gyro step.
    {
        InavFwRateGains g;
        g.kP = 0.0; g.kI = 0.0; g.kFF = 0.0;
        g.gyroLpfHz = 25.0; g.dtermLpfHz = 0.0;
        InavFwRateState s;
        inavFwRateStep(g, s, kInnerDt, 0.0, 0.0);
        const double out = inavFwRateStep(g, s, kInnerDt, 0.0, stepGyro);
        const double expectedD = (0.0 - expectedFiltered) * g.kD / kInnerDt;
        EXPECT_NEAR(out, expectedD, 1e-9);
        EXPECT_NEAR(out / (-stepGyro * g.kD / kInnerDt), gg, 1e-9);
    }

    // Low-frequency ramp group delay on upstream gyroPt1 == 1/(2*pi*25) ~ 6.37 ms
    {
        InavFwRateGains g;
        g.gyroLpfHz = 25.0;
        InavFwRateState s;
        double t = 0.0;
        for (int i = 0; i < 4000; ++i) {
            t = i * kInnerDt;
            inavFwRateStep(g, s, kInnerDt, 0.0, 1.0 * t);
        }
        const double lagMs = (t - s.gyroPt1) * 1000.0;
        EXPECT_NEAR(lagMs, 1000.0 / (2.0 * M_PI * 25.0), 0.2);
    }
}

// ============================================================================
// 045 F-09 — Elevon mixer saturation (smix ±100 weights, ±0.5 surface clamp).
// ============================================================================

TEST(InavFwRate, ElevonMixSaturationMatchesSmix100_F09) {
    double e = 0.0, a = 0.0;

    // Pure pitch and pure roll pass through unchanged
    autoc::control::mixElevonSurfaces(0.4, 0.0, e, a);
    EXPECT_DOUBLE_EQ(e, 0.4);
    EXPECT_DOUBLE_EQ(a, 0.0);

    autoc::control::mixElevonSurfaces(0.0, -0.4, e, a);
    EXPECT_DOUBLE_EQ(e, 0.0);
    EXPECT_DOUBLE_EQ(a, -0.4);

    // Combined within the |elev| + |ail| <= 0.5 diamond: no clipping
    autoc::control::mixElevonSurfaces(0.2, 0.25, e, a);
    EXPECT_NEAR(e, 0.2, 1e-12);
    EXPECT_NEAR(a, 0.25, 1e-12);

    // Partial saturation: left = clamp(0.7, -0.5, 0.5) = 0.5, right = 0.1
    // -> effective elev = 0.3, ail = 0.2 (sum = 0.5)
    autoc::control::mixElevonSurfaces(0.4, 0.3, e, a);
    EXPECT_NEAR(e, 0.3, 1e-12);
    EXPECT_NEAR(a, 0.2, 1e-12);

    // Full combined roll + pitch: each drops to half (0.25, 0.25)
    autoc::control::mixElevonSurfaces(0.5, 0.5, e, a);
    EXPECT_NEAR(e, 0.25, 1e-12);
    EXPECT_NEAR(a, 0.25, 1e-12);

    // All four sign quadrants preserve polarity and respect |e| + |a| <= 0.5
    for (double se : {-1.0, 1.0}) {
        for (double sa : {-1.0, 1.0}) {
            autoc::control::mixElevonSurfaces(se * 0.4, sa * 0.3, e, a);
            EXPECT_NEAR(e, se * 0.3, 1e-12);
            EXPECT_NEAR(a, sa * 0.2, 1e-12);
            EXPECT_LE(std::abs(e) + std::abs(a), 0.5 + 1e-12);
        }
    }
}

// ============================================================================
// 045 T117 — INAV native rc_expo (~/inav/src/main/fc/rc_curves.c:56-60,
// fc_core.c:397-399) — Mars Climate Orbiter sign + physical magnitude tests.
// ============================================================================

TEST(InavFwRate, RcExpoMatchesInavRcLookupAllDeflections_T117) {
    // Exact integer INAV rcLookup(stickDeflection, expo) from
    // ~/inav/src/main/fc/rc_curves.c:56-60.
    auto inavRcLookup = [](int32_t stickDeflection, uint8_t expo) -> int16_t {
        const float tmpf = static_cast<float>(stickDeflection) / 100.0f;
        return static_cast<int16_t>(std::lrintf(
            (2500.0f + static_cast<float>(expo) * (tmpf * tmpf - 25.0f)) * tmpf / 25.0f));
    };

    constexpr double kRoundingTol = 1.0 / 500.0;  // 0.002 (1 count on [-500..+500])
    for (uint8_t expo : {uint8_t{0}, uint8_t{50}, uint8_t{65}, uint8_t{70}}) {
        for (int32_t s = -500; s <= 500; ++s) {
            const double x = static_cast<double>(s) / 500.0;
            const double ours = applyInavRcExpo(x, static_cast<double>(expo));
            const double inav = static_cast<double>(inavRcLookup(s, expo)) / 500.0;
            EXPECT_NEAR(ours, inav, kRoundingTol)
                << "Mismatch vs INAV rcLookup at s=" << s << " expo=" << static_cast<int>(expo);
        }
    }
}

TEST(InavFwRate, RcExpoSymmetryEndpointsAndClamping_T117) {
    for (double expo : {0.0, 30.0, 50.0, 65.0, 70.0, 100.0}) {
        // Endpoint invariance: y(0) == 0, y(+1) == +1, y(-1) == -1
        EXPECT_DOUBLE_EQ(applyInavRcExpo(0.0, expo), 0.0);
        EXPECT_DOUBLE_EQ(applyInavRcExpo(1.0, expo), 1.0);
        EXPECT_DOUBLE_EQ(applyInavRcExpo(-1.0, expo), -1.0);

        // Input clamping to [-1, +1] (matches INAV constrain(rawData - 1500, -500, 500))
        EXPECT_DOUBLE_EQ(applyInavRcExpo(1.5, expo), 1.0);
        EXPECT_DOUBLE_EQ(applyInavRcExpo(-1.5, expo), -1.0);

        // Exact odd symmetry y(-x) == -y(x) and sign preservation
        double prev = 0.0;
        for (double x : {0.1, 0.25, 0.5, 0.75, 0.9, 1.0}) {
            const double yPos = applyInavRcExpo(x, expo);
            const double yNeg = applyInavRcExpo(-x, expo);
            EXPECT_DOUBLE_EQ(yNeg, -yPos) << "Odd symmetry violated at x=" << x << " expo=" << expo;
            EXPECT_GT(yPos, prev) << "Monotonicity violated at x=" << x << " expo=" << expo;
            EXPECT_LE(yPos, x + 1e-15);
            prev = yPos;
        }
    }

    // Zero expo is exact linear identity; out-of-range expo clamps to [0, 100]
    for (double x : {-0.73, -0.5, 0.0, 0.25, 0.5, 0.87}) {
        EXPECT_DOUBLE_EQ(applyInavRcExpo(x, 0.0), x);
        EXPECT_DOUBLE_EQ(applyInavRcExpo(x, -25.0), x);
        EXPECT_DOUBLE_EQ(applyInavRcExpo(x, 150.0), x * x * x);
    }
}

TEST(InavFwRate, RcExpo65PhysicalMagnitudeAndDampingInStep_T117) {
    // At rcExpo = 65 and |x| = 0.50:
    //   y = 0.50 * (0.35 + 0.65 * 0.25) = 0.25625
    //   pitch rateTarget = 0.25625 * 240 = 61.50 deg/s
    //   roll  rateTarget = 0.25625 * 360 = 92.25 deg/s
    const double y50 = applyInavRcExpo(0.50, 65.0);
    EXPECT_NEAR(y50, 0.25625, 1e-12);
    EXPECT_NEAR(applyInavRcExpo(-0.50, 65.0), -0.25625, 1e-12);

    InavFwRateGains rollLin;                           // rcExpo = 0.0, maxRate = 360
    InavFwRateGains rollExp = rollLin;
    rollExp.rcExpo = 65.0;

    InavFwRateGains pitchLin = pitchGainsDefault();    // rcExpo = 0.0, maxRate = 240
    InavFwRateGains pitchExp = pitchLin;
    pitchExp.rcExpo = 65.0;

    EXPECT_NEAR(y50 * pitchExp.maxRate, 61.5, 1e-9);
    EXPECT_NEAR(y50 * rollExp.maxRate, 92.25, 1e-9);

    // Gaussian P/D attenuation aP = aD at |x| = 0.50:
    //   expo = 0  -> aP ≈ 0.01314
    //   expo = 65 -> aP ≈ 0.32050 (~24.4x stronger damping)
    const double aP_lin_pitch = inavFwRateDamping(pitchLin, 0.50 * pitchLin.maxRate);
    const double aP_exp_pitch = inavFwRateDamping(pitchExp, y50 * pitchExp.maxRate);
    const double aP_lin_roll  = inavFwRateDamping(rollLin, 0.50 * rollLin.maxRate);
    const double aP_exp_roll  = inavFwRateDamping(rollExp, y50 * rollExp.maxRate);

    EXPECT_NEAR(aP_lin_pitch, 0.01314, 0.0005);
    EXPECT_NEAR(aP_exp_pitch, 0.32050, 0.001);
    EXPECT_NEAR(aP_lin_roll, aP_lin_pitch, 1e-12);
    EXPECT_NEAR(aP_exp_roll, aP_exp_pitch, 1e-12);
    const double expectedGainRatio = aP_exp_pitch / aP_lin_pitch;
    EXPECT_GT(expectedGainRatio, 24.0);
    EXPECT_LT(expectedGainRatio, 25.0);

    // Verify INSIDE inavFwRateStep: FF rateTarget reflects expo (both signs)
    for (double sign : {-1.0, 1.0}) {
        {
            InavFwRateGains g = pitchExp;
            g.kP = 0.0; g.kI = 0.0; g.kD = 0.0;
            InavFwRateState s;
            const double out = inavFwRateStep(g, s, kInnerDt, sign * 0.50, 0.0);
            EXPECT_NEAR(out, sign * 61.5 * g.kFF, 1e-9);
        }
        {
            InavFwRateGains g = rollExp;
            g.kP = 0.0; g.kI = 0.0; g.kD = 0.0;
            InavFwRateState s;
            const double out = inavFwRateStep(g, s, kInnerDt, sign * 0.50, 0.0);
            EXPECT_NEAR(out, sign * 92.25 * g.kFF, 1e-9);
        }
    }

    // Verify INSIDE inavFwRateStep: P-term damping rises ~24.4x at |cmd| = 0.50
    // with identical +10 deg/s rateError on both linear and rcExpo=65 loops.
    {
        InavFwRateGains gLin = pitchLin;
        gLin.kI = 0.0; gLin.kD = 0.0; gLin.kFF = 0.0; gLin.gyroLpfHz = 0.0;
        InavFwRateGains gExp = pitchExp;
        gExp.kI = 0.0; gExp.kD = 0.0; gExp.kFF = 0.0; gExp.gyroLpfHz = 0.0;

        InavFwRateState sLin, sExp;
        const double errDps = 10.0;
        const double outLin = inavFwRateStep(gLin, sLin, kInnerDt, 0.50, 0.50 * gLin.maxRate - errDps);
        const double outExp = inavFwRateStep(gExp, sExp, kInnerDt, 0.50, y50 * gExp.maxRate - errDps);

        EXPECT_NEAR(outLin, errDps * gLin.kP * aP_lin_pitch, 1e-9);
        EXPECT_NEAR(outExp, errDps * gExp.kP * aP_exp_pitch, 1e-9);
        EXPECT_NEAR(outExp / outLin, expectedGainRatio, 1e-9);
        EXPECT_GT(outExp, 0.0);  // +rateError drives +output
    }

    // Verify INSIDE inavFwRateStep: D-term damping also rises ~24.4x at |cmd| = 0.50
    // and opposes a positive gyro rate step (negative output).
    {
        InavFwRateGains gLin = rollLin;
        gLin.kP = 0.0; gLin.kI = 0.0; gLin.kFF = 0.0; gLin.gyroLpfHz = 0.0; gLin.dtermLpfHz = 0.0;
        InavFwRateGains gExp = rollExp;
        gExp.kP = 0.0; gExp.kI = 0.0; gExp.kFF = 0.0; gExp.gyroLpfHz = 0.0; gExp.dtermLpfHz = 0.0;

        InavFwRateState sLin, sExp;
        inavFwRateStep(gLin, sLin, kInnerDt, 0.50, 0.0);  // prime at 0 deg/s
        inavFwRateStep(gExp, sExp, kInnerDt, 0.50, 0.0);  // prime at 0 deg/s
        const double outLin = inavFwRateStep(gLin, sLin, kInnerDt, 0.50, 10.0);
        const double outExp = inavFwRateStep(gExp, sExp, kInnerDt, 0.50, 10.0);

        EXPECT_LT(outLin, 0.0);
        EXPECT_LT(outExp, 0.0);
        EXPECT_NEAR(outExp / outLin, expectedGainRatio, 1e-9);
    }
}
