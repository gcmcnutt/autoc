#pragma once
// 043 US2 — the modelled INAV fixed-wing ACRO rate loop, as a PURE,
// dependency-free per-axis core so it is unit-testable (tests/inav_fw_rate_tests.cc)
// independently of crrcsim's FDM. The crrcsim adapter
// (crrcsim/src/mod_cntrl/cntrl_inavfwrate/) wires fdm->getPQR() and the stick
// command into step() and maps the ±pidSumLimit output onto the surface.
//
// ⛔ THIS IS ACRO — RATE control. There is NO attitude term anywhere. An
// implementation that reads attitude has built ANGLE (spec FR-019a). See
// contracts/inav-fw-rate-loop.md (source of truth ~/inav src/main/flight/pid.c)
// and research.md R1: the loop is FEED-FORWARD DOMINANT (kFF >> kP) with P and D
// attenuated by a GAUSSIAN IN THE SETPOINT, plus an I-term lock.
//
// Units: rates in deg/s (matches the XML maxRate); the adapter converts the
// FDM's rad/s gyro to deg/s at the boundary. dt in seconds.
//
// Type-domain (Constitution VI): this is FDM-native physics math that runs
// inside crrcsim's double-precision FDM substep, not GP-determinism state, so
// every scalar here is `double` and annotated `// raw-ok` as a block.
//
// FILTERS MODELLED (T038, updated 045 F-10): `gyro_main_lpf_hz` (25 Hz PT1)
// filters the measured gyro rate UPSTREAM of P, I, and D — matching INAV's
// gyro.c -> pid.c pipeline so setpoint steps are NOT low-pass filtered on P and
// D/I see the same 25 Hz PT1 lag. `dterm_lpf_hz` (10 Hz PT2) filters D.
// ⛔ `acc_lpf_hz` is EXCLUDED: it is the accelerometer OBSERVATION path and
// contributes NO phase to the ACRO rate loop (FR-013, corrected 2026-08-25).
//
// DELIBERATELY NOT MODELLED (T039), each because it is off/identity on the
// flying config (contracts/inav-fw-rate-loop.md · research.md addendum C):
//   • TPA                       — tpa_rate=0 ⇒ tpaFactor 1.0 (a mechanism that is off).
//   • D-boost                   — d_boost_min=max=1.0 ⇒ identity.
//   • setpoint accel limit      — rate_accel_limit_roll_pitch=0 ⇒ off (FR-019b).
//                                 yaw's 10000 is irrelevant: no rudder.
//   • anti-alias LPF            — 1.15° at 5 Hz, negligible in-band.
//   • dynamic gyro notch        — effective Q=2.5, ≥30 Hz floor ⇒ <4° at 5 Hz;
//                                 measured absent per T006 (research.md addendum D).
//   • pidLevel / self-levelling — ⛔ ANGLE-only; including it is the FR-019a defect.
//   • yaw output                — computed by INAV, reaches no surface (FR-018).

#include <algorithm>  // std::clamp, std::min, std::max
#include <cmath>      // std::exp, M_PI

namespace autoc::control {

// INAV's gyro saturation guard (GYRO_SATURATION_LIMIT, deg/s). maxRate
// (360/240) is far below this, so it never bites for our commands — modelled
// for fidelity to the source, not because it is reachable.
inline constexpr double kGyroSaturationLimitDps = 1998.0;  // raw-ok: FDM-native

// Per-axis constants, loaded from the model XML (FR-014). Defaults are the
// flying-config values in contracts/inav-fw-rate-loop.md for the ROLL axis; the
// adapter overwrites every field from XML (Constitution VII — no silent
// fallback: the adapter must supply all of them).
struct InavFwRateGains {                       // raw-ok: FDM-native config block
    double kP = 0.484;
    double kI = 0.750;
    double kD = 0.003675;
    double kFF = 1.613;
    double maxRate = 360.0;                    // deg/s
    double gyroLpfHz = 25.0;                    // upstream gyro PT1 (gyro_main_lpf_hz) — F-10
    double dtermLpfHz = 10.0;                   // D path PT2 (dterm_lpf_hz)
    double itermLockRateThresholdPct = 40.0;    // sets the Gaussian width σ
    double engageThresholdPct = 10.0;           // I-lock engage on |rateError|
    double lockTimeMaxMs = 500.0;               // I-lock memory window
    double itermLimitPct = 33.0;                // I clamp as % of pidSumLimit
    double pidSumLimit = 500.0;                 // output clamp, fixed-wing
    double rcExpo = 0.0;                        // INAV rc_expo [0..100] % (0 = linear; flying config = 65)
};

// Per-axis mutable state, reset at scenario init (determinism). ⛔ No attitude
// state of ANY kind (FR-019a, data-model.md §4).
struct InavFwRateState {                       // raw-ok: FDM-native state block
    double integrator = 0.0;
    double prevGyroRate = 0.0;                   // previous filtered gyro rate (deg/s)
    double gyroPt1 = 0.0;                        // gyro_main_lpf PT1 state (upstream of P/I/D)
    double dtermPt2a = 0.0;                      // dterm PT2 = two cascaded PT1
    double dtermPt2b = 0.0;
    double msSinceTargetHigh = 1e9;             // ms since |rateTarget| last > 0.2·maxRate
    bool   primed = false;                       // first call seeds gyroPt1 + prevGyroRate (no transient / D spike)

    // 045 perf #5 — per-state caches for constant dt/cutoff PT1 gains and
    // piecewise-constant setpoint Gaussian damping (eliminates redundant
    // divisions and 90% of exp() calls across constant-command 5 ms substeps;
    // 100% bitwise identical to recomputing every call).
    double cachedDt = -1.0;
    double cachedGyroLpfHz = -1.0;
    double cachedGyroPt1Gain = 1.0;
    double cachedDtermLpfHz = -1.0;
    double cachedDtermPt1Gain = 1.0;
    double cachedRateTarget = 0.0;
    double cachedMaxRate = -1.0;
    double cachedLockThresholdPct = -1.0;
    double cachedDamping = 1.0;
    bool   dampingCached = false;

    void reset() { *this = InavFwRateState{}; }
};

// One-pole (PT1) gain for cutoff fc at timestep dt: g = dt/(dt+RC), RC=1/(2πfc).
inline double pt1Gain(double dt, double fcHz) {          // raw-ok: FDM-native
    if (fcHz <= 0.0) return 1.0;  // 0 = disabled → pass-through
    const double rc = 1.0 / (2.0 * M_PI * fcHz);
    return dt / (dt + rc);
}

// INAV native RC expo curve (~/inav/src/main/fc/rc_curves.c rcLookup(), called
// in fc_core.c:397-398 via getAxisRcCommand()). Normalized stick command x in
// [-1, +1] maps to stickDeflection = 500*x (tmpf = 5*x):
//   rcLookup(500*x, expo) / 500 = ((2500 + expo*(25*x^2 - 25)) * 5*x / 25) / 500
//                               = x * ((1 - e) + e * x^2),  e = expo / 100.
// Clamps command to [-1, +1] (matching INAV constrain(rawData - 1500, -500, 500))
// and rcExpoPct to [0, 100]. At rcExpoPct == 0 this is an exact identity.
inline double applyInavRcExpo(double command, double rcExpoPct) {  // raw-ok: FDM-native
    const double x = std::clamp(command, -1.0, 1.0);
    const double e = std::clamp(rcExpoPct, 0.0, 100.0) / 100.0;
    return x * ((1.0 - e) + e * x * x);
}

// Gaussian setpoint-attenuation width. The well's FWHM is
// itermLockRateThreshold% of maxRate; ÷2.35482 converts FWHM→σ. deg/s.
// contracts/inav-fw-rate-loop.md: σ = 61.15 (roll, maxRate 360) / 40.77 (pitch, 240).
inline double inavFwRateSigma(const InavFwRateGains& g) {   // raw-ok: FDM-native
    return (g.maxRate * g.itermLockRateThresholdPct / 100.0) / 2.35482;
}

// Setpoint-attenuation multiplier aP=aD at a given commanded rate (deg/s).
// exp(-rateTarget²/2σ²): 1.0 at zero rate, falling as |rateTarget| rises — loop
// gain is HIGHEST at zero commanded rate (research.md R1).
inline double inavFwRateDamping(const InavFwRateGains& g, double rateTarget) {
    const double sigma = inavFwRateSigma(g);              // raw-ok: FDM-native
    if (sigma <= 0.0) return 1.0;
    return std::exp(-(rateTarget * rateTarget) / (2.0 * sigma * sigma));
}

// Advance one substep. `command` ∈ [-1,+1] (the stick/NN output for this axis);
// `gyroRateDps` is the measured body rate on this axis in deg/s (raw/unfiltered
// — this function applies the upstream `gyroLpfHz` PT1 once, feeding P, I, and D).
// Returns the axis PID output in [-pidSumLimit, +pidSumLimit] — what INAV feeds
// the mixer, identical to the MANUAL rcCommand path (contracts/action-space.md).
inline double inavFwRateStep(const InavFwRateGains& g, InavFwRateState& s,
                             double dt, double command, double gyroRateDps) {
    // Upstream gyro main LPF (25 Hz PT1, gyro_main_lpf_hz) feeds P, I, and D —
    // matching INAV's gyro.c -> pid.c pipeline (045 F-10). Setpoint is NOT
    // low-pass filtered. First call seeds both gyroPt1 and prevGyroRate so
    // scenario start injects no startup transient or D spike.
    const bool dtChanged = (dt != s.cachedDt);
    if (dtChanged || g.gyroLpfHz != s.cachedGyroLpfHz) {
        s.cachedGyroLpfHz = g.gyroLpfHz;
        s.cachedGyroPt1Gain = pt1Gain(dt, g.gyroLpfHz);
    }
    if (dtChanged || g.dtermLpfHz != s.cachedDtermLpfHz) {
        s.cachedDtermLpfHz = g.dtermLpfHz;
        s.cachedDtermPt1Gain = pt1Gain(dt, g.dtermLpfHz);
    }
    if (dtChanged) {
        s.cachedDt = dt;
    }

    if (!s.primed) {
        s.gyroPt1 = gyroRateDps;
        s.prevGyroRate = gyroRateDps;
        s.primed = true;
    } else {
        s.gyroPt1 += (gyroRateDps - s.gyroPt1) * s.cachedGyroPt1Gain;
    }
    const double filteredGyro = s.gyroPt1;

    const double shapedCmd = applyInavRcExpo(command, g.rcExpo);
    double rateTarget = shapedCmd * g.maxRate;                            // deg/s
    rateTarget = std::clamp(rateTarget, -kGyroSaturationLimitDps, kGyroSaturationLimitDps);
    const double rateError = rateTarget - filteredGyro;

    // Gaussian setpoint attenuation: aP=aD=damping (highest at zero rate).
    if (!s.dampingCached || rateTarget != s.cachedRateTarget ||
        g.maxRate != s.cachedMaxRate ||
        g.itermLockRateThresholdPct != s.cachedLockThresholdPct) {
        s.cachedRateTarget = rateTarget;
        s.cachedMaxRate = g.maxRate;
        s.cachedLockThresholdPct = g.itermLockRateThresholdPct;
        s.cachedDamping = inavFwRateDamping(g, rateTarget);
        s.dampingCached = true;
    }
    const double damping = s.cachedDamping;
    const double aP = damping;
    const double aD = damping;

    // I-term lock: engage while |rateError| is large AND |rateTarget| exceeded
    // 0.2·maxRate within the last lockTimeMaxMs (a rapid-maneuver anti-windup).
    if (std::abs(rateTarget) > 0.2 * g.maxRate) s.msSinceTargetHigh = 0.0;
    else s.msSinceTargetHigh += dt * 1000.0;
    const bool iLockActive =
        (std::abs(rateError) > g.maxRate * g.engageThresholdPct / 100.0) &&
        (s.msSinceTargetHigh <= g.lockTimeMaxMs);
    const double aI = std::min(damping, iLockActive ? 0.0 : 1.0);

    // P — unfiltered setpoint minus 25 Hz PT1-filtered gyro, then attenuated.
    const double P = rateError * g.kP * aP;

    // D — on filtered measurement (prevGyro − filteredGyro), PT2-filtered at
    // dterm_lpf_hz, ×kD/dt.
    const double dRaw = (s.prevGyroRate - filteredGyro) * g.kD / dt;
    const double dg = s.cachedDtermPt1Gain;
    s.dtermPt2a += (dRaw - s.dtermPt2a) * dg;      // PT2 = two cascaded PT1
    s.dtermPt2b += (s.dtermPt2a - s.dtermPt2b) * dg;
    const double D = s.dtermPt2b * aD;

    // FF — unfiltered, the dominant term (kFF >> kP).
    const double FF = rateTarget * g.kFF;

    // I — accumulate (attenuated + lockable), clamped to ±pidSumLimit·itermLimit%.
    const double iLimit = g.pidSumLimit * g.itermLimitPct / 100.0;
    s.integrator = std::clamp(s.integrator + rateError * g.kI * dt * aI, -iLimit, iLimit);
    const double I = s.integrator;

    s.prevGyroRate = filteredGyro;
    return std::clamp(P + FF + I + D, -g.pidSumLimit, g.pidSumLimit);
}

// Pitch-axis gains matching xiao/inav-hb1.cfg (pitch_rate = 24 -> 240 deg/s,
// σ = 40.77 deg/s) and crrcsim/models/hb1_streamer.xml. Roll defaults live in
// InavFwRateGains. A convenience for tests + the adapter's default before XML load.
inline InavFwRateGains pitchGainsDefault() {             // raw-ok: FDM-native
    InavFwRateGains g;
    g.kP = 0.484; g.kI = 1.250; g.kD = 0.002625; g.kFF = 2.258;
    g.maxRate = 240.0;
    return g;
}

// ============================================================================
// 045 F-09 — Elevon mixer saturation (xiao/inav-hb1.cfg smix ±100 weights).
// ============================================================================
// On the flight wing each elevon receives ±100% roll ±100% pitch, clipped to
// ±500 (±0.5 in CRRCSim surface units). When |elev| + |ail| > 0.5 one elevon
// saturates and roll/pitch cross-couple rather than deflecting independently.
// Pure pitch or pure roll (and any combined demand with |elev|+|ail| <= 0.5)
// passes through identically.
inline void mixElevonSurfaces(double elevSurf, double ailSurf,
                              double& outElev, double& outAil,
                              double limit = 0.5) {      // raw-ok: FDM-native
    const double left  = std::clamp(elevSurf + ailSurf, -limit, limit);
    const double right = std::clamp(elevSurf - ailSurf, -limit, limit);
    outElev = 0.5 * (left + right);
    outAil  = 0.5 * (left - right);
}

// ============================================================================
// 045 F-08 — INAV throttle curve parity + first-order thrust lag.
// ============================================================================
// Matches xiao/inav-hb1.cfg: min_check = 1100 (thr = -0.80), motorstop_on_low
// = ON, throttle_idle = 5.0% (1050 us).
//   thr <  -0.80 -> 0.0 (motor off, 1000 us)
//   thr >= -0.80 -> 0.05 + 0.95 * (thr + 0.80) / 1.80  (linear 0.05..1.0)
//   (e.g. thr = 0.0 -> 0.47222... = 1472.2 us, thr = +1.0 -> 1.0 = 2000 us)
inline constexpr double kInavThrottleMinCheckCmd = -0.80;  // raw-ok: 1100 us
inline constexpr double kInavThrottleIdleFrac    =  0.05;  // raw-ok: 5% idle

inline double inavThrottleCurve(double throttleCmd) {      // raw-ok: FDM-native
    const double thr = std::clamp(throttleCmd, -1.0, 1.0);
    if (thr < kInavThrottleMinCheckCmd) return 0.0;
    return kInavThrottleIdleFrac +
           (1.0 - kInavThrottleIdleFrac) *
               (thr - kInavThrottleMinCheckCmd) / (1.0 - kInavThrottleMinCheckCmd);
}

// First-order exponential lag with time constant tau (s).
// tau <= 0 -> instant pass-through. dt <= 0 -> state unchanged.
inline double stepFirstOrderLag(double state, double target,
                                double dt, double tau) {   // raw-ok: FDM-native
    if (tau <= 0.0) return target;
    if (dt <= 0.0) return state;
    const double alpha = 1.0 - std::exp(-dt / tau);
    return state + (target - state) * alpha;
}

// ============================================================================
// 045 F-03 — FC IMU imperfections (misalignment, per-axis scale & accel bias).
// ============================================================================
// Applied identically to both the NN's rawImuSample() (before the 25/15 Hz FC
// sensor filters) and Cntrl_InavFwRate's gyro input (before its 25 Hz PT1),
// plus board-alignment attitude bias on M1's observed quaternion — matching
// the single physical IMU shared by INAV's rate loop, AHRS, and MSP telemetry.
//
// Convention: misalign{Roll,Pitch,Yaw}Deg are the board's Tait-Bryan ZYX
// mounting error relative to the true airframe FRD body frame:
//   R_{body <- imu} = Rz(yaw) * Ry(pitch) * Rx(roll)
// Therefore a true body-frame vector v_body expressed in the misaligned IMU
// sensor frame is:
//   v_imu = R_{imu <- body} * v_body = Rx(-roll) * Ry(-pitch) * Rz(-yaw) * v_body
// And the FC's reported attitude quaternion is:
//   q_{ned <- imu} = q_{ned <- body} * q_{body <- imu}
struct ImuImperfections {                                  // raw-ok: FDM-native
    double misalignRollDeg  = 0.0;
    double misalignPitchDeg = 0.0;
    double misalignYawDeg   = 0.0;
    double gyroScaleX       = 1.0;
    double gyroScaleY       = 1.0;
    double gyroScaleZ       = 1.0;
    double gyroBiasRadS[3]  = {0.0, 0.0, 0.0};  // rad/s, constant zero-rate bias (045)
    double accelScaleX      = 1.0;
    double accelScaleY      = 1.0;
    double accelScaleZ      = 1.0;
    double accelBiasX       = 0.0;  // g
    double accelBiasY       = 0.0;  // g
    double accelBiasZ       = 0.0;  // g
};

// Rotate a body-FRD vector into the misaligned IMU frame:
// v_imu = Rx(-roll) * Ry(-pitch) * Rz(-yaw) * v_body.
// Zero angles are a bit-exact identity pass-through.
inline void rotateBodyToImu(double rollDeg, double pitchDeg, double yawDeg,
                            double vx, double vy, double vz,
                            double& outX, double& outY, double& outZ) {  // raw-ok
    if (rollDeg == 0.0 && pitchDeg == 0.0 && yawDeg == 0.0) {
        outX = vx; outY = vy; outZ = vz;
        return;
    }
    constexpr double kDeg2Rad = M_PI / 180.0;
    const double r = rollDeg  * kDeg2Rad;
    const double p = pitchDeg * kDeg2Rad;
    const double y = yawDeg   * kDeg2Rad;
    const double cr = std::cos(r), sr = std::sin(r);
    const double cp = std::cos(p), sp = std::sin(p);
    const double cy = std::cos(y), sy = std::sin(y);

    // 1) Rz(-yaw)
    const double x1 =  cy * vx + sy * vy;
    const double y1 = -sy * vx + cy * vy;
    const double z1 =  vz;
    // 2) Ry(-pitch)
    const double x2 =  cp * x1 - sp * z1;
    const double y2 =  y1;
    const double z2 =  sp * x1 + cp * z1;
    // 3) Rx(-roll)
    outX =  x2;
    outY =  cr * y2 + sr * z2;
    outZ = -sr * y2 + cr * z2;
}

// Build unit Hamilton quaternion (w, x, y, z) for q_{body <- imu} =
// qz(yaw) * qy(pitch) * qx(roll), consistent with rotateBodyToImu:
// q_{body<-imu}^{-1} * v_body == rotateBodyToImu(v_body).
inline void imuMisalignQuatWxyz(double rollDeg, double pitchDeg, double yawDeg,
                                double& qw, double& qx, double& qy, double& qz) {  // raw-ok
    if (rollDeg == 0.0 && pitchDeg == 0.0 && yawDeg == 0.0) {
        qw = 1.0; qx = 0.0; qy = 0.0; qz = 0.0;
        return;
    }
    constexpr double kHalfDeg2Rad = 0.5 * M_PI / 180.0;
    const double hr = rollDeg  * kHalfDeg2Rad;
    const double hp = pitchDeg * kHalfDeg2Rad;
    const double hy = yawDeg   * kHalfDeg2Rad;
    const double cr = std::cos(hr), sr = std::sin(hr);
    const double cp = std::cos(hp), sp = std::sin(hp);
    const double cy = std::cos(hy), sy = std::sin(hy);

    qw = cy * cp * cr + sy * sp * sr;
    qx = cy * cp * sr - sy * sp * cr;
    qy = cy * sp * cr + sy * cp * sr;
    qz = sy * cp * cr - cy * sp * sr;
}

inline void applyImuGyroImperfections(const ImuImperfections& imp,
                                      double gx, double gy, double gz,
                                      double& outGx, double& outGy, double& outGz) {  // raw-ok
    double rx, ry, rz;
    rotateBodyToImu(imp.misalignRollDeg, imp.misalignPitchDeg, imp.misalignYawDeg,
                    gx, gy, gz, rx, ry, rz);
    outGx = rx * imp.gyroScaleX + imp.gyroBiasRadS[0];
    outGy = ry * imp.gyroScaleY + imp.gyroBiasRadS[1];
    outGz = rz * imp.gyroScaleZ + imp.gyroBiasRadS[2];
}

inline void applyImuAccelImperfections(const ImuImperfections& imp,
                                       double ax, double ay, double az,
                                       double& outAx, double& outAy, double& outAz) {  // raw-ok
    double rx, ry, rz;
    rotateBodyToImu(imp.misalignRollDeg, imp.misalignPitchDeg, imp.misalignYawDeg,
                    ax, ay, az, rx, ry, rz);
    outAx = rx * imp.accelScaleX + imp.accelBiasX;
    outAy = ry * imp.accelScaleY + imp.accelBiasY;
    outAz = rz * imp.accelScaleZ + imp.accelBiasZ;
}

// ============================================================================
// 045 perf #5 + compass/yaw heading offset — Precomputed per-scenario IMU
// rotation matrix R_{imu<-body}, board-alignment quaternion q_{body<-imu}, and
// world-Z (NED Down) compass yaw quaternion q_z(compassYawRad).
// Rebuilt ONCE per scenario reset instead of recomputing sin/cos every 5 ms.
// ============================================================================
struct CachedImuTransform {                                // raw-ok: FDM-native
    ImuImperfections imp{};
    double m[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0}
    };
    bool   rotIsIdentity    = true;
    double qBodyFromImu[4]  = {1.0, 0.0, 0.0, 0.0};  // w, x, y, z
    double compassYawRad    = 0.0;
    double qCompassYawW     = 1.0;                   // cos(compassYawRad / 2)
    double qCompassYawZ     = 0.0;                   // sin(compassYawRad / 2)
    bool   hasCompassYaw    = false;

    void build(const ImuImperfections& inImp, double inCompassYawRad = 0.0) {
        imp = inImp;
        compassYawRad = inCompassYawRad;
        rotIsIdentity = (imp.misalignRollDeg == 0.0 &&
                         imp.misalignPitchDeg == 0.0 &&
                         imp.misalignYawDeg == 0.0);
        if (rotIsIdentity) {
            m[0][0] = 1.0; m[0][1] = 0.0; m[0][2] = 0.0;
            m[1][0] = 0.0; m[1][1] = 1.0; m[1][2] = 0.0;
            m[2][0] = 0.0; m[2][1] = 0.0; m[2][2] = 1.0;
            qBodyFromImu[0] = 1.0;
            qBodyFromImu[1] = 0.0;
            qBodyFromImu[2] = 0.0;
            qBodyFromImu[3] = 0.0;
        } else {
            constexpr double kDeg2Rad = M_PI / 180.0;
            const double r = imp.misalignRollDeg  * kDeg2Rad;
            const double p = imp.misalignPitchDeg * kDeg2Rad;
            const double y = imp.misalignYawDeg   * kDeg2Rad;
            const double cr = std::cos(r), sr = std::sin(r);
            const double cp = std::cos(p), sp = std::sin(p);
            const double cy = std::cos(y), sy = std::sin(y);

            // R_{imu <- body} = Rx(-roll) * Ry(-pitch) * Rz(-yaw)
            m[0][0] =  cp * cy;
            m[0][1] =  cp * sy;
            m[0][2] = -sp;

            m[1][0] =  sr * sp * cy - cr * sy;
            m[1][1] =  sr * sp * sy + cr * cy;
            m[1][2] =  sr * cp;

            m[2][0] =  cr * sp * cy + sr * sy;
            m[2][1] =  cr * sp * sy - sr * cy;
            m[2][2] =  cr * cp;

            imuMisalignQuatWxyz(imp.misalignRollDeg, imp.misalignPitchDeg, imp.misalignYawDeg,
                                qBodyFromImu[0], qBodyFromImu[1], qBodyFromImu[2], qBodyFromImu[3]);
        }

        hasCompassYaw = (compassYawRad != 0.0);
        if (hasCompassYaw) {
            qCompassYawW = std::cos(0.5 * compassYawRad);
            qCompassYawZ = std::sin(0.5 * compassYawRad);
        } else {
            qCompassYawW = 1.0;
            qCompassYawZ = 0.0;
        }
    }

    inline void rotateBodyToImu(double vx, double vy, double vz,
                                double& outX, double& outY, double& outZ) const {
        if (rotIsIdentity) {
            outX = vx; outY = vy; outZ = vz;
            return;
        }
        outX = m[0][0] * vx + m[0][1] * vy + m[0][2] * vz;
        outY = m[1][0] * vx + m[1][1] * vy + m[1][2] * vz;
        outZ = m[2][0] * vx + m[2][1] * vy + m[2][2] * vz;
    }

    inline void applyGyro(double gx, double gy, double gz,
                          double& outGx, double& outGy, double& outGz) const {
        double rx, ry, rz;
        rotateBodyToImu(gx, gy, gz, rx, ry, rz);
        outGx = rx * imp.gyroScaleX + imp.gyroBiasRadS[0];
        outGy = ry * imp.gyroScaleY + imp.gyroBiasRadS[1];
        outGz = rz * imp.gyroScaleZ + imp.gyroBiasRadS[2];
    }

    inline void applyAccel(double ax, double ay, double az,
                           double& outAx, double& outAy, double& outAz) const {
        double rx, ry, rz;
        rotateBodyToImu(ax, ay, az, rx, ry, rz);
        outAx = rx * imp.accelScaleX + imp.accelBiasX;
        outAy = ry * imp.accelScaleY + imp.accelBiasY;
        outAz = rz * imp.accelScaleZ + imp.accelBiasZ;
    }

    // Apply compass heading offset (WORLD-Z NED Down LEFT-multiply) and board
    // alignment (body-frame RIGHT-multiply) to true attitude quaternion:
    //   qObs = q_z(compassYawRad) * qTrue * qBodyFromImu
    // Zero compass yaw + zero board misalignment is a bit-exact pass-through.
    inline void applyObservedAttitudeWxyz(double qw, double qx, double qy, double qz,
                                          double& outW, double& outX,
                                          double& outY, double& outZ) const {
        if (rotIsIdentity && !hasCompassYaw) {
            outW = qw; outX = qx; outY = qy; outZ = qz;
            return;
        }
        double w1 = qw, x1 = qx, y1 = qy, z1 = qz;
        if (!rotIsIdentity) {
            const double bw = qBodyFromImu[0];
            const double bx = qBodyFromImu[1];
            const double by = qBodyFromImu[2];
            const double bz = qBodyFromImu[3];
            w1 = qw * bw - qx * bx - qy * by - qz * bz;
            x1 = qw * bx + qx * bw + qy * bz - qz * by;
            y1 = qw * by - qx * bz + qy * bw + qz * bx;
            z1 = qw * bz + qx * by - qy * bx + qz * bw;
        }
        if (hasCompassYaw) {
            // Left-multiply by q_z = (qCompassYawW, 0, 0, qCompassYawZ)
            const double cw = qCompassYawW;
            const double cz = qCompassYawZ;
            outW = cw * w1 - cz * z1;
            outX = cw * x1 - cz * y1;
            outY = cw * y1 + cz * x1;
            outZ = cw * z1 + cz * w1;
        } else {
            outW = w1; outX = x1; outY = y1; outZ = z1;
        }
        const double n = std::sqrt(outW * outW + outX * outX + outY * outY + outZ * outZ);
        if (n > 0.0) {
            const double invN = 1.0 / n;
            outW *= invN; outX *= invN; outY *= invN; outZ *= invN;
        }
    }
};

// ============================================================================
// 045 latency + jitter model — per-tick compute latency draw.
// ============================================================================
// Clamps to [5, 45] ms so the single-slot gPendingCommand never overwrites
// across 50 ms frames, and quantizes to the nearest 5 ms physics substep.
inline unsigned long clampAndRoundLatencyMsec(double rawMsec) {  // raw-ok
    const double clamped = std::clamp(rawMsec, 5.0, 45.0);
    const long rounded = std::lround(clamped / 5.0) * 5L;
    return static_cast<unsigned long>(std::clamp(rounded, 5L, 45L));
}

template <typename Prng>
inline unsigned long sampleComputeLatencyMsec(unsigned long meanMsec,
                                              double jitterSigmaMsec,
                                              Prng& prng) {      // raw-ok
    const double sigma = (jitterSigmaMsec > 0.0) ? jitterSigmaMsec : 0.0;
    const double draw = prng.nextGaussian(sigma);
    return clampAndRoundLatencyMsec(static_cast<double>(meanMsec) + draw);
}

// ============================================================================
// 045 perf #3 — Direct diagonal evaluation of Dryden turbulence tensor
// transform: diag(L * W * diag(d0, d1, d2) * W^T * L^T), where W is the
// wind-to-local matrix [[wx, -wy, 0], [wy, wx, 0], [0, 0, 1]].
// Exact even when normalized airmass has nonzero vertical component (wx^2+wy^2!=1).
// ============================================================================
inline void transformDrydenDiagonals(
    const double L[3][3], double wx, double wy,
    double Lu_in, double Lv_in, double Lw_in,
    double sigu_in, double sigw_in,  // sigv_in == sigu_in
    double& Lu_out, double& Lv_out, double& Lw_out,
    double& sigu_out, double& sigv_out, double& sigw_out) {      // raw-ok
    const double m00 = L[0][0] * wx + L[0][1] * wy;
    const double m01 = L[0][1] * wx - L[0][0] * wy;
    const double m10 = L[1][0] * wx + L[1][1] * wy;
    const double m11 = L[1][1] * wx - L[1][0] * wy;
    const double m20 = L[2][0] * wx + L[2][1] * wy;
    const double m21 = L[2][1] * wx - L[2][0] * wy;

    const double m00_2 = m00 * m00, m01_2 = m01 * m01, l02_2 = L[0][2] * L[0][2];
    const double m10_2 = m10 * m10, m11_2 = m11 * m11, l12_2 = L[1][2] * L[1][2];
    const double m20_2 = m20 * m20, m21_2 = m21 * m21, l22_2 = L[2][2] * L[2][2];

    Lu_out = m00_2 * Lu_in + m01_2 * Lv_in + l02_2 * Lw_in;
    Lv_out = m10_2 * Lu_in + m11_2 * Lv_in + l12_2 * Lw_in;
    Lw_out = m20_2 * Lu_in + m21_2 * Lv_in + l22_2 * Lw_in;

    sigu_out = (m00_2 + m01_2) * sigu_in + l02_2 * sigw_in;
    sigv_out = (m10_2 + m11_2) * sigu_in + l12_2 * sigw_in;
    sigw_out = (m20_2 + m21_2) * sigu_in + l22_2 * sigw_in;
}

// ============================================================================
// 045 F-05 — Entry NED position offsets applied to CRRCSim runway state.
// ============================================================================
// EOM01 runway coordinates are NED feet: posX = +North, posY = +East,
// Z = -Altitude (+Down). Therefore +northOffset moves +posX, +eastOffset
// moves +posY, and +altDownOffset (NED +Down) DECREASES Altitude (-Up).
inline void applyEntryOffsetsNedFeet(double& posX_ft, double& posY_ft, double& altitude_ft,
                                     double northOffset_ft, double eastOffset_ft,
                                     double altDownOffset_ft) {  // raw-ok: FDM-native
    posX_ft     += northOffset_ft;
    posY_ft     += eastOffset_ft;
    altitude_ft -= altDownOffset_ft;
}

// ============================================================================
// 045 F-06 — Arena thermal horizontal drift velocity (ft/s).
// ============================================================================
// cfg->wind->getVelocity() is ALREADY in ft/s across CRRCSim. Meteorological
// wind_dir_deg is the direction wind blows FROM (0°=N, 90°=E, 330°=NW), so
// airmass / thermal drift blows TOWARD (-cos, -sin) at windVelFtps (NO M_TO_FT!).
inline void computeThermalDriftFtps(double windVelFtps, double windDirDeg,
                                    double& driftXFtps, double& driftYFtps) {  // raw-ok
    const double rad = windDirDeg * M_PI / 180.0;
    driftXFtps = -windVelFtps * std::cos(rad);
    driftYFtps = -windVelFtps * std::sin(rad);
}

}  // namespace autoc::control
