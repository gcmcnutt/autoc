#pragma once
#include <cstddef>
#include <cstdint>

// 030 M11.preA.2 (2026-05-09) — Tracker-mode input normalization constants.
//
// Applied in gather_tracker_inputs (src/nn/evaluator.cc). These rescale the
// raw chase-state values into NN-friendly ranges:
//
//   - Cruise-normalized airspeed: hb1 cruises ~13 m/s; chase at cruise ⇒ 1.0.
//     Replaces raw m/s. Range becomes ≈ [0, 2].
//     ⚠️ 041 P2-2 briefly reverted this to raw for BOTH modes; P2-8 restored it.
//
//   - Soft-saturated dist_to_boundary: cylinder always contains chase in sim
//     (top + ceiling), so distanceToBoundary ≥ 0 by construction. Raw meters
//     (range [0, ~tens]) is replaced by tanh(d / scale). With scale=20 (M11.preA.2
//     bump from 10 → 20 on 2026-05-09 to match craft's ~10-15m emergency-turn
//     budget): 10m → 0.46, 15m → 0.64, 20m → 0.76, 30m → 0.91, 40m → 0.96.
//     NN gets meaningful gradient over ~2 turn-radii of warning instead of
//     reacting only inside the commit zone. Smooth NN-space saturation; the
//     world-frame safety layer (true OOB envelope, eventually for real flight)
//     is a separate future addition that operates on raw distance, not NN input.
//
// NOT a layout change — TrackerInputs struct stays float[45]. Old genomes
// trained against raw airspeed/dist are NOT portable across this normalization
// (greenfield, no backward compat per project policy). data.dat byte format
// unchanged.
// 047 FR-004: Multi-flight calibrated HB1 cruise speed scale (Flights 1/2/4 center ~15.5 m/s).
constexpr float kCruiseSpeed_mps = 15.5f;
// 046 Phase 5B: zero-when-safe exponential boundary proximity warning
// exp(-d / kDistToBoundaryScale_m) ∈ (0, 1] (0 = safe/far, 0.37 @ 25 m,
// 0.67 @ 10 m, 0.82 @ 5 m, 1.0 @ wall), replacing tanh(d/20) which sat pinned
// at 0.996 DC bias (std 0.037) across 95% of the 70 m arena.
constexpr float kDistToBoundaryScale_m = 25.0f;
// 046 Phase 5B: boundary closure rate normalized by 2x cruise (26 m/s) so its
// std (~0.39) sits beside span/gyro/accel_z instead of 2x louder (0.78).
constexpr float kBoundaryClosureRateScale_mps = 26.0f;

// ============================================================================
// 041 P2-8 (2026-08-20) — FINISH THE JOB 030 STARTED. Scale the four remaining
// raw-units inputs so every slot reaches the first layer on comparable footing.
//
// ⛔ WHY THIS IS NOT TUNING. A unit sees Σ wᵢxᵢ, so an input's influence is
// weight × SPREAD, not weight alone. Measured over 131,493 t5 ticks the spread
// ran from 7.53 (CLOSING_RATE, raw m/s) down to 0.036 (DIST_TO_BOUNDARY) — a
// 200× span. With Xavier init every weight starts comparable, so the small-scale
// slots start ~100× quieter, and NNSigmaFloor=0.05 is the SAME mutation step for
// every weight. Reaching a useful weight on a quiet slot is therefore a long
// random walk whose every intermediate step is fitness-neutral: no gradient, no
// selection, no arrival. The weight data shows exactly that — across t5 gens
// 1→475 every input's investment sat at ~1.0 and eff_rank went 11.2 → 10.9. The
// network never differentiated between its inputs AT ALL.
//
// ⭐ So this does not move the optimum, it makes terms REACHABLE. 041's premise
// was "the policy cannot observe its own energy"; we added SPECIFIC_ENERGY and
// left it below the search's own noise floor. Symptom: throttle pegged 99.3% of
// ticks (prior M1: 37.7%) — with no usable energy signal, "more thrust is never
// worse" is correct.
//
// ⚠️ 041 P2-2 made this worse rather than better: it "unified" AIRSPEED on RAW,
// which discarded the cruise-normalization 030 M11.preA.2 had deliberately given
// tracker mode (see the block above). This restores it and applies the same
// treatment to the other three, so the shared block is consistent in BOTH modes.
//
// Scales are p95 of |x| over that same t5 tick set, rounded — the derivation
// already used for kEnergyScale_m and kScoreGradScale. AIRSPEED reuses the
// existing physical constant rather than adding a fifth.
//     DIST         p95 25.87 →  26.0 m
//     CLOSING_RATE p95 15.93 →  16.0 m/s
//     GYRO         p95  6.17 →   6.0 rad/s
//     AIRSPEED     ÷ kCruiseSpeed_mps (15.5 in Layout v7; was 13.0) — chase at cruise ⇒ 1.0
//
// ⛔ BREAKING for trained weights, deliberately. Genomes trained against raw
// dist/airspeed/gyro are NOT portable across this change (greenfield, no
// backward compat per project policy). Layout is UNCHANGED — still float[45] /
// float[66] — so no schema bump and no nn2cpp count change.
constexpr float kTargetDistScale_m    = 26.0f;
constexpr float kClosingRateScale_mps = 16.0f;
constexpr float kGyroScale_radps      = 6.0f;

// 041 T032 — ACCEL_* normalization. Body specific force is divided by this, so
// the channel carries "g's, scaled". Sized from the observed envelope rather
// than a round number: the standing record is +11.2 g / -8.4 g, and loads have
// crept up run over run. ⚠️ That peak is from SIM, not real-flight telemetry —
// operator confirmed 2026-08-22 ("we saw 11 on earlier sim"). The previous
// wording "flight record" read as airborne data; it is not, and reading it that
// way would make a sim/real fidelity argument out of nothing. At 8 g the raw ratio is 1.0, which
// keeps the common flight regime (0..3 g) inside [0, 0.4] where tanh is close
// to linear, while an 11 g excursion reaches 1.4 -- large and clearly distinct
// without saturating the unit. A scale of 1 g would put every manoeuvre deep in
// tanh saturation and destroy exactly the resolution the load axis needs.
constexpr float kAccelScale_g = 8.0f;
// 046 Phase 5B: dedicated longitudinal/lateral accel scales (Flight 2 blackbox
// acX p95|x| = 1.13 g, std = 0.49 g; knife-edge acY = ±1.0 g, std = 0.13 g).
// Keeps kAccelScale_g = 8.0 g for acZ (load axis, matches AccelScaleG .ini key
// and g_load.py) while lifting acX/acY out of the 8 g basement.
constexpr float kAccelXScale_g = 2.0f;
constexpr float kAccelYScale_g = 1.0f;

// 038 P0-D FR-P0H (A) — time-since-seen normalization. Blind-tick count × dt
// (seconds) fed through tanh(t / kTimeSinceSeenScale_s): 1 s → 0.46, 2 s →
// 0.76, 4 s → 0.96. Gives the tracker NN a graded "how long since the target
// was last visible" signal that saturates within a few seconds of blindness;
// 0.0 exactly when a beacon is visible this tick.
constexpr float kTimeSinceSeenScale_s = 2.0f;

// ============================================================================
// 037 R5/T021 — History time-basis (ms-based, log-spaced lags)
// ----------------------------------------------------------------------------
// History lags are defined in MILLISECONDS, log-spaced (octaves), oldest
// first; the slot order matches the *_TM5..NOW array layout below. Tick
// offsets derive at the consumer (lagMsec / SIM_TIME_STEP_MSEC,
// static_assert-ed integral in aircraft_state.h).
//
// t10 (2026-06-13): window HALVED 1.6 s → 0.8 s (operator: 1.6 s is an
// eternity for this regime, even in patrol) AND the finest slot tightened
// 100 ms → 50 ms for close-in LOS-rate resolution. The 50 ms finest slot
// only divides integer ticks at >=20 Hz, so this set is NOT 10 Hz-compatible
// (a 10 Hz build trips historyLagsIntegral — intended):
//   50 ms tick (20 Hz) → ticks {16,8,4,2,1,0}   ← t10 operating point
//   25 ms tick (40 Hz) → ticks {32,16,8,4,2,0}
//   10 ms tick (100 Hz)→ ticks {80,40,20,10,5,0}
// Derivatives (closing_rate, span_rate) divide by the NOW↔TM1 gap
// (kNNHistoryRecentGapSec, now 50 ms), never an implicit one-tick assumption.
constexpr int kNNHistoryLagsMsec[6] = {800, 400, 200, 100, 50, 0};
constexpr float kNNHistoryRecentGapSec =
    static_cast<float>(kNNHistoryLagsMsec[4] - kNNHistoryLagsMsec[5]) / 1000.0f;

// 037 T023 — fail-loud layout marker (Principle V). The slot COUNT did not
// change at the R5 re-lag (NN_INPUT_COUNT stays 33, TrackerInput::COUNT
// stays 54), so the existing count checks cannot catch the semantic
// mismatch; this version is serialized in the per-state NN block
// (aircraft_state.h) and checked on read.
//   v1 = uniform one-tick lags {5,4,3,2,1,0} (pre-037, 100 ms grid)
//   v2 = ms-based log-spaced lags {1600,800,400,200,100,0} (1.6 s window)
//   v3 = ms-based log-spaced lags {800,400,200,100,50,0}   (t10, 0.8 s window)
//   v4 = 044: + craft-sensor history (gyro p/q/r + accel z at 100 / 50 ms)
//        beside each current value in the craft block (53 M1 / 74 M2 inputs)
//   v5 = 046: − SPECIFIC_ENERGY − SCORE_GRAD_X/Y/Z from CraftCommonInputs
//        (28→24 common; 49 M1 / 70 M2 inputs) and retired M2 aux predictor
//        head (7→3 outputs)
//   v6 = 046 Phase 5B: slot #50 AIRSPEED = frozen-wind-snapshot estimated
//        airspeed (not groundspeed), acX ÷ 2.0 g, acY ÷ 1.0 g,
//        bClR ÷ 26.0 m/s, dBnd = exp(-d / 25 m) zero-when-safe proximity
//   v7 = 047 US1: kCruiseSpeed_mps updated 13.0 -> 15.5 m/s (multi-flight
//        HB1 cruise alignment; slot counts unchanged at 49 M1 / 70 M2)
constexpr uint32_t kNNHistoryLayoutVersion = 7;

// 044 FR-001 — craft-sensor HISTORY lags, oldest first, ending at now. ONE
// definition: the ring depth (aircraft_state.h), the gather and the slot names
// (*_TM2 = lag [0], *_TM1 = lag [1]) all follow it. Which signals carry history
// is the CraftSample struct (aircraft_state.h): body rates p/q/r and body normal
// specific force z — longitudinal / lateral accel alias heavily in flight and
// predict nothing (044 README), and the recurrent state already holds the
// previous command. Changing a lag is one edit here + a format break.
constexpr int kNNCraftHistoryLagsMsec[3] = {100, 50, 0};

// CONSTITUTIONAL NOTE -- SERIALIZATION CONTRACT
// Field declaration order IS the on-disk byte order for cereal, data.dat,
// nn2cpp, and sim_response.py. Reordering fields is a format-breaking change.
// DO NOT add padding or non-float members.

// ============================================================================
// 041 P2-1 — CraftCommonInputs: the block M1 and M2 SHARE, defined ONCE.
// ----------------------------------------------------------------------------
// Operator 2026-08-17: *"sensor inputs to m1 and m2 are the same except for
// target representation."* That is exactly true, and until now it was expressed
// by declaring the same 17 slots twice — in `NNInputs` and in `TrackerInputs` —
// so a change to what `ACCEL_Z` MEANS had to be made in two unrelated structs
// or the modes silently diverged. This is the parallel-definition hazard the
// index-coupling inventory exists to retire.
//
// ⚠️ THE TWO STRUCTS HAD ALREADY DIVERGED, and the refactor is what exposed it:
// `AIRSPEED` was RAW m/s in M1 and CRUISE-NORMALIZED (÷ kCruiseSpeed_mps) in M2.
// A "shared" slot with two different scales. Unified here on RAW m/s per the
// input-vector proposal's shared-block table. M2 genomes retrain across this
// boundary anyway (greenfield, no backward compat), so the fix is free now and
// would not have been later.
//
// CONSTITUTIONAL NOTE -- SERIALIZATION CONTRACT
// Field declaration order IS the on-disk byte order for cereal, data.dat,
// nn2cpp, and analysis tooling. This sub-struct is embedded as the LAST member
// of both mode structs, so each mode's layout is [target representation][common]
// and the common block occupies the final NN_COMMON_INPUT_COUNT slots in both.
// DO NOT add padding or non-float members.
struct CraftCommonInputs {  // raw-ok: NN-byte-format struct, all members fp32 by xiao-firmware-locked contract
    float quat_w;            // raw-ok: NN-byte-format buffer — attitude q_EB, aerospace FRD, unit norm
    float quat_x;            // raw-ok: NN-byte-format buffer
    float quat_y;            // raw-ok: NN-byte-format buffer
    float quat_z;            // raw-ok: NN-byte-format buffer
    float airspeed;          // raw-ok: NN-byte-format buffer — ÷ kCruiseSpeed_mps (041 P2-8)
    // 044 FR-001/003 — each rate's HISTORY sits beside its current value, oldest
    // first (as target_x[] does): _tm2 = kNNCraftHistoryLagsMsec[0] (100 ms),
    // _tm1 = [1] (50 ms), then now. Read from AircraftState's craft ring — the
    // values the gather used on those ticks (sim: FC-filtered, FR-008).
    float gyro_p_tm2;        // raw-ok: NN-byte-format buffer — 100 ms ago
    float gyro_p_tm1;        // raw-ok: NN-byte-format buffer — 50 ms ago
    float gyro_p;            // raw-ok: NN-byte-format buffer — rad/s ÷ kGyroScale_radps, body, aerospace RHR
    float gyro_q_tm2;        // raw-ok: NN-byte-format buffer
    float gyro_q_tm1;        // raw-ok: NN-byte-format buffer
    float gyro_q;            // raw-ok: NN-byte-format buffer
    float gyro_r_tm2;        // raw-ok: NN-byte-format buffer
    float gyro_r_tm1;        // raw-ok: NN-byte-format buffer
    float gyro_r;            // raw-ok: NN-byte-format buffer
    // The other half of the IMU. Body-frame specific force INCLUDING gravity
    // (a_world - g_world rotated into body), scaled by kAccelScale_g — NOT FDM
    // kinematic acceleration, which would put a constant ~1 g offset in the most
    // load-relevant axis. autoc/eval/specific_force.h is the one definition,
    // shared with dmp-dump so reader and input cannot disagree.
    float accel_x;           // raw-ok: NN-byte-format buffer — longitudinal ÷ kAccelXScale_g (2.0 g)
    float accel_y;           // raw-ok: NN-byte-format buffer — lateral ÷ kAccelYScale_g (1.0 g, knife-edge)
    float accel_z_tm2;       // raw-ok: NN-byte-format buffer — 100 ms ago (044)
    float accel_z_tm1;       // raw-ok: NN-byte-format buffer — 50 ms ago (044)
    float accel_z;           // raw-ok: NN-byte-format buffer — normal ÷ kAccelScale_g (8.0 g), the load axis
    // Outward radial velocity (p·v)/‖p‖ over the horizontal radius, normalized
    // by kBoundaryClosureRateScale_mps (26 m/s). POSITIVE = closing on the wall.
    float boundary_closure_rate;  // raw-ok: NN-byte-format buffer — (p̂·v)/kBoundaryClosureRateScale_mps, + = outward
    float dist_to_boundary;  // raw-ok: NN-byte-format buffer — exp(-d/kDistToBoundaryScale_m), (0,1], 0=safe 1=wall
    float inward_body_x;     // raw-ok: NN-byte-format buffer — chase_quat.conjugate()*normalize(center-pos), body frame
    float inward_body_y;     // raw-ok: NN-byte-format buffer
    float inward_body_z;     // raw-ok: NN-byte-format buffer
};

static_assert(sizeof(CraftCommonInputs) == 24 * sizeof(float),
              "CraftCommonInputs must be contiguous float[24] with no padding "
              "(4 quat + 1 airspeed + 3x3 gyro p/q/r with 2-lag history + 2 accel "
              "+ 3 accel_z with history + 1 closure-rate + 1 dist-to-boundary "
              "+ 3 inward). 28 before 046 (-SPECIFIC_ENERGY -SCORE_GRAD_X/Y/Z).");
static_assert(alignof(CraftCommonInputs) == alignof(float),
              "CraftCommonInputs must be float-aligned for matrix multiply");

constexpr int NN_COMMON_INPUT_COUNT = sizeof(CraftCommonInputs) / sizeof(float);

// CONSTITUTIONAL NOTE -- SERIALIZATION CONTRACT
// Field declaration order IS the on-disk byte order for cereal, data.dat,
// nn2cpp, and sim_response.py. Reordering fields is a format-breaking change.
// DO NOT add padding or non-float members.

struct NNInputs {
    // ----- M1 TARGET REPRESENTATION (25 slots) -----
    // Time samples: [-0.8s, -0.4s, -0.2s, -0.1s, -0.05s, now]
    // (kNNHistoryLagsMsec — t10 0.8 s log-spaced lags; past-only per
    // 029 US1, no future lookahead. The *_TM5..NOW slot NAMES are lag-slot
    // indices, not tick counts.)
    float target_x[6];   // body-frame unit-vec x component (was dPhi)
    float target_y[6];   // body-frame unit-vec y component (was dTheta partial)
    float target_z[6];   // body-frame unit-vec z component (NEW)
    float dist[6];       // m ÷ kTargetDistScale_m (041 P2-8), distance to rabbit
    float closing_rate;  // m/s ÷ kClosingRateScale_mps (041 P2-8), + = approaching
    // ----- CRAFT STATE (24 slots) — one definition, shared with TrackerInputs
    CraftCommonInputs common;
};

static_assert(sizeof(NNInputs) == 49 * sizeof(float),
              "NNInputs layout must be contiguous float[49] with no padding "
              "(25 M1 target representation + 24 CraftCommonInputs). History: "
              "33 pre-038; 37 at 038; 42 at 041 US4; 45 at 041 P2-2; "
              "53 at 044 (+8 craft history); 49 at 046 (-SPECIFIC_ENERGY -SCORE_GRAD_X/Y/Z)");
static_assert(alignof(NNInputs) == alignof(float),
              "NNInputs must be float-aligned for matrix multiply");
static_assert(offsetof(NNInputs, common) == 25 * sizeof(float),
              "CraftCommonInputs must start at slot 25 in NNInputs — the enum, "
              "the metadata table and the flat float view all assume it");

constexpr int NN_INPUT_COUNT = sizeof(NNInputs) / sizeof(float);

// ============================================================================
// 030 M2 — Type-safe NN sensor interface (FR-006 + FR-019)
// ----------------------------------------------------------------------------
// Two enums name the per-mode NN input slots. Values are indices into the
// flat float array (a typed view over NNInputs / future TrackerInputs storage).
// Enum order MUST match the underlying struct field order (= cereal byte
// order). The COUNT trailer terminates the enum and serves as the slot count.
//
// Pluggable mode dispatch (FR-019): one autoc binary supports both modes;
// the active mode is selected at startup by config-file path (autoc.ini →
// pathgen, autoc-tracker.ini → tracker). The NN forward-pass code is
// mode-agnostic (consumes a flat float[N] of typed dimensionality
// N = ModeInput::COUNT).
//
// Xiao firmware uses preprocessor-driven compile-time mode selection
// (-DAUTOC_MODE=PATHGEN | =TRACKER) so only the active mode's enum compiles
// in — runtime branching avoided on the embedded target.
// ============================================================================

struct SensorInputMeta {
    const char* name;          // enum name as string (e.g. "TARGET_X_TM5")
    const char* display_name;  // data.dat header column label (e.g. "tgX-5")
    int header_width;          // data.dat column width incl. leading separator
                               // space (matches the corresponding `% N.Mf`
                               // format spec in src/autoc.cc per-tick line:
                               // 7 = " % 6.Xf", 8 = " % 7.Xf"). Right-aligned
                               // header text uses this; static text and format
                               // string must remain mutually consistent.
};

// ----------------------------------------------------------------------------
// 041 P2-1/P2-2 — the two enums now share a TAIL, because the structs share a
// sub-struct. Both end with the same 20 CraftCommonInputs slots, in the same
// order, with the same names and the same semantics. Only the leading target
// representation differs: 25 slots for M1 (direction cosines + range), 46 for
// M2 (two points of light and what can be inferred from them).
//
// ⚠️ Keep the two COMMON tails textually identical. They are declared twice
// because C++ enums do not compose, not because they are allowed to differ —
// the struct behind them is one definition and the static_asserts below pin the
// counts, but nothing but review pins the ORDER. If they drift, the modes read
// each other's slots and every value is plausible.
// ----------------------------------------------------------------------------

// PathgenInput — 49 inputs: 25 M1 target representation + 24 craft common.
enum class PathgenInput : uint16_t {
    TARGET_X_TM5 = 0, TARGET_X_TM4, TARGET_X_TM3, TARGET_X_TM2, TARGET_X_TM1, TARGET_X_NOW,
    TARGET_Y_TM5,     TARGET_Y_TM4, TARGET_Y_TM3, TARGET_Y_TM2, TARGET_Y_TM1, TARGET_Y_NOW,
    TARGET_Z_TM5,     TARGET_Z_TM4, TARGET_Z_TM3, TARGET_Z_TM2, TARGET_Z_TM1, TARGET_Z_NOW,
    DIST_TM5,         DIST_TM4,     DIST_TM3,     DIST_TM2,     DIST_TM1,     DIST_NOW,
    CLOSING_RATE,
    // ----- CraftCommonInputs (25..48) — shared tail, see note above -----
    QUAT_W, QUAT_X, QUAT_Y, QUAT_Z,
    AIRSPEED,
    GYRO_P_TM2, GYRO_P_TM1, GYRO_P,
    GYRO_Q_TM2, GYRO_Q_TM1, GYRO_Q,
    GYRO_R_TM2, GYRO_R_TM1, GYRO_R,
    ACCEL_X, ACCEL_Y,
    ACCEL_Z_TM2, ACCEL_Z_TM1, ACCEL_Z,
    BOUNDARY_CLOSURE_RATE,
    DIST_TO_BOUNDARY,
    INWARD_BODY_X, INWARD_BODY_Y, INWARD_BODY_Z,
    COUNT
};

// The shared tail's metadata, written once and spliced into both tables by the
// CRAFT_COMMON_INPUT_META macro. Same reason as the struct: a display name or a
// column width that differs between modes is a silent reporting bug.
#define CRAFT_COMMON_INPUT_META                                    \
    {"QUAT_W", "qw", 8}, {"QUAT_X", "qx", 8},                      \
    {"QUAT_Y", "qy", 8}, {"QUAT_Z", "qz", 8},                      \
    {"AIRSPEED", "vel", 8},                                        \
    {"GYRO_P_TM2", "gyrP-2", 7}, {"GYRO_P_TM1", "gyrP-1", 7}, {"GYRO_P", "gyrP", 7}, \
    {"GYRO_Q_TM2", "gyrQ-2", 7}, {"GYRO_Q_TM1", "gyrQ-1", 7}, {"GYRO_Q", "gyrQ", 7}, \
    {"GYRO_R_TM2", "gyrR-2", 7}, {"GYRO_R_TM1", "gyrR-1", 7}, {"GYRO_R", "gyrR", 7}, \
    {"ACCEL_X", "acX", 7}, {"ACCEL_Y", "acY", 7},                  \
    {"ACCEL_Z_TM2", "acZ-2", 7}, {"ACCEL_Z_TM1", "acZ-1", 7}, {"ACCEL_Z", "acZ", 7}, \
    {"BOUNDARY_CLOSURE_RATE", "bClR", 8},                          \
    {"DIST_TO_BOUNDARY", "dBnd", 8},                               \
    {"INWARD_BODY_X", "inX", 7}, {"INWARD_BODY_Y", "inY", 7},      \
    {"INWARD_BODY_Z", "inZ", 7}

constexpr SensorInputMeta kPathgenInputMeta[] = {
    {"TARGET_X_TM5", "tgX-5", 7}, {"TARGET_X_TM4", "tgX-4", 7}, {"TARGET_X_TM3", "tgX-3", 7},
    {"TARGET_X_TM2", "tgX-2", 7}, {"TARGET_X_TM1", "tgX-1", 7}, {"TARGET_X_NOW", "tgX0",  7},
    {"TARGET_Y_TM5", "tgY-5", 7}, {"TARGET_Y_TM4", "tgY-4", 7}, {"TARGET_Y_TM3", "tgY-3", 7},
    {"TARGET_Y_TM2", "tgY-2", 7}, {"TARGET_Y_TM1", "tgY-1", 7}, {"TARGET_Y_NOW", "tgY0",  7},
    {"TARGET_Z_TM5", "tgZ-5", 7}, {"TARGET_Z_TM4", "tgZ-4", 7}, {"TARGET_Z_TM3", "tgZ-3", 7},
    {"TARGET_Z_TM2", "tgZ-2", 7}, {"TARGET_Z_TM1", "tgZ-1", 7}, {"TARGET_Z_NOW", "tgZ0",  7},
    {"DIST_TM5",     "ds-5",  7}, {"DIST_TM4",     "ds-4",  7}, {"DIST_TM3",     "ds-3",  7},
    {"DIST_TM2",     "ds-2",  7}, {"DIST_TM1",     "ds-1",  7}, {"DIST_NOW",     "ds0",   7},
    {"CLOSING_RATE", "dd/dt", 7},
    CRAFT_COMMON_INPUT_META,
};

static_assert(static_cast<size_t>(PathgenInput::COUNT) ==
              sizeof(kPathgenInputMeta) / sizeof(SensorInputMeta),
              "PathgenInput enum count must match kPathgenInputMeta length");
static_assert(static_cast<int>(PathgenInput::COUNT) == NN_INPUT_COUNT,
              "PathgenInput::COUNT must equal NN_INPUT_COUNT (NNInputs struct size)");
static_assert(static_cast<int>(PathgenInput::QUAT_W) ==
              static_cast<int>(PathgenInput::COUNT) - NN_COMMON_INPUT_COUNT,
              "The CraftCommonInputs block must be the LAST NN_COMMON_INPUT_COUNT slots of "
              "PathgenInput — offsetof(NNInputs, common) says so and the flat "
              "float view the forward pass uses depends on it");

// ----------------------------------------------------------------------------
// TrackerInput — 74 inputs: 46 M2 target representation + 28 craft common.
//
// M2 target representation (46):
//   36 beacon (left + right x 6 history slots x {x, y, CEP})
//    9 032 phase-1 derived (span x6 + span_rate + tilt sin/cos)
//    1 TIME_SINCE_SEEN — the target-lost cue. Tracker-only: M1's rabbit is
//      never invisible, so this belongs to the TARGET block, not the shared one.
//
// ⚠️ 041 P2-1 REORDERED THIS ENUM. Pre-041 the shared craft slots were SPLIT by
// the target block (quat/airspeed/gyro/boundary at 36..44, then span and tilt,
// then inward/envelope/accel at 54..62). A shared sub-struct cannot be
// non-contiguous, so the craft slots are now gathered into one tail. Legal
// inside this format break, and M2 genomes retrain across it regardless.
//
// Also folded in: DIST_TO_BOUNDARY_ALONG_VEL is now just DIST_TO_BOUNDARY. The
// two names described the SAME quantity computed by the SAME function — M1's
// gather calls autoc::eval::distanceToBoundary along velocity too — and two
// names for one thing is the hazard this refactor exists to retire.
//
// M2 has NO direct distance and NO direct bearing to the target: range is
// inferred from SPAN (wider = closer), which is why span and its rate carry
// what DIST_*/CLOSING_RATE carry in M1. That is the whole M1↔M2 difference —
// M1 is TOLD where the target is; M2 must infer it from two points of light.
// ----------------------------------------------------------------------------
enum class TrackerInput : uint16_t {
    BEACON_L_X_TM5 = 0, BEACON_L_X_TM4, BEACON_L_X_TM3, BEACON_L_X_TM2, BEACON_L_X_TM1, BEACON_L_X_NOW,
    BEACON_L_Y_TM5,     BEACON_L_Y_TM4, BEACON_L_Y_TM3, BEACON_L_Y_TM2, BEACON_L_Y_TM1, BEACON_L_Y_NOW,
    BEACON_L_CEP_TM5,   BEACON_L_CEP_TM4, BEACON_L_CEP_TM3, BEACON_L_CEP_TM2, BEACON_L_CEP_TM1, BEACON_L_CEP_NOW,
    BEACON_R_X_TM5,     BEACON_R_X_TM4, BEACON_R_X_TM3, BEACON_R_X_TM2, BEACON_R_X_TM1, BEACON_R_X_NOW,
    BEACON_R_Y_TM5,     BEACON_R_Y_TM4, BEACON_R_Y_TM3, BEACON_R_Y_TM2, BEACON_R_Y_TM1, BEACON_R_Y_NOW,
    BEACON_R_CEP_TM5,   BEACON_R_CEP_TM4, BEACON_R_CEP_TM3, BEACON_R_CEP_TM2, BEACON_R_CEP_TM1, BEACON_R_CEP_NOW,
    // ----- 032 phase-1 derived perceptual features (36..44) -----
    BEACON_PAIR_SPAN_TM5, BEACON_PAIR_SPAN_TM4, BEACON_PAIR_SPAN_TM3,
    BEACON_PAIR_SPAN_TM2, BEACON_PAIR_SPAN_TM1, BEACON_PAIR_SPAN_NOW,
    SPAN_RATE,
    TARGET_TILT_SIN,
    TARGET_TILT_COS,
    // ----- 038 FR-P0H (A) target-lost cue (45) — tracker-only -----
    // (038 US3, 2026-07-05: EXIT_DIR_SIN/COS removed — redundant with the beacon
    //  history inside the 0.8 s window, stale beyond it; low-value hand-built cue.)
    TIME_SINCE_SEEN,
    // ----- CraftCommonInputs (46..69) — shared tail, identical to PathgenInput
    QUAT_W, QUAT_X, QUAT_Y, QUAT_Z,
    AIRSPEED,
    GYRO_P_TM2, GYRO_P_TM1, GYRO_P,
    GYRO_Q_TM2, GYRO_Q_TM1, GYRO_Q,
    GYRO_R_TM2, GYRO_R_TM1, GYRO_R,
    ACCEL_X, ACCEL_Y,
    ACCEL_Z_TM2, ACCEL_Z_TM1, ACCEL_Z,
    BOUNDARY_CLOSURE_RATE,
    DIST_TO_BOUNDARY,
    INWARD_BODY_X, INWARD_BODY_Y, INWARD_BODY_Z,
    COUNT
};

constexpr SensorInputMeta kTrackerInputMeta[] = {
    {"BEACON_L_X_TM5", "blX-5", 7},   {"BEACON_L_X_TM4", "blX-4", 7},   {"BEACON_L_X_TM3", "blX-3", 7},
    {"BEACON_L_X_TM2", "blX-2", 7},   {"BEACON_L_X_TM1", "blX-1", 7},   {"BEACON_L_X_NOW", "blX0",  7},
    {"BEACON_L_Y_TM5", "blY-5", 7},   {"BEACON_L_Y_TM4", "blY-4", 7},   {"BEACON_L_Y_TM3", "blY-3", 7},
    {"BEACON_L_Y_TM2", "blY-2", 7},   {"BEACON_L_Y_TM1", "blY-1", 7},   {"BEACON_L_Y_NOW", "blY0",  7},
    {"BEACON_L_CEP_TM5", "blC-5", 7}, {"BEACON_L_CEP_TM4", "blC-4", 7}, {"BEACON_L_CEP_TM3", "blC-3", 7},
    {"BEACON_L_CEP_TM2", "blC-2", 7}, {"BEACON_L_CEP_TM1", "blC-1", 7}, {"BEACON_L_CEP_NOW", "blC0",  7},
    {"BEACON_R_X_TM5", "brX-5", 7},   {"BEACON_R_X_TM4", "brX-4", 7},   {"BEACON_R_X_TM3", "brX-3", 7},
    {"BEACON_R_X_TM2", "brX-2", 7},   {"BEACON_R_X_TM1", "brX-1", 7},   {"BEACON_R_X_NOW", "brX0",  7},
    {"BEACON_R_Y_TM5", "brY-5", 7},   {"BEACON_R_Y_TM4", "brY-4", 7},   {"BEACON_R_Y_TM3", "brY-3", 7},
    {"BEACON_R_Y_TM2", "brY-2", 7},   {"BEACON_R_Y_TM1", "brY-1", 7},   {"BEACON_R_Y_NOW", "brY0",  7},
    {"BEACON_R_CEP_TM5", "brC-5", 7}, {"BEACON_R_CEP_TM4", "brC-4", 7}, {"BEACON_R_CEP_TM3", "brC-3", 7},
    {"BEACON_R_CEP_TM2", "brC-2", 7}, {"BEACON_R_CEP_TM1", "brC-1", 7}, {"BEACON_R_CEP_NOW", "brC0",  7},
    {"BEACON_PAIR_SPAN_TM5", "spn-5", 7}, {"BEACON_PAIR_SPAN_TM4", "spn-4", 7},
    {"BEACON_PAIR_SPAN_TM3", "spn-3", 7}, {"BEACON_PAIR_SPAN_TM2", "spn-2", 7},
    {"BEACON_PAIR_SPAN_TM1", "spn-1", 7}, {"BEACON_PAIR_SPAN_NOW", "spn0",  7},
    {"SPAN_RATE",            "dspn",  7},
    {"TARGET_TILT_SIN",      "tltS",  7},
    {"TARGET_TILT_COS",      "tltC",  7},
    {"TIME_SINCE_SEEN",      "tSee",  7},
    CRAFT_COMMON_INPUT_META,
};

static_assert(static_cast<size_t>(TrackerInput::COUNT) ==
              sizeof(kTrackerInputMeta) / sizeof(SensorInputMeta),
              "TrackerInput enum count must match kTrackerInputMeta length");
static_assert(static_cast<int>(TrackerInput::COUNT) == 70,
              "TrackerInput::COUNT must equal 70 (46 M2 target representation + "
              "24 CraftCommonInputs). History: 58 pre-041; 63 at 041 US4; 66 at "
              "041 P2-2; 74 at 044; 70 at 046 (-SPECIFIC_ENERGY -SCORE_GRAD_X/Y/Z)");

// 030 M6d — Tracker-mode NN input storage struct (FR-006 + FR-016).
//
// CONSTITUTIONAL NOTE -- SERIALIZATION CONTRACT
// Field declaration order IS the on-disk byte order for cereal, data.dat,
// nn2cpp, and analysis tooling. Reordering fields is a format-breaking
// change. DO NOT add padding or non-float members. Layout MUST match
// TrackerInput enum order so reinterpret_cast<float*>(&trackerInputs)
// agrees with enum-indexed access for the NN forward pass + the data.dat
// header walk via kTrackerInputMeta.
//
// Time samples: [-0.8s, -0.4s, -0.2s, -0.1s, -0.05s, now] — kNNHistoryLagsMsec
// (t10 0.8 s log-spaced lags; slot names are lag-slot indices).
struct TrackerInputs {  // raw-ok: NN-byte-format struct, all members fp32 by xiao-firmware-locked contract
    // ----- M2 TARGET REPRESENTATION (46 slots) -----
    float beacon_l_x[6];     // raw-ok: NN-byte-format buffer (per Principle VI whitelist: NN-byte-format buffers)
    float beacon_l_y[6];     // raw-ok: NN-byte-format buffer
    float beacon_l_cep[6];   // raw-ok: NN-byte-format buffer
    float beacon_r_x[6];     // raw-ok: NN-byte-format buffer
    float beacon_r_y[6];     // raw-ok: NN-byte-format buffer
    float beacon_r_cep[6];   // raw-ok: NN-byte-format buffer

    // ----- 032 PHASE 1 — derived perceptual features (046-t2 log-span) -----
    // beacon_pair_span: 046-t2 log10-encoded great-circle angular separation
    // (`encode_log_span`: 0.0 when unavailable/blind/<SeparationMinResolvablePx,
    // `log10(max(span_rad, 0.010) / 0.010)` when resolvable). Every range
    // doubling shifts by exactly -0.301; Gen-277 empirical std = 0.359.
    float beacon_pair_span[6];   // raw-ok: NN-byte-format buffer
    // span_rate: 046-t2 gated fractional closing rate `tanh(d(ln span)/dt / 2.0)`
    // over 200 ms lag (slot 2->5, fallback 100 ms / 50 ms immediately after lock).
    // Strictly 0.0 across 0 <-> valid gating transitions (kills +/-27 rad/s spikes).
    float span_rate;             // raw-ok: NN-byte-format buffer
    // target_tilt encoded as (sin θ, cos θ) where θ = atan2(y_r-y_l, x_r-x_l)
    // over bearings. θ = 0 ⇔ port→starboard line is horizontal in image plane (chase
    // and target wings level relative). Substituted to (0, 1) per-tick when
    // CEP-gated OR when beacon pair is geometrically degenerate (<1e-4 rad).
    float target_tilt_sin;       // raw-ok: NN-byte-format buffer
    float target_tilt_cos;       // raw-ok: NN-byte-format buffer
    // 038 FR-P0H (A) target-lost cue — TRACKER-ONLY, hence part of the target
    // representation and not of CraftCommonInputs. Stateful (held/decaying),
    // reset per scenario/engage in the stepper.
    float time_since_seen;   // raw-ok: NN-byte-format buffer — tanh(ticks_lost·scale), [0,1); 0 = visible now

    // ----- CRAFT STATE (24 slots) — one definition, shared with NNInputs -----
    // The RNN receives identical input channels in both modes; only the SOURCE
    // of a channel may differ (see CraftCommonInputs for which, and why).
    CraftCommonInputs common;
};

static_assert(sizeof(TrackerInputs) == 70 * sizeof(float),
              "TrackerInputs layout must be contiguous float[70] with no padding "
              "(46 M2 target representation + 24 CraftCommonInputs; 74 before 046)");
static_assert(alignof(TrackerInputs) == alignof(float),
              "TrackerInputs must be float-aligned for matrix multiply");
static_assert(static_cast<int>(TrackerInput::COUNT) ==
              sizeof(TrackerInputs) / sizeof(float),
              "TrackerInputs struct size must match TrackerInput::COUNT");
static_assert(offsetof(TrackerInputs, common) == 46 * sizeof(float),
              "CraftCommonInputs must start at slot 46 in TrackerInputs");
static_assert(static_cast<int>(TrackerInput::QUAT_W) ==
              static_cast<int>(TrackerInput::COUNT) - NN_COMMON_INPUT_COUNT,
              "The CraftCommonInputs block must be the LAST NN_COMMON_INPUT_COUNT slots of "
              "TrackerInput, exactly as it is of PathgenInput");

// ⚠️ The one assertion that pins the two enums' shared tails to each other.
// The structs are one definition; the enums are two, and nothing else stops
// them drifting apart. If they do, each mode reads the other's slot meanings
// and every resulting value looks entirely plausible.
static_assert(
    static_cast<int>(TrackerInput::INWARD_BODY_Z) - static_cast<int>(TrackerInput::QUAT_W) ==
    static_cast<int>(PathgenInput::INWARD_BODY_Z) - static_cast<int>(PathgenInput::QUAT_W),
    "PathgenInput and TrackerInput must lay out CraftCommonInputs identically");

// ============================================================================
// 044 FR-016 (c) — INPUT-LAYOUT SIGNATURE, derived from the metadata tables.
// ----------------------------------------------------------------------------
// FNV-1a 64 over each slot's ENUM NAME (SensorInputMeta::name, e.g. "GYRO_Q") —
// the canonical identifier; display names are cosmetic — followed by a NUL
// separator, in slot order, then the layout version as 4 little-endian bytes. It travels with every
// artifact that is only meaningful against ONE layout — the NN01 genome file,
// the nn2cpp-generated firmware (static_assert) and the flight-log header — so a
// genome, firmware or log from a different layout fails loudly, INCLUDING a
// same-count reorder that every count check passes. Decoders that only have the
// names (the flight log carries them) can recompute it. Changing a slot name,
// the order or kNNHistoryLayoutVersion changes the signature: that is the point.
// ============================================================================
constexpr size_t kNNSlotNameLen = 24;  // flight-log slot-name field (23 chars + NUL)

constexpr uint64_t nnLayoutSignature(const SensorInputMeta* meta, size_t n, uint32_t version) {
    uint64_t h = 0xcbf29ce484222325ull;
    for (size_t i = 0; i < n; ++i) {
        for (const char* p = meta[i].name; *p != '\0'; ++p) {
            h ^= static_cast<uint8_t>(*p);
            h *= 0x100000001b3ull;
        }
        h ^= 0u;                       // NUL separator ("ab"+"c" != "a"+"bc")
        h *= 0x100000001b3ull;
    }
    for (int b = 0; b < 4; ++b) {
        h ^= static_cast<uint8_t>((version >> (8 * b)) & 0xFFu);
        h *= 0x100000001b3ull;
    }
    return h;
}

constexpr bool nnSlotNamesFit(const SensorInputMeta* meta, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        size_t len = 0;
        for (const char* p = meta[i].name; *p != '\0'; ++p) ++len;
        if (len >= kNNSlotNameLen) return false;
    }
    return true;
}

constexpr uint64_t kNNInputLayoutSignature = nnLayoutSignature(
    kPathgenInputMeta, static_cast<size_t>(PathgenInput::COUNT), kNNHistoryLayoutVersion);
constexpr uint64_t kTrackerInputLayoutSignature = nnLayoutSignature(
    kTrackerInputMeta, static_cast<size_t>(TrackerInput::COUNT), kNNHistoryLayoutVersion);

static_assert(nnSlotNamesFit(kPathgenInputMeta, static_cast<size_t>(PathgenInput::COUNT)) &&
              nnSlotNamesFit(kTrackerInputMeta, static_cast<size_t>(TrackerInput::COUNT)),
              "every slot (enum) name must fit the flight log's kNNSlotNameLen-byte name field");
