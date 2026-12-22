#ifndef CONFIG_MANAGER_H
#define CONFIG_MANAGER_H

#include <string>
#include <vector>
#include <iostream>
#include <memory>
#include <cstdint>

#include "autoc/eval/aircraft_state.h"  // SIM_TIME_STEP_MSEC (cadence master)
#include "autoc/eval/beacon_config.h"   // kBeaconMountY (F-07 default pin)

// Forward declarations
namespace Aws { namespace S3 { class S3Client; } }

// Unified configuration parsed from autoc.ini via inih INIReader.
struct AutocConfig {
    // --- Evolution ---
    int populationSize = 500;
    int numberOfGenerations = 50;
    double crossoverProbability = 90.0;
    double creationProbability = 5.0;
    int tournamentSize = 7;
    double swapMutationProbability = 5.0;
    int addBestToNewPopulation = 1;

    // --- NN-specific ---
    double nnMutationSigma = 0.1;
    double nnCrossoverAlpha = -1.0;
    double nnSigmaFloor = 0.0;       // Minimum mutation sigma (0 = disabled)
    double nnWeightDecay = 0.003;    // 045 Phase 0d: L2 decay applied in nn_gaussian_mutation only (never on elites)
    std::string nnWeightFile = "nn_weights.dat";
    std::string nnInitMethod = "xavier";

    // --- Simulation ---
    // 037 T001 -- control-loop cadence (ms). Single source of truth for the
    // NN/sensor interval, read from .ini (NOT the AUTOC_EVAL_INTERVAL_MSEC env
    // var per feedback_cli_over_env_vars). Defaults like every other knob -- a
    // missing key is NOT a fail-loud here: the value is auto-printed at
    // startup (AUTOC_CONFIG_FIELDS), so a defaulted cadence is auditable in the
    // log, not silent. 037 T017: the default tracks the compile-time master
    // SIM_TIME_STEP_MSEC (was a literal 100, which broke every defaulted
    // config at the 20 Hz flip). config.cc DOES fail-loud if an explicit .ini
    // value != SIM_TIME_STEP_MSEC -- the two must move together when
    // retraining at a new rate. Threaded to the crrcsim worker via WorkerInit
    // priming (workers have no ConfigManager). Per contracts/cadence-config.md
    // + research.md R6.
    int controlIntervalMsec = SIM_TIME_STEP_MSEC;
    // 045 latency/jitter parity upgrade: end-to-end MSP+NN compute latency
    // (Article 1 flight measured 24.3 ± 6.1 ms at 115200 baud). Safe compiled
    // defaults (10 ms, 0 jitter) match pre-upgrade behavior; production .inis
    // set 25 / 6.0. Threaded to workers via WorkerInit.
    int computeLatencyMsec = 10;
    double computeLatencyJitterSigmaMsec = 0.0;
    int simNumPathsPerGen = 1;
    std::string generatorMethod = "classic";
    int evalThreads = 1;
    std::string workerProgram = "./scripts/crrcsim.sh";
    unsigned short workerPortOverride = 0;

    // --- S3 ---
    std::string s3Bucket = "autoc-storage";
    std::string s3Profile = "default";

    // --- Eval mode ---
    int evaluateMode = 0;

    // --- Scenarios ---
    int windScenarioCount = 1;
    // 043 T008a (FR-058) — pre-run regiment gate. When > 0, autoc FATALs if
    // paths × winds != this value, so a silent regiment bump (e.g. WindScenarios
    // edited) cannot reach a 27 h bake. 0 = disabled (other experiments are
    // free to vary the regiment). 043's autoc.ini pins it at 294 (6 × 49).
    int expectedScenarioCount = 0;
    int randomPathSeedB = 67890;
    int randomPathSeedA = 12345;                 // 043 T100 -- second random course (slot 3 when AeroStandardPath3=randomA)
    std::string aeroStandardPath3 = "fortyFive"; // 043 T100 -- "fortyFive" (historical) | "randomA"
    // 034 FR-011 — int64_t (not int) so the operator can paste a logged
    // `effectiveMasterSeed` (uint64-surfaced, may exceed 2^31-1; `time(NULL)`
    // does after 2038) into `Seed=N` and reproduce the run without truncation.
    // -1 = wall-clock auto-seed. Widening preserves the value (and thus the
    // PRNG sequence) for every in-range seed.
    int64_t seed = -1;

    // --- Demetic grouping (scenario assignment) ---
    int demeticGrouping = 0;
    int demeSize = 100;
    double demeticMigProbability = 0.0;

    // --- Entry and wind direction variations ---
    int enableEntryVariations = 0;
    int enableWindVariations = 0;
    // 037 servo v2 — in-FDM servo model master switch (PWM latch + slew).
    // 0/1 like every enable knob; lets the t8 (off, 10 Hz confirm) / t9 (on,
    // servo-v2) A/B pair differ by ini only, no rebuild. The per-scenario
    // craft draws (incl. PWM phase) run regardless so toggling never shifts
    // PRNG draw order.
    int servoModelEnabled = 0;
    int enableRabbitSpeedVariations = 0;
    // 037 T006 -- entry-envelope tighten. The Gaussian draw is clamped to
    // +/-kGaussianSigmaClamp (2.5) sigma (scenario_prng.h), so these sigmas set
    // the HARD limit at 2.5 sigma: cone 18 deg -> 45 deg max half-angle;
    // speed 0.06 -> 15% max delta. Enforces the 45 deg / 15% envelope we agreed
    // (was 30 deg / 10%). Folds into the Phase-A retrain (T026); t6 baseline
    // keeps the old 30/0.1 in its eval inis.
    double entryConeSigma = 18.0;     // degrees: half-angle of nose direction cone (2.5sigma = 45 deg)
    double entryRollSigma = 22.5;     // degrees: roll around body axis
    double entrySpeedSigma = 0.06;    // fraction (2.5sigma = 15% speed delta)
    double windDirectionSigma = 45.0;
    // 043 t4 T087/T087a/T087b/T088 -- wind envelope; ALL default OFF (no change)
    double windSpeedMinMps = -1.0;        // <0 = OFF; else per-scenario uniform [min,max] m/s, ramped
    double windSpeedMaxMps = -1.0;
    double windTurbIntensityMin = 1.0;    // multiplier on T_Wind::turbulence; 1/1 = OFF
    double windTurbIntensityMax = 1.0;
    double windGustLengthScaleMin = 1.0;  // multiplier on Dryden L_u/L_v/L_w; 1/1 = OFF
    double windGustLengthScaleMax = 1.0;
    double thermalStrengthScaleMin = 1.0; // multiplier on arena-thermal strength; 1/1 = OFF
    double thermalStrengthScaleMax = 1.0;
    int    thermalCountMax = 0;           // 0 = keep autoc_config.xml count_max

    // --- Entry position variations ---
    double entryPositionRadiusSigma = 0.0;
    double entryPositionAltSigma = 0.0;

    // --- 034 US4 craft variations (per-scenario airframe parameter draws) ---
    // EnableCraftVariations is the macro-level disable (parallels
    // EnableEntry/Wind/RabbitSpeed). When 0, the craft-class PRNG is still
    // advanced (draw-and-discard semantics) but the drawn deltas are zeroed
    // before being written into ScenarioMetadata — same dataflow as
    // enableEntry=0. Sigma=0 is a finer-grained no-op on a single axis.
    //
    // Defaults mirror the entry/wind pattern: enable flag = 0 (off until
    // operator opts in via ini) but sigma values are SENSIBLE non-zero
    // numbers so that a missing-from-ini key still produces meaningful
    // diversity instead of a silent no-op. Per-class units:
    //   craftCGSigma         dimensionless (chord-fraction / MAC units —
    //                        not meters: CRRCSim's CG_arm in XML is
    //                        dimensionless, e.g. hb1_streamer = 0.28)
    //   craftDragSigma       fractional multiplier on CD_prof (0.05 = ±5%)
    //   craftTrimSigma       rad — Cm_0 trim Gaussian sigma
    //   craftThrustSigma     fractional multiplier on engine thrust
    //   craftPitchEffSigma   fractional multiplier on Cm_de/CL_de
    //   craftRollEffSigma    fractional multiplier on Cl_da
    //
    // 037 actuator-dynamics craft axes (DYNAMICS, not fractional multipliers
    // like the six above -- each is a nominal physical CENTER plus a Gaussian
    // delta, then clamped to a positive physical range at the draw site so the
    // time constants never go non-positive). These set the per-scenario
    // slew_servo / tau_thrust used by the inputdev_autoc actuator filter
    // (servo slew, thrust lag) instead of the nominal constants:
    //   craftServoSlewSigma  /second  -- servo slew-rate-limit sigma (autoc
    //                        [-1,1] command units/s); center ≈24.2, clamp [16,32]
    //   craftThrustTauSigma  seconds  -- thrust first-order lag time constant
    //                        sigma; center 0.150 s, clamped [0.050, 0.300]
    // (servo first-order tau removed 2026-06-12 — v2 has no lag term.)
    int enableCraftVariations = 0;
    // 040 US6 — camera variation. A new CLASS in the existing variation
    // pipeline, mirroring craft: enable flag + sigmas, drawn parent-side,
    // recorded raw in ScenarioMetadata, NOT ramped (scenario_meta_apply.h
    // already decided that: camera is diversity, not difficulty).
    //
    // PRINCIPLE VI: every `double` below is `// raw-ok:` as a BLOCK, on the
    // `cepGateThreshold` precedent — ini-loaded config-struct fields, inih
    // returns double, and each is cast to gp_scalar at the CameraSigmas
    // boundary in src/autoc.cc.
    int enableCameraVariations = 0;
    // Sigmas express the ENVELOPE through the pipeline-wide 2.5-sigma truncation
    // in ClassPRNG::nextGaussian, same convention as entryConeSigma.
    // 2026-08-03 (t3): 8.0 → 0.8 after the 20° bake capped hard — see the ini
    // for the evidence. 2° keeps the random draw so the plumbing stays
    // exercised, making the next run a diagnostic rather than a retreat.
    double cameraBoresightSigmaDeg = 4.0;        // M  yaw+pitch; 2.5σ = 10 deg
    double cameraRollSigmaDeg = 4.0;             // M  HIGHEST-IMPACT (biases tilt 1:1); 2.5σ = 10 deg
    // PER-AXIS: the bond face is the wing LE, so tolerance is not isotropic.
    double cameraMountTranslationSigmaX = 0.0020; // M  2.5σ = ±5 mm  (into/out of the face)
    double cameraMountTranslationSigmaY = 0.0040; // M  2.5σ = ±10 mm (spanwise, loosest)
    double cameraMountTranslationSigmaZ = 0.0012; // M  2.5σ = ±3 mm  (vertical, tightest)
    double cameraWingThicknessSigmaM = 0.0008;   // A  folded foam board is variable
    // DEFERRED (operator 2026-08-02): emitter stays perfect until the lens +
    // bandpass field tests pin SignalAmbientKnee. Plumbed, held at zero.
    double cameraAmbientSigmaFrac = 0.0;         // A
    // 038 T001 — member-level hull-crash penalty (M2 safety experiment). When on,
    // a member's per-scenario tracking `score` is multiplied by factor^(#hull-strike
    // scenarios) before fitness/selection, so a crasher's tracking advantage
    // collapses (score is negative-lower-better; ×<1 → toward 0 = worse). Penalizes
    // the score axis only; energy untouched. Default off ⇒ bit-identical to pre-038.
    int enableHullCrashPenalty = 0;
    double hullCrashPenaltyFactor = 0.5;   // rare hull strikes: factor^(K_hull·scale), scale=variationScale ramp (t14 tracker = 0.75)
    double oobCrashPenaltyWeight = 0.0;    // common OOB: smooth decay exp(−weight·scale·K_oob/N), curriculum-ramped, never clamps; 0 = off
    // 046 Layout v5 — EnablePredictorHead retired with aux outputs[3..6].
    // 045 Phase 0d — conditional composite control-effort tie-break inside every
    // tracking lexicase case (replaces 043 EnableExcessRotationAxis /
    // ExcessRotationAxisMode cleanly; excess_rotation stays logged in #NNGen).
    bool controlEffortTiebreak = true;
    double controlEffortSlewTau = 2.0;         // τ_s (τ_s² = 4.0) weighting Δy_pt² + Δy_rl² + Δu_th² (post-expo y)
    double inavRcExpo = 65.0;                  // INAV ACRO rc_expo [0..100] % (matches hb1_streamer.xml & inav-hb1.cfg)
    double lexicographicElitismBand = 0.005;   // 0.5% of |best_raw_score| for calm-elite tie-break
    // 046 M2 population & calmness tuning (t5 wrap):
    //   - lexicaseStandaloneEnergy: true = M1 legacy (50% standalone energy_score cases);
    //     false = M2 glider-free (energy_score runs only as a conditional tie-break inside
    //     tracking score cases, after control_effort, so zero-tracking gliders never win).
    //   - lexicaseScoreEpsScale: multiplier on tracking-score MAD epsilon (> 0; 1.0 = legacy,
    //     1.5 widens sparse M2 score tie-break entry so control_effort votes on ~50% of picks).
    //   - nnMultiScaleMutation: when true, mutation-only offspring sample multi-scale sigma
    //     (35% fine 0.35x, 50% nominal 1.0x, 15% jump 1.5x) to prevent self-adaptive sigma lock-in.
    bool lexicaseStandaloneEnergy = true;
    double lexicaseScoreEpsScale = 1.0;
    bool nnMultiScaleMutation = false;
    // 038 t7 — tracker-only: derive the CHASE's per-scenario variation seed
    // from the M1 SOURCE's recorded scenarioSeed instead of a fresh M2 seed, so
    // the chase flies the SAME realized wind/thermal/gust + entry + craft +
    // crash-hull the source (target) flew (all classes derive from scenarioSeed
    // via deriveClassSubSeeds). NN mutation + future camera stay on the M2 seed.
    // 0 = independent M2 draws (t6 behavior); 1 = share the source's airspace.
    // Requires the source list to be 1:1 with the scenario seed table (full
    // path×wind set, no subset) — loud-fail guard enforces it.
    int trackerChaseUseSourceScenarioSeed = 0;
    double craftCGSigma = 0.02;        // ~±7% MAC at hb1_streamer CG_arm=0.28
    double craftDragSigma = 0.05;      // ±5% CD_prof
    double craftTrimSigma = 0.02;      // ±1.15° pitch trim
    double craftThrustSigma = 0.05;    // ±5% maxThrust
    double craftPitchEffSigma = 0.05;  // ±5% pitch authority
    double craftRollEffSigma = 0.05;   // ±5% roll authority
    double craftServoSlewSigma = 4.0;    // /s, servo slew sigma (autoc [-1,1] units, center ≈24.2)
    double craftThrustTauSigma = 0.060;  // s, thrust lag tau sigma (center 0.150s)
    // 043 US5 -- IMU imperfection + pitch-damping craft axes (append; draw order
    // frozen). One sigma per GROUP; 2.5σ is the intended physical limit via the
    // pipeline-wide nextGaussian truncation (no bespoke clips). The FDM feeds the
    // SAME IMU to INAV's rate feedback and the policy's observation, so these
    // rotate/scale/bias both loops consistently (contracts/craft-imu-axes.md).
    double craftImuMisalignSigma = 2.0;  // deg;      2.5σ = ±5° foam-tape IMU mount
    double craftGyroScaleSigma   = 0.02; // fraction; 2.5σ = ±5% gyro cal tolerance
    double craftAccelScaleSigma  = 0.02; // fraction; 2.5σ = ±5% accel cal tolerance
    double craftAccelBiasSigma   = 0.04; // g; from 041-t7 audit (accel_y ~1.7σ; provisional on acc_1G scale)
    double craftCmQSigma         = 0.6;  // Cm_q width; 043 t6: center -1.0, clamp [-2.0,-0.2] (2.5σ reaches the clamps)
    double craftClPSigma         = 0.10; // 044 FR-006: roll damping Cl_p width; center -0.36 (~3 Hz roll corner), clamp [-0.60,-0.18]
    // 045 gyro-bias + compass-yaw parity upgrade (drawn worker-side from
    // ClassSubSeeds::simNoise so craft PRNG stream is untouched). Safe compiled
    // defaults (0.0, 0.0); production .inis set 0.6 deg/s and 4.0 deg.
    double craftGyroBiasSigmaDps   = 0.0; // deg/s, 3-axis gyro zero-rate bias (NN + ACRO)
    double craftCompassYawSigmaDeg = 0.0; // deg, world-Z heading offset (qObs only)

    // --- 044 FR-011: explicit evaluation strength ---
    // -1 = evaluate at the variation_scale stored in the weights file (the
    // pre-044 behaviour); 0..1 overrides it, so genomes saved at different ramp
    // steps can be judged in ONE environment. Validated at startup
    // (evalVariationScaleValid); ignored outside eval mode.
    double evalVariationScale    = -1.0;

    // --- Variation landscape ramp ---
    int variationRampStep = 0;

    // --- Selection strategy (015) ---
    std::string selectionMode = "sum";  // "sum", "minimax", "lexicase"
    // 035 FR-003 — lexicase epsilon scaling: "constant" (legacy fixed 0.5) or
    // "mad" (MAD-relative per-scenario). Declared now; MAD impl lands in US1.
    std::string lexicaseEpsilonMode = "constant";

    // --- Fitness: point-accumulation scoring (022 conical surface -> 045 Phase 0d Unified Surface 2) ---
    double fitDistScaleBehind = 5.0;     // Distance scale around goal peak (m; S2B = 5.0, S2A = 4.5)
    double fitDistScaleAhead = 2.0;      // Ahead-of-goal distance scale (m; S2B = 2.0, S2A = 1.0)
    double fitConeAngleDeg = 45.0;       // Angular excess half-decay (deg; S2B = 45, S2A = 30)
    double fitCoreRadius = 0.0;          // 045 Phase 0d: flat-top core radius d_core (m; 0 = S2B smooth dome, 1 = S2A flat ball)
    double fitApexOffset = 0.5;          // 045 Phase 0d: apex offset a_apex ahead of rabbit/target (m, > 0)
    double fitGoalAlong = -3.0;          // 045 Phase 0d: along-track goal peak offset a_goal (m, <= 0; -3.0 = 3 m behind)
    double fitCoreAngleDeg = 0.0;        // 045 Phase 0d: flat-top angular core θ_core (deg; 0 = S2B, 15 = S2A)
    double fitStreakThreshold = 0.5;     // Min stepPoints to maintain streak
    double fitStreakRampSec = 5.0;       // Seconds to reach max multiplier
    double fitStreakMultiplierMax = 5.0; // Maximum streak multiplier
    double fitStreakDecayRatio = 4.0;    // 045 Phase 0d: asymmetric leaky streak decay (-4/tick out vs +1/tick in)

    // --- 041 US4: envelope occupancy + specific-force inputs ---
    // Ablation gates, so the T068 matrix can turn each half off without a
    // rebuild. Default ON: they are what the feature exists to test.
    int enableAccelInputs = 1;           // ACCEL_X/Y/Z populated
    double accelScaleG = 8.0;            // must match kAccelScale_g (nn_inputs.h)
    // M2 direct-perception envelope estimator (FR-018b). Reserved: read by
    // gather_tracker_inputs only. In-envelope ⇔ both beacons CEP-visible AND
    // pair separation within [lo, hi] AND pair centroid within the radius.
    double envelopeSpanLo = 0.02;        // rad, pair span lower bound (far edge)
    double envelopeSpanHi = 0.35;        // rad, pair span upper bound (near edge)
    double envelopeCentroidRadius = 0.5; // rad, max pair-centroid offset from boresight

    // --- Variable rabbit speed ---
    double rabbitSpeedNominal = 16.0;
    double rabbitSpeedSigma = 0.0;
    double rabbitSpeedMin = 8.0;
    double rabbitSpeedMax = 25.0;
    double rabbitSpeedCycleMin = 0.5;
    double rabbitSpeedCycleMax = 5.0;

    // === 030 TRACKER MODE (FR-011 + FR-019) =============================
    // Mode dispatch — "pathgen" (default, original autoc.ini behavior) or
    // "tracker" (this file launches tracker-mode training against a
    // recorded source dmp). All `tracker*` / `crashHull*` / `arena*` /
    // `camera*` / `beacon*` fields below are inert when mode == "pathgen".

    std::string mode = "pathgen";

    // --- Tracker source dmp + scenario subset (FR-001 + FR-011) ---
    // S3 key form: "<run-id>/gen<N>.dmp" (resolved against `trackerSourceBucket`),
    // or absolute / relative local file path for offline-test convenience.
    std::string trackerSourceRun;
    // Bucket holding the source dmp. 035: M2 tracks an M1 run, so the source lives
    // in autoc-m1 while M2 output goes to s3Bucket (autoc-m2). Required in tracker
    // mode; NO fallback to s3Bucket (M2-era no-silent-default policy).
    std::string trackerSourceBucket;
    // Comma-separated path-variant indices (e.g. "0,1,2,3,4,5"). Empty = all.
    std::string trackerPathSubset;
    // Comma-separated wind-variant indices (e.g. "0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19").
    // Empty = all. Cross-product with TrackerPathSubset per FR-011.
    std::string trackerWindSubset;

    // --- Tracker fitness: trail rabbit (FR-008 + FR-008a + R10) ---
    double trailDistance = 3.048;          // m; 10 ft per FR-008
    double lowSpeedTrailThreshold = 2.0;   // m/s; below ⇒ nose-trail per R10
    double lowSpeedTrailHysteresis = 0.5;  // m/s; ±band around threshold

    // --- Tracker fitness: crash hull (FR-008b + R3) ---
    // Shape: "SPHERE" only in v1; "AABB_HB1"/"MESH_AIRFRAME" reserved.
    std::string crashHullShape = "SPHERE";
    double crashHullRadius = 1.0;           // m
    // 030 M11.preA.3 (2026-05-10): replaced 4-param ramp curriculum with a
    // single fixed Bernoulli probability per NN tick (10Hz). The ramp added
    // determinism risk (per-gen state) and made debugging awkward. Fixed
    // probability ⇒ deterministic per (scenario, gen) given the scenarioSeed-derived rabbit-class PRNG.
    // 0.10 default = ~"50% chance of dying within 7 ticks (~0.7s) inside
    // hull" → strong incentive to keep target outside the 1m sphere.
    double crashHullProbability = 0.10;

    // --- Tracker arena (FR-016) ---
    double flightArenaRadius = 70.0;        // m horizontal
    // 041 P2-3 — ONE arena for BOTH modes and BOTH sides (operator 2026-08-18:
    // *"Should be the same for both. 70m radius. Hat of perhaps 10 (bottom of
    // cyl) top at 100m above bottom is fine."*). The entry / arm point sits at
    // 55 m AGL = −SIM_INITIAL_ALTITUDE — 30 m above the deck, NOT the centre — which is
    // what makes resolveEngageArena an identity on the virtual arena.
    // ⛔ Moving floor or ceiling without moving SIM_INITIAL_ALTITUDE breaks that
    // — arena_tests.cc pins the relationship.
    double flightArenaFloorAGL = 25.0;      // m AGL hard deck = arm − 30 (asymmetric band)
    double flightArenaCeilingAGL = 105.0;   // m AGL ceiling = arm + 50 (asymmetric band)

    // --- Camera config (FR-003) ---
    int cameraCount = 1;
    // 040 T029 — the sensor grid is the ONLY resolution input; FOV is derived
    // as pixels × deg/px, so field and resolution cannot disagree. The former
    // CameraFOVHorizontalDeg / CameraFOVVerticalDeg keys are retired: they let
    // a config declare a field its own grid contradicted.
    // 320 × 200 @ 0.304°/px ⇒ 97.3° H × 60.8° V. All three now MEASURED, not
    // assumed: 041 T041d takes them from 031's 2026-08-16 ruled-mat calibration
    // of the flight optic (1.8 mm fisheye on OV9281 — equidistant confirmed,
    // 0.076°/px native, 95° × 61° by tape). The sim grid is that sensor binned
    // 4×, so grid AND pitch both trace to hardware. Full derivation and the
    // retired-estimate history in include/autoc/eval/camera_config.h.
    int cameraPixelsH = 320;      // the grid the sensor delivers (4x bin of 1280); 320 x 0.304 = 97.3 H
    int cameraPixelsV = 200;   // 041 T041a: 240 → 200 (1.6 aspect). See camera_config.h.
    double cameraDegPerPixel = 0.304;  // raw-ok: ini-loaded config-struct field — inih::GetReal returns double; cast to gp_scalar at the WorkerInit boundary
    // 046 FR-006 — circular image-circle half-angle clip (deg, in (0, 90]).
    // 1.26 mm flight optic = 73.5° (147° circular FOV); 1.8 mm = 90.0° (unclipped).
    double cameraMaxHalfAngleDeg = 90.0;  // raw-ok: ini-loaded config-struct field

    // 046 US3 (FR-006/FR-007) — signal fidelity mode & composable layers.
    // Constitution VII: trackerSignalMode defaults to EMPTY STRING and MUST be
    // set explicitly to PERFECT or REALISTIC in every Mode = tracker .ini.
    std::string trackerSignalMode = "";
    int signalLayerSnrQuality = 0;
    int signalLayerAcquisition = 0;
    int signalLayerRateSmear = 0;
    int signalLayerBackdropClutter = 0;
    std::string signalHoldMode = "SENTINEL";
    double signalQFixThreshold = 0.75;      // raw-ok: ini-loaded config-struct field
    double signalRateKneeDps = 35.0;        // raw-ok: ini-loaded config-struct field
    double signalRateMaxDps = 60.0;         // raw-ok: ini-loaded config-struct field
    double signalTerrainPenaltyDb = 8.0;    // raw-ok: ini-loaded config-struct field
    // 040 T017 — CameraFrameRateHz / CameraLatencyMs retired. Sensor cadence
    // follows ControlIntervalMsec (037); latency emerges from the acquisition
    // state machine (US4). See include/autoc/eval/camera_config.h.
    // 040 T043 — THE BASELINE MOUNT: wing leading edge, 8″ outboard, ~1¼″ above
    // the thrust line, on the prop-axle datum. Mirrors CameraConfig's default
    // and hb1LeadingEdgeCameraMount(); the retired (0, 0, −0.05) sat on the
    // centreline INSIDE the 6.985 cm prop radius, i.e. behind the disc.
    double cameraMountOffsetX = -0.150400;  // raw-ok: ini-loaded config-struct field (inih::GetReal → double; cast to gp_scalar at the WorkerInit boundary). 2 mm proud of the LE face
    double cameraMountOffsetY = 0.203200;   // raw-ok: ini-loaded config-struct field. 8″ outboard — clears the prop disc
    double cameraMountOffsetZ = -0.031750;  // raw-ok: ini-loaded config-struct field. ~1.25″ up (NED, +Z down ⇒ −Z is up)

    // --- Beacon config (FR-004) ---
    int beaconLeftWavelengthNm = 850;
    int beaconRightWavelengthNm = 940;
    double beaconLeftMountX = 0.0;
    double beaconLeftMountY = -0.386;       // left wingtip (body -y); matches -kBeaconMountY (beacon_config.h)
    double beaconLeftMountZ = 0.0;
    double beaconRightMountX = 0.0;
    double beaconRightMountY = +0.386;      // right wingtip (body +y); matches +kBeaconMountY (beacon_config.h)
    double beaconRightMountZ = 0.0;

    // === 032 PHASE 1 — DERIVED PERCEPTUAL FEATURES =====================
    // [DerivedFeatures] section in autoc-tracker.ini. Inert in pathgen mode
    // (no derived-feature slots in PathgenInputs). Per spec.md Q4 +
    // contracts/ini_schema.md.
    //
    // CepGateThreshold: substitute neutral values for derived features
    // when EITHER beacon's CEP at the current tick is >= this. Default
    // matches kCepSentinelThreshold (1.25) from camera_projection.h.
    double cepGateThreshold = 1.25;  // raw-ok: ini-loaded config-struct field — inih::GetReal returns double; cast to float at the eval-pipeline consumption boundary

    // === 040 US4 — SIGNAL BUDGET + ACQUISITION (FR-014..FR-020a) =========
    //
    // Every value here is a physical quantity, so every one is exposed rather
    // than baked: FR-036's calibration rehearsal (T092) requires substituting a
    // plausible alternative for each ASSUMED value and confirming NO structural
    // change is needed. A value that lives only in a C++ factory cannot be
    // rehearsed. Defaults mirror hb1SignalConfig() / hb1AcquisitionConfig() so
    // the two cannot drift, and contract_tracker_config_tests asserts every key
    // is present in all three tracker inis so a default can never silently
    // stand in for a missing key.
    //
    // PRINCIPLE VI (T065): every `double` in this block is `// raw-ok:` as a
    // BLOCK, on the `cepGateThreshold` precedent above — these are ini-loaded
    // config-struct fields, inih::GetReal returns double, and each is cast to
    // gp_scalar at the WorkerInit boundary in src/autoc.cc. The matching
    // AUTOC_CONFIG_FIELDS entries carry `double` for the same reason and must
    // agree with the field type or the X-macro will not compile.
    //
    // Classification per FR-035 — M measured, D derived, A assumed:
    double signalFluxConstant = 0.27;        // M/D  µA·m² PER EMITTER: 031 bench 1.35 (five co-aimed) ÷ 5 faces
    double signalOpticsGain = 1.0;           // A    collection optics, none fitted yet
    double signalAmbientFloor = 2.16e-5;     // A    µA — varied per scenario in US6
    double signalNoiseFloor = 0.54e-5;       // A    µA — fixed sensor term
    // A  µA — ambient at which signal TRANSFER halves (031 field test #4).
    // Ambient both SHUNTS signal at the PD (this) and adds noise (above). With
    // only the noise term, more emitter current always buys SNR — the model
    // would claim you can out-power the sun, which the bench disproved: at ~6×
    // current a shaded PD locks at ~20 ft and a sun-exposed one fails at any
    // distance. The 850 nm bandpass RAISES this knee, which is why 031 calls the
    // filter a gate rather than an optimisation. Expected to be pinned by the
    // lens + filter field tests (~week of 2026-08-03).
    double signalAmbientKnee = 2.16e-3;
    double signalCdmaPenaltyDb = 3.0;        // M    031 §4, ≈ one SNR tier
    double signalQFloorDb = 0.0;             // M    031 decode floor
    double signalQSaturationDb = 20.0;       // A    where the AGC-normalised metric tops out
    double beaconEmissionFlatDeg = 45.0;     // M    Lumileds DS190 flat region
    double beaconEmissionHalfPowerDeg = 75.0;// M    Lumileds DS190 half-power angle
    double cameraDetectionRangeM = 100.0;    // A    ASSERTED envelope (FR-033a), not emergent
    double separationMinResolvablePx = 5.0;  // A    below this, range from separation is a quantisation artefact
    double sharedElementPx = 1.5;            // M    031 single-detector rig is exactly this case

    double acquisitionCodeWordMs = 154.0;    // M    N=31 @ 200 Hz chips — the WARM budget
    double acquisitionColdMs = 308.0;        // M    rate stale, needs MINLOCK
    double acquisitionHoldMaxMs = 308.0;     // M    HOLDMAX = 2 bad periods
    double acquisitionCoastWindowMs = 10000.0; // M  COASTMAX=65 — the parameter sim difficulty actually hinges on
    double qualityConfidentCep = 0.02;       // D    cep at q = 9
    double qualityTentativeCep = 1.0;        // D    cep at q = 0
    double qualityIdentityUncertainCep = 0.75; // A  FR-017d floor for unresolved identity

    // --- 040 airframe obstruction (FR-007/008/009, FR-034) ---
    // Chase self-occlusion geometry, METRES in body frame.
    // DATUM: propeller axle / back of prop is station 0 = (0,0,0). Axes per
    // docs/COORDINATE_CONVENTIONS.md: +x forward, +y right wing, +z down.
    // Stations run AFT (negative x); "up" is negative z.
    // Defaults mirror hb1AirframeObstruction() so the two cannot drift;
    // contract_tracker_config_tests asserts every key is present in the ini,
    // so a default can never silently stand in for a missing key.
    int airframeObstructionEnabled = 1;   // 040 T043 — ON at the baseline mount
    double airframeWingMinX = -0.330200;  // trailing edge
    double airframeWingMinY = -0.381000;  // port tip
    double airframeWingMinZ = -0.044450;  // wing top (up)
    double airframeWingMaxX = -0.152400;  // leading edge
    double airframeWingMaxY = 0.381000;   // starboard tip
    double airframeWingMaxZ = -0.019050;  // wing underside
    double airframeNoseMinX = -0.152400;
    double airframeNoseMinY = -0.038100;
    double airframeNoseMinZ = -0.038100;
    double airframeNoseMaxX = 0.0;
    double airframeNoseMaxY = 0.038100;
    double airframeNoseMaxZ = 0.038100;
    double airframePropPlaneX = 0.0;      // the datum plane
    double airframePropAxisY = 0.0;
    double airframePropAxisZ = 0.0;
    double airframePropRadius = 0.069850; // 5.5in two-blade
    double airframePropAttenuation = 0.18;// ASSUMED blade-over-pupil duty; FR-035
};

// 034 FR-010 — single source of truth for config parse + startup print.
// X(type, field, "IniKey") for every AutocConfig field that maps 1:1 to an
// ini key via inih (int/unsigned short → GetInteger, double → GetReal,
// std::string → Get). config.cc expands this to parse and autoc.cc expands it
// to print, so parse and the startup banner CANNOT drift — adding a knob here
// auto-parses AND auto-prints with no hand-maintained print line. Defaults +
// doc comments live on the struct above; post-parse validation (cepGateThreshold
// range, Mode enum) stays explicit in config.cc after the macro expansion.
// Order mirrors the struct sections for readability.
#define AUTOC_CONFIG_FIELDS(X) \
    X(int,            populationSize,            "PopulationSize") \
    X(int,            numberOfGenerations,       "NumberOfGenerations") \
    X(double,         crossoverProbability,      "CrossoverProbability") \
    X(double,         creationProbability,       "CreationProbability") \
    X(int,            tournamentSize,            "TournamentSize") \
    X(double,         swapMutationProbability,   "SwapMutationProbability") \
    X(int,            addBestToNewPopulation,    "AddBestToNewPopulation") \
    X(double,         nnMutationSigma,           "NNMutationSigma") \
    X(double,         nnCrossoverAlpha,          "NNCrossoverAlpha") \
    X(double,         nnSigmaFloor,              "NNSigmaFloor") \
    X(double,         nnWeightDecay,             "NNWeightDecay") \
    X(std::string,    nnWeightFile,              "NNWeightFile") \
    X(std::string,    nnInitMethod,              "NNInitMethod") \
    X(int,            controlIntervalMsec,       "ControlIntervalMsec") \
    X(int,            computeLatencyMsec,        "ComputeLatencyMsec") \
    X(double,         computeLatencyJitterSigmaMsec, "ComputeLatencyJitterSigmaMsec") \
    X(int,            simNumPathsPerGen,         "SimNumPathsPerGeneration") \
    X(std::string,    generatorMethod,           "PathGeneratorMethod") \
    X(int,            evalThreads,               "EvalThreads") \
    X(std::string,    workerProgram,             "WorkerProgram") \
    X(unsigned short, workerPortOverride,        "WorkerPortOverride") \
    X(std::string,    s3Bucket,                  "S3Bucket") \
    X(std::string,    s3Profile,                 "S3Profile") \
    X(int,            evaluateMode,              "EvaluateMode") \
    X(int,            windScenarioCount,         "WindScenarios") \
    X(int,            expectedScenarioCount,     "ExpectedScenarioCount") \
    X(int,            randomPathSeedB,           "RandomPathSeedB") \
    X(int,            randomPathSeedA,           "RandomPathSeedA") \
    X(std::string,     aeroStandardPath3,         "AeroStandardPath3") \
    X(int64_t,        seed,                      "Seed") \
    X(int,            demeticGrouping,           "DemeticGrouping") \
    X(int,            demeSize,                  "DemeSize") \
    X(double,         demeticMigProbability,     "DemeticMigProbability") \
    X(int,            enableEntryVariations,     "EnableEntryVariations") \
    X(int,            enableWindVariations,      "EnableWindVariations") \
    X(int,            servoModelEnabled,         "ServoModelEnabled") \
    X(int,            enableRabbitSpeedVariations, "EnableRabbitSpeedVariations") \
    X(double,         entryConeSigma,            "EntryConeSigma") \
    X(double,         entryRollSigma,            "EntryRollSigma") \
    X(double,         entrySpeedSigma,           "EntrySpeedSigma") \
    X(double,         windDirectionSigma,        "WindDirectionSigma") \
    X(double,         windSpeedMinMps,           "WindSpeedMinMps") \
    X(double,         windSpeedMaxMps,           "WindSpeedMaxMps") \
    X(double,         windTurbIntensityMin,      "WindTurbIntensityMin") \
    X(double,         windTurbIntensityMax,      "WindTurbIntensityMax") \
    X(double,         windGustLengthScaleMin,    "WindGustLengthScaleMin") \
    X(double,         windGustLengthScaleMax,    "WindGustLengthScaleMax") \
    X(double,         thermalStrengthScaleMin,   "ThermalStrengthScaleMin") \
    X(double,         thermalStrengthScaleMax,   "ThermalStrengthScaleMax") \
    X(int,            thermalCountMax,           "ThermalCountMax") \
    X(double,         entryPositionRadiusSigma,  "EntryPositionRadiusSigma") \
    X(double,         entryPositionAltSigma,     "EntryPositionAltSigma") \
    X(int,            enableCraftVariations,     "EnableCraftVariations") \
    X(int,            enableCameraVariations,    "EnableCameraVariations") \
    X(double,         cameraBoresightSigmaDeg,   "CameraBoresightSigmaDeg") \
    X(double,         cameraRollSigmaDeg,        "CameraRollSigmaDeg") \
    X(double,         cameraMountTranslationSigmaX,"CameraMountTranslationSigmaX") \
    X(double,         cameraMountTranslationSigmaY,"CameraMountTranslationSigmaY") \
    X(double,         cameraMountTranslationSigmaZ,"CameraMountTranslationSigmaZ") \
    X(double,         cameraWingThicknessSigmaM, "CameraWingThicknessSigmaM") \
    X(double,         cameraAmbientSigmaFrac,    "CameraAmbientSigmaFrac") \
    X(int,            enableHullCrashPenalty,    "EnableHullCrashPenalty") \
    X(bool,           controlEffortTiebreak,     "ControlEffortTiebreak") \
    X(double,         controlEffortSlewTau,      "ControlEffortSlewTau") \
    X(double,         inavRcExpo,                "InavRcExpo") \
    X(double,         lexicographicElitismBand,  "LexicographicElitismBand") \
    X(bool,           lexicaseStandaloneEnergy,  "LexicaseStandaloneEnergy") \
    X(double,         lexicaseScoreEpsScale,     "LexicaseScoreEpsScale") \
    X(bool,           nnMultiScaleMutation,      "NNMultiScaleMutation") \
    X(int,            trackerChaseUseSourceScenarioSeed, "TrackerChaseUseSourceScenarioSeed") \
    X(double,         hullCrashPenaltyFactor,    "HullCrashPenaltyFactor") \
    X(double,         oobCrashPenaltyWeight,     "OobCrashPenaltyWeight") \
    X(double,         craftCGSigma,              "CraftCGSigma") \
    X(double,         craftDragSigma,            "CraftDragSigma") \
    X(double,         craftTrimSigma,            "CraftTrimSigma") \
    X(double,         craftThrustSigma,          "CraftThrustSigma") \
    X(double,         craftPitchEffSigma,        "CraftPitchEffSigma") \
    X(double,         craftRollEffSigma,         "CraftRollEffSigma") \
    X(double,         craftServoSlewSigma,       "CraftServoSlewSigma") \
    X(double,         craftThrustTauSigma,       "CraftThrustTauSigma") \
    X(double,         craftImuMisalignSigma,     "CraftImuMisalignSigma") \
    X(double,         craftGyroScaleSigma,       "CraftGyroScaleSigma") \
    X(double,         craftAccelScaleSigma,      "CraftAccelScaleSigma") \
    X(double,         craftAccelBiasSigma,       "CraftAccelBiasSigma") \
    X(double,         craftCmQSigma,             "CraftCmQSigma") \
    X(double,         craftClPSigma,             "CraftClPSigma") \
    X(double,         craftGyroBiasSigmaDps,     "CraftGyroBiasSigmaDps") \
    X(double,         craftCompassYawSigmaDeg,   "CraftCompassYawSigmaDeg") \
    X(double,         evalVariationScale,        "EvalVariationScale") \
    X(int,            variationRampStep,         "VariationRampStep") \
    X(std::string,    selectionMode,             "SelectionMode") \
    X(std::string,    lexicaseEpsilonMode,       "LexicaseEpsilonMode") \
    X(double,         fitDistScaleBehind,        "FitDistScaleBehind") \
    X(double,         fitDistScaleAhead,         "FitDistScaleAhead") \
    X(double,         fitConeAngleDeg,           "FitConeAngleDeg") \
    X(double,         fitCoreRadius,             "FitCoreRadius") \
    X(double,         fitApexOffset,             "FitApexOffset") \
    X(double,         fitGoalAlong,              "FitGoalAlong") \
    X(double,         fitCoreAngleDeg,           "FitCoreAngleDeg") \
    X(double,         fitStreakThreshold,        "FitStreakThreshold") \
    X(double,         fitStreakRampSec,          "FitStreakRampSec") \
    X(double,         fitStreakMultiplierMax,    "FitStreakMultiplierMax") \
    X(double,         fitStreakDecayRatio,       "FitStreakDecayRatio") \
    X(int,            enableAccelInputs,         "EnableAccelInputs") \
    X(double,         accelScaleG,               "AccelScaleG") \
    X(double,         envelopeSpanLo,            "EnvelopeSpanLo") \
    X(double,         envelopeSpanHi,            "EnvelopeSpanHi") \
    X(double,         envelopeCentroidRadius,    "EnvelopeCentroidRadius") \
    X(double,         rabbitSpeedNominal,        "RabbitSpeedNominal") \
    X(double,         rabbitSpeedSigma,          "RabbitSpeedSigma") \
    X(double,         rabbitSpeedMin,            "RabbitSpeedMin") \
    X(double,         rabbitSpeedMax,            "RabbitSpeedMax") \
    X(double,         rabbitSpeedCycleMin,       "RabbitSpeedCycleMin") \
    X(double,         rabbitSpeedCycleMax,       "RabbitSpeedCycleMax") \
    X(std::string,    mode,                      "Mode") \
    X(std::string,    trackerSourceRun,          "TrackerSourceRun") \
    X(std::string,    trackerSourceBucket,       "TrackerSourceBucket") \
    X(std::string,    trackerPathSubset,         "TrackerPathSubset") \
    X(std::string,    trackerWindSubset,         "TrackerWindSubset") \
    X(double,         trailDistance,             "TrailDistance") \
    X(double,         lowSpeedTrailThreshold,    "LowSpeedTrailThreshold") \
    X(double,         lowSpeedTrailHysteresis,   "LowSpeedTrailHysteresis") \
    X(std::string,    crashHullShape,            "CrashHullShape") \
    X(double,         crashHullRadius,           "CrashHullRadius") \
    X(double,         crashHullProbability,      "CrashHullProbability") \
    X(double,         flightArenaRadius,         "FlightArenaRadius") \
    X(double,         flightArenaFloorAGL,       "FlightArenaFloorAGL") \
    X(double,         flightArenaCeilingAGL,     "FlightArenaCeilingAGL") \
    X(int,            cameraCount,               "CameraCount") \
    X(int,            cameraPixelsH,             "CameraPixelsH") \
    X(int,            cameraPixelsV,             "CameraPixelsV") \
    X(double,         cameraDegPerPixel,         "CameraDegPerPixel") \
    X(double,         cameraMaxHalfAngleDeg,     "CameraMaxHalfAngleDeg") \
    X(std::string,    trackerSignalMode,         "TrackerSignalMode") \
    X(int,            signalLayerSnrQuality,     "SignalLayerSnrQuality") \
    X(int,            signalLayerAcquisition,    "SignalLayerAcquisition") \
    X(int,            signalLayerRateSmear,      "SignalLayerRateSmear") \
    X(int,            signalLayerBackdropClutter,"SignalLayerBackdropClutter") \
    X(std::string,    signalHoldMode,            "SignalHoldMode") \
    X(double,         signalQFixThreshold,       "SignalQFixThreshold") \
    X(double,         signalRateKneeDps,         "SignalRateKneeDps") \
    X(double,         signalRateMaxDps,          "SignalRateMaxDps") \
    X(double,         signalTerrainPenaltyDb,    "SignalTerrainPenaltyDb") \
    X(double,         cameraMountOffsetX,        "CameraMountOffsetX") \
    X(double,         cameraMountOffsetY,        "CameraMountOffsetY") \
    X(double,         cameraMountOffsetZ,        "CameraMountOffsetZ") \
    X(int,            beaconLeftWavelengthNm,    "BeaconLeftWavelengthNm") \
    X(int,            beaconRightWavelengthNm,   "BeaconRightWavelengthNm") \
    X(double,         beaconLeftMountX,          "BeaconLeftMountX") \
    X(double,         beaconLeftMountY,          "BeaconLeftMountY") \
    X(double,         beaconLeftMountZ,          "BeaconLeftMountZ") \
    X(double,         beaconRightMountX,         "BeaconRightMountX") \
    X(double,         beaconRightMountY,         "BeaconRightMountY") \
    X(double,         beaconRightMountZ,         "BeaconRightMountZ") \
    X(double,         cepGateThreshold,          "CepGateThreshold") \
    /* 040 T015 — airframe obstruction, METRES in body frame. Datum: prop \
       axle = (0,0,0); +x fwd, +y right, +z down; stations aft = -x. */ \
    X(double,         signalFluxConstant,        "SignalFluxConstant") \
    X(double,         signalOpticsGain,          "SignalOpticsGain") \
    X(double,         signalAmbientFloor,        "SignalAmbientFloor") \
    X(double,         signalNoiseFloor,          "SignalNoiseFloor") \
    X(double,         signalAmbientKnee,         "SignalAmbientKnee") \
    X(double,         signalCdmaPenaltyDb,       "SignalCdmaPenaltyDb") \
    X(double,         signalQFloorDb,            "SignalQFloorDb") \
    X(double,         signalQSaturationDb,       "SignalQSaturationDb") \
    X(double,         beaconEmissionFlatDeg,     "BeaconEmissionFlatDeg") \
    X(double,         beaconEmissionHalfPowerDeg,"BeaconEmissionHalfPowerDeg") \
    X(double,         cameraDetectionRangeM,     "CameraDetectionRangeM") \
    X(double,         separationMinResolvablePx, "SeparationMinResolvablePx") \
    X(double,         sharedElementPx,           "SharedElementPx") \
    X(double,         acquisitionCodeWordMs,     "AcquisitionCodeWordMs") \
    X(double,         acquisitionColdMs,         "AcquisitionColdMs") \
    X(double,         acquisitionHoldMaxMs,      "AcquisitionHoldMaxMs") \
    X(double,         acquisitionCoastWindowMs,  "AcquisitionCoastWindowMs") \
    X(double,         qualityConfidentCep,       "QualityConfidentCep") \
    X(double,         qualityTentativeCep,       "QualityTentativeCep") \
    X(double,         qualityIdentityUncertainCep,"QualityIdentityUncertainCep") \
    X(int,            airframeObstructionEnabled,"AirframeObstructionEnabled") \
    X(double,         airframeWingMinX,          "AirframeWingMinX") \
    X(double,         airframeWingMinY,          "AirframeWingMinY") \
    X(double,         airframeWingMinZ,          "AirframeWingMinZ") \
    X(double,         airframeWingMaxX,          "AirframeWingMaxX") \
    X(double,         airframeWingMaxY,          "AirframeWingMaxY") \
    X(double,         airframeWingMaxZ,          "AirframeWingMaxZ") \
    X(double,         airframeNoseMinX,          "AirframeNoseMinX") \
    X(double,         airframeNoseMinY,          "AirframeNoseMinY") \
    X(double,         airframeNoseMinZ,          "AirframeNoseMinZ") \
    X(double,         airframeNoseMaxX,          "AirframeNoseMaxX") \
    X(double,         airframeNoseMaxY,          "AirframeNoseMaxY") \
    X(double,         airframeNoseMaxZ,          "AirframeNoseMaxZ") \
    X(double,         airframePropPlaneX,        "AirframePropPlaneX") \
    X(double,         airframePropAxisY,         "AirframePropAxisY") \
    X(double,         airframePropAxisZ,         "AirframePropAxisZ") \
    X(double,         airframePropRadius,        "AirframePropRadius") \
    X(double,         airframePropAttenuation,   "AirframePropAttenuation")

// 041 T006 -- turn inih's bare "cannot parse" into a diagnosis. `error` is
// INIReader::ParseError()'s value: a positive value is the 1-based line number
// of the first bad line, -1 is a file-open failure, -2 is allocation failure.
// Split out of ConfigManager::initialize() so it is reachable from a test
// without the exit(1) that follows it in production (T007).
void reportIniParseError(const std::string& filename, int error, std::ostream& out);

// 045 config hygiene — scan `filename` through inih and return any keys not in
// AUTOC_CONFIG_FIELDS (case-insensitive, matching INIReader::MakeKey) or placed
// inside an unexpected [section]. Empty vector means all keys are known.
// Split out of ConfigManager::initialize() so tests can call it without exit(1).
std::vector<std::string> findUnknownIniKeys(const std::string& filename);

// 045 F-07 — AccelScaleG in .ini must match compile-time kAccelScale_g (nn_inputs.h).
bool accelScaleGValid(double accelScaleG);

// 044 FR-011 — EvalVariationScale is -1 (use the weights file's stored scale)
// or a strength in [0, 1]; anything else (incl. NaN) is a startup error.
inline bool evalVariationScaleValid(double v) {
    return v == -1.0 || (v >= 0.0 && v <= 1.0);
}

// 045 parity upgrade — latency/jitter/gyro-bias/compass-yaw validation helpers.
// ComputeLatencyMsec must fit within a single 50 ms frame ([0, 45] ms so the
// single-slot gPendingCommand never overwrites); sigmas must be finite >= 0.
bool simParityConfigValid(int computeLatencyMsec,
                          double computeLatencyJitterSigmaMsec,
                          double craftGyroBiasSigmaDps,
                          double craftCompassYawSigmaDeg);

// 045 Phase 0d — validate flat-top tube, leaky streak, control-effort, elitism, and weight-decay knobs.
bool phase0dConfigValid(const AutocConfig& cfg);

// 046 US3 — fail-loud validation for Mode = tracker camera + signal config
// (Constitution VII: TrackerSignalMode must be explicitly PERFECT or REALISTIC,
// CameraCount == 1, CameraMaxHalfAngleDeg in (0, 90], valid layer thresholds).
bool trackerCameraAndSignalConfigValid(const AutocConfig& cfg, std::string* errOut = nullptr);

class ConfigManager {
public:
    static void initialize(const std::string& filename = "autoc.ini", std::ostream& out = std::cout);
    static AutocConfig& getConfig();
    static bool isInitialized();
    static std::shared_ptr<Aws::S3::S3Client> getS3Client();

private:
    static AutocConfig* config;
    static bool initialized;
};

#endif // CONFIG_MANAGER_H
