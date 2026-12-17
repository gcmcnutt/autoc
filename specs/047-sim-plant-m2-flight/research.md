# Phase 0 Research — 047 Refined Sim Plant, Speed-Aligned M1 & Virtual-Target M2 Real Flight

**Feature**: `047-sim-plant-m2-flight` · **Date**: `2026-12-16` · **Spec**: [spec.md](spec.md)

Every technical unknown and design choice from the `047` specification is resolved below against the live repository (`autoc`, `crrcsim`, `xiao`) and Article 1 multi-flight blackbox evidence (`flight-20261206`, `flight-20261208`, `flight-20261216`).

---

## R1. Multi-Flight Sim Cruise Drag/Thrust Calibration & Drag Spread (`FR-001`, `FR-003`)

- **Decision:** Re-fit `crrcsim/models/hb1_streamer.xml` drag and thrust (`CD_prof`, `Uexp_CD`, `CD_CLsq`, `<automagic F="...">` / prop parameters) to sit centered across Article 1's multi-flight envelope — **~12.0–12.5 m/s idle glide**, **~15.0–16.0 m/s mid-throttle (50–60%) cruise**, and **~19.5–21.0 m/s level full-throttle Vmax** — while keeping the Flight 2+3 validated pitch/roll closed-loop Bode response within `±15%` (`Cm_a = -0.60`, `Cm_de = -0.68`, `kCraftCmQ = -1.35`, `kFF = 1.613`, `ComputeLatencyMsec = 40`). Widen `CraftDragSigma` in `autoc.ini` and `autoc-tracker.ini` (from `0.05` [±12.5% at 2.5σ] to `~0.14–0.16` [±35–40% at 2.5σ]) so per-scenario craft diversity spans both Flight 2's heavier fresh-streamer drag (`13.5–18.0 m/s`) and Flight 4's lighter drag (`17.0–21.0 m/s`).
- **Rationale:** Blackbox analysis across Flights 1 (`12-06`), 2 (`12-08`, calm), and 4 (`12-16`, 9 kt) revealed a large real-world streamer drag spread:
  - Flight 2 (fresh full streamer): idle `12.4 m/s`, mid `13.1–13.7 m/s`, full-throttle level `14.5 m/s` (p90 `18.0 m/s`).
  - Flight 1: idle `12.9 m/s`, mid `15.3–18.7 m/s`, full-throttle level `15.2 m/s` (p90 `19.0 m/s`).
  - Flight 4: idle `12.9 m/s`, 30–50% `16.8 m/s`, LOITER `18.6 m/s`, full-throttle `>1.8 g` maneuvering `16.9 m/s` (p90 `20.8 m/s`, 1g-lvl p90 `22.3 m/s`).
  - Today's `hb1_streamer.xml` (`CD_prof = 0.15, F = 7.5`) cruises at only `~12.4 m/s` at 65% throttle, sitting below the entire real envelope, while `CraftDragSigma = 0.05` is far too narrow to bridge Flight 2 to Flight 4. Centering at `~15.5 m/s` cruise with wider `CraftDragSigma` covers both flights honestly without overfitting to Flight 4 alone.
  - Because pitching and rolling moments scale with dynamic pressure `q̄ = ½ρV²`, any cruise-speed shift must be cross-checked with the closed-loop pitch/roll Bode harness (`0.5–1.2 Hz`, `1.2–2.2 Hz`, `2.2–3.2 Hz`) and adjusted (if needed on `Cm_de` / `Cl_da`) so the Flight 2+3 Bode match stays within `±15%`.
- **Alternatives considered:**
  - *Fit solely to Flight 4 (`18.5 m/s` cruise):* Rejected — would make the sim too fast for fresh-streamer flights like Flight 2 (`13.5–14.5 m/s`) and mask real full-throttle limits.
  - *Keep `hb1_streamer.xml` unchanged and widen `CraftDragSigma` only:* Rejected — nominal center at `12.4 m/s` is outside the real multi-flight center (`~15.5 m/s`), biasing both M1 and M2 trajectories too slow.
- **Locked `T012` Calibration Values (2026-12-16, verified by `plant_cruise_and_stall_tests`):**
  - `crrcsim/models/hb1_streamer.xml`: `ref speed="15.5"`, `CD_prof="0.095"`, `Uexp_CD="0.5"` (turbulent streamer flutter scaling + fast-path `sqrt()` in `fdm_larcsim.cpp`), `<automagic F="3.2" V="15.5">` with `eta="0.35"` (3S full-throttle sag), `Cm_de="-0.63"` (preserving Flight 2+3 Bode at higher cruise `q̄`), `Cn_r2="-0.5"` (deep-stall flat spin `453.4 °/s` vs `2,147.4 °/s` un-damped; `< 0.02 rad/s` normal-turn delta).
  - Measured steady-flight curve: idle (`0.00`) `12.59 m/s` (`vz = -3.25 m/s`, `L/D = 3.87`), low (`0.35`) `10.74 m/s` level, mid (`0.55`) `15.22 m/s`, hi (`0.75`) `18.42 m/s`, full (`1.00`) `21.68 m/s`.
  - Closed-loop Bode (`Cm_q = -1.0`, `40 ms` latency): Pitch `0.85 Hz` `1.13`, `1.70 Hz` `1.53` (`-4.4%` vs old `1.60`), `2.70 Hz` `1.77` (`+8.6%` vs old `1.63`, dead-center of Flight 2 `1.70` / Flight 3 `1.90`), Roll `1.70 Hz` `1.29` (dead-center of Flight 2+3 `1.17–1.52`).
  - `CraftDragSigma = 0.15` (`±37.5%` @ 2.5σ) across all `autoc*.ini` files.
  - **Locked normalization & target constants:** `kCruiseSpeed_mps = 15.5f` (Layout v7), `kDefaultRabbitSpeedMps = 14.0f` (`RabbitSpeedNominal = 14.0`, `RabbitSpeedSigma = 1.5`, `RabbitSpeedMin = 10.0`, `RabbitSpeedMax = 18.0`).

---

## R2. LaRCSim Post-Stall Quadratic Yaw Damping (`FR-002`, `FR-003`)

- **Decision:** Add an optional XML aerodynamic yaw-damping coefficient `Cn_r2` (default `0.0` when omitted, preserving all non-HB1 CRRCSim models unchanged) in `crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.{h,cpp}` applied as quadratic rotational drag in dimensionless yaw rate `Rhat = r · B_ref / (2 · V_rel_wind)`:
  ```cpp
  Cn = Cn_b*Beta + Cn_p_mod*Phat + Cn_r*Rhat + Cn_r2*Rhat*fabs(Rhat)
     + Cn_dr*rudder + Cn_da*aileron + dCn_stall;
  ```
  (with safe handling when `V_rel_wind` drops near zero in deep vertical stall so dimensional yaw damping `~ -ρ S b (b/2)² |Cn_r2| r |r|` remains finite and non-singular even at tiny airspeed). Size `Cn_r2` in `crrcsim/models/hb1_streamer.xml` (order `-0.5` to `-1.5`, verified by unit/FDM deep-stall test) so normal flight (`|Rhat| < 0.05` → `|Rhat|² < 0.0025`, `< 1%` perturbation) is unaffected while deep-stall flat spins cap below `~500–800 °/s` instead of winding up to `3,700–3,970 °/s`.
- **Rationale:** In `fdm_larcsim.cpp:981`, `Cn` currently has only linear `Cn_r * Rhat` (`Cn_r = -0.0246`), which scales as `O(r)` while asymmetric wing-stall yaw moment `dCn_stall` can drive spin energy faster than linear damping dissipates it at low `V_rel_wind`. Physical flat-plate rotational drag on a spinning wing scales quadratically with tip velocity (`r |r|`, independent of forward `V_rel_wind` in the dimensional limit: `M_z,quad = -½ ρ S b (b/2)² C_D,spin · r |r|`). Evaluating whether pure `Rhat·|Rhat|` (which scales with `QS * B_ref / V_rel_wind² = ½ ρ S B_ref³ / 4`, i.e., **exact `V_rel_wind` cancellation!**) gives exact airspeed-independent rotational drag:
  - Check algebra: `QS * B_ref * Rhat * |Rhat| = (½ ρ V² S) * B_ref * (r B_ref / 2V) * (|r| B_ref / 2V) = (1/8) ρ S B_ref³ · r |r|`!
  - `V²` cancels **identically**! Computing the dimensional term directly as `Cn_r2 * (0.125 * Density * S_ref * B_ref * B_ref * B_ref) * r * fabs(r)` (or guarding `V_rel_wind` via the cancelled dimensional form) is physically exact at **every** airspeed including `V_rel_wind → 0`, has zero divide-by-zero singularity, and is `< 1%` of linear `Cn_r` in normal turns while completely eliminating runaway flat spins!
- **Alternatives considered:**
  - *Simply increase linear `Cn_r`:* Rejected — alters normal attached-flight dutch-roll and adverse-yaw dynamics (already tuned against flight data).
  - *Hard-clamp yaw rate `r`:* Rejected — unphysical discontinuity that violates EOM angular-momentum integration.

---

## R3. Ballpark Cruise-Speed Normalization & Atomic Layout v6 → v7 Cutover (`FR-004`)

- **Decision:** Update `kCruiseSpeed_mps` in `include/autoc/nn/nn_inputs.h` from `13.0f` to `15.5f` (or `16.0f`, locked after R1's steady-cruise sweep — ballpark center of Article 1's multi-flight cruise envelope), and bump `kNNHistoryLayoutVersion` atomically from **`6` → `7`** (Constitution III & V). Keep `kClosingRateScale_mps = 16.0f`, `kBoundaryClosureRateScale_mps = 26.0f`, `kTargetDistScale_m = 26.0f`, `kGyroScale_radps = 6.0f`, `kAccelScale_g = 8.0f`, `kAccelXScale_g = 2.0f`, `kAccelYScale_g = 1.0f`, and `kDistToBoundaryScale_m = 25.0f` unchanged (already ballpark-scaled for `15–18 m/s` flight).
- **Rationale:** `kCruiseSpeed_mps` feeds `AIRSPEED = relVel / kCruiseSpeed_mps` (slot #29 M1 / #50 M2) and is compiled into `tools/nn2cpp.cc`'s `static_assert` scale guard, `include/autoc/rpc/protocol.h`, `tools/renderer.cc`, and `src/nn/evaluator.cc`. Bumping `kNNHistoryLayoutVersion` `6 → 7` automatically changes both `kNNInputLayoutSignature` and `kTrackerInputLayoutSignature` (FNV-1a 64 hashes `layout_version`), guaranteeing that:
  1. Legacy v6 NN01 weight files fail loudly in `nn_check_genome_layout()`, `autoc`, and `nn2cpp`;
  2. Legacy v6 `.dmp` files fail loudly if accidentally mixed;
  3. Existing `046` `.srctraj.zst` libraries remain readable (topology-independent) if ever needed for comparison, while `047` M2 trains on fresh `047` M1 `.srctraj.zst`.
  - Keep `LAYOUT_WIDTHS` in `scripts/check_input_layout_literals.py` (`49` M1 / `70` M2 unchanged) and add `specs/047-sim-plant-m2-flight` to `SCAN_DIRS`.
- **Alternatives considered:**
  - *Leave `kCruiseSpeed_mps = 13.0f` (no layout bump):* Viable, but operator explicitly endorsed updating normalization as best practice (`~1.0` at cruise) with fail-loud versioning.
  - *Re-tune every scale constant:* Rejected — operator explicitly warned against fine-tuning knobs; other scales are already ballpark-appropriate.

---

## R4. Achievable Ground-Referenced M1 Rabbit Speed & Unified Desktop/Onboard Pathgen (`FR-007`..`FR-010`)

- **Decision:**
  1. **Achievable ground-referenced speed envelope:** Keep M1 rabbit purely ground-referenced (Clarification Q1, Option A). Set `RabbitSpeedNominal = 14.0` m/s (finalized in `[13.5, 14.0]` m/s once R1 steady-cruise sweep finishes — cleanly above `~12.2–12.9 m/s` idle glide so Flight 4 stops looping at idle, while preserving `+4 to +7 m/s` full-throttle maneuvering headroom below `18–21 m/s` Vmax across Flight 2 through Flight 4 drag states). Set `RabbitSpeedSigma = 1.5` m/s, `RabbitSpeedMin = 10.0` m/s, `RabbitSpeedMax = 18.0` m/s.
  2. **Shared nominal speed constant:** Define `constexpr gp_scalar kDefaultRabbitSpeedMps = static_cast<gp_scalar>(14.0f);` in a single shared header (`include/autoc/eval/pathgen_core.h`), consumed by both `xiao/src/msplink.cpp` (replacing hardcoded `XIAO_RABBIT_SPEED_MPS = 12.0f`) and `tests/ini_pair_consistency_tests.cc` (asserting `autoc.ini` `RabbitSpeedNominal == kDefaultRabbitSpeedMps` so desktop and Xiao can never drift!).
  3. **Unified desktop/onboard path generation (`include/autoc/eval/pathgen_core.h`):** Factor the 6 `AeroStandard` course geometry builders (`StraightAndLevel`, `SpiralClimb`, `HorizontalFigureEight`, `FortyFiveDegreeAngledLoop` / `SeededRandomA`, `HighG` Split-S/Immelmann, `SeededRandomB` + `addStraightSegment`, `addHorizontalTurn`, `addSpiralTurn`, `addHorizontalFigureEight`, `addPitchDownLoop`, `addImmelmannTurn`, `appendSeededRandom`, `localRandomPointInCylinder`) into one header-only, templated-sink module `include/autoc/eval/pathgen_core.h` (zero dynamic heap allocation required on embedded!).
     - Desktop `include/autoc/eval/pathgen.h` (`AeroStandardPathGenerator`) passes a `std::vector<Path>` sink with desktop seeds (`RandomPathSeedA = 12345`, `RandomPathSeedB = 13337`).
     - Xiao `xiao/include/embedded_pathgen_selector.h` becomes a thin wrapper passing its fixed-capacity `Path segments[MAX_EMBEDDED_PATH_SEGMENTS]` sink with flight generalization seeds (`EMBEDDED_PATH_SEED_A = 24680`, `EMBEDDED_PATH_SEED = 67890`).
     - Automated unit test (`tests/pathgen_unified_parity_tests.cc`) instantiates both desktop and embedded wrappers with identical seeds across all 6 courses and asserts bit-identical waypoint counts, positions, and odometer distances!
- **Rationale:** Eliminates the historical desktop-vs-Xiao drift bug class (`FortyFiveDegreeAngledLoop` 0.5 vs 0.05 rad, `SIM_PATH_HEIGHT_BOUNDS` 100 vs 40 m) permanently while preserving nRF52840 static-memory safety and independent flight random seeds (`043 T100a`).
- **Alternatives considered:**
  - *Keep two separate copies and only sync by unit test:* Rejected — `FR-010` explicitly requires a single unified path-generation definition.
  - *Use `std::vector<Path>` directly on Xiao:* Rejected — risks heap fragmentation on mbed/nRF52840; a templated sink gives zero-overhead static storage on Xiao and `std::vector` on desktop from one implementation.

---

## R5. M1 Anti-Stall Evolutionary Search Settings (`FR-011`, `FR-012`)

- **Decision:** Update `autoc.ini` to port the proven `046-t6b` anti-stall search improvements while preserving M1's strong lexicase calmness:
  - `NNMultiScaleMutation = true` (was `false` in `autoc.ini`, breaking the 230-gen & 192-gen sigma lock-in plateaus seen in `046-m1-v2`).
  - `AddBestToNewPopulation = 3` (or `5`, protecting diverse near-elite / lower-sigma lineages instead of funneling everything through 1 frozen slot-0 elite).
  - Keep `SelectionMode = lexicase`, `ControlEffortTiebreak = true`, `ControlEffortSlewTau = 2.0`, `InavRcExpo = 65.0`, `VariationRampStep = 40`, and `NNWeightDecay = 0.003`.
  - Keep `LexicaseStandaloneEnergy = true` / `CrossoverProbability = 95` OR shift to `LexicaseStandaloneEnergy = false` + mutation-heavy `30/65/5`? **Decision:** Run a fast 100-gen smoke A/B check (or adopt `NNMultiScaleMutation = true` + `AddBestToNewPopulation = 5` + `LexicaseStandaloneEnergy = false` + `30/65/5` if 100-gen smoke beats legacy M1 on both score and `ctrlEffort` — default to `NNMultiScaleMutation = true` + `AddBestToNewPopulation = 5` which has zero downside and directly fixes the `046-m1-v2` sigma lock-in).
- **Rationale:** `046-m1-v2` achieved `0/294` crashes and `p23 = 16.9 °/s`, with its only training inefficiency being two ~200-gen sigma plateaus (`g278→507`, `g508→699`) that cleared immediately once sigma stepped down at `g700`. Multi-scale mutation + multi-elite retention directly eliminates those plateaus.
- **Alternatives considered:**
  - *Leave M1 breeding untouched:* Rejected — wastes ~400 of 800 gens sitting in sigma lock-in.

---

## R6. Advisory Sim Throughput Profiling (`FR-005`)

- **Decision:** Run one time-boxed (`≤ 2 h`) `perf record` / per-phase timing breakdown on `build/autoc` + `crrcsim` worker during M1 & M2 smoke runs before launching the 800-gen bakes. Only land changes that (a) yield ≥ 10% measurable wall-clock speedup, (b) keep code simple, and (c) pass strict bitwise determinism (`tier0-repro Δ = 0.000000`). If no clean win appears within the time-box, log the profiling findings and proceed directly to the M1 bake.
- **Finding (`T014`, 2026-12-16):**
  - Landed one simple, bit-exact (`0` approximation) fast-path in `crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.cpp` alongside `Uexp_CD = +0.5`: special-cased `Uexp_CD == 0.0`, `+0.5`, and `-0.5` to avoid calling `pow(V / U_ref, Uexp_CD)` at 360 Hz per substep (replacing `pow(x, 0.5)` with `sqrt(x)`).
  - Measured on the 50-gen M1 smoke (`logs/autoc-047-m1-smoke.log`, 20 workers, clean `PERFORMANCE_BUILD=ON`): `evalUsPerTick = 8.3–8.6 µs/tick`, `evalSec ≈ 1.35 s` for `3.2M` ticks (`~2.4M ticks/s` across 20 cores). In a small 200-pop smoke, S3 upload wait dominates total gen wall-clock, which amortizes away on full 5000-pop bakes (`evalSec ≈ 35 s/gen`). No further high-leverage simple wins needed before launching the 800-gen M1 bake.
- **Rationale:** Honors `FR-005` (advisory, non-blocking) and Constitution IX (determinism gate).
- **Alternatives considered:**
  - *Major IPC/architecture rewrite or GPU port:* Out of scope for `047`.

---

## R7. Unified Mode-Switched `nn2cpp` (`--mode m1|m2`) & 6-of-294 Virtual Target Embedding (`FR-018`)

- **Decision:** Extend `tools/nn2cpp.cc` directly (single tool, single workflow) with:
  - `--mode m1|m2` (default `m1`, backward-compatible with all existing M1 invocations).
  - `--source <path_or_s3_key>` (required when `--mode m2`; loads `SourceTrajectoryLibrary` via shared `loadSourceDmp` / `deserializeSourceTrajectoryLibrary`, also accepts local `.srctraj.zst`).
  - `--scenarios <s0,s1,s2,s3,s4,s5>` (optional explicit 6-scenario override for `--mode m2`).
  - `--targets-out <file>` (optional path for the generated virtual-target table; defaults to sibling `m2_virtual_targets.cpp` next to `-o`, or embedded directly in the `-o` translation unit — **preferred: emit everything into one self-contained `-o xiao/src/generated/nn_program_m2.cpp`** so weight ID, topology, camera config, arena template, and 6 virtual target trajectories are atomically locked together by one `firmware_id` SHA-256!).
- **Deterministic 6-of-294 auto-selection algorithm (`FR-018` + Clarification Q3):**
  1. Group trajectories in the loaded `SourceTrajectoryLibrary` by `variation.pathVariantIndex` (`0..5`).
  2. Filter to clean, full-length candidates: `samples.size() >= MIN_SCENARIO_TICKS` (and specifically not early-terminated / non-crashed; note `SourceTrajectoryLibrary` already filters crashed scenarios on extraction, and we additionally verify `samples.size() >= 0.9 * max_ticks_in_slot` so truncated outliers are never selected).
  3. Within each slot `p ∈ {0..5}`, compute realized horizontal wind magnitude `wH` from `variation.windSpeedMps` (or mean realized wind), and select the candidate minimizing `wH` (tie-break deterministically by smallest `sourceScenarioIndex`). Preserve recorded virtual NED positions and orientations verbatim — **no** entry-offset filtering, **no** translation, **no** rotation.
  4. If any slot `0..5` has zero eligible candidates (or an explicit `--scenarios` index is missing/crashed), **fail loudly** with non-zero exit code.
- **Compact Flash encoding (`0 B` extra RAM):**
  - Quantize each `SourceTickSample` into a packed 14-byte `const` struct in Flash:
    ```cpp
    struct PackedTargetSample {
        int16_t pos_ned[3];   // virtual NED m × kScalePosM (16.0 => 6.25 cm res, ±2047.9 m)
        int16_t quat_wxyz[4]; // unit Hamilton quat × kScaleUnit (32767.0 => 3e-5 res)
    };
    ```
  - Footprint: 6 courses × ~600 samples × 14 B ≈ **50.4 KB Flash, 0 B RAM** (Xiao nRF52840 has ~430 KB free Flash at `46.5%` used → `~53%` total Flash, huge margin!).
  - Quantization accuracy check: `6.25 cm` position quantization at `10 m` range is `0.35°` (`< 1 px` on `0.548°/px` lens); wait — at `3 m` close range, `6.25 cm` is `1.2°` (`~2 px`) and could add slight stair-stepping to `span_rate` (`d(span)/dt` over 50 ms)! **Upgrade `pos_ned` scale inside `PackedTargetSample` to `128.0f` (`7.8 mm` resolution, `±256 m` range — more than 3× the `70 m` arena radius!)** → at `3 m`, `7.8 mm` is `0.15°` (`0.27 px`, completely smooth!), STILL `int16_t[3]` (`14 B/sample`), ZERO extra Flash!
  - Let's also check `source_library_id[8]`: first 8 bytes of SHA-256 over the source `.srctraj.zst` bytes (or `sourceRunKey` + `effectiveMasterSeed`), embedded per-slot alongside `source_scenario_index` (`int32_t`, e.g., `33`, `272`, ...), `wind_speed_mps`, and `sample_count`.
- **Camera & obstruction constants in M2 mode:** `nn2cpp --mode m2 -i autoc-tracker.ini` also bakes `generatedNNProgramCameraConfig()`, `generatedNNProgramBeaconLeft/Right()`, `generatedNNProgramAirframeGeometry()`, and `generatedNNProgramTickRuleConfig()` directly from `autoc-tracker.ini` (Constitution VII — single source of truth, zero hardcoded camera literals in `msplink.cpp`!).
- **Rationale:** Putting weights, camera/airframe config, arena template, and all 6 virtual targets into one generated C++ unit (`nn_program_m2.cpp`) via one `nn2cpp --mode m2` command guarantees atomic consistency, single `firmware_id` provenance, and zero chance of flashing mismatched weights + targets.
- **Alternatives considered:**
  - *Separate `srctraj2cpp` binary:* Rejected — user asked for one unified command with a `mode=m2` switch.
  - *Raw `float[7]` (`28 B/sample`, ~100 KB):* Works too, but `int16` @ `128/m` (`7.8 mm`) + `32767` quat gives sub-centimeter precision at half the Flash (`~50 KB`).

---

## R8. Dual Xiao Builds, Shared Engage-Origin Anchoring & Portable Synthetic Vision (`FR-017`, `FR-019`, `FR-020`, `FR-024`)

- **Decision:**
  1. **Dual PlatformIO environments (`xiao/platformio.ini`):**
     - `[env:xiaoblesense_arduinocore_mbed]` (Constitution II canonical M1 env): `-DAUTOC_MODE_PATHGEN`, links `src/nn/evaluator.cc`, `src/eval/sensor_math.cc`, `src/eval/arena.cc`, `xiao/src/generated/nn_program_generated.cpp`. Removes retired `src/eval/fitness_computer.cc` (and deletes dead `EnvelopeState` / `SCORE_GRAD_*` code from `msplink.cpp`!).
     - `[env:xiaoblesense_m2_sim]` (new M2 virtual-target env): `-DAUTOC_MODE_TRACKER`, links `src/nn/evaluator.cc`, `src/eval/sensor_math.cc`, `src/eval/arena.cc`, `src/eval/camera_projection.cc`, `src/eval/airframe_occlusion.cc`, `src/eval/signal_model.cc`, `src/eval/acquisition_state.cc`, `src/eval/tracker_tick_rule.cc`, and `xiao/src/generated/nn_program_m2.cpp` (excluding `nn_program_generated.cpp` via `build_src_filter`).
  2. **Header portability cleanup (zero duplication):**
     - Guard `#include "autoc/rpc/scenario_metadata.h"` and `struct SourceScenarioTrajectory` under `#ifndef ARDUINO` in `include/autoc/eval/source_trajectory.h` so `SourceTickSample` compiles cleanly on ARM with zero cereal dependency.
     - Move `TrackerHistoryWindow` and `gather_tracker_inputs()` in `include/autoc/nn/evaluator.h` and `src/nn/evaluator.cc` from `#ifndef ARDUINO` to `#if !defined(ARDUINO) || defined(AUTOC_MODE_TRACKER)` so Xiao M2 runs the **exact same `projectPerceptionTick()` + `gather_tracker_inputs()`** code as CRRCSim!
     - Guard desktop-only `std::string` parser declarations (`parseTrackerSignalMode` / `parseSignalHoldMode`) under `#ifndef ARDUINO` in `signal_model.{h,cc}` if needed to keep embedded binary slim.
  3. **Identical shared engage-origin anchoring (`FR-019`):**
     - Both M1 and M2 execute the **exact same engage-activation function** in `xiao/src/msplink.cpp`:
       ```cpp
       test_origin_offset = neuVectorToNedMeters(state.autoc_state.pos);
       test_origin_set = true;
       engage_arena = resolveEngageArena(generatedNNProgramArenaTemplate(), test_origin_offset);
       ```
       Virtual craft position is `inav_pos_ned - test_origin_offset`, fixed NED orientation, zero extra translation/offset/rotation/sign-flip!
     - On M2 engage: reset `PerceptionCarryState` via `resetPerceptionState()`, reset `TrackerHistoryWindow` (`targetHistory_.reset()`), reset NN recurrent state (`generatedNNProgramReset()`), select slot `selected_path_index % 6` from `generatedM2VirtualTargets`, and advance sample index `tick_idx` 1-to-1 at 20 Hz (`50 ms` per sample, matching M1 `.srctraj.zst` 20 Hz sample rate).
     - When `tick_idx >= target.sample_count`, call `stopAutoc(flightlog::kReasonPathComplete, true)` — identical to M1 end-of-path!
  4. **Virtual 1 m hull-sphere contact (`FR-024`, Clarification Q4):**
     - Each M2 tick, compute `dist_to_target = (target_pos - craft_pos).norm()`. If `dist_to_target < 1.0f`, **do NOT disengage**; set `flightlog::kStatusVirtualHullContact` (bit 25 of `TickRecord::status_flags`) and increment a per-span counter logged on console/summary.
  5. **MCO parity test (`FR-020`):**
     - Add `tests/xiao_m2_synthetic_cam_tests.cc` exercising the exact embedded unpack + `projectPerceptionTick()` + `gather_tracker_inputs()` path against desktop `CrrcsimTrackerHelper`/desktop `projectPerceptionTick()` across level, rolled, pitched, yawed, crossing, inverted, airframe-occluded, out-of-FOV, and blind-to-visible transitions, asserting `≤ 1e-5` agreement on all 46 tracker perception slots + 24 craft common slots (`70` total) when unpacked from `PackedTargetSample` (and exact float parity for identical poses).
- **Rationale:** Sharing `projectPerceptionTick()`, `gather_tracker_inputs()`, and the engage-origin code path makes sim-to-real sign/frame divergence structurally impossible.
- **Alternatives considered:**
  - *Re-implement lightweight camera projection in `msplink.cpp`:* Rejected — violates single-source-of-truth and invites Mars Climate Orbiter bugs.

---

## R9. Self-Contained Flight Log v9 Format & Multi-Version Decoders (`FR-021`, `FR-022`)

- **Decision:** Bump `flightlog::kFormatVersion` from `8` → **`9`** in `xiao/include/flight_log_format.h` (keeping `kMinSupportedVersion = 6` so v6/v7/v8 logs remain decodable):
  1. **Mode-aware compile-time input block in `flight_log_format.h`:**
     - Under `AUTOC_MODE_TRACKER`: `kNumInputs = TRACKER_NN_INPUT_COUNT` (`70`), `kLayoutSignature = kTrackerInputLayoutSignature`, slot names from `kTrackerInputMeta`, and `defaultScaleTable()` assigns scales by `TrackerInput` enum name (`bearing_*` → `kScaleNN4` [±4 rad, `0.007°` res], `cep` → `kScaleNN4`, `beacon_pair_span` → `kScaleNN4` [normalized log-span], `span_rate` → `kScaleNN8`, `target_tilt_{sin,cos}` → `kScaleUnit`, `time_since_seen` → `kScaleUnit`, plus the shared `CraftCommonInputs` tail).
     - Under `AUTOC_MODE_PATHGEN` (default): `kNumInputs = NN_INPUT_COUNT` (`49`), `kLayoutSignature = kNNInputLayoutSignature`, slot names from `kPathgenInputMeta`.
  2. **`EngageHeader` v9 (`38 → 50 B`, `+12 B` once per span):**
     - Append `int32_t source_scenario_index` (`-1` in M1; M1 scenario/arena ID `0..293` in M2) and `uint8_t source_library_id[8]` (zeros in M1; 8-byte `.srctraj.zst` hash in M2). Preserve `EngageHeaderV7` (29 B) and `EngageHeaderV8` (38 B) for legacy decoding.
  3. **`TickRecord` v9 (`+8 B` per tick):**
     - Append `int16_t target_quat[4]` (Hamilton `(w,x,y,z)` scaled by `kScaleUnit = 32767.0f`; `(32767,0,0,0)` in M1, exact virtual target quaternion in M2).
     - `rabbit[3]` carries virtual target 3D NED position in both M1 and M2 (zero field duplication!).
     - Add `kStatusVirtualHullContact = (1u << 25)` to `status_flags` (`0 B` extra per tick!).
     - **Flash budget verification:**
       - M1 (`49` inputs) v9 `TickRecord`: `156 B` × `7,200` ticks = `1,123,200 B` = **`53.6%`** of 2 MB (`≤ 70%` PASS).
       - M2 (`70` inputs) v9 `TickRecord`: `198 B` × `7,200` ticks = `1,425,600 B` = **`68.0%`** of 2 MB (`≤ 70%` PASS — fits inside the existing `static_assert` without relaxing the budget!).
  4. **Decoders & Renderer:** Update `src/analytics/flightlog_decode.py` (`SUPPORTED_VERSIONS = (5, 6, 7, 8, 9)`), `xiao/web/flight_logger.html`, `tools/renderer.cc` (`-x` flight-log playback — renders both chase ribbon and target ribbon + wingtip attitude for M2 logs!), and `tests/flightlog_roundtrip_tests.cc` (testing BOTH 49-input M1 v9 and 70-input M2 v9 round-trips plus legacy v6/v7/v8 reading).
- **Rationale:** Achieves 100% self-contained M2 replay (zero S3 fetch required), exact scenario/arena provenance, and virtual hull-contact flagging while staying strictly inside the existing 2 MB QSPI flash duration budget.
- **Alternatives considered:**
  - *Separate `target_pos[3]` + `target_quat[4]` (`+14 B`/tick → `204 B` in M2):* Rejected — duplicates `rabbit[3]` and breaches the `203 B` (`70%`) flash budget `static_assert`.

---

## R10. Coordinate Conventions Doc Sync (`FR-006`)

- **Decision:** Update `docs/COORDINATE_CONVENTIONS.md` after R1–R4 settle so it documents the exact `047` state in one pass: Layout v7 (`49` M1 / `70` M2, `3` outputs, retired `SPECIFIC_ENERGY` / `SCORE_GRAD_*` / predictor head, `log(span)`, updated `kCruiseSpeed_mps`, `acX ÷ 2 g`, `acY ÷ 1 g`, `dBnd = exp(-d/25)`, `bClR ÷ 26`), frozen-wind estimated airspeed (`LOITER → AUTOC=Y`), `1.26 mm` circular `73.5°` optic (`0.548°/px`, `2 px` min span), synced pitch plant & `fw_ff_pitch = 50` / `rc_expo = 65` / `msp_override_channels = 175`, and M2 virtual-target shared engage-origin + flight log v9.
- **Rationale:** One clean sync avoids updating the same tables twice.
