# Tasks: 046 M2 Tracking — Tuned Airframe, Camera-Updated M2 Dust-Off & Layered Vision Realism

**Input**: Design documents from `/specs/046-m2-tracking/`
**Prerequisites**: [plan.md](plan.md), [spec.md](spec.md), [research.md](research.md), [data-model.md](data-model.md), [contracts/camera-signal-contract.md](contracts/camera-signal-contract.md), [contracts/nn-layout-v5.md](contracts/nn-layout-v5.md), [quickstart.md](quickstart.md)

**Tests**: Required by Constitution I (Testing-First) and the Mars Climate Orbiter rule (automated sign + magnitude cross-check tests for every coordinate, projection, alignment, or signal-layer change; bench verification before flight). Write tests first and confirm they fail before implementing.

**Organization**: Grouped by user story in strict priority order (`P1` → `P2` → `P3`) and dependency-safe execution order (Setup → Foundational → US1 [parallel Hardware Track] → US3 [Camera & `PERFECT` Signal] → US2 [Layout v5, `tracker_dmp_inspect`, 17-Panel PNGs & Smoke] → US4 [800-Gen `PERFECT` Bake] → US5 [Composable `REALISTIC` Layers & `042` Hardware Pushback] → US6 [Dual Xiao M1/M2 Bench Prototype & Optional Cleanup] → Polish).

## Format: `[ID] [P?] [Story] Description`

- **[P]**: Can run in parallel (different files, no dependencies on incomplete tasks)
- **[Story]**: User story tag (`[US1]`..`[US6]`) for story phases only (omitted in Setup, Foundational, Polish)
- Exact file paths included in every task; every constrained entity field cites `data-model.md` explicitly

---

## Phase 1: Setup (Shared Infrastructure & Baseline Verification)

**Purpose**: Confirm clean starting state, verify `045-final` preservation, and ensure pinned `045-t3` source dumps are cached locally before any code edits.

- [x] T001 Verify clean `046-m2-tracking` build and full test baseline (`ctest --test-dir build --output-on-failure`) plus `045-final` tag intact for Article 1/2 M1 flights in `CMakeLists.txt`
- [x] T002 [P] Confirm pinned `045-t3 g800` M1 source dump (`s3://autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/gen9200.dmp.zst`) is present in local `AUTOC_DMP_CACHE`, extract its Layout v4 weights via `build/nnextractor -k autoc-9223370240511720344-2026-12-04T00:10:55.463Z -g 800 -o nn_weights.dat -i autoc.ini`, and run `build/autoc -i autoc-eval.ini` while still on Layout v4 to generate/cache the 7×7 (`49`-scenario) novel-path `045-t3` M1 eval dump
- [x] T003 [P] Add Layout v5 widths (`49`, `70`) to `LAYOUT_WIDTHS` and add `specs/046-m2-tracking` to `SCAN_DIRS` in `scripts/check_input_layout_literals.py`

---

## Phase 2: Foundational (Pre-Break Source Export & M2 Plumbing Parity — BLOCKS US2–US6)

**Purpose**: Decouple M2 source trajectories from M1's `NNInputs` layout version *before* Layout v4 → v5 cutover (`FR-005a`), and land the three M1-vs-M2 plumbing parity fixes surfaced by `R6` (`FR-005b`). *(US1 Hardware Track A is independent and may execute in parallel.)*

**⚠️ CRITICAL**: T004–T008 MUST complete and export `045-t3` `.srctraj.zst` files **before** any Layout v5 change in US2 (otherwise `AircraftState::serialize` will fail-loud reject `045-t3`'s Layout v4 `gen9200.dmp.zst`).

### Pre-Break Topology-Independent Source Library (`FR-005a`)

- [x] T004 Write failing unit tests for `SourceTrajectoryLibrary` roundtrip serialization, zstd compression, fail-loud version check (`SourceTrajectoryLibrary.formatVersion` per `data-model.md` §5), and `loadSourceDmp` `.srctraj.zst` loading in `tests/source_dmp_loader_tests.cc`
- [x] T005 Define `SourceTrajectoryLibrary` (citing `data-model.md` §5: `SourceTrajectoryLibrary.formatVersion`, `SourceTrajectoryLibrary.effectiveMasterSeed`, `SourceTrajectoryLibrary.sourceRunKey`, `SourceTrajectoryLibrary.runConfig`, `SourceTrajectoryLibrary.trajectories`) in `include/autoc/eval/source_trajectory.h` and implement `.srctraj.zst` local + S3 cache-through (`s3GetDmpBlob` / `AUTOC_DMP_CACHE`) read/write support in `src/eval/source_dmp_loader.cc`
- [x] T006 Add `tools/extract_source_traj.cc` CLI target to `CMakeLists.txt` that exports any current-layout `.dmp[.zst]` into a topology-independent `.srctraj.zst` archive
- [x] T007 Build `extract-source-traj` and export pinned `045-t3 g800` (294 train scenarios) and the 7×7 `045-t3` novel eval run (49 scenarios) to `.srctraj.zst` artifacts (cached locally + uploaded `retain=keep` to `autoc-m1` / `autoc-eval` with recorded provenance in `specs/046-m2-tracking/README.md`)

### M2-vs-M1 Plumbing Parity (`FR-005b`)

- [x] T008 [P] Write failing unit tests in `tests/tracker_plumbing_parity_tests.cc` covering: (a) shared `subseeds.wind` bit-equality vs independent chase `entry`/`craft`/`camera`/`rabbit`/`simNoise` streams (`data-model.md` §5), (b) target-anchored chase spawn sign & magnitude (`4.5 m` behind `source[0]` along target velocity + independent dither, clamped to `computeEntrySafeBounds(flightArena)`), (c) unified `applyBoardAlignToQuat` on `aircraftState` vs explicit `q_true` camera raycast (MCO sign/magnitude check proving gyro/accel/quat share one FC frame and `CraftCompassYawSigmaDeg` is live in M2), and (d) tracker source-length `tick_horizon` crash padding bitwise parity between `EvalResultsLite` and full `computeScenarioScores`
- [x] T009 Implement shared-wind / independent-chase seed split (`subseeds.wind` from source scenario seed, chase streams from M2 `activeScenario.scenarioSeed` per `data-model.md` §5) in `src/autoc.cc` and `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp`, plus target-anchored arena-clamped chase spawn in `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp`
- [x] T010 Remove the `trackerActiveTick ?` special-case on `aircraftState.setOrientation(applyBoardAlignToQuat(q))` in `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp` and pass explicit `q_true` into `CrrcsimTrackerHelper::initScenario`/`tick` (`crrcsim/src/mod_inputdev/inputdev_autoc/crrcsim_tracker_helper.h`, `crrcsim/src/mod_inputdev/inputdev_autoc/crrcsim_tracker_helper.cpp`, `src/eval/tracker_tick_rule.cc`, `include/autoc/eval/tracker_tick_rule.h`) so camera raycasting uses true airframe orientation while the NN reads unified FC-frame attitude/gyro/accel (`data-model.md` §5)
- [x] T011 Thread per-scenario `sourceTickCount` (`min(source.samples.size(), maxSimTicks)` per `data-model.md` §5) through `ScoringParams` / `computeSingleScenarioScore` (`include/autoc/eval/fitness_decomposition.h`, `src/eval/fitness_decomposition.cc`) and both `EvalResultsLite` (`crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp`) and parent `computeScenarioScores` (`src/eval/fitness_decomposition.cc`), replacing dummy `pathList[i]` horizon in tracker mode
- [x] T012 Run `ctest --test-dir build --output-on-failure` and verify all Phase 2 tests (`source_dmp_loader_tests`, `tracker_plumbing_parity_tests`, `fitness_decomposition_tests`) pass

**Checkpoint**: Topology-independent `045-t3` `.srctraj.zst` library exported and all M2-vs-M1 plumbing parity defects closed with unit tests green.

---

## Phase 3: User Story 1 — Article 1 Tuned-ACRO Flight, Plant Sync & Optional Article 2 First Flight (Priority: P1) 🎯 Hardware Track

**Goal**: Eliminate Article 1's `2–3 Hz` pitch oscillation with mechanical pitch-reflex trim + INAV `fw_ff_pitch: 70 → 50` on the unchanged `045-t3` genome, align `crrcsim/models/hb1_streamer.xml` to the flight-confirmed pitch stiffness/FF, fix 59 Hz blackbox heading analysis, and optionally bring Article 2 (`HGLRCF722LITE`) onto the same baseline.

**Independent Test**: Single Article 1 flight session (`PILOT_MANUAL` glide trim + `PILOT_ACRO` `±30 °/s` pulses + ≥ 4 engaged `045-t3` spans) verified via `flight_gates.py`, `nav_span_scan.py`, `nav_accel_fit.py`, `nav_heading_check.py`, and 50 Hz FRF comparison, plus a 294-scenario sim regression check confirming `0/294` crashes on `045-t3` after the 2-line XML update.

### Tests & Tooling for User Story 1

- [x] T013 [P] [US1] Fix sample-rate-aware minimum block threshold (`max(10, int(0.35 * fs))`) in `specs/045-m2-tracking/nav_heading_check.py` so `59 Hz` (`blackbox_rate_denom = 32`) logs pass without false "no straight & level samples", and verify directly against `flight-results/flight-20261206` (`+0.66°` bias) and `flight-results/flight-20261108` (`FR-003`)

### Hardware Flight & Plant Alignment for User Story 1

- [x] T014 [US1] Apply Article 1 mechanical up-elevon reflex/CG trim (clearing `−78 µs` manual glide bias) and INAV CLI `fw_ff_pitch = 50` (optional gentle `tpa_rate = 20–25` at `tpa_breakpoint = 1500`), verify `diff all` read-back before/after reboot, erase FC SPIFLASH + Xiao QSPI (`ERASE:ALL`), and fly Article 1 Flight 2 on unchanged `045-t3 g800` (`f9e3217988972c2e`) (`FR-001`) *(flown 2026-12-08: 3 clean spans, 1,651 ticks / 82.6 s, `fw_ff_pitch=50`, `servo 1/2 = 1422/1578`, calm mid-50s °F)*
- [x] T015 [US1] Decode Flight 2 blackbox + Xiao v7 log (`flight_gates.py`, `nav_span_scan.py`, `nav_accel_fit.py`, `nav_heading_check.py`, 50 Hz FRF) and record gate verdict (`SC-001`: `pitch 2–3 Hz` drop ≥ 25% from `79.0 °/s`, `az_osc_m` drop, `roll35 < 82 °/s`, `dist ≤ 10 m`, 0 faults) in `specs/046-m2-tracking/flight-report-art1-flt2.md` *(ALL GATES PASS: `p23 = 43.2 °/s` [−45.3%], `p35 = 34.6 °/s` [−25.6%], `r35 = 33.1 °/s` m, `az = 1.50 g` [−32.3%], `dist = 7.17 m` / `goal = 6.59 m`, `servoSat 27.4%→3.4%`, `3/3` spans clean)*
- [x] T016 [US1] Sync confirmed `fw_ff_pitch = 50` into `xiao/inav-hb1.cfg` and apply the 2-line pitch stiffness/FF update (`Cm_a="-0.85"`, `Cm_de="-0.52"`, `kFF="1.613"`) in `crrcsim/models/hb1_streamer.xml` (`FR-002`)
- [x] T017 [US1] Run 294-scenario sim regression on `045-t3 g800` and closed-loop pitch FRF check verifying `0/294` crashes and `±15%` gain parity in both `0.5 Hz` steady-turn and `2.5–3.2 Hz` short-period bands (`SC-002`) *(superseded & closed by `T040h` Bode-synced pitch plant `Cm_a=-0.60, Cm_de=-0.68, kCraftCmQ=-1.35`, `11/11` eval tiers PASS incl. `294/294` on `tier3-craft`, and 2026-12-16 Flight 4 verifying real `p23=16.5 °/s` vs sim `16.9 °/s`)*
- [ ] T018 [P] [US1] *(Deferred → `047`, operator 2026-12-15)* Calibrate Article 2 (`HGLRCF722LITE`) accelerometer, external compass, `GPS_ONLY`, `AIR_4G`, 2-GNSS, and tuned ACRO (`xiao/inav-hb1-art2.cfg`), pass props-off bench gate, fly initial M1 flight, and feed into multi-article plant centering (`FR-004`)

**Checkpoint**: Article 1 Flight 2 confirms tuned pitch plant and `hb1_streamer.xml` is synced cleanly for M2 bakes.

---

## Phase 4: User Story 3 — Consolidated Field-Measured Camera Geometry, `PERFECT` Signal Mode & Renderer Sync (Priority: P1)

**Goal**: Consolidate camera angular scale (`CameraDegPerPixel`) to a single source of truth, configure `042` Field Session 1's `1.26 mm` wing-leading-edge optic (`0.548°/px`, circular `CameraMaxHalfAngleDeg = 73.5°`, `100 m` range, 3-primitive airframe obstruction), add fail-loud `TrackerSignalMode = PERFECT | REALISTIC` (with `PERFECT` active and zero `.dmp` schema break), and synchronize `tools/renderer.cc` + `dmp-dump --obstruction-report`.

**Independent Test**: Unit/contract tests pass for `1.26 mm` equidistant projection + circular `73.5°` clip + 3-primitive obstruction (MCO sign/magnitude verified), startup aborts loudly when `TrackerSignalMode` is omitted or invalid, `PERFECT` mode returns locked `q=9`/`CEP=0.02` for all unobstructed in-FOV beacons `≤ 100 m`, and `renderer` + `dmp-dump -O` display the exact configured lens/obstruction geometry.

### Tests for User Story 3 (TDD First ⚠️)

- [x] T019 [P] [US3] Write failing MCO sign-and-magnitude projection & circular-vignette tests (`CameraConfig.pixels_h`, `CameraConfig.pixels_v`, `CameraConfig.deg_per_px`, `CameraConfig.max_half_angle_deg`, `CameraConfig.mount_offset_body`, `CameraConfig.mount_orientation_body`, `BeaconConfig.mount_body` per `data-model.md` §2) for both `1.26 mm` (`0.548°/px`, `73.5°`) and `1.8 mm` (`0.304°/px`, `90.0°`) optics + 3-primitive obstruction in `tests/camera_projection_tests.cc`
- [x] T020 [P] [US3] Write failing fail-loud config & `PERFECT`-mode perception tests (`TrackerSignalMode` required with no silent default, `CameraCount == 1`, `CameraMaxHalfAngleDeg ∈ (0, 90.0]` per `data-model.md` §2–§3 and `contracts/camera-signal-contract.md` §1–§2) in `tests/signal_model_tests.cc` and `tests/contract_config_tests.cc`

### Implementation for User Story 3

- [x] T021 [P] [US3] Consolidate `CameraConfig` and `BeaconConfig` into a single source of truth in `include/autoc/eval/camera_config.h` (citing `data-model.md` §2: `CameraConfig.pixels_h`, `CameraConfig.pixels_v`, `CameraConfig.deg_per_px`, `CameraConfig.max_half_angle_deg`, `CameraConfig.mount_offset_body`, `CameraConfig.mount_orientation_body`, `BeaconConfig.mount_body`; no in-class silent defaults on `WorkerInit`-carried structs) and remove duplicate hardcoded constants across `include/` and `src/` (`FR-010`, `FR-011`)
- [x] T022 [US3] Implement circular off-axis vignette clip (`sqrt(θx² + θy²) ≤ maxHalfAngleRad()` using `CameraConfig.max_half_angle_deg` per `data-model.md` §2) in `src/eval/camera_projection.cc` and `computeEffectiveField` / `obstructionOnsetDeg`, verified with `gp_scalar`/`gp_vec3`/`gp_quat` (Constitution VI) (`FR-011`)
- [x] T023 [US3] Add `TrackerSignalMode`, `SignalHoldMode`, `SignalLayerConfig`, and `PerceptionCarryState` extensions (citing `data-model.md` §3: `TrackerSignalMode`, `SignalHoldMode`, `SignalLayerConfig.SignalLayerSnrQuality`, `SignalLayerConfig.SignalLayerAcquisition`, `SignalLayerConfig.SignalLayerRateSmear`, `SignalLayerConfig.SignalLayerBackdropClutter`, `PerceptionCarryState.has_prev_geom_bearing`, `PerceptionCarryState.prev_geom_bearing_x_rad`, `PerceptionCarryState.prev_geom_bearing_y_rad`, `PerceptionCarryState.hold_bearing_x_rad`, `PerceptionCarryState.hold_bearing_y_rad`) to `include/autoc/eval/signal_model.h`, `include/autoc/eval/tracker_tick_rule.h`, `include/autoc/rpc/protocol.h` (`WorkerInit`-only, zero `.dmp` schema break), and `include/autoc/util/config.h` / `src/util/config.cc` (`FR-012`)
- [x] T024 [US3] Implement fail-loud startup validation and one-line `TrackerPerception:` summary logging (`contracts/camera-signal-contract.md` §1) in `src/autoc.cc`, and wire `TrackerSignalMode::PERFECT` bypass (locked `TRACKING`, `q=9`, `CEP=0.02`, no CDMA/aspect cutoff, geometric + 3-primitive obstruction active per `contracts/camera-signal-contract.md` §2) in `src/eval/tracker_tick_rule.cc` (`FR-012`)
- [x] T025 [P] [US3] Synchronize `tools/renderer.cc` for full M2 playback compatibility: replace stale hardcoded `kBeaconLeftMountBody`/`kBeaconRightMountBody` (`±0.45 m` → measured `±0.386 m`), `kCamOffsetY`, `kCamOffsetZ`, and `kBeaconSepM` with shared `camera_config.h` constants; clamp wide-FOV 3D frustum pyramid display tan angle (`≤ 75°`); render exact equidistant 2D HUD + circular `CameraConfig.max_half_angle_deg` (`data-model.md` §2) boundary + obstruction contour + per-beacon `TRACKING`/`HOLDING`/`ACQUIRING`/`SEARCHING` indicators; and verify 3D ribbons, chase→target segments, HUD parallax, and `N`/`P` lock-event scrubber all work cleanly on Layout v5 (`3`-output) M2 dumps (`FR-014`)
- [x] T026 [P] [US3] Wire `CameraMaxHalfAngleDeg` into `emitObstructionReport` (`dmp-dump -O`) in `tools/dmp_dump.cc` so effective-field solid angles and obstruction onset match the `73.5°` circular clip (`contracts/camera-signal-contract.md` §3)
- [x] T027 [US3] Run `ctest --test-dir build --output-on-failure` and verify all camera projection, obstruction, config fail-loud, and `PERFECT`-mode tests pass

**Checkpoint**: Consolidated `1.26 mm` camera geometry, fail-loud `TrackerSignalMode = PERFECT`, renderer HUD/frustum, and `-O` obstruction report all verified and green.

---

## Phase 5: User Story 2 — Layout v5 Cutover, Tooling & 17-Panel PNG Parity, M2 Smoke & Input-Domain Gate (Priority: P1) 🎯 M2 Pipeline MVP

**Goal**: Land clean-cut Layout v5 (`49` M1 / `70` M2 inputs, `3` control-only outputs — retiring `SPECIFIC_ENERGY`, `SCORE_GRAD_*`, and the dead `r² ≈ 0` auxiliary span-predictor head while keeping `craft_hist_8`), fix `tracker_dmp_inspect`, restore full 17-panel M2 PNG parity (`scripts/generate_pngs.sh m2`), repoint tracker `.ini` files to `045-t3` `.srctraj.zst` + add `autoc-basic-m2.ini`, run a fast `PERFECT` M2 smoke via `scripts/train.sh`, and run `input_domain.py` to gate any bearing/span rescaling.

**Independent Test**: Clean `scripts/rebuild-perf.sh` + `ctest` (100% pass including Layout v5 signature/literal tests & `ini_pair_consistency_tests`), zero Constitution VI raw-type hits on touched files, fast `autoc-basic-m2.ini` smoke completes cleanly, `scripts/generate_pngs.sh m2` renders all 17 PNG panels without errors, `tracker_dmp_inspect` reads local `.dmp.zst` & `autoc-m2` S3 keys, and `input_domain.py` reports bounds/spreads/sentinels for all 70 M2 slots.

### Tests for User Story 2 (TDD First ⚠️)

- [ ] T028 [P] [US2] Write failing tests for `tracker_dmp_inspect` resolving `S3Bucket` (`autoc-m2`) and transparently decompressing local `.dmp.zst` files (Constitution V fail-loud) in `tests/tracker_dmp_inspect_tests.cc` (`FR-006`)
- [x] T029 [P] [US2] Update Layout v5 assertions (`kNNHistoryLayoutVersion == 5`, `CraftCommonInputs` 24 slots, `NNInputs` 49 inputs / 3 outputs, `TrackerInputs` 70 inputs / 3 outputs per `data-model.md` §1 & `contracts/nn-layout-v5.md` §1–§2) in `tests/nn_layout_tests.cc`, `tests/flightlog_roundtrip_tests.cc`, `tests/fitness_decomposition_tests.cc`, and `tests/ini_pair_consistency_tests.cc` (retiring `EnablePredictorHead` key check, adding `TrackerSignalMode` & `CameraMaxHalfAngleDeg` agreement checks)

### Atomic Layout v5 Cutover & Predictor Retirement (`FR-007`, `FR-009`)

- [x] T030 [US2] Cut `CraftCommonInputs` from 28 → 24 slots (deleting `specific_energy` and `score_grad_{x,y,z}` while keeping `craft_hist_8`), bump `kNNHistoryLayoutVersion` `4 → 5`, and retire `kNumSpanPredictHorizons` / `kNumSpanAuxOutputs` so `TRACKER_NN_OUTPUT_COUNT = 3` (`data-model.md` §1) in `include/autoc/nn/nn_inputs.h` and `include/autoc/nn/topology.h`
- [x] T031 [US2] Update all Layout v5 gather/eval/scoring/selection callers atomically with zero shims (Constitution III): remove `SPECIFIC_ENERGY` & `SCORE_GRAD_*` slot writes in `src/nn/evaluator.cc`, `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp`, `crrcsim/src/mod_inputdev/inputdev_autoc/crrcsim_tracker_helper.cpp`, `src/eval/tracker_stepper.cc`, `tools/nn2cpp.cc` (drop `ConeConstants`/`SCORE_GRAD` emission), and delete `computeSpanPredictionError` / `prediction_score` / `EnablePredictorHead` in `src/eval/fitness_decomposition.cc`, `include/autoc/eval/fitness_decomposition.h`, `src/eval/selection.cc`, `include/autoc/eval/selection.h`, `src/autoc.cc`, `include/autoc/util/config.h`, `src/util/config.cc`
- [x] T032 [P] [US2] Fix `tools/tracker_dmp_inspect.cc` to honour `cfg.s3Bucket` (`autoc-m2`) instead of `trackerSourceBucket` and reuse shared zstd magic-sniffing decompression for local `.dmp.zst` files (`FR-006`)

### 17-Panel M2 PNG Parity & Analytics Updates (`FR-016a`, `contracts/nn-layout-v5.md` §4)

- [x] T033 [P] [US2] Update `tools/dmp_dump.cc` tracker `--csv-only` to drop `spP1,spP2,spP3,spdR` and emit `dist,along,mult` via the shared `FitnessComputer` (retaining unscaled `Es_m,Ps_mps,bClR_ms` so `energy_progress.py` stays green)
- [x] T034 [P] [US2] Update `src/analytics/input_investment.py` to parse both `kPathgenInputMeta` and `kTrackerInputMeta` (auto-selected by `n_in`) with Layout v5 `NEW_SLOTS`, fix `TimeLimit` non-crash check (`in {"Eval","HullStrike","Sim","Boot"}`) in `src/analytics/tracking_by_wind.py` and `src/analytics/tracking_by_path_progress.py`, update `3.048 m` refs to `3.0 m` (`FitGoalAlong`) in `src/analytics/intercept_analysis.py` and `src/analytics/score_by_path.py`, and update `scripts/generate_pngs.sh` (retire `predictor_analysis.py`, forward `--variation-ramp` to `plot_gen_diag.py`)
- [x] T035 [P] [US2] Verify `src/analytics/flightlog_decode.py` and `xiao/web/flight_logger.html` decode Layout v5 v7 flight logs (`49` M1 / `70` M2 inputs, `3` outputs) cleanly via `tests/flightlog_roundtrip_tests.cc`

### Tracker Configs, Clean Perf Build, Smoke & Input-Domain Gate (`FR-005`, `FR-008`)

- [x] T036 [US2] Update `autoc-tracker.ini`, `autoc-eval-tracker.ini`, and `autoc-eval-tracker-visual.ini` (and create `autoc-basic-m2.ini` fast smoke config) to point `TrackerSourceRun` at the exported `045-t3` `.srctraj.zst` libraries, set `042` `1.26 mm` optic (`CameraDegPerPixel = 0.548`, `CameraMaxHalfAngleDeg = 73.5`, `CameraDetectionRangeM = 100.0`), set explicit `TrackerSignalMode = PERFECT`, align M1 parity keys (`OobCrashPenaltyWeight = 10.0`, `ExpectedScenarioCount = 294`, `AeroStandardPath3 = randomA`, `RandomPathSeedA = 12345`, `VariationRampStep = 0`), and remove retired `EnablePredictorHead` (`contracts/camera-signal-contract.md` §1)
- [x] T037 [US2] Run clean `bash scripts/rebuild-perf.sh` (Constitution IV), full `ctest --test-dir build --output-on-failure` (Constitution II), and Constitution VI raw-type grep audit across touched `src/eval/`, `src/nn/`, `include/autoc/eval/`, `include/autoc/nn/` files
- [x] T038 [US2] Implement `specs/046-m2-tracking/input_domain.py` reporting min/max/mean/std/p05/p95/saturation/sentinel rates for all 70 M2 input slots from `dmp-dump --csv-only` (`FR-008`)
- [x] T039 [US2] Run fast `PERFECT` M2 smoke via `bash scripts/train.sh autoc-basic-m2.ini logs/autoc-046-smoke-m2.log` (Constitution IX), verify `scripts/generate_pngs.sh m2` renders all 17 PNG panels cleanly, inspect with `tracker_dmp_inspect` & `renderer`, and run `input_domain.py` to decide whether isotropic bearing scaling or `log(span)` (`Proposal C`) is warranted before Phase 6 (`SC-003`)
- [x] T040 [US2] *(Conditional on T039 `input_domain.py` dead-band gate)* If `beacon_pair_span` or bearings show dead bands (`std < 0.05`), apply isotropic bearing scaling and/or normalized `log(span)` in `include/autoc/nn/nn_inputs.h` & `src/nn/evaluator.cc`, add unit tests, and re-verify via `rebuild-perf.sh` + `ctest` (`FR-008`) *(2026-12-08: triggered by `046-t1` Gen 277 `input_domain.py` showing `spn0` `68.7%` zeros / `std=0.043` and `dspn` `95%` fake `0↔valid` spikes up to `-27.3 rad/s`; implemented `encode_log_span` + gated 200 ms `encode_log_span_rate` + `SeparationMinResolvablePx=2.0` + wind-pinned `VariationRampStep=40` + M2 perf caching — see `specs/046-m2-tracking/t1-stall-research.md`)*

**Checkpoint**: M2 Layout v5 pipeline, `045-t3` source library, `1.26 mm` `PERFECT` camera, 17-panel PNG suite, and `input_domain.py` are all verified end-to-end (`SC-003`).

---

## Phase 5B: Intermediate Generic Plant, Estimated-Airspeed & Sensor Fixes → M1 Refresh (Post-`046-t3` Overnight)

**Purpose**: Capture everything learned from overnight `autoc-046-t3-m2-perfect` (including the `046-t3` groundspeed-in-headwind discovery and `046` Flight 2 pitch-plant confirmation), apply the shared M1/M2 fixes once cleanly, rerun and validate M1, and export a fresh `.srctraj.zst` library before launching the final Phase 6 `PERFECT` M2 bake (`046-t4`). *(Bearings in raw equidistant radians and body-frame `inX/Y/Z` stay unchanged.)*

**Execution Order**: `T040a` (overnight M2 inspection & stop) → `T016`/`T017` (Flight-2 plant sync) + `T040b`–`T040d` (generic airspeed/sensor fixes + tests) → `T040e` (M1 rerun & eval) → `T040f` (`.srctraj.zst` export) → Phase 6 (`T041`–`T045`, M2 rerun & eval).

- [x] T040a [US4] Inspect overnight `autoc-046-t3-m2-perfect` results (`scripts/generate_pngs.sh m2 logs/autoc-046-t3-m2-perfect.log --out specs/046-m2-tracking/`), audit convergence / wind split / `energy_progress` / `g_load` / `input_domain.py` for any additional generic fixes, record findings in `specs/046-m2-tracking/t1-stall-research.md`, and cleanly stop `046-t3` (`PID 20109`) *(stopped cleanly at Gen 476: `Best=-16,105.8`, `8.9%` streak, `rotRatio=2.34`, `0/294` OOB, `1/294` spawn-inside-hull `HullStrike`; findings recorded in `t1-stall-research.md` §6)*
- [x] T040b [US2] Implement **estimated airspeed** in CRRCSim (`crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp`, feeding slot #50 `AIRSPEED` / `vel` via `aircraftState.setRelVel()` instead of raw GPS groundspeed `velocity_vector.norm()`): frozen horizontal wind snapshot per scenario (`include/autoc/eval/airspeed_estimator.h`, `wind_z = 0`, `σ = 1.5 m/s` 2.5σ-clamped residual error). Added Mars Climate Orbiter unit tests (`tests/airspeed_estimator_tests.cc`: headwind/tailwind sign+magnitude, all-attitude vertical dive, zero vertical wind invariant, error clamp)
- [x] T040c [P] [US1] Expose airspeed estimate over `MSP2_INAV_LOCAL_STATE` (`inav/src/main/fc/fc_msp.c` v3 76 B — pitot `getAirspeedEstimate()` when fitted, plus horizontal `estimatedWind[0..1]`, never `wind[2]`) and update `xiao/src/msplink.cpp` to snapshot wind at engage and feed `aircraftState.setRelVel()` from estimated airspeed instead of GPS `velocity.norm()` *(completed 2026-12-12: INAV `e681e629` + Xiao `3cc791f228f9ee75` flashed to Article 1, `msp_override_channels=175`, `nav_fw_bank_angle=60`, `fw_loiter_direction=LEFT`; props-off bench gate passed in `eval-results/bench-20261212/` — v8/Layout v6 decode clean, `0` overruns/drops, `NAVPOSHOLD`+`MANUAL` overridden cleanly to ACRO, 17 ms RC9 pilot escape, TX-cycle recovery verified, INAV blackbox wiped to `0 B` for `T040g` flight)*
- [x] T040d [US2] Bundle generic `CraftCommonInputs` conditioning + M2 spawn-guard fixes alongside `T016` (`hb1_streamer.xml` `Cm_a=-0.85, Cm_de=-0.52, kFF=1.613` + `xiao/inav-hb1.cfg` `fw_ff_pitch=50`): (a) `computeTrackerChaseSpawnOffsets()` (`include/autoc/eval/scenario_meta_apply.h`) anchors `2.5×` behind target (`7.5 m`) with `≥ 2.0 m` behind-plane + `≥ 5.0 m` 3D separation guard before arena clamp, (b) `acX ÷ 2.0 g` & `acY ÷ 1.0 g` (knife-edge kept; `acZ ÷ 8.0 g` 3-lag unchanged), (c) `dBnd = exp(-d/25 m)` zero-when-safe & `bClR ÷ 26.0 m/s`, (d) bumped `kNNHistoryLayoutVersion` `5 → 6` + `nn2cpp` scale guards, clean `scripts/rebuild-perf.sh` + `57/57` CTest pass
- [x] T040e [US1] Rerun full 800-gen M1 bake (`bash scripts/train.sh autoc.ini logs/autoc-046-m1-airspeed.log`) on the synced pitch plant + estimated airspeed + sensor fixes, generate M1 PNGs (`scripts/generate_pngs.sh m1`), run `autoc-eval.ini` (novel paths + `tracking_by_wind` + `pitch 2–3 Hz` comparison vs `045-t3 g800`), and pin passing elite `retain=keep` in `autoc-m1` *(completed 2026-12-11: `Best=-94,352.55` bit-exact `tier0-repro`, `0/294` train & `830/830` nominal novel crashes, `p23=15.14/14.01 °/s`, `p35=10.31/8.91 °/s`, `r35=1%` share, `0/294` over `027` slew; pinned `retain=keep` & documented in `specs/046-m2-tracking/m1-airspeed-report.md`)*
- [x] T040f [US2] Export the new pinned M1 elite (294 train + 49 novel-eval scenarios) via `build/extract-source-traj` to `.srctraj.zst` (cached locally + pinned `retain=keep` in `autoc-m1`/`autoc-eval`), update `TrackerSourceRun` in `autoc-tracker.ini` / `autoc-eval-tracker.ini` / `autoc-eval-tracker-visual.ini` / `autoc-basic-m2.ini`, and verify fast `autoc-basic-m2.ini` smoke + `input_domain.py` before launching Phase 6 M2 (`T041`) *(completed 2026-12-11: train `autoc-9223370240019786002-2026-12-09T16:49:49.805Z/gen9200.srctraj.zst` + 7x7 eval `autoc-9223370239833082690-2026-12-11T20:41:33.117Z/gen9999.srctraj.zst` pinned `retain=keep`; 5-gen smoke `logs/autoc-046-t4-smoke-m2.log` green in 6.7 s: 70/70 inputs clean, 0/24 zero-wind, headwind `v_est-v_gnd = +3.54 m/s`, tailwind `-3.12 m/s`, `0` hullStrikes, tick-1 range `4.33–19.35 m`)*
- [x] T040g [P] [US1] *(Flight track, post-bench `T040c`)* Fly `autoc-046-m1-airspeed g800` (`weight_id = 3cc791f228f9ee75`) on Article 1 (and/or Article 2 after `T018` cal) with `LOITER → AUTOC=Y` wind-snapshot engagement, decode v8 log + INAV blackbox, and verify airborne `wind_snap` convergence + flight smoothness gates (`m1-airspeed-report.md` §5) *(completed 2026-12-12, `flight-results/flight-20261212/`, `flight3-and-plant-fit.md`: `LOITER->AUTOC` wind latch PASS in 9G15 kt @ 310° cutting airspeed RMSE -34%/-59%, 0 overruns/drops, Span 2 PATH COMPLETE; surfaced `1.90 Hz` pitch PIO root-caused to `T016` 2×-weak sim pitch plant + `46 ms` measured airborne delay + narrow `CraftPitchEffSigma=0.05`)*
- [x] T040h [US1] Apply Flight-2+3 Bode-synced pitch plant & robustness fixes (`hb1_streamer.xml` `Cm_a=-0.60, Cm_de=-0.68`, `kCraftCmQ=-1.35 [-2.5,-0.7] σ=0.4`, `CraftPitchEffSigma=0.18`, `ComputeLatencyMsec=40`), rebuild (`scripts/rebuild-perf.sh`), run full CTest + PIO stress gate, execute fresh 800-gen M1 rebake (`logs/autoc-046-m1-v2.log`), pin `.srctraj.zst` libraries, and verify in real flight on Article 1 *(COMPLETED & FLIGHT-GATE PASSED 2026-12-16: `autoc-046-m1-v2 g800` `Best=-85,369.71`, `0/294` crashes, `11/11` eval tiers PASS, `294`-train & `49`-novel `.srctraj.zst` pinned `retain=keep`, `m1-v2-report.md`; flashed to Article 1 `weight_id=be9506893b7775cc` + calmed LOITER; **Flight 4 `flight-results/flight-20261216/`** [3 spans / 1,580 ticks, 340°@5g9 kt, 0 drops/overruns/MSP dropouts]: **AUTOC `p23 = 16.5 °/s` [7% share, −5.8× vs 12-12, matching sim `16.9 °/s`!]**, `pitch cap = 0.0%`, `roll35 = 28.2 °/s` SC-001 PASS, **LOITER `pRMS = 14.1 °/s` / `p23 = 0.8 °/s` [−66%]**, wind latch `339°@8.8kt` & `344°@9.0kt` within 1–4° of observed, Flat-8 `d50=9.7m` / `51.2%<10m` / `8.5%` streak, Random p5 40.3s PATH COMPLETE `d50=13.6m`; surfaced Article 1 real cruise `17.1–17.9 m/s` vs `12.0 m/s` rabbit → routed to `047` in `specs/BACKLOG.md`)*

**Checkpoint**: All 046 M1 sim, plant-sync, wind-latch, and Article 1 flight gates **PASSED**; pinned `046-m1-v2` `.srctraj.zst` libraries feed Phase 6 M2.

---

## Phase 6: User Story 4 — Large-Scale `PERFECT`-Camera M2 Training & Flight-Plausibility Validation (Priority: P1)

**Goal**: Run the full 800-generation `PERFECT`-camera M2 bake on the refreshed M1 source library (with Phase 5B plant sync + estimated airspeed + sensor conditioning), validate bitwise tier-0 replay, unseen-target generalization, `0.8×/1.0×/1.2×` environmental sensitivity, ACRO smoothness, and renderer visual plausibility, and pin the Phase 3 baseline `retain=keep` in `autoc-m2`.

**Independent Test**: Detached bake via `scripts/train.sh` converges cleanly on local `AUTOC_DMP_CACHE`, `autoc-eval-tracker.ini` reproduces tier-0 bitwise (`Δ = 0.000000`), unseen/sensitivity tiers pass `SC-004` (`≤ 2%` crash rate, smooth ACRO commands, plausible blind-gap reacquisition), and S3 checkpoint is pinned `retain=keep`.

- [x] T041 [US4] Confirm pre-run build/test gate (`scripts/rebuild-perf.sh` + `ctest`) and run full `PERFECT`-camera M2 bake on `046-m1-v2` `.srctraj.zst` (`logs/autoc-046-t6b-m2-perfect.log`, Constitution IX, `FR-015`) *(Completed & wrapped 2026-12-16 @ Gen 419 after breaking the `-16k` ceiling via 4 generic levers `1fda02e5`: `Best=-24,784.28` [peak `-31.7k` pre-g240], `293/294` complete, `0` hullStrike, `ctrlEffort=35.1k`, `avgVis=0.86`, `avgRngMed=11.3m`, `worstBlind=5.2s`, `qRMS=89 °/s`, `r35=2%`)*
- [x] T042 [US4] Generate streamlined 8-PNG M2 report (`b4a1fd7b`) via `bash scripts/generate_pngs.sh m2 logs/autoc-046-t6b-m2-perfect.log --compare 046-t6:logs/autoc-046-t6-m2-perfect.log --compare 046-t5:logs/autoc-046-t5-m2-perfect.log` and verify convergence *(Final Gen 419 8-PNG suite generated & committed)*
- [x] T043 [US4] Extract Phase 3 elite via `build/nnextractor` and run M2 evaluation suite (`autoc-eval-tracker.ini`) on 7×7 unseen-target `.srctraj.zst` generalization (`FR-016`, `SC-004`) *(Completed 2026-12-16: `48/49` clean `RabbitComplete` [2.0% crash, `0` hullStrike], `-4,103.14` = `-24,619` 294-scn equiv [`99.3%` zero-shot retention], `avgVis=0.836`, `rngMed=12.90m`, `worstBlind=4.65s`, `rotRatio=1.90×`)*
- [ ] T044 [US4] *(Deferred → `047` alongside refreshed plant M2 bake)* Visually inspect Phase 3 elite pursuit, FOV exits, airframe obstruction, and blind-gap reacquisition in `build/renderer -i autoc-eval-tracker-visual.ini`
- [x] T045 [US4] Pin Phase 3 `PERFECT`-camera M2 baseline checkpoint `retain=keep` in S3 `autoc-m2` and record full run-id, seed, lens/signal provenance, and evaluation metrics in `specs/046-m2-tracking/outcome.md` *(Pinned `s3://autoc-m2/autoc-9223370239473258018-2026-12-16T00:38:37.789Z/gen9581.dmp.zst` `retain=keep`, 2026-12-16)*

**Checkpoint**: Pinned Phase 3 `PERFECT`-camera M2 baseline validated and archived (`SC-004`).

---

## Phase 7: User Story 5 — Composable Layered Realistic Camera Signal & `042` Hardware Pushback (Priority: P2)

**Goal**: Implement the 4 deterministic, independently toggleable `REALISTIC` signal layers (`L1` SNR/`q_fix`/HOLD, `L2` acquisition & `5–10 s` coast window, `L3` angular-rate smear, `L4` below-horizon NED terrain clutter), evaluate the pinned Phase 3 elite across each individual layer to produce the quantitative `042` hardware-pushback table (`camera-gaps.md`), and run one targeted mild-to-moderate realistic-layer M2 bake.

**Independent Test**: Deterministic unit tests pass for L1–L4 in isolation + scenario-boundary reset + zero PRNG bitwise replay, zero-bake per-layer sensitivity matrix populates `specs/046-m2-tracking/camera-gaps.md`, and the targeted realistic-layer M2 bake measurably recovers performance over zero-bake under active signal layers (`SC-005`).

### Tests for User Story 5 (TDD First ⚠️)

- [ ] T046 [P] [US5] Write failing deterministic unit tests for Layer 1 (`SignalLayerConfig.SignalLayerSnrQuality`, `SignalQFixThreshold`, `SignalHoldMode::SENTINEL` vs `SignalHoldMode::EXPANDING_CONE`, `PerceptionCarryState.hold_bearing_{x,y}_rad` per `data-model.md` §3) and Layer 4 (`SignalLayerConfig.SignalLayerBackdropClutter`, `SignalTerrainPenaltyDb`, MCO sign test verifying NED `ray_world.z > 0` below-horizon penalty vs `ray_world.z ≤ 0` `0 dB` sky) in `tests/signal_model_tests.cc`
- [ ] T047 [P] [US5] Write failing deterministic unit tests for Layer 2 (`SignalLayerConfig.SignalLayerAcquisition`, `AcquisitionCodeWordMs = 258`, `AcquisitionColdMs = 500`, `AcquisitionHoldMaxMs = 150`, `AcquisitionCoastWindowMs = 7000` vs `700` per `data-model.md` §3) and Layer 3 (`SignalLayerConfig.SignalLayerRateSmear`, `SignalRateKneeDps = 35`, `SignalRateMaxDps = 60`, `PerceptionCarryState.has_prev_geom_bearing`/`prev_geom_bearing_x_rad`/`prev_geom_bearing_y_rad` scenario-reset zero-leakage) in `tests/acquisition_state_tests.cc` and `tests/signal_model_tests.cc`

### Implementation for User Story 5 (`FR-013`)

- [ ] T048 [P] [US5] Implement Layer 1 (`SignalLayerConfig.SignalLayerSnrQuality`, `SignalQFixThreshold`, `SignalHoldMode::SENTINEL`/`EXPANDING_CONE`, `PerceptionCarryState.hold_bearing_x_rad`, `PerceptionCarryState.hold_bearing_y_rad` per `data-model.md` §3) and Layer 4 (`SignalLayerConfig.SignalLayerBackdropClutter`, `SignalTerrainPenaltyDb` deterministic NED world-ray below-horizon terrain clutter penalty per `data-model.md` §3) in `src/eval/signal_model.cc` and `src/eval/acquisition_state.cc` using `gp_scalar`/`gp_vec3` (Constitution VI)
- [ ] T049 [US5] Implement Layer 2 (`SignalLayerConfig.SignalLayerAcquisition` with `AcquisitionCodeWordMs`/`AcquisitionColdMs`/`AcquisitionHoldMaxMs`/`AcquisitionCoastWindowMs` per `data-model.md` §3) and Layer 3 (`SignalLayerConfig.SignalLayerRateSmear` with `SignalRateKneeDps`/`SignalRateMaxDps` and `PerceptionCarryState.has_prev_geom_bearing`, `PerceptionCarryState.prev_geom_bearing_x_rad`, `PerceptionCarryState.prev_geom_bearing_y_rad` per `data-model.md` §3, reset in `resetPerceptionState`) in `src/eval/tracker_tick_rule.cc`, verifying bitwise determinism across all 4 layers
- [ ] T050 [US5] Run `ctest --test-dir build --output-on-failure` and Constitution VI raw-type grep check on `src/eval/signal_model.cc`, `src/eval/acquisition_state.cc`, `src/eval/tracker_tick_rule.cc`

### Sensitivity Matrix, `042` Hardware Pushback & Realistic Bake (`SC-005`)

- [ ] T051 [US5] Run zero-bake per-layer sensitivity sweep on the pinned Phase 3 `PERFECT` elite across all 6 conditions in `contracts/camera-signal-contract.md` §4 (`PERFECT`, `+L1`, `+L2 [7s vs 0.7s coast, 500 vs 1500 ms cold]`, `+L3 [35/60 vs 70/120 °/s]`, `+L4 [8 vs 12 dB terrain]`, combined mild-to-moderate preset) and publish the quantitative `042` hardware-pushback table in `specs/046-m2-tracking/camera-gaps.md`
- [ ] T052 [US5] Launch one targeted mild-to-moderate `REALISTIC`-layer M2 bake via `bash scripts/train.sh` (`logs/autoc-046-t2-m2-realistic.log`), generate 17-panel PNG report (`scripts/generate_pngs.sh m2 --compare`), evaluate against Phase 3 zero-bake on the same realistic suite, pin `retain=keep` in `autoc-m2`, and append recovery results to `specs/046-m2-tracking/camera-gaps.md` (`SC-005`)

**Checkpoint**: Composable `REALISTIC` layers L1–L4 verified, `042` hardware-pushback requirements published, and realistic-layer M2 adaptation demonstrated (`SC-005`).

---

## Phase 8: User Story 6 — Dual Xiao M1/M2 Bench Prototype & Optional NN Cleanup (Priority: P3)

**Goal**: Keep `[env:xiaoblesense_arduinocore_mbed]` (`PATHGEN`, Constitution II canonical M1 env) and add `[env:xiaoblesense_m2_sim]` (`TRACKER`, onboard virtual target + `PERFECT` synthetic camera, zero `FitnessComputer`), verify Mars Climate Orbiter bit-level parity between desktop and Xiao synthetic-camera projections, pass powered props-off Xiao bench verification (ready for `047` M2 Flight Phase 1), and optionally evaluate bounded NN history-pruning A/Bs.

**Independent Test**: Both `pio run -e xiaoblesense_arduinocore_mbed -d xiao` and `pio run -e xiaoblesense_m2_sim -d xiao` compile cleanly within RAM/flash budgets, desktop-vs-Xiao MCO projection parity unit tests pass (`< 1e-5` across roll/pitch/yaw/crossing/inverted attitudes), and powered props-off Xiao bench capture decodes cleanly as a v7 `70`-input / `3`-output flight log with `0` timing overruns (`SC-006`).

### Tests for User Story 6 (TDD First ⚠️)

- [ ] T053 [P] [US6] Write failing Mars Climate Orbiter desktop-vs-Xiao synthetic-camera parity test (`contracts/nn-layout-v5.md` §3: asserting `≤ 1e-5` agreement on `beacon_l_{x,y,cep}`, `beacon_r_{x,y,cep}`, `beacon_pair_span`, `span_rate`, `target_tilt_{sin,cos}`, `time_since_seen` under roll, pitch, yaw, crossing, and inverted target attitudes) in `tests/xiao_m2_synthetic_cam_tests.cc`

### Implementation & Bench Verification for User Story 6 (`FR-017`, `SC-006`)

- [ ] T054 [US6] Keep `[env:xiaoblesense_arduinocore_mbed]` (`-DAUTOC_MODE=PATHGEN`, Constitution II canonical M1 env) and add `[env:xiaoblesense_m2_sim]` (`-DAUTOC_MODE=TRACKER`, linking portable `camera_projection.cc`, `signal_model.cc`, `acquisition_state.cc`, `airframe_occlusion.cc`, `tracker_tick_rule.cc`; removing `fitness_computer.cc`, `ConeConstants`, `EnvelopeState` from both Layout v5 builds per `data-model.md` §4 & `contracts/nn-layout-v5.md` §3) in `xiao/platformio.ini`
- [ ] T055 [US6] Remove `FitnessComputer` / `SCORE_GRAD_*` / `SPECIFIC_ENERGY` code from `xiao/src/msplink.cpp` (`PATHGEN` path) and implement the `-DAUTOC_MODE=TRACKER` onboard virtual-target + `PERFECT` synthetic-camera 20 Hz loop (identity-stable port/starboard mapping, Layout v5 `70`-input gather, unrolled `nn_program_m2.cpp` inference, v7 flight-log capture) in `xiao/src/msplink.cpp` and `xiao/include/`
- [ ] T056 [US6] Generate Layout v5 M2 unrolled C++ weights (`build/nn2cpp -w <phase3-or-phase4-weights.dat> -i autoc-tracker.ini -o xiao/src/generated/nn_program_m2.cpp`) and verify both `pio run -e xiaoblesense_arduinocore_mbed -d xiao` and `pio run -e xiaoblesense_m2_sim -d xiao` compile within RAM/flash budgets plus `ctest` (`xiao_m2_synthetic_cam_tests`) passes
- [ ] T057 [US6] Flash `xiaoblesense_m2_sim` to bench Xiao, run powered props-off virtual-target + synthetic-camera bench test (`dwtEvalCycles` `< 10 ms` inside `50 ms` 20 Hz tick, `0` overruns/drops), pull flash log over USB/BLE, and verify `src/analytics/flightlog_decode.py` decodes all `70` inputs / `3` outputs cleanly (`SC-006`)
- [ ] T058 [P] [US6] *(Optional, post-Phase 6)* Run a bounded 200-gen retrain A/B on candidate NN history/lag pruning (e.g., pruning oldest beacon lag slot or `craft_hist_8`), adopting only if tracking, reacquisition, smoothness, and crash rate match or beat the Phase 6 baseline under full latency/noise variations

**Checkpoint**: Dual Xiao M1/M2 firmware images compiled and `xiaoblesense_m2_sim` bench-verified ready for `047` M2 Flight Phase 1 (`SC-006`).

---

## Phase 9: Polish, Closeout & Cross-Cutting Governance

**Purpose**: Final quickstart validation, repo provenance, backlog routing, and `046` closeout documentation.

- [ ] T059 *(Deferred → `047` closeout with `xiaoblesense_m2_sim`)* Run full `specs/046-m2-tracking/quickstart.md` validation checklist, Constitution VI raw-type grep audit across all `046`-touched eval/nn files, and final `ctest --test-dir build --output-on-failure` + dual `pio run` compile gates
- [x] T060 [P] Write `specs/046-m2-tracking/outcome.md` summarizing Track A flight/plant results, Phase 3 `PERFECT` M2 pinned baseline (`retain=keep` S3 URI + unseen-target eval), and `047` routing
- [x] T061 [P] Update `specs/BACKLOG.md` (routing deferred `047` plant/rabbit alignment, Article 2, sim physics/speed polish, `REALISTIC` camera layers, and `xiaoblesense_m2_sim` virtual-target flight per Constitution X) and `AGENTS.md` active-feature status

---

## Dependencies & Execution Order

### Phase Dependencies

- **Phase 1 (Setup)**: Starts immediately.
- **Phase 2 (Foundational)**: Depends on Phase 1. **BLOCKS Phase 4 (US3), Phase 5 (US2), Phase 6 (US4), Phase 7 (US5), Phase 8 (US6).** Specifically, `T004–T007` (`.srctraj.zst` export of `045-t3`) MUST finish before Layout v5 cutover (`T030`).
- **Phase 3 (US1 — Hardware Track A)**: **Independent of Phase 2** — can execute in parallel immediately (only needs `045-final` already flashed on Article 1 + `T013` 59 Hz script fix). If `T016` (`hb1_streamer.xml` 2-line update) completes before Phase 6 (`US4`), the 800-gen bake trains directly on the Flight-2-confirmed plant.
- **Phase 4 (US3 — Camera Geometry & `PERFECT` Signal)**: Depends on Phase 2.
- **Phase 5 (US2 — Layout v5, Tooling, 17-Panel PNGs & Smoke)**: Depends on Phase 2 (`.srctraj.zst` exported) + Phase 4 (`TrackerSignalMode = PERFECT` & `1.26 mm` lens ready for `autoc-basic-m2.ini` smoke).
- **Phase 6 (US4 — 800-Gen `PERFECT` Bake)**: Depends on Phase 5 (`SC-003` smoke + `input_domain.py` gate passed) and ideally `T016` (`hb1_streamer.xml` plant sync).
- **Phase 7 (US5 — Composable `REALISTIC` Layers & `042` Pushback)**: Layer implementation/tests (`T046–T050`) can start immediately after Phase 4 (parallel with US2/US4!); sensitivity sweep & realistic bake (`T051–T052`) depend on Phase 6's pinned `PERFECT` elite.
- **Phase 8 (US6 — Dual Xiao M1/M2 Bench Prototype)**: Firmware split & MCO tests (`T053–T055`) can start immediately after Phase 5 (Layout v5); weight codegen & bench test (`T056–T057`) depend on Phase 6 (Phase 3 M2 weights).
- **Phase 9 (Polish)**: Depends on all desired stories completing.

### Parallel Opportunities

- **Hardware vs. Software Tracks**: US1 (`T013–T018`) runs completely in parallel with Phase 2 + US3 + US2 (`T004–T040`).
- **Within Phase 2**: `T004–T007` (`SourceTrajectoryLibrary`) and `T008–T011` (M2 plumbing parity) touch mostly separate files after `T005` lands `source_trajectory.h`.
- **Within US3 (Phase 4)**: `T019` and `T020` tests in parallel; `T025` (`renderer.cc`) and `T026` (`dmp_dump.cc -O`) in parallel once `T021` (`camera_config.h`) lands.
- **Within US2 (Phase 5)**: `T028`/`T029` tests in parallel; `T032` (`tracker_dmp_inspect.cc`), `T033` (`dmp_dump.cc`), `T034` (`src/analytics/` + `generate_pngs.sh`), and `T035` (`flightlog_decode.py` / HTML) all run in parallel after `T030–T031` Layout v5 cutover.
- **Overlap across US4/US5/US6**: While the 800-gen `PERFECT` bake (`T041`) runs detached on the GB10, `T046–T050` (L1–L4 realistic signal layers + unit tests) and `T053–T055` (Xiao dual targets + synthetic camera + MCO tests) can be implemented and unit-tested in parallel!

### Parallel Example: Phase 5 (User Story 2) Post-Layout-v5 Fan-Out

```bash
# Once T030-T031 (Layout v5 core cutover) completes, these 4 workstreams touch disjoint files:
Task T032: Fix tools/tracker_dmp_inspect.cc (S3Bucket + .dmp.zst)
Task T033: Update tools/dmp_dump.cc tracker CSV (dist,along,mult; retire spP1..spdR)
Task T034: Update src/analytics/*.py + scripts/generate_pngs.sh (17-panel M2 parity)
Task T038: Implement specs/046-m2-tracking/input_domain.py
```

---

## Implementation Strategy

### MVP Scope (First Executable M2 Milestone)

1. Complete **Phase 1 (Setup)** + **Phase 2 (Foundational — `.srctraj.zst` export & M2 plumbing parity)**
2. Complete **Phase 4 (US3 — `1.26 mm` camera + `TrackerSignalMode = PERFECT` + renderer)**
3. Complete **Phase 5 (US2 — Layout v5 + `tracker_dmp_inspect` + 17-panel PNGs + `PERFECT` smoke + `input_domain.py`)**
4. **STOP & VALIDATE (`SC-003`)**: Full `ctest` green, zero raw-type violations, all 17 PNG panels clean, `input_domain.py` audited, renderer visually verified.
5. In parallel on the field: complete **Phase 3 (US1 — Article 1 Flight 2 & 2-line `hb1_streamer.xml` sync)**.
6. Proceed incrementally: **Phase 6 (US4 — 800-gen `PERFECT` M2 bake)** → **Phase 7 (US5 — L1–L4 sensitivity & `camera-gaps.md` + realistic bake)** → **Phase 8 (US6 — Dual Xiao M1/M2 bench prototype)** → **Phase 9 (Polish & Closeout)**.
