# Tasks: 047 Refined Sim Plant, Speed-Aligned M1 & Virtual-Target M2 Real Flight

**Input**: Design documents from `/specs/047-sim-plant-m2-flight/`
**Prerequisites**: [plan.md](plan.md), [spec.md](spec.md), [research.md](research.md), [data-model.md](data-model.md), [contracts/flight-log-v9.md](contracts/flight-log-v9.md), [contracts/nn2cpp-m2-export.md](contracts/nn2cpp-m2-export.md), [quickstart.md](quickstart.md)

**Tests**: Required by Constitution I (Testing-First) and the Mars Climate Orbiter rule (automated sign + magnitude cross-check tests for every aerodynamic, pathgen, normalization, and synthetic-camera projection change; powered props-off bench gate before every real-air flight). Write tests first and confirm they fail before implementing.

**Organization**: Grouped by phase and user story in strict causal execution order (Setup → Foundational [Flight Log v9 & Xiao cleanup] → US1 [Refined Sim Plant, Stall Damping & Layout v7] → US2 [Unified Pathgen & Achievable M1 Speed Envelope] → US3 [Improved M1 Bake, Article 1 Flight & `.srctraj.zst` Export] → US4 [Big `PERFECT`-Vision M2 Bake & Clearance Gates] → US5 [Unified `nn2cpp --mode m2`, `xiaoblesense_m2_sim` Bench & Real-Air M2 Flight] → Polish & Closeout).

## Format: `[ID] [P?] [Story] Description`

- **[P]**: Can run in parallel (different files, no dependencies on incomplete tasks)
- **[Story]**: User story tag (`[US1]`..`[US5]`) for story phases only (omitted in Setup, Foundational, Polish)
- Exact file paths included in every task; constrained fields cite `data-model.md` explicitly

---

## Phase 1: Setup (Shared Infrastructure & Baseline Verification)

**Purpose**: Confirm clean starting state on `047-sim-plant-m2-flight` and wire `047` into the index-free layout literal gate before editing code.

- [X] T001 Verify clean baseline build and test suite (`bash scripts/rebuild.sh` and `ctest --test-dir build --output-on-failure`) plus canonical Xiao compile (`pio run -e xiaoblesense_arduinocore_mbed -d xiao`) in `CMakeLists.txt` and `xiao/platformio.ini`
- [X] T002 [P] Add `specs/047-sim-plant-m2-flight` to `SCAN_DIRS` in `scripts/check_input_layout_literals.py`

---

## Phase 2: Foundational (Self-Contained Flight Log v9 & Xiao Dead-Code Removal — Shared by US3 & US5)

**Purpose**: Land the mode-aware, self-contained Flight Log v9 format (`contracts/flight-log-v9.md`) and remove retired `fitness_computer.cc` / `SCORE_GRAD_*` / `EnvelopeState` code from Xiao once so both US3 (Article 1 M1 flight) and US5 (Article 1 M2 virtual-target flight) share one clean binary log format and decoder stack.

### Tests First (TDD ⚠️)

- [X] T003 Write failing Flight Log v9 round-trip and multi-version tests (covering `FlightLogV9.kFormatVersion == 9`, `FlightLogV9.kMinSupportedVersion == 6`, `EngageHeader.source_scenario_index`, `EngageHeader.source_library_id`, `TickRecord.rabbit`, `TickRecord.target_quat`, `TickRecord.status_flags` bit 25 `kStatusVirtualHullContact` per `data-model.md` §6 and `contracts/flight-log-v9.md`, plus fail-loud truncation/CRC/version checks) in `tests/flightlog_roundtrip_tests.cc`, and register a second `-DAUTOC_MODE_TRACKER` target `flightlog_roundtrip_m2_tests` (`add_executable`, `add_test`, and `run_autoc_tests` `DEPENDS` + `COMMAND`) in `CMakeLists.txt` so both 49-input M1 v9 and 70-input M2 v9 streams are compiled and verified

### Implementation

- [X] T004 Upgrade `xiao/include/flight_log_format.h` to Flight Log v9 (`contracts/flight-log-v9.md`): mode-parameterize `kNumInputs`/`kLayoutSignature`/`defaultScaleTable()` via `AUTOC_MODE_TRACKER` vs `AUTOC_MODE_PATHGEN`, bump `FlightLogV9.kFormatVersion` `8 → 9` (`FlightLogV9.kMinSupportedVersion = 6`), add `EngageHeader.source_scenario_index` + `EngageHeader.source_library_id` (`50 B`, keeping frozen `EngageHeaderV7`/`EngageHeaderV8` structs only for multi-version stream decoding), document `TickRecord.rabbit` as the shared virtual target NED position for both modes, append `TickRecord.target_quat` (`+8 B`, `156 B` M1 / `198 B` M2 passing the `≤ 70%` QSPI `static_assert`), and add `kStatusVirtualHullContact` (bit 25 in `TickRecord.status_flags`) per `data-model.md` §6
- [X] T005 Update `xiao/src/flight_log.cpp`, `xiao/include/flight_log.h`, `xiao/src/msplink.cpp`, and `xiao/platformio.ini` to write v9 `EngageHeader` (`EngageHeader.source_scenario_index = -1`, zero `EngageHeader.source_library_id` in M1) and v9 `TickRecord` (`TickRecord.rabbit` = virtual target NED position, `TickRecord.target_quat` = identity in M1 per `data-model.md` §6), and remove retired `src/eval/fitness_computer.cc`, `EnvelopeState`, and `SCORE_GRAD_*` dead code from Xiao while retaining header-only `ConeConstants` for M1 `FileHeader` provenance (`FR-017`, `FR-021`)
- [X] T006 [P] Update desktop and browser Flight Log decoders (`src/analytics/flightlog_decode.py` and `xiao/web/flight_logger.html`) to support `v5..v9` (printing `source_scenario_index` + `source_library_id` in span headers, emitting `target_qw/x/y/z` and `virtual_hull_contact` columns, and failing loudly on unknown versions or corrupt headers per `contracts/flight-log-v9.md`)
- [X] T007 [P] Update `tools/renderer.cc` (`-x` flight-log playback) to read v6–v9 logs cleanly and render self-contained M2 virtual target ribbons + wingtip orientation from `TickRecord.rabbit` and `TickRecord.target_quat` (`data-model.md` §6, `contracts/flight-log-v9.md` §5) without external S3 lookups *(Completed 2026-12-21: dynamic v6–v9 M1 49-in & M2 70-in reader + self-contained M2 target craft tape & wingtip beacon trails)*
- [X] T008 Run `ctest --test-dir build -R "flightlog_roundtrip|flightlog_decode_py" --output-on-failure` (both M1 49-in and M2 70-in v9 targets) and `pio run -e xiaoblesense_arduinocore_mbed -d xiao` to confirm Phase 2 green

**Checkpoint**: Self-contained Flight Log v9 and clean Xiao M1 build are green and verified.

---

## Phase 3: User Story 1 — Real-Cruise Plant Calibration, Stall Damping & Normalization Sync (Priority: P1) 🎯 MVP

**Goal**: Calibrate `hb1_streamer.xml` drag/thrust and `CraftDragSigma` across Article 1's multi-flight envelope (Flights 1, 2, and 4: ~12 m/s idle glide, ~15–16 m/s nominal cruise, ~19–21 m/s level Vmax while preserving Flight 2+3 pitch/roll Bode within `±15%`), add singularity-free LaRCSim quadratic post-stall yaw damping (`Cn_r2 · r|r|`), cut over cleanly to Layout v7 (`kCruiseSpeed_mps` ballpark update + fail-loud signature bump), run time-boxed advisory profiling (`FR-005`), and sync `docs/COORDINATE_CONVENTIONS.md`.

**Independent Test**: Steady-flight throttle-step and deep-stall unit/FDM tests pass (`SC-001`), Flight 2+3 pitch/roll closed-loop Bode matches within `±15%`, Layout v7 fail-loud tests reject v6 weights/dumps cleanly, and `docs/COORDINATE_CONVENTIONS.md` matches active configs.

### Tests for User Story 1 (TDD ⚠️)

- [X] T009 [P] [US1] Write failing unit/FDM tests in `tests/plant_cruise_and_stall_tests.cc` (registering `add_executable`, `add_test`, AND `run_autoc_tests` `DEPENDS` + `COMMAND` in `CMakeLists.txt`) proving: (a) LaRCSim `Cn_r2` quadratic yaw-damping sign & magnitude (exact `V_rel_wind` cancellation, `< 1%` perturbation in normal `|Rhat| < 0.05` turns, bounded `< 1,000 °/s` yaw rate in deep-stall spin vs unphysical `> 3,000 °/s` without `Cn_r2`), and (b) calibrated `hb1_streamer.xml` steady-flight throttle sweep matching Flights 1/2/4 center (`~12 m/s` idle glide, `~15–16 m/s` mid cruise, `~19–21 m/s` full-throttle level Vmax within `±10%`) (`FR-001`, `FR-002`, `FR-003`)
- [X] T010 [P] [US1] Update Layout v7 assertions (`LayoutV7.kNNHistoryLayoutVersion == 7`, updated `LayoutV7.kCruiseSpeed_mps`, unchanged `LayoutV7.NN_INPUT_COUNT == 49` and `LayoutV7.TRACKER_NN_INPUT_COUNT == 70`, fail-loud rejection of v6 signature per `data-model.md` §1) in `tests/nn_layout_tests.cc`, `tests/nn_input_scaling_tests.cc`, and `tests/gather_tracker_inputs_tests.cc` (`FR-004`)

### Implementation for User Story 1

- [X] T011 [US1] Add optional XML aerodynamic coefficient `HB1Plant.Cn_r2` (default `0.0` for models omitting it, per `data-model.md` §2.1) and singularity-free dimensional quadratic yaw-damping moment `Cn_r2 * (0.125 * Density * S_ref * B_ref^3) * r * fabs(r)` in `crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.h` and `crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.cpp` (`FR-002`)
- [X] T012 [US1] Calibrate `HB1Plant.CD_prof`, `HB1Plant.Uexp_CD`, `HB1Plant.CD_CLsq`, `HB1Plant.F`, and `HB1Plant.Cn_r2` (`data-model.md` §2.1) in `crrcsim/models/hb1_streamer.xml` to match Article 1 Flights 1/2/4 multi-flight `motor → vAir` while verifying Flight 2+3 closed-loop pitch/roll Bode remains within `±15%` (adjusting `Cm_de` / `Cl_da` only if dynamic-pressure shift requires it), widen `CraftSigmas.CraftDragSigma` (`0.05 → 0.14–0.16`, `data-model.md` §2.2) across `autoc.ini`, `autoc-tracker.ini`, `autoc-eval*.ini`, and `autoc-basic-m2.ini`, and record the locked nominal cruise speed (`kCruiseSpeed_mps`) and achievable rabbit nominal speed (`kDefaultRabbitSpeedMps` / `RabbitSpeedNominal`) in `specs/047-sim-plant-m2-flight/research.md` (`FR-001`, `SC-001`)
- [X] T013 [US1] Execute atomic Layout v6 → v7 cutover (`data-model.md` §1): update `LayoutV7.kCruiseSpeed_mps` (locked from `T012`) and bump `LayoutV7.kNNHistoryLayoutVersion` `6 → 7` (preserving `LayoutV7.NN_INPUT_COUNT == 49` and `LayoutV7.TRACKER_NN_INPUT_COUNT == 70`) in `include/autoc/nn/nn_inputs.h`, verify all desktop consumers compile with zero compatibility shims, and immediately regenerate a Layout v7 smoke `xiao/src/generated/nn_program_generated.cpp` (via `build/nn2cpp`) so Constitution II Xiao compile stability stays green until `T027` replaces it with the flown `047` M1 elite (`FR-004`)
- [X] T014 [P] [US1] *(Advisory, time-boxed ≤ 2 h — non-blocking)* Profile CRRCSim worker + `autoc` evaluation loop on a short smoke run, landing only simple, bit-exact (`tier0-repro Δ = 0.000000`) throughput wins in `crrcsim/` or `src/` and logging findings in `specs/047-sim-plant-m2-flight/research.md` (`FR-005`)
- [X] T015 [P] [US1] Sync `docs/COORDINATE_CONVENTIONS.md` from Layout v4 to Layout v7 (`kCruiseSpeed_mps`, frozen-wind estimated airspeed, retired `SPECIFIC_ENERGY`/`SCORE_GRAD_*`/predictor, `log(span)`, `acX ÷ 2 g`, `acY ÷ 1 g`, `dBnd = exp(-d/25)`, `bClR ÷ 26`, `1.26 mm` circular `73.5°` optic, `fw_ff_pitch = 50`, `rc_expo = 65`, `msp_override_channels = 175`, Flight Log v9, and shared M1/M2 engage-origin anchoring) (`FR-006`)
- [X] T016 [US1] Run clean `bash scripts/rebuild-perf.sh` (Constitution IV), `ctest --test-dir build --output-on-failure`, and `pio run -e xiaoblesense_arduinocore_mbed -d xiao` (Constitution II) verifying `plant_cruise_and_stall_tests`, `nn_layout_tests`, `nn_input_scaling_tests`, all existing tests, and Xiao Layout v7 compile pass (`SC-001`)

**Checkpoint**: Calibrated multi-flight HB1 plant, bounded post-stall yaw damping, Layout v7, and synced coordinate docs are green and verified (`SC-001`).

---

## Phase 4: User Story 2 — Cruise-Aligned Target Speed Envelope & Shared Path Definitions (Priority: P1)

**Goal**: Unify desktop and onboard M1 `AeroStandard` path generation into one single-source header (`include/autoc/eval/pathgen_core.h`) while retaining all six existing course geometries unchanged, raise/narrow M1's purely ground-referenced target speed to an achievable maneuvering envelope (`~13.5–14.0 m/s` nominal, leaving real full-throttle catch-up headroom), and lock Xiao's constant M1 flight rabbit speed to that shared nominal constant.

**Independent Test**: Automated tests pass proving bit-identical 6-course geometry between desktop and embedded pathgen adapters (`FR-010`) and asserting `autoc.ini` `RabbitSpeedNominal == kDefaultRabbitSpeedMps` (`FR-009`), with both desktop and Xiao builds green (`SC-002`).

### Tests for User Story 2 (TDD ⚠️)

- [X] T017 [P] [US2] Write failing unified pathgen parity test in `tests/pathgen_unified_parity_tests.cc` (registering `add_executable`, `add_test`, AND `run_autoc_tests` `DEPENDS` + `COMMAND` in `CMakeLists.txt`) instantiating both desktop `AeroStandardPathGenerator` and embedded `EmbeddedPathSelector` with identical seeds across all 6 courses (`StraightAndLevel`, `SpiralClimb`, `HorizontalFigureEight`, `FortyFiveDegreeAngledLoop`/`SeededRandomA`, `HighG`, `SeededRandomB`) and asserting identical waypoint counts, canonical `(0, 0, 0)` origin, 3D positions, and odometer distances (`FR-007`, `FR-010`)
- [X] T018 [P] [US2] Add config-to-code parity test asserting `autoc.ini` `UnifiedPathDef.RabbitSpeedNominal == UnifiedPathDef.kDefaultRabbitSpeedMps` (and achievable bounds `UnifiedPathDef.RabbitSpeedMin` / `UnifiedPathDef.RabbitSpeedMax` per `data-model.md` §3) in `tests/ini_pair_consistency_tests.cc` (`FR-008`, `FR-009`)

### Implementation for User Story 2

- [X] T019 [US2] Create header-only `include/autoc/eval/pathgen_core.h` containing the single canonical implementation of all 6 `AeroStandard` courses (templated segment sink for zero heap allocation on embedded, unchanged course geometries per `FR-007`) and `UnifiedPathDef.kDefaultRabbitSpeedMps` (`~13.5–14.0 m/s`, `data-model.md` §3) (`FR-007`, `FR-009`, `FR-010`)
- [X] T020 [P] [US2] Refactor desktop `include/autoc/eval/pathgen.h` (and `src/eval/pathgen.cc` if applicable) to delegate `AeroStandardPathGenerator` directly to `include/autoc/eval/pathgen_core.h` with a `std::vector<Path>` sink (`FR-010`)
- [X] T021 [P] [US2] Refactor `xiao/include/embedded_pathgen_selector.h` into a thin static-buffer wrapper (`Path segments[MAX_EMBEDDED_PATH_SEGMENTS]`) over `include/autoc/eval/pathgen_core.h` (preserving independent flight generalization seeds `EMBEDDED_PATH_SEED` / `EMBEDDED_PATH_SEED_A`), and update `xiao/src/msplink.cpp` to consume `UnifiedPathDef.kDefaultRabbitSpeedMps` (`data-model.md` §3) instead of hardcoded `XIAO_RABBIT_SPEED_MPS = 12.0f` (`FR-009`, `FR-010`)
- [X] T022 [US2] Update ground-referenced `UnifiedPathDef.RabbitSpeedNominal` (`~13.5–14.0`), `UnifiedPathDef.RabbitSpeedSigma` (`1.5`), `UnifiedPathDef.RabbitSpeedMin` (`10.0`), and `UnifiedPathDef.RabbitSpeedMax` (`18.0`) (`data-model.md` §3) in `autoc.ini`, `autoc-eval.ini`, and `autoc-tracker*.ini` (key-surface parity) (`FR-008`)
- [X] T023 [US2] Run clean `bash scripts/rebuild-perf.sh`, `ctest --test-dir build --output-on-failure`, and `pio run -e xiaoblesense_arduinocore_mbed -d xiao` verifying `pathgen_unified_parity_tests`, `ini_pair_consistency_tests`, and Xiao M1 compile all pass (`SC-002`)

**Checkpoint**: Unified desktop/Xiao pathgen and achievable cruise-aligned M1 speed envelope are verified and green (`SC-002`).

---

## Phase 5: User Story 3 — Improved M1 Training, Real-Flight Validation & M2 Source Library Export (Priority: P1)

**Goal**: Port proven anti-stall evolutionary search levers into `autoc.ini`, execute a full 800-generation M1 training bake on the calibrated plant and achievable rabbit envelope, verify 11-tier generalization + high-gain PIO stress gate, validate improved tracking and throttle smoothness in real Article 1 flight (with Article 2 remaining an optional operator decision point if hardware becomes ready), and export pinned `294`-train + `49`-novel `.srctraj.zst` libraries for US4.

**Independent Test**: 800-gen M1 run reproduces bitwise (`tier0-repro Δ = 0.000000`), achieves `≥ 99%` nominal/unseen completion and passes PIO stress check, Article 1 flight decodes cleanly in Flight Log v9 with calm pitch/roll (`p23 ≤ 25 °/s`, `r35 ≤ 40 °/s`) and reduced overshoot S-loops / idle throttle chops vs Flight 4, and both `.srctraj.zst` archives load cleanly (`SC-003`).

### Implementation, Training & Flight Validation for User Story 3

- [X] T024 [US3] Enable proven anti-stall M1 evolutionary search settings (`NNMultiScaleMutation = true`, `AddBestToNewPopulation = 5`) in `autoc.ini`, verify clean pre-run build gate (`ctest --test-dir build --output-on-failure`), and run a quick 50-gen smoke via `bash scripts/train.sh` confirming healthy population & sigma dynamics (`FR-011`)
- [X] T025 [US3] Launch detached full 800-generation M1 training run via `bash scripts/train.sh autoc.ini logs/autoc-047-m1.log` (Constitution IX) and generate 6-panel M1 PNG suite via `bash scripts/generate_pngs.sh m1 logs/autoc-047-m1.log --out specs/047-sim-plant-m2-flight/` (`FR-012`) *(Completed via `logs/autoc-047-m1-v2.log`, `Best = -46824.15`, `0/294` crashes, `ctrlEffort = 12,222`, `800/800 NN_ELITE_SAME`, final 6-panel PNGs generated in `specs/047-sim-plant-m2-flight/autoc-047-m1-v2_*.png`)*
- [X] T026 [US3] Extract Gen 800 elite via `build/nnextractor`, run full 11-tier evaluation (`build/autoc -i autoc-eval.ini`) plus the `+30%` pitch-gain / `Cm_q = -0.8` / `45 ms` PIO stress check, and pin the passing M1 elite checkpoint `retain=keep` in S3 `autoc-m1` (`FR-012`, `SC-003`) *(Completed: `nn_weights_047_m1.dat`, `11/11` eval tiers PASS in `eval-results/2026-12-19T22:14:39Z/` + PIO stress gate PASS `292/294 (99.3%)`, `p23=24.0 °/s`, `r35=14.1 °/s`, `dPt=0.056`; `s3://autoc-m1/autoc-9223370239304048180-2026-12-17T23:38:47.627Z/gen9200.dmp.zst` pinned `retain=keep`)*
- [X] T027 [US3] Export the validated M1 elite to Xiao (`build/nn2cpp -w nn_weights_047_m1.dat -i autoc.ini -o xiao/src/generated/nn_program_generated.cpp`, default M1 mode), compile (`pio run -e xiaoblesense_arduinocore_mbed -d xiao`), flash Article 1 Xiao, pass powered props-off bench gate (v9 log decode, `LOITER → AUTOC` wind latch, RC9 escape, `ERASE:ALL`), fly Article 1 acceptance sortie, and decode/analyze Flight 5 (`flightlog_decode.py` + `flight_gates.py`) confirming `SC-003` (`p23 ≤ 25 °/s`, `r35 ≤ 40 °/s`, `0` faults, fewer idle chops / S-loops than Flight 4) in `specs/047-sim-plant-m2-flight/m1-flight-report.md` (`FR-013`, `SC-003`) *(Completed 2026-12-20: Flight 5 in `flight-results/flight-20261220/`, `3/3` PATH COMPLETE / `1,397` ticks, `0` overruns/drops/gaps, `p23 = 14.1–15.9 °/s`, `r35 = 14.8–15.8 °/s` [−52% vs F4], `5.6×` fewer idle chops [`16` vs `89`], tighter `<5m` tracking on matched `p0`/`p2`, report in `specs/047-sim-plant-m2-flight/m1-flight-report.md`)*
- [X] T028 [US3] Export topology-independent `.srctraj.zst` libraries (`294`-scenario training set + `49`-scenario `7×7` unseen evaluation set) from the pinned `047` M1 elite via `build/extract-source-traj`, upload and pin both `retain=keep` in `autoc-m1` / `autoc-eval`, and update `TrackerSourceRun` in `autoc-tracker.ini`, `autoc-eval-tracker.ini`, `autoc-eval-tracker-visual.ini`, and `autoc-basic-m2.ini` (`FR-014`) *(Completed: pinned `s3://autoc-m1/autoc-9223370239304048180-2026-12-17T23:38:47.627Z/gen9200.srctraj.zst` (`294` scenarios) and `s3://autoc-eval/autoc-9223370239135616670-2026-12-19T22:25:59.137Z/gen9999.srctraj.zst` (`49/49` clean, `Seed=4720261219`); all 4 M2 `.ini` updated & `ctest` 60/60 PASS)*

**Checkpoint**: Calibrated `047` M1 baseline is flight-verified on Article 1 and fresh pinned `294`/`49` `.srctraj.zst` libraries are ready for M2 (`SC-003`).

---

## Phase 6: User Story 4 — Full-Scale `PERFECT`-Vision M2 Pursuit Training & Validation (Priority: P1)

**Goal**: Run a full 800-generation `PERFECT`-camera M2 pursuit training bake on the calibrated plant and US3's pinned `047` M1 trajectory library (keeping `046-t6b`'s 4 population/calmness levers), verify all hard flight-clearance gates (`≥ 98%` completion, `0` hull strikes, `≥ 90%` unseen retention, PIO stress pass) plus advisory operator review of spectral smoothness and 3D/HUD playback, and pin the passing M2 flight candidate `retain=keep`.

**Independent Test**: Detached 800-gen M2 bake converges cleanly, `autoc-eval-tracker.ini` reproduces bitwise (`Δ = 0.000000`) and passes all `SC-004` hard gates on both train and `7×7` unseen targets plus PIO stress check, and `build/renderer -i autoc-eval-tracker-visual.ini` passes operator visual inspection.

### Training & Validation for User Story 4

- [X] T029 [US4] Run fast `PERFECT`-camera M2 smoke via `bash scripts/train.sh autoc-basic-m2.ini logs/autoc-047-m2-smoke.log` confirming Layout v7 `70`-input gather, calibrated plant, new `.srctraj.zst` library, and `0` startup/runtime errors (`FR-015`) *(Completed: `7,800` sims in `14.97 s`, `5/5 NN_ELITE_SAME`, `0` errors)*
- [X] T030 [US4] Launch detached full 800-generation `PERFECT`-camera M2 bake via `bash scripts/train.sh autoc-tracker.ini logs/autoc-047-m2-perfect.log` (Constitution IX) and generate 8-panel M2 PNG suite via `bash scripts/generate_pngs.sh m2 logs/autoc-047-m2-perfect.log --out specs/047-sim-plant-m2-flight/` (`FR-015`) *(Completed 2026-12-21: `Best = -27,464.55`, `800/800 NN_ELITE_SAME`, `293/294`, `0` hull strikes, `ctrlEffort = 25,805`, `avgVis = 0.90`, `avgRngMed = 11.4 m`, final 8-panel PNGs updated)*
- [X] T031 [US4] Extract M2 elite via `build/nnextractor`, run full M2 evaluation (`build/autoc -i autoc-eval-tracker.ini` on tier-0 repro, `7×7` unseen targets, and `0.8×/1.0×/1.2×` environmental sensitivity) plus the high-gain `+30%` pitch-gain PIO stress check, verifying hard flight-clearance gates (`≥ 98%` completion, `0` hull strikes, `≥ 90%` unseen retention, PIO stress PASS per `SC-004`) (`FR-016`) *(Completed 2026-12-21 in `eval-results/m2-047-perfect-g800-20261221T234037Z/`: `tier0` exact `-27,464.55` `293/294` `0` hull, `146/147` [99.3%] unseen 7×7 aero survival / `97–145%` unpenalized retention, `293/294` PIO stress `p23 = 22.2 °/s`, `293/294` slick Art1 `rngMed = 10.1 m`; `2–3.4%` novel-seed `<1m` virtual hull-contact rate from `CrashHullProbability=0.10` logged to `BACKLOG.md` for post-047 2-craft flights)*
- [X] T032 [US4] Perform advisory operator sign-off by inspecting pitch/roll spectral smoothness metrics and visually reviewing M2 pursuit, FOV exits, airframe obstruction, and blind-gap reacquisition in `build/renderer -i autoc-eval-tracker-visual.ini`, then pin the cleared M2 checkpoint `retain=keep` in S3 `autoc-m2` (`FR-016`, `SC-004`) *(Completed 2026-12-21: operator cleared `047-m2-perfect g800`; pinned `s3://autoc-m2/autoc-9223370239135483627-2026-12-19T22:28:12.180Z/gen9200.dmp.zst` `retain=keep`)*

**Checkpoint**: Cleared `047` `PERFECT`-vision M2 flight candidate is validated and pinned (`SC-004`).

---

## Phase 7: User Story 5 — Onboard Virtual-Target M2 Deployment & First Real-Air M2 Flight (Priority: P2)

**Goal**: Implement the unified mode-switched `nn2cpp --mode m1|m2` exporter (embedding unrolled `70→32→16r→3` M2 weights, baked `PERFECT` camera/airframe config, and 6 lowest-wind full-length trajectories selected from the 294-scenario M1 library), add the `[env:xiaoblesense_m2_sim]` PlatformIO target sharing exact desktop `projectPerceptionTick()` + `gather_tracker_inputs()` + identical M1 engage-origin anchoring + non-terminating `1.0 m` virtual hull contact (`kStatusVirtualHullContact`), prove `≤ 1e-5` MCO projection parity and powered props-off bench safety, and execute the first real-air virtual-target M2 flight on Article 1 with self-contained Flight Log v9 replay.

*(Note: Implementation & unit tests `T033`–`T040` can run **in parallel** while US3/US4 detached training bakes execute, using pinned `046` `.srctraj.zst` fixtures for test validation before swapping in `047`'s final M2 weights + M1 library at `T041`!)*

**Independent Test**: `nn2cpp_m2_export_tests` and `xiao_m2_synthetic_cam_tests` (`≤ 1e-5`) pass, both `xiaoblesense_arduinocore_mbed` and `xiaoblesense_m2_sim` compile within Flash/RAM budgets, powered props-off bench capture decodes cleanly as self-contained v9 (`70` inputs / `3` outputs / `target_quat` / `source_scenario_index` / `virtual_hull_contact`, `0` overruns/drops), and Article 1 completes ≥ 2 engaged real-air M2 spans reconstructable directly in `renderer -x` (`SC-005`, `SC-006`).

### Tests for User Story 5 (TDD ⚠️)

- [X] T033 [P] [US5] Write failing unit tests in `tests/nn2cpp_m2_export_tests.cc` (registering `add_executable`, `add_test`, AND `run_autoc_tests` `DEPENDS` + `COMMAND` in `CMakeLists.txt`) verifying `nn2cpp --mode m2` CLI validation (`contracts/nn2cpp-m2-export.md` §1–§2): deterministic 6-of-294 lowest-wind full-length auto-selection per course slot `0..5` (preserving recorded arena positions verbatim), explicit `--scenarios` override, fail-loud errors on missing slot/source/mode mismatch, and `PackedTargetSample.pos_ned` / `PackedTargetSample.quat_wxyz` (`data-model.md` §4) round-trip accuracy (`≤ 7.8 mm` pos, `≤ 1e-4` quat) (`FR-018`)
- [X] T034 [P] [US5] Write failing Mars Climate Orbiter desktop-vs-Xiao synthetic-camera parity test in `tests/xiao_m2_synthetic_cam_tests.cc` (registering `add_executable`, `add_test`, AND `run_autoc_tests` `DEPENDS` + `COMMAND` in `CMakeLists.txt`) comparing desktop `projectPerceptionTick` + `gather_tracker_inputs` against the Xiao unpack + synthetic-camera gather path across level, rolled, pitched, yawed, crossing, inverted, wing/nose-occluded, `73.5°` circular-vignette edge, `> 100 m` out-of-range, and blind→visible transitions (`≤ 1e-5` exact pose parity; bounded `≤ 0.005 rad` packed round-trip at `≥ 3 m`), plus verifying `M2SpanState.kStatusVirtualHullContact` (`data-model.md` §5) sets without disengaging when range `< generatedNNProgramCrashHullRadiusM()` (`FR-020`, `FR-024`)

### Implementation for User Story 5

- [X] T035 [P] [US5] Create shared cereal-free header `include/autoc/eval/embedded_virtual_target.h` defining `PackedTargetSample` (`PackedTargetSample.pos_ned`, `PackedTargetSample.quat_wxyz`), `EmbeddedVirtualTarget` (`EmbeddedVirtualTarget.source_scenario_index`, `EmbeddedVirtualTarget.path_variant_index`, `EmbeddedVirtualTarget.wind_variant_index`, `EmbeddedVirtualTarget.wind_speed_mps`, `EmbeddedVirtualTarget.sample_count`, `EmbeddedVirtualTarget.samples`), and `unpackTargetSample()` (`data-model.md` §4) using `gp_scalar`/`gp_vec3`/`gp_quat` (Constitution VI) (`FR-018`, `FR-020`)
- [X] T036 [P] [US5] Make tracker perception headers/sources ARM-portable for Xiao: guard cereal-bearing `scenario_metadata.h` and `SourceScenarioTrajectory` under `#ifndef ARDUINO` in `include/autoc/eval/source_trajectory.h`, move `TrackerHistoryWindow` and `gather_tracker_inputs()` to `#if !defined(ARDUINO) || defined(AUTOC_MODE_TRACKER)` in `include/autoc/nn/evaluator.h` and `src/nn/evaluator.cc`, and guard desktop-only `std::string` parsers in `include/autoc/eval/signal_model.h` / `src/eval/signal_model.cc` if needed (`FR-017`, `FR-020`)
- [X] T037 [US5] Extend `tools/nn2cpp.cc` with unified `--mode m1|m2` (default `m1` implied when omitted), `--source`, and `--scenarios` (`contracts/nn2cpp-m2-export.md` §1–§2): implement deterministic 6-of-294 lowest-wind selection (preserving recorded arena positions verbatim), pack `PackedTargetSample` arrays (`data-model.md` §4), emit `generatedM2VirtualTargets[6]`, `generatedM2SourceLibraryId[8]`, `generatedM2SourceRunKey`, baked `CameraConfig`/`BeaconConfig`/`AirframeGeometry`/`TickRuleConfig`/`generatedNNProgramCrashHullRadiusM()` accessors from `autoc-tracker.ini` (Constitution VII), unrolled `70→32→16r→3` `generatedNNProgramM2()`, Layout v7 + scale `static_assert` guards, and build-log 6-slot provenance table (`FR-018`)
- [X] T038 [US5] Add `[env:xiaoblesense_m2_sim]` (`-DAUTOC_MODE_TRACKER`, linking `camera_projection.cc`, `airframe_occlusion.cc`, `signal_model.cc`, `acquisition_state.cc`, `tracker_tick_rule.cc`, and `xiao/src/generated/nn_program_m2.cpp` per `contracts/nn2cpp-m2-export.md` §3) alongside canonical `[env:xiaoblesense_arduinocore_mbed]` (`-DAUTOC_MODE_PATHGEN`) in `xiao/platformio.ini` and declare M2 symbols in `xiao/include/nn_program.h` (`FR-017`)
- [X] T039 [US5] Implement shared engage-origin anchoring helper (`EngageOrigin.test_origin_offset`, `EngageOrigin.engage_arena` per `data-model.md` §5, enforcing identical fixed-NED zero-offset anchoring for BOTH M1 and M2) and the `AUTOC_MODE_TRACKER` 20 Hz virtual-target loop (`M2SpanState.virtual_tick_idx`, `unpackTargetSample()`, non-terminating `< generatedNNProgramCrashHullRadiusM()` hull check setting `M2SpanState.kStatusVirtualHullContact`, shared `projectPerceptionTick()` + `gather_tracker_inputs()` + `generatedNNProgramM2()`, clean `kReasonPathComplete` stop frames at trajectory end, and v9 `EngageHeader`/`TickRecord` logging of `EngageHeader.source_scenario_index`, `EngageHeader.source_library_id`, `TickRecord.rabbit`, `TickRecord.target_quat`, and `TickRecord.status_flags` per `data-model.md` §6) in `xiao/src/msplink.cpp` (`FR-019`, `FR-021`, `FR-024`)
- [X] T040 [US5] Run clean `bash scripts/rebuild-perf.sh` and `ctest --test-dir build --output-on-failure` confirming `nn2cpp_m2_export_tests`, `xiao_m2_synthetic_cam_tests`, and `flightlog_roundtrip_tests` all pass (`SC-005`) *(62/62 CTest tests PASS)*

### Export, Bench Gate & First Real-Air M2 Flight (Depends on US4 Cleared Elite)

- [X] T041 [US5] Run `build/nn2cpp --mode m2 -w nn_weights_047_m2.dat -i autoc-tracker.ini --source <pinned-047-m1-294-train.srctraj.zst> -o xiao/src/generated/nn_program_m2.cpp`, record the 6 selected `source_scenario_index` IDs, and verify BOTH `pio run -e xiaoblesense_arduinocore_mbed -d xiao` and `pio run -e xiaoblesense_m2_sim -d xiao` compile cleanly within Flash/RAM budgets (`FR-017`, `FR-018`, `SC-005`) *(Exported 2026-12-21: `weight_id=3564e05c53a87d71`, `firmware_id=bde1a5669571cfdf`, `source_library_id=671333fbda4b0b22`, slots `[11, 58, 101, 147, 216, 247]`; M1 `53.7%` RAM / `46.2%` Flash, M2 `40.6%` RAM / `52.2%` Flash; bench rig `MAMBAF722_2022A e681e629` + bench Xiao `xiaoblesense_m2_sim` flashed and verified `mspOK=Y`)*
- [X] T042 [US5] Flash `xiaoblesense_m2_sim` to Article 1 Xiao and pass mandatory powered props-off bench gate (`FR-022`, `SC-005`): verify `dwtEvalCycles` + synthetic-camera time well under `50 ms` (`0` overruns, `0` MSP drops), `LOITER → AUTOC` wind latch, RC9 pilot escape, TX-off failsafe lockout, clean end-of-trajectory stop frames, and self-contained v9 decode via `src/analytics/flightlog_decode.py` + `build/renderer -x` showing `source_scenario_index`, `source_library_id`, `70` inputs, `3` outputs, `target_qw/x/y/z`, and `virtual_hull_contact`; clear FC blackbox + `ERASE:ALL` Xiao *(Completed 2026-12-21/22: bench rig `MAMBAF722_2022A e681e629` + Xiao M2 verified `125` ticks, `0` overruns/drops, `dwtEvalCycles=47,218`, `eval=1.3ms`, `renderer -x` v9 M2 self-contained load OK; Article 1 `MATEKF722MINI` blackbox erased to `0 B` & Xiao M2 flashed + verified `mspOK=Y nav=XZ`)*
- [X] T043 [US5] Execute first real-air virtual-target M2 flight sortie on Article 1 (≥ 2 engaged spans from LOITER), pull v9 flight log + INAV blackbox, verify `0` overruns/MSP drops/failsafes, wind-latch convergence, clean RC9 recovery, and self-contained 3D chase-vs-virtual-target replay in `build/renderer -x` (including any flagged virtual hull-contact events), documenting full results in `specs/047-sim-plant-m2-flight/m2-flight-report.md` (`FR-023`, `SC-006`) *(Completed 2026-12-22 in `flight-results/flight-20261222/`: `3/3` spans [`305+380+442 = 1,127` ticks, Spans 2–3 `PATH COMPLETE`, Span 1 RC9 at `99.3%`], `0` overruns/drops/failsafes/hull contacts, `83.4–93.7%` both-beacon visibility, `10.1–16.7 m` med range, `p23 = 11.2–15.9 °/s` on turning Spans 2–3, `LOITER→AUTOC` wind latch `3.5–6.4 kt @ 300–334°` matching `320@5G9`, `renderer -x` v9 replay verified, report in `specs/047-sim-plant-m2-flight/m2-flight-report.md`)*

**Checkpoint**: First real-air virtual-target M2 flight completed and self-containedly reconstructed (`SC-005`, `SC-006`).

---

## Phase 8: Polish, Closeout & Cross-Cutting Governance

**Purpose**: Final quickstart verification, Constitution VI/II/X closeout audits, and `047` outcome report.

- [X] T044 Run full `specs/047-sim-plant-m2-flight/quickstart.md` validation checklist, `python3 scripts/check_input_layout_literals.py`, Constitution VI raw-type grep audit across all `047`-touched `src/eval/`, `src/nn/`, `include/autoc/eval/`, `include/autoc/nn/` files, final `ctest --test-dir build --output-on-failure`, and dual `pio run` compile gates *(Completed 2026-12-22: `input-layout gate: clean (166 files)`, `0` raw float/double violations in new `047` headers, `62/62` CTest PASS, `xiaoblesense_arduinocore_mbed` 53.7% RAM / 46.2% Flash + `xiaoblesense_m2_sim` 40.6% RAM / 52.2% Flash)*
- [X] T045 [P] Write `specs/047-sim-plant-m2-flight/outcome.md` recording all pinned S3 checkpoints (`047` M1 elite, `294`/`49` `.srctraj.zst`, `047` M2 elite), Article 1 M1 + M2 flight gate verdicts, 6 embedded virtual-target scenario IDs, and `048` routing
- [X] T046 [P] Update `specs/BACKLOG.md` (closing `047` items, updating deferred Article 2 / `REALISTIC` L1–L4 / real-flight virtual target / checkpointing / failsafe entries per Constitution X) and `AGENTS.md` active-feature status

---

## Dependencies & Execution Order

### Phase Dependencies

- **Phase 1 (Setup)**: Starts immediately (`T001`–`T002`).
- **Phase 2 (Foundational — Flight Log v9 & Xiao cleanup)**: Depends on Phase 1 (`T003`–`T008`). Blocks US3 flight deploy and US5 flight deploy.
- **Phase 3 (US1 — Refined Sim Plant, `Cn_r2` & Layout v7)**: Can start immediately after Phase 1 (parallel with Phase 2!). **Blocks US3 M1 bake** (`T024`–`T028`).
- **Phase 4 (US2 — Unified Pathgen & Achievable M1 Speed Envelope)**: Depends on US1's calibrated nominal cruise speed (`T012`) to lock `kDefaultRabbitSpeedMps` / `RabbitSpeedNominal`; pathgen refactoring (`T017`, `T019`–`T021`) can run in parallel with US1! **Blocks US3 M1 bake**.
- **Phase 5 (US3 — Improved M1 Bake, Article 1 Flight & `.srctraj.zst` Export)**: Depends on Phase 2 + US1 + US2. **Blocks US4 M2 bake** (`T029`–`T032`). *(Optional mid-feature Article 2 decision point sits at the end of Phase 5 if Article 2 becomes flight-ready.)*
- **Phase 6 (US4 — Big `PERFECT`-Vision M2 Bake & Clearance)**: Depends on US3 (`T028` fresh `.srctraj.zst`). **Blocks US5 final export, bench & flight** (`T041`–`T043`).
- **Phase 7 (US5 — Onboard Virtual-Target M2)**: Software/firmware implementation & unit tests (`T033`–`T040`) depend ONLY on Phase 2 + Layout v7 (`T013`) and can execute **fully in parallel while US3 and US4 detached 800-gen training bakes run**! Final export, bench gate, and real-air flight (`T041`–`T043`) depend on US4 (`T032`).
- **Phase 8 (Polish & Closeout)**: Depends on all stories completing.

### Parallel Opportunities

- **Code vs. Training Overlap (biggest wall-clock win):** Once Phase 1 + Phase 2 + US1 + US2 land and the detached 48-hour M1 bake (`T025`) starts, implement and unit-test ALL of US5's software/firmware (`T033`–`T040`: `embedded_virtual_target.h`, ARM portability, `nn2cpp --mode m2`, `xiaoblesense_m2_sim`, shared engage-origin helper, `nn2cpp_m2_export_tests`, `xiao_m2_synthetic_cam_tests`) using pinned `046` `.srctraj.zst` fixtures — so US5 is 100% code-complete and bench-ready the moment US4's M2 bake finishes!
- **Within Phase 2:** `T006` (`flightlog_decode.py` + `flight_logger.html`) and `T007` (`tools/renderer.cc`) touch disjoint files after `T004` defines `flight_log_format.h`.
- **Within US1:** `T009` and `T010` tests in parallel; `T014` (advisory profiling) and `T015` (`COORDINATE_CONVENTIONS.md` sync) in parallel once `T012`–`T013` settle.
- **Within US2:** `T017` and `T018` tests in parallel; `T020` (desktop `pathgen.h`) and `T021` (Xiao `embedded_pathgen_selector.h` + `msplink.cpp`) in parallel once `T019` lands `pathgen_core.h`.
- **Within US5:** `T033` and `T034` tests in parallel; `T035` (`embedded_virtual_target.h`) and `T036` (ARM portability guards) in parallel.

### Parallel Example: Overlap US5 Software While US3 M1 Bake Runs

```bash
# Background detached M1 bake (US3):
Task T025: bash scripts/train.sh autoc.ini logs/autoc-047-m1.log

# Simultaneously build & test US5 (zero contention with detached bake):
Task T033: Write tests/nn2cpp_m2_export_tests.cc
Task T034: Write tests/xiao_m2_synthetic_cam_tests.cc
Task T035: Create include/autoc/eval/embedded_virtual_target.h
Task T036: Guard ARM portability in source_trajectory.h & evaluator.{h,cc}
```

---

## Implementation Strategy

### MVP First (US1 + US2 — Calibrated Sim & Unified Pathgen)

1. Complete Phase 1 (Setup) + Phase 2 (Flight Log v9 + clean Xiao).
2. Complete Phase 3 (US1: calibrated multi-flight plant, `Cn_r2`, Layout v7, synced coordinate docs) and Phase 4 (US2: unified `pathgen_core.h` + achievable ground-referenced M1 speed envelope).
3. **STOP and VALIDATE**: Confirm `SC-001` and `SC-002` green before spending 48h of compute on M1.

### Incremental Flight Delivery (US3 → US4 → US5)

1. **US3**: Bake & flight-verify improved M1 on Article 1 (`SC-003`), export pinned `294`/`49` `.srctraj.zst`.
2. **US5 software (overlapped with US3/US4 bakes)**: Build & unit-test `nn2cpp --mode m2`, `xiaoblesense_m2_sim`, shared engage-origin anchoring, and MCO parity (`≤ 1e-5`).
3. **US4**: Bake & clear `PERFECT`-vision M2 on refined plant (`SC-004`).
4. **US5 hardware**: Export final M2 + 6 targets, pass props-off bench gate (`SC-005`), and fly the first real-air virtual-target M2 sortie on Article 1 (`SC-006`).
5. **Phase 8**: Close out `outcome.md`, `BACKLOG.md`, and `AGENTS.md`.
