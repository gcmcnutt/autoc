---

description: "Actionable, dependency-ordered task list for 048 Fixed-Camera Ground-to-Air Tracking (100 m) & Base-Filter Rethink"
---

# Tasks: 048 Fixed-Camera Ground-to-Air Tracking (100 m) & Base-Filter Rethink

**Input**: Design documents from `/specs/048-fixed-camera-tracking/`
**Prerequisites**: [plan.md](plan.md), [spec.md](spec.md), [research.md](research.md), [data-model.md](data-model.md), [contracts/](contracts/), [quickstart.md](quickstart.md)

**Tests**: Included where explicitly required by Constitution Principle I (Testing-First), `FR-010`, `FR-011`, `FR-017`, `SC-001`, and `SC-002` (C11 unit/equivalence/golden parity tests, `pytest` sim/field tool tests, and unified `tools/regression.py` gate).

**Organization**: Tasks are grouped by user story (`US1` → `US2` → `US3` → `US4`) in causal execution order so each story is an independently testable increment. All tabletop hardware tasks MUST follow [.agents/skills/beacon-bench/SKILL.md](../../.agents/skills/beacon-bench/SKILL.md).

## Format: `[ID] [P?] [Story] Description`

- **[P]**: Can run in parallel (different files, no dependencies on incomplete tasks)
- **[Story]**: User story label (`[US1]`, `[US2]`, `[US3]`, `[US4]`) — omitted on Setup, Foundational, and Polish phases
- Exact file paths are included in every task description

---

## Phase 1: Setup (Shared Infrastructure)

**Purpose**: Establish directory layout, archived outdoor background fixtures, and test scaffolding for `048` across dev host (`promaxgb10-4331`) and `beaconpi5`.

- [X] T001 Create `048` directories and package scaffolding in `firmware/beacon-receiver/tools/sim_lab/__init__.py`, `firmware/beacon-receiver/tests/python/__init__.py`, and `specs/048-fixed-camera-tracking/results/.gitkeep`
- [X] T002 [P] Pull representative outdoor real-sensor `.bcnr` background clips (`rng71ft_c.bcnr` skyward and `rng46ft_a.bcnr` sunlit ground/horizon) from `beaconpi5:/data` into a documented local dev fixture cache path recorded in `specs/048-fixed-camera-tracking/results/fixtures.md`
- [X] T003 [P] Verify clean baseline build and test pass (`scripts/rebuild-perf.sh` + `-DBEACON_RECEIVER=ON` CTest), snapshot the pre-048 `beacon_trackd` binary (for US1 `baseline_042` benchmarking without keeping legacy shims in `core/`), and record baseline commit hash and `pend4` golden metrics in `specs/048-fixed-camera-tracking/results/baseline-042.md`

---

## Phase 2: Foundational (Blocking Prerequisites)

**Purpose**: Shared binary `.bcnr`/`.bcn1` Python I/O helpers, fail-loud sidecar version validation, and `048` config schema foundations that block multiple stories.

**⚠️ CRITICAL**: No user story work should start until this phase is complete.

- [X] T004 Implement shared `.bcnr` v1 reader/writer (including 2×2 box downsample from `640×400` to `320×200` and stride-padding strip) and `.bcn1` / JSON-line track parser with fail-loud version checks (Constitution V) in `firmware/beacon-receiver/tools/sim_lab/bcnr_io.py`
- [X] T005 [P] Implement shared fail-loud `format_version == 1` JSON/CSV sidecar reader/writer helpers in `firmware/beacon-receiver/tools/sidecar_io.py` (enforcing `contracts/sidecar-schemas.md` version checks across US1, US3, and US4 tools)
- [X] T006 [P] Add fail-loud `048` receiver config schema parsing (`[camera] sensor_mode`, `[code] code_mask` / `clock_holdover_ms`, `[event]`, `[tbd]`, `[track] widen_cep_q8` per `contracts/receiver-config-048.md`) in `firmware/beacon-receiver/src/core/config.h` and `firmware/beacon-receiver/src/core/config.c`
- [X] T007 Create `firmware/beacon-receiver/beacon-320x200.ini` (048 M2-A standard: `sensor_mode = 640x400`, `mode = 320x200`, `code_mask = 3`, pinned skyward exposure `100–200 µs` per FR-009) and update `firmware/beacon-receiver/beacon-event.ini` with all required `048` keys while preserving `640×400` replay compatibility
- [X] T008 Update `firmware/beacon-receiver/tests/unit/test_config.c` to verify fail-loud rejection of missing/invalid `048` keys and clean loading of both `beacon-320x200.ini` and `beacon-event.ini`

**Checkpoint**: Foundation ready — US1 (Sim & Filter Lab) and US2 (C11 Receiver Redesign) can proceed cleanly; US3 sidecar plumbing can start in parallel once config is green.

---

## Phase 3: User Story 1 - Real-Flight-Track Simulation & Filter Evaluation Lab (Priority: P1) 🎯 MVP

**Goal**: Build a deterministic offline simulation & injection lab that replays real M1/M2 `.dmp.zst` trajectories AND real Flight 5 (`flight-20261220`) / Flight 6 (`flight-20261222`) v9 flight logs onto real recorded outdoor `.bcnr` backgrounds across close-in (`~5–15 m`, including saturation/blooming) to `100 m` range, `0–100 °/s` fixed-tripod and `0–250+ °/s` chase ego-motion slew, and `288 vs 500+ fps` frame-rate sweeps — benchmarking 3 candidate filter families against the `042` baseline on two-stage slew limits, `25/50 ms` prediction error, and lightweight non-Pi compute/SRAM cost.

**Independent Test**: Run `pytest firmware/beacon-receiver/tests/python/test_sim_lab.py` (verifying byte-identical determinism, photometry/saturation physics, dual-code CDMA overlap, and two-stage scorer math), then execute `bench_filters.py` over `sim-manifest.json` and confirm reproducible JSON/CSV tables with zero live hardware required.

### Tests for User Story 1 ⚠️

> **NOTE: Write these tests FIRST, ensure they FAIL before implementation**

- [X] T009 [P] [US1] Write injector determinism, photometry/blooming saturation, v9 flight-log ingest, and schema contract tests in `firmware/beacon-receiver/tests/python/test_sim_lab.py` covering `contracts/injector-cli.md` and fail-loud `format_version` checks
- [X] T010 [P] [US1] Write filter scorer unit tests (Stage 1 lock ceiling, Stage 2 `25/50 ms` `x_pred/y_pred` `p90 ≤ 2.0°` ceiling, `id_swaps`, `false_track_rate`, and `effective_latency_ms`) in `firmware/beacon-receiver/tests/python/test_bench_scorer.py`

### Implementation for User Story 1

- [X] T011 [P] [US1] Implement trajectory loaders for both M1/M2 `.dmp.zst` (via `./build/dmp-dump`) and real v9 flight logs (`src/analytics/flightlog_decode.py` on `flight-20261220` / `flight-20261222`) with configurable `FIXED_TRIPOD` offset aiming and `CHASE_MOUNTED` ego-motion projection in `firmware/beacon-receiver/tools/sim_lab/trajectories.py`
- [X] T012 [US1] Implement deterministic Gold-31 dual-code beacon injector (`--dmp` and `--flight-bin`, `320×200` `.bcnr` v1 output, Field Session 1 photometry anchor, high-flux `[0, 255]` clipping/blooming under pinned `100–200 µs` exposure, and chase angular-rate background warp) in `firmware/beacon-receiver/tools/sim_lab/inject_flight.py`, enforcing all `data-model.md` fields `InjectedScenario.format_version`, `InjectedScenario.scenario_id`, `InjectedScenario.background_bcnr`, `InjectedScenario.source_dmp`, `InjectedScenario.source_flight_bin`, `InjectedScenario.camera_mode`, `InjectedScenario.tripod_pos_ned_m`, `InjectedScenario.tripod_look_ned_m`, `InjectedScenario.fps`, `InjectedScenario.exposure_us`, `InjectedScenario.emitter_flux_scale`, `InjectedScenario.codes_enabled`, `InjectedScenario.ego_derot_hint`, `InjectedScenario.seed`, and emitting exact truth rows with `data-model.md` fields `InjectedTruthRow.frame_idx`, `InjectedTruthRow.t_us`, `InjectedTruthRow.code_id`, `InjectedTruthRow.visible`, `InjectedTruthRow.x_m2`, `InjectedTruthRow.y_m2`, `InjectedTruthRow.vx_dps`, `InjectedTruthRow.vy_dps`, `InjectedTruthRow.range_m`, `InjectedTruthRow.sep_px`, `InjectedTruthRow.flux_adu`, `InjectedTruthRow.in_cdma_overlap`, `InjectedTruthRow.ego_wx_dps`, `InjectedTruthRow.ego_wy_dps`, `InjectedTruthRow.ego_wz_dps`
- [X] T013 [P] [US1] Implement the three candidate filter prototypes — (1) full-field event-differential + phase-synced matched filter, (2) many-candidate dual-code Beam-TBD, and (3) ego-derotated differential + Beam-TBD — with explicit per-frame op-count and hot-SRAM/total-RAM accounting in `firmware/beacon-receiver/tools/sim_lab/filters.py`
- [X] T014 [US1] Implement the head-to-head evaluation harness (invoking `beacon_trackd` as `baseline_042` alongside the 3 Python filter families, scoring range tiers `≤60 m` / `60–100 m`, two-stage slew ceilings, and `25/50 ms` `x_pred/y_pred` error) in `firmware/beacon-receiver/tools/sim_lab/bench_filters.py`, emitting `data-model.md` fields `FilterBenchmarkResult.det_duty_le60m`, `FilterBenchmarkResult.det_duty_60_100m`, `FilterBenchmarkResult.det_duty_overall`, `FilterBenchmarkResult.reacq_p50_ms`, `FilterBenchmarkResult.reacq_p90_ms`, `FilterBenchmarkResult.reacq_max_ms`, `FilterBenchmarkResult.never_recovered`, `FilterBenchmarkResult.false_track_rate`, `FilterBenchmarkResult.id_swaps`, `FilterBenchmarkResult.bearing_err_p50_deg`, `FilterBenchmarkResult.bearing_err_p90_deg`, `FilterBenchmarkResult.effective_latency_ms`, `FilterBenchmarkResult.pred_err_25ms_p50_deg`, `FilterBenchmarkResult.pred_err_25ms_p90_deg`, `FilterBenchmarkResult.pred_err_50ms_p50_deg`, `FilterBenchmarkResult.pred_err_50ms_p90_deg`, `FilterBenchmarkResult.slew_ceiling_stage1_lock_dps`, `FilterBenchmarkResult.slew_ceiling_stage2_pred_dps`, `FilterBenchmarkResult.ops_per_frame`, `FilterBenchmarkResult.wall_ms_per_frame`, `FilterBenchmarkResult.ram_bytes_total`, and `FilterBenchmarkResult.sram_bytes_hot`
- [X] T015 [US1] Author the deterministic benchmark scenario manifest (offset M1/M2 `.dmp.zst` tripod passes at `15–100 m`, close-in `5–15 m` saturation passes, real Flight 5 M1 & Flight 6 M2 tripod + chase ego-motion passes across `0–250+ °/s`, sky vs sunlit ground backgrounds, and `288 vs 588 fps` photon sweeps) in `specs/048-fixed-camera-tracking/sim-manifest.json`
- [X] T016 [US1] Run `bench_filters.py` across `sim-manifest.json`, archive outputs in `specs/048-fixed-camera-tracking/results/filter_bench.json` and `specs/048-fixed-camera-tracking/results/filter_bench.csv`, and document the winning C11 filter architecture, `288 vs 500+ fps` two-stage slew ceiling predictions, and lightweight non-Pi compute/SRAM budget in `specs/048-fixed-camera-tracking/results/us1-filter-study.md`

**Checkpoint**: US1 complete & verified (`SC-001` MET) — winning base-filter architecture and `288 vs 500+ fps` limits are quantitatively locked before writing C11 core code.

---

## Phase 4: User Story 2 - Rethought Base Acquisition & Tracking Filters in C11 (Priority: P1)

**Goal**: Implement the winning zero-dependency C11 base-filter architecture (`GlobalClock`, every-frame `320×200` `event_diff` scalar + NEON, always-on dual-code CDMA-safe `Beam-TBD`, `T084` weak-but-located aperture stability) plus PiSP hardware `640×400 → 320×200` streaming in `src_libcamera.cc`, passing 100% of dev + Pi CTests, bit-exact replay parity, and zero regression on `pend4`.

**Independent Test**: Build with `-DBEACON_RECEIVER=ON` on both dev host and `beaconpi5`, run `ctest --test-dir build -R beacon --output-on-failure` and `python3 firmware/beacon-receiver/tools/regression.py` (verifying `pend4` zero regression + injected dual-code/high-slew gates + 20 Hz real-time deadline margin on live PiSP `320×200` capture).

### Tests for User Story 2 ⚠️

> **NOTE: Write these tests FIRST, ensure they FAIL before implementation (Constitution Principle I)**

- [X] T017 [P] [US2] Write unit tests for `GlobalClock` state transitions/holdover, `T084` weak-but-located aperture stability (narrow aperture preserved when `cep` tight & `q` weak), and shared-pixel dual-code CDMA independence in `firmware/beacon-receiver/tests/unit/test_clock_tbd.c`
- [X] T018 [P] [US2] Write scalar-vs-NEON bit-exact equivalence test for the every-frame `320×200` temporal differential & tile noise-floor kernel in `firmware/beacon-receiver/tests/equivalence/test_event_neon.c`
- [X] T019 [P] [US2] Write cold and warm acquisition unit tests (carried from `042 T052`: dual-code simultaneous lock with second beacon entering while first is locked, dim beacon under brighter static glints, high-slew moving acquisition, and `0` ID swaps) in `firmware/beacon-receiver/tests/unit/test_acquire.c`

### Implementation for User Story 2

- [X] T020 [P] [US2] Implement promoted receiver-global clock & phase state machine (`CLK_UNSYNCED` / `CLK_PHASE_LOCKED` / `CLK_RATE_LOCKED`, T083 rate estimator + T081 global phase + blind holdover fallback) in `firmware/beacon-receiver/src/core/clock.h` and `firmware/beacon-receiver/src/core/clock.c`, enforcing `data-model.md` fields `GlobalClock.state`, `GlobalClock.epoch_us`, `GlobalClock.chip_hz_q8`, `GlobalClock.chip_phase`, `GlobalClock.last_sync_us`, `GlobalClock.holdover_max_us`, `GlobalClock.rate_acc_chips`, and `GlobalClock.rate_obs`
- [X] T021 [P] [US2] Implement every-frame `320×200` (and `640×400`-compatible) temporal differential front end with `16×10` local tile noise-floor tracking and sparse `18.5 KB` event ring (scalar C11 + aarch64 NEON implementation) in `firmware/beacon-receiver/src/core/event_diff.h` and `firmware/beacon-receiver/src/core/event_diff.c`, enforcing `data-model.md` fields `DiffEvent.x`, `DiffEvent.y`, `DiffEvent.delta`, `EventRing.t_us`, and `EventRing.local_floor_q8`
- [X] T022 [US2] Implement event-seeded dual-code `Beam-TBD` acquisition & high-slew recovery engine (clean-cutting and retiring legacy raw-brightness `firmware/beacon-receiver/src/core/trail.c` and single-code `acquire.c` per Constitution Principle III, exploiting `GlobalClock.chip_phase` when synced, searching per unacquired `code_id` in `code_mask`) in `firmware/beacon-receiver/src/core/tbd.h` and `firmware/beacon-receiver/src/core/tbd.c`, enforcing `data-model.md` fields `BeamHypothesis.code_id`, `BeamHypothesis.x_q8`, `BeamHypothesis.y_q8`, `BeamHypothesis.vx_q8`, `BeamHypothesis.vy_q8`, `BeamHypothesis.phase`, `BeamHypothesis.q_q8`, and `BeamHypothesis.energy`
- [X] T023 [US2] Wire always-on dual-code acquisition (removing `!have_confirmed` gate and hardcoded Code B `1u`), per-code-only clash suppression (enabling shared-pixel Code A + Code B CDMA tracking), `GlobalClock` phase/rate updates, and guard-rescue `last_fix_us` refresh in `firmware/beacon-receiver/src/core/engine.h`, `firmware/beacon-receiver/src/core/engine.c`, and `firmware/beacon-receiver/src/core/bank.c`
- [X] T024 [US2] Implement `T084` weak-but-located scale-ladder stability (gating aperture widening on `cep_q8 > widen_cep_q8` or consecutive missed fixes instead of low `q_q8`, extending coherent integration `31 → 62 → 124` chips at tight aperture) in `firmware/beacon-receiver/src/core/track.c`
- [X] T025 [P] [US2] Update PiSP libcamera stream setup to separate `SensorConfiguration.outputSize` (`[camera] sensor_mode = 640x400`) from `StreamConfiguration.size` (`[camera] mode = 320x200` `YUV420`, stripping stride padding on contiguous `.bcnr` writes and failing loud on silent resolution substitution per `contracts/receiver-config-048.md`) in `firmware/beacon-receiver/src/io/src_libcamera.cc`
- [X] T026 [US2] Wire new C11 sources (`clock.c`, `event_diff.c`, `tbd.c`), remove retired `trail.c`/`acquire.c` entries, and add CTest targets (`beacon_unit_test_clock_tbd`, `beacon_equivalence_test_event_neon`, `beacon_unit_test_acquire`) in `firmware/beacon-receiver/CMakeLists.txt`, then run a clean `scripts/rebuild-perf.sh` + `-DBEACON_RECEIVER=ON` build per Constitution Principle IV
- [X] T027 [US2] Implement unified automated regression gate (`042 T068`: dev CTest + golden replay parity + `pend4` zero-regression check `≥4,277` fixes / `0.0%` false / `100%` ≥8 °/s / `100%` relock) AND run the compiled C11 `beacon_trackd` (`c11_048`) back through `bench_filters.py` against `baseline_042` across the full US1 slew, weak-SNR noise, saturation, CDMA overlap, and clutter manifest in `firmware/beacon-receiver/tools/regression.py` and `specs/048-fixed-camera-tracking/results/c11-slew-noise-bench.csv`
- [X] T028 [US2] Sync to `beaconpi5` via `firmware/beacon-receiver/pi/sync-to-pi.sh --go`, clean-rebuild with `BUILD_AUTOC=OFF`, verify 100% Pi CTest pass, benchmark `event_diff` NEON timing in `beacon_bench`, and confirm live PiSP `640×400 → 320×200 @ ~288 fps` capture (`0` drops, `<0.1%` deadline misses at `≥5 ms` margin) on the tabletop bench rig
- [X] T029 [US2] Run live static-bench UART on/off gating gate (`'D' 31` ↔ `'R'` at arbitrary code phases across `0.3 s`–`65 s` blind intervals + `'F'` rate skew + stepped short camera `exposure_us`, following `.agents/skills/beacon-bench/SKILL.md`) on `beaconpi5` to verify cold lock, `GlobalClock` phase capture, warm re-entry, holdover expiry, and `T084` aperture stability, archiving metrics in `specs/048-fixed-camera-tracking/results/bench-static-gate.md`
- [X] T030 [US2] Run live pendulum-stand enhancement gate on `beaconpi5` (`320×200` streaming via `ascii_scope.py` + recorded `.bcnr` clip with pole occlusion) and verify tracking, slew acquisition, and relock latency beat the prior `042` `pend4` benchmark, archiving results in `specs/048-fixed-camera-tracking/results/bench-pendulum-gate.md`

**Checkpoint**: US2 complete & verified (`SC-002` and core `SC-003`/`SC-004` MET) — rethought C11 receiver runs live at `320×200 @ ~288 fps` on `beaconpi5` and beats prior `042` bench and pendulum baselines.

---

## Phase 5: User Story 3 - Bench Pre-Work: Calibration, Weak-Signal / Indoor Range, Mirror & Dual-Code Verification (Priority: P1)

**Goal**: Implement host thermal/undervoltage + NTP metadata sidecars and complete all carried-forward Stage 1 bench pre-work on the verified tabletop rig (`beacon-bench` skill required): `1.26 mm` wide-angle lens calibration (`T075`), phase-immune weak-SNR exposure-step + indoor-range/ND attenuation ladder down to `100 m`-equivalent flux + close-in saturation verification, real-mirror multipath flagging (`T055`), cluttered false-alarm rate (`T058`), and dual-code + near-far verification (`T054`/`T057`) once the second 300 mA flight emitter is ready.

**Independent Test**: Verify sidecar unit tests pass, then execute and archive each bench pre-work report independently in `specs/048-fixed-camera-tracking/results/` (`lens_cal_v1.json`, `bench-weak-snr.csv`, `bench-multipath.md`, `bench-false-alarm.md`, `bench-dual-code.md`, `bench-thermal.csv`).

### Tests for User Story 3 ⚠️

- [X] T031 [P] [US3] Write unit tests for `<clip>.meta.json` and `<clip>.thermal.csv` writers/readers (verifying `format_version == 1` fail-loud check, NTP UTC fields, nested `tripod.*`/`offline_fit.*` schema, and sticky `throttled_hex` transition warning) in `firmware/beacon-receiver/tests/python/test_sidecars_and_cal.py`

### Implementation for User Story 3

- [X] T032 [P] [US3] Implement recording metadata sidecar writer (`<clip>.meta.json` capturing NTP sync state via `adjtimex`/`STA_UNSYNC`, wall UTC ms, sensor timestamp, `build_id`, `config_hash`, and CLI tripod metadata without modifying `.bcnr` v1) in `firmware/beacon-receiver/src/io/sidecar_meta.h` and `firmware/beacon-receiver/src/io/sidecar_meta.c`, enforcing `data-model.md` fields `RecordingMetaSidecar.format_version`, `RecordingMetaSidecar.bcnr_file`, `RecordingMetaSidecar.build_id`, `RecordingMetaSidecar.config_hash`, `RecordingMetaSidecar.sensor_mode`, `RecordingMetaSidecar.output_mode`, `RecordingMetaSidecar.start_wall_utc_ms`, `RecordingMetaSidecar.ntp_synced`, `RecordingMetaSidecar.start_sensor_t_us`, `RecordingMetaSidecar.tripod.lat_deg`, `RecordingMetaSidecar.tripod.lon_deg`, `RecordingMetaSidecar.tripod.alt_m`, `RecordingMetaSidecar.tripod.rough_az_deg`, and `RecordingMetaSidecar.tripod.rough_el_deg`
- [X] T033 [P] [US3] Implement 1 Hz host thermal & sticky undervoltage/throttling logger (`<clip>.thermal.csv`, reading SoC thermal zone, NVMe hwmon, and `vcgencmd get_throttled`, printing immediate `WARNING` on any newly set bit per `FR-014`) in `firmware/beacon-receiver/src/io/thermal_log.h` and `firmware/beacon-receiver/src/io/thermal_log.c`, enforcing `data-model.md` fields `ThermalLogRow.t_wall_utc_ms`, `ThermalLogRow.t_mono_us`, `ThermalLogRow.soc_temp_c`, `ThermalLogRow.nvme_temp_c`, `ThermalLogRow.throttled_hex`, and `ThermalLogRow.newly_throttled`
- [X] T034 [US3] Wire `sidecar_meta` and `thermal_log` into `firmware/beacon-receiver/src/app/beacon_record.c`, `firmware/beacon-receiver/src/app/beacon_trackd.cc`, and `firmware/beacon-receiver/CMakeLists.txt`, run a clean `scripts/rebuild-perf.sh` + `-DBEACON_RECEIVER=ON` build on dev (Constitution Principle IV) + clean rebuild on `beaconpi5`, and run a 5 min continuous thermal logging soak test archived in `specs/048-fixed-camera-tracking/results/bench-thermal.csv`
- [X] T035 [P] [US3] Implement `1.26 mm` equidistant-fisheye checkerboard lens calibration tool (`T075`, fitting full `147°` cone and generating 128-entry monotone radial LUT for offline bearing/rate scoring) in `firmware/beacon-receiver/tools/calibrate_lens.py`, enforcing `data-model.md` fields `LensCalibration.format_version`, `LensCalibration.lens_id`, `LensCalibration.image_w`, `LensCalibration.image_h`, `LensCalibration.model`, `LensCalibration.cx_px`, `LensCalibration.cy_px`, `LensCalibration.fx_px`, `LensCalibration.fy_px`, `LensCalibration.k`, `LensCalibration.max_half_angle_deg`, `LensCalibration.reproj_rms_px`, `LensCalibration.radial_lut_r_max_px`, and `LensCalibration.radial_lut_theta_deg`
- [ ] T036 [US3] *(Deferred pending post-sortie lens choice — 1.26 mm vs longer focal length)* Capture checkerboard sequence covering the `147°` cone on `beaconpi5` (`targets/checkerboard_8x11sq_20mm_inner7x10.png`) and run `calibrate_lens.py` to generate and archive `specs/048-fixed-camera-tracking/results/lens_cal_v1.json` (`reproj_rms_px < 0.5 px`)
- [X] T037 [US3] Execute phase-immune weak-SNR ladder (stepping OV9281 `exposure_us` down + indoor hallway range / ND filter attenuation down to `100 m`-equivalent `Δ ≈ 2–10 ADU`, explicitly avoiding `'P'` pulse-width shutter-beating per `firmware/beacon-pod/src/main.c:L17-24`) PLUS close-in saturated/bloomed decoding check under pinned `150–200 µs` exposure (following `.agents/skills/beacon-bench/SKILL.md`), archiving measurements vs US1 sim prediction in `specs/048-fixed-camera-tracking/results/bench-weak-snr.csv`
- [X] T038 [US3] Execute cluttered-room & blazing `200 W` `120 Hz` incandescent lamp false-alarm test (`T058`, verified **`0.00%` far-clutter false locks** & `0` swaps across 1,800 ticks, `98%` lock `2.2 px` from `236 ADU` filament) + lampshade real-code multipath characterization (`q = 0.924` at `11.71/27.25 Hz` harmonics), archiving report in `specs/048-fixed-camera-tracking/results/bench-false-alarm.md` *(optional deliberate below-horizon mirror check deferred to field ground-bounce observation)*
- [ ] T039 [US3] **Pre-field flight-article bench gate:** Execute simultaneous two-code (`Code A` + `Code B`, `0.62 Ω` / `306.5 mA` flight wingtip cubes built per [cad/beacon-pod/beacon-cube-assembly.md](../../cad/beacon-pod/beacon-cube-assembly.md)) bench tracking, **3-axis pitch/yaw/roll rotation aspect profiling of the 5-LED beacon cubes** (verifying no coverage nulls, aspect flux uniformity, and simultaneous dual-code lock across airframe attitudes), and near-far dynamic-range / shared-pixel CDMA isolation check (`T054`/`T057`, `0` ID swaps), archiving results in `specs/048-fixed-camera-tracking/results/bench-dual-code.md`

**Checkpoint**: US3 complete & verified (`SC-005` MET, `bench-journal.md` updated) — hardware, lens calibration, indoor-range / weak-SNR floor, multipath, clutter immunity, and dual-code isolation are proven on the bench before field deployment.

---

## Phase 6: User Story 4 - Fixed-Tripod Ground-to-Air Field Campaign (M2-A, 100 m) & M2 Calibration Handoff (Priority: P1)

**Goal**: Build offline NTP↔INAV/GPS alignment & range-tiered envelope scoring tools, execute the M2-A outdoor fixed-tripod field campaign (starting with an HB1 fixed-wing carrying both Code A and Code B 300 mA wingtip beacons flying close-in `~10–15 m` to `100 m` passes, with optional repeatable precision follow-up passes on the Holybro quad), verify the two-tier skyward gate (`≤60 m` hard gate + `60–100 m` envelope), and publish `m2_calib_v1.json` (L1–L4 + physical camera/beacon mounts for Flight Log v10).

**Independent Test**: Run `pytest firmware/beacon-receiver/tests/python/test_field_tools.py` on synthetic INAV blackbox CSV + Xiao v9 `.bin` fixtures to prove `tripod_align.py` recovers 3-DOF pointing (`<0.5°` RMS) and clock offset (`<10 ms`) offline; then run the full pipeline on real M2-A outdoor tripod sorties and verify all `SC-003`, `SC-004`, `SC-006`, `SC-007`, and `SC-008` metrics.

### Tests for User Story 4 ⚠️

- [X] T040 [P] [US4] Write unit tests for `tripod_align.py` (INAV blackbox CSV + optional Xiao v9 `.bin` ingest, synthetic 3-DOF pointing + sub-second clock offset recovery) and `score_field.py` (range-binned duty, reacquisition percentiles, `<1%` false rate, `0` ID swaps, and `m2_calib_v1.json` schema validation) in `firmware/beacon-receiver/tests/python/test_field_tools.py`

### Implementation for User Story 4

- [X] T041 [P] [US4] Implement NTP↔GPS alignment and 3-DOF camera-pointing solver (ingesting standard INAV blackbox CSV common to HB1 and Holybro quad plus optional Xiao v9 `.bin` logs, using `lens_cal_v1.json` radial LUT to fit high-SNR close passes, and updating `<clip>.meta.json`) in `firmware/beacon-receiver/tools/tripod_align.py`, populating `data-model.md` fields `RecordingMetaSidecar.offline_fit.flight_log`, `RecordingMetaSidecar.offline_fit.clock_offset_ms`, `RecordingMetaSidecar.offline_fit.cam_quat_ned`, `RecordingMetaSidecar.offline_fit.fit_rms_deg`, and `RecordingMetaSidecar.offline_fit.n_fit_samples`
- [X] T042 [P] [US4] Implement range-tiered outdoor field envelope scorer (`≤60 m` hard gate vs `60–100 m` extended envelope, FOV re-entry reacquisition `p50/p90`, false-track rate, dual-code ID swaps, and M2 L1–L4 + physical mount calibration handoff emitter) in `firmware/beacon-receiver/tools/score_field.py`, emitting `data-model.md` fields `M2CalibrationHandoff.format_version`, `M2CalibrationHandoff.source_campaign`, `M2CalibrationHandoff.camera_config.pixels_h`, `M2CalibrationHandoff.camera_config.pixels_v`, `M2CalibrationHandoff.camera_config.deg_per_px`, `M2CalibrationHandoff.camera_config.max_half_angle_deg`, `M2CalibrationHandoff.camera_config.mount_offset_body_m`, `M2CalibrationHandoff.camera_config.mount_orientation_body_quat`, `M2CalibrationHandoff.beacon_config.left_mount_body_m`, `M2CalibrationHandoff.beacon_config.right_mount_body_m`, `M2CalibrationHandoff.latency_budget.camera_capture_to_emit_ms_p50`, `M2CalibrationHandoff.latency_budget.camera_capture_to_emit_ms_p95`, `M2CalibrationHandoff.latency_budget.pred_err_25ms_p50_deg`, `M2CalibrationHandoff.latency_budget.pred_err_50ms_p50_deg`, `M2CalibrationHandoff.latency_budget.xiao_loop_flight6_mean_ms`, `M2CalibrationHandoff.signal_layers.detection_range_m_sky`, `M2CalibrationHandoff.signal_layers.detection_range_m_ground`, `M2CalibrationHandoff.signal_layers.q_fix_threshold`, `M2CalibrationHandoff.signal_layers.cold_acq_ms_p50`, `M2CalibrationHandoff.signal_layers.warm_relock_ms_p50`, `M2CalibrationHandoff.signal_layers.rate_knee_dps_fixed_288fps`, `M2CalibrationHandoff.signal_layers.rate_max_dps_fixed_288fps`, `M2CalibrationHandoff.signal_layers.rate_knee_dps_ego_derot_288fps`, `M2CalibrationHandoff.signal_layers.rate_knee_dps_projected_588fps`, `M2CalibrationHandoff.signal_layers.terrain_penalty_db`, and `M2CalibrationHandoff.signal_layers.cdma_penalty_db`
- [ ] T043 [US4] Execute M2-A outdoor tripod field campaign pre-flight (`beaconpi5` `GregPhone` hotspot re-enabled for NTP UTC sync, tripod GPS & rough pointing logged, single pinned `150–200 µs` skyward exposure in `beacon-320x200.ini`) and fly initial HB1 fixed-wing sorties carrying both Code A + Code B 300 mA wingtip beacons across close (`~10–15 m`) to `100 m` multi-orientation passes (recording continuous `.bcnr` + `.meta.json` + `.thermal.csv` on NVMe `/data` paired with INAV blackbox logs)
- [ ] T044 [US4] Run `tripod_align.py` and `score_field.py` on the HB1 M2-A sorties (and execute optional repeatable precision follow-up passes on the Holybro quad if HB1 reveals gaps needing controlled slew/range sweeps), archiving the scored envelope report in `specs/048-fixed-camera-tracking/results/field2-envelope.md` and verifying `SC-003`, `SC-004`, `SC-006`, and `SC-007`
- [ ] T045 [US4] Distill measured US1 simulation + US3 bench + US4 M2-A field envelopes (including measured physical `CameraConfig`/`BeaconConfig` wingtip mounts for post-`047` Flight Log v10 and two-stage `~288 fps` vs projected `500+ fps` slew/latency ceilings for M2-B/M2-C) into `specs/048-fixed-camera-tracking/results/m2_calib_v1.json` and document recommended `autoc-tracker.ini` L1–L4 updates in `specs/048-fixed-camera-tracking/results/m2-calibration-handoff.md`

**Checkpoint**: US4 complete & verified (`SC-003`, `SC-004`, `SC-006`, `SC-007`, `SC-008` MET) — real-aircraft 100 m dual-code ground-to-air optical tracking proven and handed off to M2 `REALISTIC` training and `049` (M2-B).

---

## Phase 7: Polish & Cross-Cutting Concerns

**Purpose**: Final documentation sync, bench-state hygiene, end-to-end validation, and clean feature closeout.

- [ ] T046 [P] Update living bench record in `specs/031-beacon-camera/bench-journal.md` and `firmware/beacon-receiver/README.md` with `048` PiSP `320×200` pipeline, `beacon-320x200.ini`, `lens_cal_v1.json`, and `tools/regression.py` usage
- [ ] T047 [P] Disable `GregPhone` hotspot autoconnect on `beaconpi5` after field sorties (bench hygiene per `beacon-bench` skill) and verify full `quickstart.md` validation checklist + `python3 firmware/beacon-receiver/tools/regression.py` green
- [ ] T048 Write feature closeout report in `specs/048-fixed-camera-tracking/outcome.md` (scoring `SC-001`–`SC-008` against evidence, summarizing M2-B `049` and M2-C `050+` recommendations) and update `AGENTS.md` and `specs/BACKLOG.md`

---

## Dependencies & Execution Order

### Phase Dependencies

- **Phase 1 (Setup)**: Starts immediately.
- **Phase 2 (Foundational)**: Depends on Phase 1 — BLOCKS all user stories (`bcnr_io.py`, `sidecar_io.py`, fail-loud `config.c` keys).
- **Phase 3 (US1 — Sim & Filter Lab)**: Depends on Phase 2 (`T004`, `T005`). **MVP milestone** — locks the winning filter design and `288 vs 500+ fps` limits before C11 implementation.
- **Phase 4 (US2 — Rethought C11 Receiver + Live Bench/Pendulum Gates)**: Depends on Phase 2 (`T006`–`T008`) and US1's filter selection (`T016`) so C11 implements the quantitatively winning design and proves superiority over `042` on live static UART gating (`T029`) and live pendulum stand (`T030`).
- **Phase 5 (US3 — Bench Pre-Work & Indoor Range)**: Sidecar implementation (`T031`–`T035`) can run in parallel with late US2; bench verification sweeps (`T036`–`T039`) depend on US2 Pi sync (`T028`) so measurements run against the rethought `320×200` receiver. (`T039` dual-code bench check gates on physical arrival of the second 300 mA flight emitter.)
- **Phase 6 (US4 — M2-A Field Campaign & Handoff)**: Offline alignment/scoring tools (`T040`–`T042`) can be built in parallel with US3; outdoor flights (`T043`–`T045`) depend on US2 (`T028`–`T030`) and US3 (`T034`, `T036`–`T039`).
- **Phase 7 (Polish & Closeout)**: Depends on US1–US4 completion.

### Parallel Opportunities

- **Setup**: `T002` and `T003` run in parallel after `T001`.
- **Foundational**: `T004`, `T005`, and `T006` touch independent files and run in parallel.
- **US1**: Tests `T009` + `T010` run in parallel; `T011` (`trajectories.py`) and `T013` (`filters.py`) run in parallel.
- **US2**: Tests `T017`, `T018`, `T019` run in parallel; core modules `T020` (`clock`), `T021` (`event_diff`), and `T025` (`src_libcamera.cc`) run in parallel.
- **US3**: `T031`, `T032` (`sidecar_meta`), `T033` (`thermal_log`), and `T035` (`calibrate_lens.py`) all run in parallel.
- **US4**: `T040`, `T041` (`tripod_align.py`), and `T042` (`score_field.py`) run in parallel while bench pre-work finishes.

---

## Parallel Example: User Story 2

```bash
# 1. Launch all US2 tests first (Constitution Principle I — verify they fail before implementation):
Task T017: "Write GlobalClock / T084 / CDMA unit tests in firmware/beacon-receiver/tests/unit/test_clock_tbd.c"
Task T018: "Write scalar-vs-NEON equivalence test in firmware/beacon-receiver/tests/equivalence/test_event_neon.c"
Task T019: "Write cold/warm dual-code & high-slew acquire tests in firmware/beacon-receiver/tests/unit/test_acquire.c"

# 2. Launch independent core/IO modules in parallel:
Task T020: "Implement GlobalClock in firmware/beacon-receiver/src/core/clock.{h,c}"
Task T021: "Implement event_diff (scalar + NEON) in firmware/beacon-receiver/src/core/event_diff.{h,c}"
Task T025: "Implement PiSP sensor_mode vs mode split in firmware/beacon-receiver/src/io/src_libcamera.cc"
```

---

## Implementation Strategy

### MVP First (User Story 1 — Offline Sim & Filter Lab)
1. Complete **Phase 1 (Setup)** + **Phase 2 (Foundational)** (`T001`–`T008`).
2. Complete **Phase 3 (US1)** (`T009`–`T016`).
3. **STOP & VALIDATE**: Inspect `filter_bench.csv` and `us1-filter-study.md` — confirm the winning filter family, verify close-in saturation + `100%` `<1 px` CDMA overlap behavior, and review the predicted `~288 fps` vs `500+ fps` two-stage slew limits before committing to C11 implementation.

### Incremental Hardware Delivery (US2 Bench/Pendulum → US3 Indoor Range → US4 Field)
4. Complete **Phase 4 (US2)** (`T017`–`T030`) → rethought C11 receiver running live at `320×200 @ ~288 fps` on `beaconpi5`, passing `regression.py` (`pend4` zero regression), AND beating prior `042` baselines on live static UART gating (`T029`) and live pendulum stand tracking (`T030`).
5. Complete **Phase 5 (US3)** (`T031`–`T039`) → full bench pre-work archived (`lens_cal_v1.json`, phase-immune exposure-step + indoor-range weak-SNR ladder, multipath, false-alarm, two-code near-far, thermal soak).
6. Complete **Phase 6 (US4)** (`T040`–`T045`) → M2-A outdoor tripod campaign (HB1 first, optional Holybro precision follow-up) scored against INAV blackbox truth → `m2_calib_v1.json` handoff.
7. Complete **Phase 7 (Polish)** (`T046`–`T048`) → `outcome.md` closeout and `049` (M2-B) handoff.

---

## Notes

- `[P]` tasks operate on distinct files with zero dependency on incomplete sibling tasks.
- Every constrained field defined in [data-model.md](data-model.md) is explicitly cited (`Entity.field`) in its implementing task.
- All tabletop PSU/emitter/Pi tasks MUST follow [.agents/skills/beacon-bench/SKILL.md](../../.agents/skills/beacon-bench/SKILL.md) (read PSU first, `4.5 V / 1.3 A` max, `ports.py`, `38400` UART echo, `pymcuprog` UPDI un-latch).
- Any `CMakeLists.txt` edit (`T026`, `T034`) requires a clean `scripts/rebuild-perf.sh` rebuild per Constitution Principle IV.
- Commit logically after each checkpoint (`Foundational`, `US1`, `US2`, `US3`, `US4`, `Polish`).
