# Implementation Plan: 046 M2 Tracking — Tuned Airframe, Camera-Updated M2 Dust-Off & Layered Vision Realism

**Branch**: `046-m2-tracking` | **Date**: `2026-12-07` | **Spec**: [spec.md](spec.md)

**Input**: Feature specification from `/specs/046-m2-tracking/spec.md` (clarified 2026-12-07, 13/13 checklist passing) + merged `042-camera-receiver` field measurements (`28204f0e`).

---

## Summary

Dust off M2 vision-limited tracking on top of the verified `045-t3 g800` M1 source library (`s3://autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/gen9200.dmp.zst`) and honest ACRO plant, executed across two coordinated tracks:

1. **Track A (Hardware & Plant Alignment):** Fly Article 1 Flight 2 with mechanical pitch-reflex trim (`−78 µs` cleared) + INAV `fw_ff_pitch: 70 → 50` on the unchanged `045-t3` genome to close `SC-002`/`SC-005`; fix `nav_heading_check.py` for 59 Hz blackbox; mirror the confirmed 2-line pitch stiffness/FF update (`Cm_a = -0.85, Cm_de = -0.52`, `kFF = 1.613`) into `crrcsim/models/hb1_streamer.xml` and `xiao/inav-hb1.cfg`; optionally calibrate and fly Article 2 (`HGLRCF722LITE`) on `045-final`.
2. **Track B/C (M2 Plumbing Parity, `SourceTrajectoryLibrary`, Layout v5, `042` Camera Geometry, Composable Signal Layers & Full PNG Parity):** Export pinned `045-t3` (294 train + 49 novel eval) to a topology-independent `SourceTrajectoryLibrary` (`.srctraj.zst`) before Layout v5 cutover so future M1 layout bumps never orphan M2 sources; fix M2 plumbing misses caught in the M1-vs-M2 audit (shared `subseeds.wind` airspace only + independent chase `entry`/`craft`/`camera`/`simNoise` + target-anchored arena-clamped spawn, unified `applyBoardAlignToQuat` on `aircraftState` with explicit `q_true` camera raycasting, source-length `tick_horizon` crash padding in `computeSingleScenarioScore`, `OobCrashPenaltyWeight = 10.0`, `ExpectedScenarioCount = 294`, `AeroStandardPath3 = randomA`); fix `tracker_dmp_inspect` (`S3Bucket` + `.dmp.zst`); land clean-cut **Layout v5** (`49` M1 / `70` M2 inputs, **`3` control-only outputs** — cutting `SPECIFIC_ENERGY`, `SCORE_GRAD_*`, and the empirically dead `r² ≈ 0` auxiliary span-predictor head while keeping `craft_hist_8`); consolidate `CameraDegPerPixel` (5 → 1) and configure `042` Field Session 1's `1.26 mm` wing-leading-edge optic (`0.548°/px`, `CameraMaxHalfAngleDeg = 73.5°`, `100 m` range, 3-primitive airframe obstruction); sync `tools/renderer.cc` HUD & wide-FOV frustum; add fail-loud `TrackerSignalMode = PERFECT | REALISTIC` plus 4 deterministic composable `REALISTIC` layers (`L1`–`L4`) traveling exclusively in `WorkerInit` (zero `.dmp` schema break); restore full 17-panel M2 PNG parity (`dmp_dump.cc` emitting `dist,along,mult` + analytics script updates); run `input_domain.py` on the first `PERFECT` smoke to gate any isotropic bearing / `log(span)` rescaling.
3. **Track D (Large-Scale M2 Training, Hardware Pushback & Dual Xiao Bench Prototype):** Run the Phase 3 `PERFECT`-camera 800-gen M2 bake via `scripts/train.sh` and pin `retain=keep` in `autoc-m2`; evaluate the per-layer `REALISTIC` sensitivity matrix on the Phase 3 elite → publish `specs/046-m2-tracking/camera-gaps.md` hardware-pushback table for `042` + run one targeted mild-to-moderate realistic-layer M2 bake; keep `[env:xiaoblesense_arduinocore_mbed]` (`PATHGEN`, Constitution II) cleanly separated from `[env:xiaoblesense_m2_sim]` (`TRACKER`, virtual target + onboard `PERFECT` synthetic camera, zero `FitnessComputer`) in `xiao/platformio.ini` and bench-verify M2 on Xiao ahead of `047` M2 flights.

---

## Technical Context

**Language/Version**: C++17 (`autoc`, `crrcsim`, `tools`, `tests`), C++ / Arduino-mbed (`xiao` via PlatformIO), Python 3.12 (analytics & `input_domain.py` / `nav_heading_check.py`)

**Primary Dependencies**: Eigen 3 (`gp_vec3`/`gp_quat`), cereal (serialization), inih (config parsing), GoogleTest, AWS SDK C++ (S3 + local dmp cache), zstd, VTK (`tools/renderer`), CRRCSim LaRCSim FDM, PlatformIO (`nordicnrf52` + `ArduinoBLE` + `ArduinoEigen`)

**Storage**: File-based (`autoc*.ini`, `data.dat`, `data.stc`, local `AUTOC_DMP_CACHE` `/tmp/autoc-dmp-cache`, S3 `autoc-m1`/`autoc-m2`/`autoc-eval`, Xiao QSPI flash v7 logs)

**Testing**: GoogleTest via CTest (`56/56` currently passing, expanding with `046` camera/signal/layout/synthetic-camera unit & contract tests), Python `input_layout_literals` & `flightlog_decode_py`, PlatformIO dual-image compile gate (`pio run -e xiaoblesense_arduinocore_mbed` and `xiaoblesense_m2_sim`), Mars Climate Orbiter sign/magnitude cross-checks, and bitwise tier-0 replay (`Δ = 0.000000`)

**Target Platform**: Linux ARM64 GB10 training host (`promaxgb10-4331`, 20 eval threads), Seeed XIAO nRF52840 BLE Sense (Cortex-M4F, 256 KB RAM / 1 MB Flash), INAV 8.0 `MATEKF722MINI` (Article 1) & `HGLRCF722LITE` (Article 2); `firmware/beacon-receiver/` (`042`, Pi 5 / OV9281) is read-only reference

**Project Type**: Real-time neuroevolution simulator + desktop visualizer + embedded flight controller firmware

**Performance Goals**: Maintain `~6,000+ sims/s` throughput on GB10 (`~4 min/gen` at 294 scenarios, `0` PRNG overhead in perception layers); Xiao `xiaoblesense_m2_sim` synthetic-camera projection + `70→32→16r→3` unrolled inference `< 10 ms` total inside the `50 ms` (20 Hz) control tick with `0` overruns

**Constraints**: Zero `.dmp` cereal schema break (all new camera/signal mode fields live in RPC-only `WorkerInit` + as-run `.ini`); strict bitwise replay determinism across all 4 realistic signal layers; zero compatibility shims on Layout v5 cutover; `045-final` tag remains untouched for Article 1/2 M1 Xiao flights; `firmware/beacon-receiver/` unmodified

**Scale/Scope**: Single-camera (`CameraCount = 1`, wing leading edge outside prop circle), 294-scenario `045-t3` source trajectory library, 1 full `PERFECT` 800-gen M2 bake + 1 targeted `REALISTIC`-layer M2 bake + 2 cleanly separated Xiao firmware builds

---

## Constitution Check

*Pre-research gate: PASS. Post-Phase-1 design re-check: **PASS (0 unjustified violations)**.*

| Principle | Gate Requirement | `046` Plan Compliance |
|---|---|---|
| **I. Testing-First** | TDD for all significant changes (camera projection, signal layers, Layout v5, Xiao synthetic camera) | **PASS** — Unit/contract tests written first for `CameraMaxHalfAngleDeg`, fail-loud `TrackerSignalMode`, L1–L4 deterministic layers, Layout v5 signatures, `tracker_dmp_inspect` `.zst`/bucket, and Mars Climate Orbiter desktop-vs-Xiao projection parity |
| **II. Build Stability** | `rebuild.sh` / `ctest` green + Xiao `pio run -e xiaoblesense_arduinocore_mbed` green | **PASS** — Both `xiaoblesense_arduinocore_mbed` (M1) and `xiaoblesense_m2_sim` (M2) verified via `pio run`; `ctest` 100% pass gate on every milestone |
| **III. No Compatibility Shims** | Clean-cut Layout v5 (`49`/`70` inputs, `3` outputs) & dead predictor removal | **PASS** — Atomic cutover across all C++/Python/HTML/Xiao consumers; deletes `SPECIFIC_ENERGY`, `SCORE_GRAD_*`, `out[3..6]`, `computeSpanPredictionError`, and Xiao `FitnessComputer` cleanly with zero shims |
| **IV. Unified Build** | Top-level `CMakeLists.txt` single source; clean `scripts/rebuild-perf.sh` after CMake/layout changes | **PASS** — `042` merge preserved unified CMake (`BEACON_RECEIVER=OFF` default); clean `rebuild-perf.sh` scheduled before smoke and production bakes |
| **V. Versioned Persistence Artifacts** | Explicit version & fail-loud readers; bump `kNNHistoryLayoutVersion` `4 → 5`; no silent `.dmp` drift | **PASS** — Layout v5 FNV-1a signature rejects v4 genomes loudly; flight log v7 dynamic slot names handle 49/70 inputs cleanly; `tracker_dmp_inspect` gains fail-loud `.zst` inflation; zero `.dmp` schema break (`WorkerInit`-only signal config) |
| **VI. Type-Domain Discipline** | `gp_scalar` / `gp_vec3` / `gp_quat` / `gp_fitness`; grep audit on touched eval/nn files | **PASS** — All new camera/signal/layer math uses `gp_scalar`/`gp_vec3`/`gp_quat`; raw-type grep check included in milestone gate |
| **VII. No Silent Fallback Defaults** | Constructor-supplied / `WorkerInit` members carry no in-class defaults; fail-loud missing `.ini` keys | **PASS** — `TrackerSignalMode` has NO default (startup abort if omitted); all `SignalLayerConfig` / `CameraConfig` fields set via named factory or explicit `WorkerInit` |
| **VIII. Training-Artifact Lifecycle & Retention** | Ephemeral `retain=expire` default; explicit `retain=keep` pin for milestones; repo provenance; fail-loud `TrackerSourceRun` | **PASS** — Local `AUTOC_DMP_CACHE` active; Phase 3 `PERFECT` and Phase 4 `REALISTIC` baselines pinned `retain=keep` in `autoc-m2` and recorded in `046` outcome/MANIFEST |
| **IX. Detached Training Launch** | All training via `scripts/train.sh` after pre-run build/test gate | **PASS** — Smoke and 800-gen M2 bakes launch exclusively via `scripts/train.sh` |
| **X. Single Ordered Backlog** | Deferrals appended to `specs/BACKLOG.md` | **PASS** — Future daylight/sun-angle variations, optional history pruning, and `047` M2 flight phases route cleanly through `specs/BACKLOG.md` |
| **Mars Climate Orbiter Rule** | Automated sign + magnitude unit tests for every coordinate/projection tweak; bench gate before flight | **PASS** — Explicit sign & magnitude tests for `1.26 mm` equidistant projection, below-horizon NED `+z` elevation sign, port/starboard identity under target roll, and desktop-vs-Xiao synthetic-camera parity |

---

## Project Structure

### Documentation (this feature)

```text
specs/046-m2-tracking/
├── README.md                            # Feature seed & 045→046 handoff context
├── spec.md                              # Clarified specification (13/13 checklist passing)
├── plan.md                              # This implementation plan
├── research.md                          # Phase 0 research (R1–R5 resolved)
├── data-model.md                        # Layout v5, CameraConfig, SignalLayerConfig, Xiao targets
├── quickstart.md                        # End-to-end validation & flight/bench runbook
├── contracts/
│   ├── camera-signal-contract.md        # INI/WorkerInit/renderer/pushback-table contract
│   └── nn-layout-v5.md                  # Layout v5 byte contract & dual Xiao M1/M2 targets
├── checklists/
│   └── requirements.md                  # Spec quality checklist (13/13)
├── input_domain.py                      # New FR-008 M2 input-domain audit script (Phase 2)
├── camera-gaps.md                       # Phase 4 per-layer sensitivity & 042 hardware pushback
└── tasks.md                             # Generated by /speckit-tasks (next step)
```

### Source Code (repository root)

```text
autoc*.ini                               # autoc-tracker.ini, autoc-eval-tracker.ini, autoc-eval-tracker-visual.ini, new autoc-basic-m2.ini
crrcsim/models/hb1_streamer.xml          # Track A: 2-line pitch stiffness (Cm_a=-0.85, Cm_de=-0.52) & kFF=1.613 sync
crrcsim/src/mod_inputdev/inputdev_autoc/ # inputdev_autoc.cpp, crrcsim_tracker_helper.cpp (Layout v5, WorkerInit signal layers)
include/autoc/
├── eval/
│   ├── camera_config.h                  # Single source of truth for CameraDegPerPixel, CameraMaxHalfAngleDeg, mount geometry
│   ├── camera_projection.h              # Off-axis circular vignette & projection API
│   ├── signal_model.h                   # SignalLayerConfig (L1–L4), SignalHoldMode
│   ├── acquisition_state.h              # Configurable 042 timings (258 ms word, 150 ms hold, 5–10 s coast)
│   └── tracker_tick_rule.h              # TrackerSignalMode (PERFECT|REALISTIC), PerceptionCarryState rate/hold fields
├── nn/
│   ├── nn_inputs.h                      # Layout v5 (49 M1 / 70 M2 inputs, -SPECIFIC_ENERGY, -SCORE_GRAD_*)
│   └── topology.h                       # TRACKER_NN_OUTPUT_COUNT = 3 (auxiliary predictor retired)
├── rpc/protocol.h                       # WorkerInit carries TrackerSignalMode + SignalLayerConfig + max_half_angle_deg
└── util/config.h                        # Fail-loud TrackerSignalMode + camera/signal INI keys
src/
├── autoc.cc                             # Startup validation & logging of TrackerSignalMode / lens / layers
├── eval/
│   ├── camera_projection.cc             # Equidistant + circular max_half_angle_deg clip
│   ├── signal_model.cc                  # L1 q_fix/SNR, L4 NED below-horizon terrain clutter penalty
│   ├── acquisition_state.cc             # Configurable word/cold/hold/coast + EXPANDING_CONE support
│   ├── tracker_tick_rule.cc             # PERFECT bypass + L1–L4 composable execution + L3 rate smear
│   ├── fitness_decomposition.cc         # Retire dead computeSpanPredictionError / prediction_score
│   ├── selection.cc                     # Remove dead prediction_score lexicase axis
│   └── tracker_stepper.cc               # Layout v5 gather
├── nn/evaluator.cc                      # Layout v5 gather (shared CraftCommonInputs[24])
└── analytics/flightlog_decode.py        # Verified on Layout v5 v7 logs (49/70 inputs)
tools/
├── renderer.cc                          # Sync camera HUD/mount/beacon constants + safe wide-FOV 3D frustum
├── tracker_dmp_inspect.cc               # Honor S3Bucket (autoc-m2) + transparent .dmp.zst inflation
├── dmp_dump.cc                          # Layout v5 tick export
└── nn2cpp.cc                            # Layout v5 codegen (drop ConeConstants/SCORE_GRAD)
xiao/
├── platformio.ini                       # Separated [env:xiaoblesense_arduinocore_mbed] (M1) & [env:xiaoblesense_m2_sim] (M2)
├── inav-hb1.cfg                         # Synced Article 1 tuned fw_ff_pitch=50 after Flight 2
├── include/ & src/msplink.cpp           # Layout v5 M1 path + virtual-target synthetic-camera M2 path (zero FitnessComputer)
└── web/flight_logger.html               # Verified on Layout v5 v7 logs
tests/                                   # New/updated TDD unit & contract tests (camera, signal layers, layout v5, inspect, Xiao parity)
specs/045-m2-tracking/nav_heading_check.py # Sample-rate-aware min-samples fix for 59 Hz blackbox
firmware/beacon-receiver/                # Merged 042 hardware reference (READ-ONLY in 046)
```

**Structure Decision**: Existing unified CMake + PlatformIO monorepo structure (`autoc` + `crrcsim` submodule + `xiao`), with read-only `firmware/beacon-receiver/` merged for reference and zero new top-level directories or build systems.

---

## Phased Delivery Plan

1. **Phase A — Hardware Track & 59 Hz Tooling (parallel with Phase B):**
   - Fix `specs/045-m2-tracking/nav_heading_check.py` for 59 Hz blackbox (`FR-003`).
   - Article 1 Flight 2 (`fw_ff_pitch: 70 → 50` + mechanical pitch-reflex trim on flashed `045-t3 g800`); validate `SC-001` (`pitch 2–3 Hz` drop ≥ 25%, `az_osc_m` drop); sync `xiao/inav-hb1.cfg` and apply the 2-line `crrcsim/models/hb1_streamer.xml` stiffness/FF update (`FR-001`, `FR-002`).
   - Optional Article 2 (`HGLRCF722LITE`) calibration & initial M1 flight on `045-final` (`FR-004`).
2. **Phase B — Pre-Break Source Export, M2 Plumbing Parity, Camera Consolidation & Layered Signal Plumbing (TDD first):**
   - Add topology-independent `SourceTrajectoryLibrary` (`.srctraj.zst`) + `extract-source-traj` tool and export pinned `045-t3` (294 train + 49 novel eval) **before** touching Layout v4 (`FR-005a`).
   - Land M2 plumbing parity fixes (`FR-005b`): shared `subseeds.wind` only + independent chase `entry`/`craft`/`camera`/`simNoise` + target-anchored arena-clamped spawn; unified `applyBoardAlignToQuat` on `aircraftState` + explicit `q_true` into `CrrcsimTrackerHelper`; source-length `tick_horizon` crash padding in `computeSingleScenarioScore` (`EvalResultsLite` + parent bitwise parity tests).
   - Consolidate `CameraDegPerPixel` + `CameraMaxHalfAngleDeg` (`042` `1.26 mm` `0.548°/px`, `73.5°`) in `camera_config.h` / `camera_projection.cc` with MCO sign/magnitude tests (`FR-010`, `FR-011`).
   - Implement fail-loud `TrackerSignalMode = PERFECT | REALISTIC` + L1–L4 composable layers in `config.h`, `protocol.h`, `signal_model`, `acquisition_state`, `tracker_tick_rule` with deterministic unit tests (`FR-012`, `FR-013`).
   - Fix `tracker_dmp_inspect.cc` (`S3Bucket` + `.dmp.zst`, `FR-006`) and sync `tools/renderer.cc` HUD + wide-FOV frustum (`FR-014`).
3. **Phase C — Layout v5 Cutover, Full 17-Panel M2 Analytics Parity, M2 Smoke & Input-Domain Gate:**
   - Atomic Layout v5 cutover (`CraftCommonInputs` 24 slots, `NNInputs` 49, `TrackerInputs` 70, `3` outputs — retiring `SPECIFIC_ENERGY`, `SCORE_GRAD_*`, `EnablePredictorHead`, and dead predictor head per R1; `FR-007`, `FR-009`), updating `scripts/check_input_layout_literals.py` (`49`/`70`).
   - Update `tools/dmp_dump.cc` (`dist,along,mult` on tracker CSV, drop `spP1..spdR`, wire `max_half_angle_deg` into `-O`) and `scripts/generate_pngs.sh m2` + `src/analytics/` (`input_investment.py`, `tracking_by_wind.py`, `tracking_by_path_progress.py`, `intercept_analysis.py`, `score_by_path.py`, `plot_gen_diag.py`, retire `predictor_analysis.py`) (`FR-016a`).
   - Repoint `autoc-tracker*.ini` to the exported `045-t3` `.srctraj.zst` library with aligned parity keys (`OobCrashPenaltyWeight = 10.0`, `ExpectedScenarioCount = 294`, `AeroStandardPath3 = randomA`, `VariationRampStep = 0`), create `autoc-basic-m2.ini` (`PERFECT`, `1.26 mm`, `100 m`), run clean `rebuild-perf.sh` + `ctest` + Constitution VI grep audit (`FR-005`).
   - Run fast `PERFECT` M2 smoke via `scripts/train.sh` + `scripts/generate_pngs.sh m2` (verifying all 17 PNG panels generate with 0 crashes!) + `specs/046-m2-tracking/input_domain.py` (`FR-008`); apply isotropic bearing / `log(span)` rescaling only if dead bands are measured.
4. **Phase D — Phase 3 `PERFECT` M2 Bake, Phase 4 Layered Sensitivity & Dual Xiao Bench Prototype:**
   - Run full 800-gen `PERFECT`-camera M2 bake via `scripts/train.sh`, evaluate & render, pin `retain=keep` in `autoc-m2` (`FR-015`, `FR-016`, `SC-004`).
   - Run Phase 4 zero-bake per-layer `REALISTIC` sensitivity sweep (`PERFECT`, `+L1`, `+L2 (7s vs 0.7s)`, `+L3 (35/60 vs 70/120)`, `+L4 (8 vs 12 dB)`, combined) → publish `specs/046-m2-tracking/camera-gaps.md` hardware-pushback table, then run one targeted mild-to-moderate realistic-layer M2 bake (`SC-005`).
   - Keep `[env:xiaoblesense_arduinocore_mbed]` (M1) and add `[env:xiaoblesense_m2_sim]` (M2) in `xiao/platformio.ini`, wire portable synthetic-camera + virtual-target M2 inference, pass desktop-vs-Xiao MCO parity tests + props-off bench verification (`FR-017`, `SC-006`).
   - *(Optional, post-Phase 3)* Bounded 200-gen retrain A/B on candidate NN history/lag pruning if desired.

---

## Complexity Tracking

No Constitution violations — every design decision adheres cleanly to Principles I–X without shims, schema breaks, or extra build systems.
