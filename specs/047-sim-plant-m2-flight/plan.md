# Implementation Plan: 047 Refined Sim Plant, Speed-Aligned M1 & Virtual-Target M2 Real Flight

**Branch**: `047-sim-plant-m2-flight` | **Date**: 2026-12-16 | **Spec**: [spec.md](spec.md)

**Input**: Feature specification from `/specs/047-sim-plant-m2-flight/spec.md`

## Summary

Calibrate the CRRCSim HB1 flight dynamics model to Article 1's multi-flight throttle-to-airspeed envelope (Flights 1, 2, and 4: ~12 m/s idle glide, ~15–16 m/s nominal cruise, ~19–21 m/s level Vmax, wider `CraftDragSigma` spanning fresh-streamer to lighter-drag flights) while adding LaRCSim quadratic post-stall yaw damping (`Cn_r2 · r|r|` in singularity-free dimensional form) and preserving the Flight 2+3 pitch/roll Bode fit; update ballpark cruise-speed normalization (`kCruiseSpeed_mps`, atomic Layout v6 → v7 bump) and coordinate documentation; unify desktop and Xiao `AeroStandard` path generation into one shared header (`pathgen_core.h`) with an achievable ground-referenced M1 rabbit speed (~13.5–14.0 m/s nominal, synced constant on Xiao); execute and flight-validate an improved 800-gen M1 baseline on Article 1 with anti-stall multi-scale mutation and export fresh `294`/`49` `.srctraj.zst` libraries; train and validate an 800-gen `PERFECT`-vision M2 pursuit policy on the refreshed plant and library; and deploy/fly the first real-air virtual-target M2 sortie on Article 1 using a unified mode-switched `nn2cpp --mode m2` export (embedding 6 calm-wind scenarios from the 294-scenario M1 library), dual PlatformIO targets (`xiaoblesense_arduinocore_mbed` + `xiaoblesense_m2_sim`), shared M1/M2 engage-origin anchoring, non-terminating virtual hull-contact flagging, and self-contained Flight Log v9 (`EngageHeader` provenance + per-tick `target_quat[4]`).

## Technical Context

**Language/Version**: C++17 (`autoc`, `crrcsim`, `tools`), C++ / Arduino-mbed (`xiao`, ARM Cortex-M4F via PlatformIO), Python 3.11 (analytics & flight-log decoding)

**Primary Dependencies**: Eigen (`gp_vec3`/`gp_quat`), cereal (NN01 / `.dmp` / `.srctraj.zst` / EvalData wire), zstd, inih, GoogleTest, AWS SDK C++ (S3 + `AUTOC_DMP_CACHE`), CRRCSim LaRCSim FDM, VTK (`tools/renderer`), ArduinoBLE 2.1.0 + ArduinoEigen (`xiao`). *(No INAV firmware changes required — INAV 8.0 v3 MSP `e681e6297` stays frozen.)*

**Storage**: File-based — `crrcsim/models/hb1_streamer.xml`, `autoc*.ini`, S3 per-mode buckets (`autoc-m1`, `autoc-m2`, `autoc-eval`) with local write/read-through cache (`AUTOC_DMP_CACHE`), `.srctraj.zst` topology-independent libraries, Xiao 2 MB QSPI flash (Flight Log **v9**).

**Testing**: GoogleTest (`ctest --test-dir build --output-on-failure`), dual PlatformIO compile checks (`xiaoblesense_arduinocore_mbed` + `xiaoblesense_m2_sim`), `scripts/check_input_layout_literals.py`, Constitution VI raw-type grep audit, Mars Climate Orbiter desktop-vs-Xiao synthetic-camera parity test (`≤ 1e-5`), powered props-off bench gate, and real-air Article 1 flight validation.

**Target Platform**: Linux ARM64/x86_64 training host (`autoc` + `crrcsim` workers) and Seeed XIAO nRF52840 BLE Sense (`xiao`) paired with Article 1 `MATEKF722MINI` FC running INAV 8.0 v3 MSP.

**Project Type**: Multi-component robotics/neuroevolution training stack (`autoc` + `crrcsim` + `tools`) and embedded companion flight firmware (`xiao`).

**Performance Goals**:
- Xiao 20 Hz (`50 ms`) control loop with `0` tick overruns and `0` MSP dropouts (synthetic camera + M2 unrolled `70→32→16r→3` inference well under `10 ms`).
- Flight Log v9 M2 `TickRecord` (`198 B`) fits `7,200` ticks (two 3-min spans @ 20 Hz) inside `≤ 70%` (`68.0%`) of the 2 MB QSPI log region.
- Desktop sim throughput profiling is explicitly **advisory** (`FR-005`): adopt only zero-risk bit-exact speedups.

**Constraints**:
- Bitwise deterministic replay (`tier0-repro Δ = 0.000000`) under clean single-threaded `scripts/rebuild-perf.sh` (Constitution IV & IX).
- Zero compatibility shims on Layout v6 → v7 cutover (Constitution III); fail-loud on legacy version/signature mismatches (Constitution V).
- Identical engage-origin anchoring between M1 and M2 (`test_origin_offset = raw engage pos`, fixed NED orientation, no bespoke offsets/sign flips/rotations — `FR-019`).
- Xiao Flash/RAM budgets: `< 80%` Flash (projected `~53%` with 6 embedded `14 B/sample` virtual targets ≈ `50 KB` const Flash, `0 B` extra RAM).
- `PERFECT` camera mode only in `047` (no `REALISTIC` L1–L4 layers; no INAV firmware modifications; no long-run checkpoint/resume; no failsafe changes).

**Scale/Scope**: 294-scenario (`6 × 49`) training + 49-scenario (`7 × 7`) unseen evaluation suites; 800-gen M1 bake + Article 1 flight; 800-gen M2 bake + visual inspection; 6-of-294 virtual target embedding + first real-air M2 virtual-target flight on Article 1.

## Constitution Check

*GATE: Checked pre-research and re-verified post-Phase 1 design.*

| Principle | Pre-Design Status | Post-Design Status | Plan Compliance |
|---|---|---|---|
| **I. Testing-First** | PASS | PASS | TDD tests planned before implementation for: steady-cruise & `Cn_r2` deep-stall (`FR-001`–`FR-003`), Layout v7 fail-loud rejection (`FR-004`), unified desktop-vs-embedded pathgen parity & `RabbitSpeedNominal == kDefaultRabbitSpeedMps` (`FR-009`–`FR-010`), `nn2cpp --mode m2` 6-of-294 selection & fail-loud CLI (`FR-018`), Flight Log v9 M1/M2 round-trip (`FR-021`), and MCO desktop-vs-Xiao synthetic-camera parity (`FR-020`). |
| **II. Build Stability** | PASS | PASS | Both `bash scripts/rebuild.sh` (+ `ctest`) and `pio run -e xiaoblesense_arduinocore_mbed -d xiao` remain green at every commit, plus new compile gate `pio run -e xiaoblesense_m2_sim -d xiao`. |
| **III. No Compatibility Shims** | PASS | PASS | Layout v6 → v7 cutover (`kCruiseSpeed_mps` + `kNNHistoryLayoutVersion`) updates all callers atomically; retired `fitness_computer.cc` / `EnvelopeState` / `SCORE_GRAD_*` deleted from Xiao builds; desktop & embedded pathgen unified into `pathgen_core.h` with zero stale duplicate geometry. |
| **IV. Unified Build** | PASS | PASS | Top-level `CMakeLists.txt` remains single source of truth; any `CMakeLists.txt` change (new tests, `nn2cpp` library link if needed) triggers clean `scripts/rebuild-perf.sh`. |
| **V. Versioned Persistence Artifacts** | PASS | PASS | Layout version bumped `6 → 7` (changes FNV-1a signature across NN01, `nn2cpp`, and logs); Flight Log bumped `v8 → v9` (`kMinSupportedVersion = 6`, fail-loud on unknown version/CRC/layout/truncation); `.srctraj.zst` stays `formatVersion = 1` (topology-independent). |
| **VI. Type-Domain Discipline** | PASS | PASS | All new eval/pathgen/projection/packing math uses `gp_scalar`/`gp_vec3`/`gp_quat`/`gp_fitness`; wire/byte-format fields annotated `// raw-ok: <reason>`; closing grep audit enforced per milestone. |
| **VII. No Silent Fallback Defaults** | PASS | PASS | `nn2cpp --mode m2` bakes `CameraConfig`/`BeaconConfig`/`AirframeGeometry`/`TickRuleConfig` directly from `autoc-tracker.ini` and fails loudly on missing source/mode/slot; `RabbitSpeedNominal` pinned to `kDefaultRabbitSpeedMps` by test. |
| **VIII. Artifact Lifecycle & Retention** | PASS | PASS | All new S3 runs upload `retain=expire`; only validated `047` M1 elite, `294`/`49` `.srctraj.zst` libraries, and `047` M2 elite are pinned `retain=keep` with S3 URIs recorded in `specs/047-sim-plant-m2-flight/outcome.md`. |
| **IX. Detached Training Launch** | PASS | PASS | All M1 and M2 bakes launch exclusively via `scripts/train.sh <ini> <unique-log>` after clean `scripts/rebuild-perf.sh` + `ctest` pre-run build gate. |
| **X. Single Ordered Backlog** | PASS | PASS | Deferred items (`047` real-flight virtual targets, long-run checkpointing, `REALISTIC` L1–L4, failsafe review) recorded exclusively in `specs/BACKLOG.md`. |
| **Mars Climate Orbiter Rule (`AGENTS.md`)** | PASS | PASS | Automated sign + magnitude tests prove both `Cn_r2` yaw-damping polarity, desktop-vs-Xiao synthetic-camera projection (`≤ 1e-5` across all attitudes/occlusions/FOV), shared engage-origin anchoring, and mandatory powered props-off bench gate before Article 1 M1 and M2 flights. |

No constitutional violations exist; Complexity Tracking requires no exceptions.

## Project Structure

### Documentation (this feature)

```text
specs/047-sim-plant-m2-flight/
├── spec.md                              # Feature specification (clarified 2026-12-16)
├── plan.md                              # This implementation plan
├── research.md                          # Phase 0 research & empirical flight analysis (R1-R10)
├── data-model.md                        # Phase 1 entities, Layout v7, packed target & v9 model
├── quickstart.md                        # Phase 1 stage-by-stage validation checklist
├── checklists/
│   └── requirements.md                  # Spec quality checklist (16/16 pass)
├── contracts/
│   ├── flight-log-v9.md                 # Flight Log v9 wire format & multi-version decoder contract
│   └── nn2cpp-m2-export.md              # Unified nn2cpp --mode m1|m2 & dual Xiao build contract
└── tasks.md                             # Phase 2 task breakdown (/speckit-tasks — next step)
```

### Source Code (repository root)

```text
crrcsim/
├── models/
│   └── hb1_streamer.xml                 # US1: multi-flight drag/thrust calibration + Cn_r2
└── src/mod_fdm/fdm_larcsim/
    ├── fdm_larcsim.h                    # US1: optional Cn_r2 member
    └── fdm_larcsim.cpp                  # US1: singularity-free dimensional quadratic yaw damping

include/autoc/
├── eval/
│   ├── pathgen_core.h                   # US2: NEW single unified AeroStandard pathgen + kDefaultRabbitSpeedMps
│   ├── pathgen.h                        # US2: desktop adapter delegating to pathgen_core.h
│   ├── source_trajectory.h              # US5: guard cereal-bearing SourceScenarioTrajectory under #ifndef ARDUINO
│   └── embedded_virtual_target.h        # US5: NEW shared PackedTargetSample / EmbeddedVirtualTarget unpack helper
└── nn/
    ├── nn_inputs.h                      # US1: kCruiseSpeed_mps update + Layout v6 -> v7 bump
    └── evaluator.h                      # US5: expose TrackerHistoryWindow & gather_tracker_inputs for AUTOC_MODE_TRACKER

src/
├── nn/
│   └── evaluator.cc                     # US5: enable gather_tracker_inputs under AUTOC_MODE_TRACKER
└── analytics/
    └── flightlog_decode.py              # US5: Flight Log v9 decoder (target_quat, scenario ID, hull-contact)

tools/
├── nn2cpp.cc                            # US5: unified --mode m1|m2, 6-of-294 selection, camera/target codegen
└── renderer.cc                          # US5: Flight Log v9 M2 self-contained playback (chase + target ribbons)

xiao/
├── platformio.ini                       # US5: xiaoblesense_arduinocore_mbed (M1) + xiaoblesense_m2_sim (M2); drop fitness_computer.cc
├── include/
│   ├── embedded_pathgen_selector.h      # US2: thin static-buffer wrapper over pathgen_core.h
│   ├── flight_log_format.h              # US5: Flight Log v9 (mode-aware 49/70 inputs, EngageHeader 50B, TickRecord target_quat + bit 25)
│   └── nn_program.h                     # US5: declare M2 virtual-target & synthetic-camera contract symbols
├── src/
│   ├── msplink.cpp                      # US2+US5: shared kDefaultRabbitSpeedMps, shared engage-origin helper, M2 20Hz loop, delete dead FitnessComputer
│   ├── flight_log.cpp                   # US5: write v9 EngageHeader provenance + TickRecord target_quat
│   └── generated/
│       ├── nn_program_generated.cpp     # US3: regenerated M1 v7 weights
│       └── nn_program_m2.cpp            # US5: generated M2 v7 weights + 6 virtual targets + camera config
└── web/
    └── flight_logger.html               # US5: Flight Log v9 browser decoder sync

tests/
├── plant_cruise_and_stall_tests.cc      # US1: NEW throttle-speed & Cn_r2 deep-stall yaw damping tests
├── pathgen_unified_parity_tests.cc      # US2: NEW desktop-vs-embedded 6-course geometry parity tests
├── nn2cpp_m2_export_tests.cc            # US5: NEW 6-of-294 selection, packing, and fail-loud CLI tests
├── xiao_m2_synthetic_cam_tests.cc       # US5: NEW MCO desktop-vs-Xiao synthetic-camera parity tests (<= 1e-5)
├── flightlog_roundtrip_tests.cc         # US5: updated for v9 M1 (49-in) + M2 (70-in) + v6/v7/v8 legacy
├── nn_layout_tests.cc                   # US1: updated for Layout v7
├── nn_input_scaling_tests.cc            # US1: updated for new kCruiseSpeed_mps
└── ini_pair_consistency_tests.cc        # US2: assert RabbitSpeedNominal == kDefaultRabbitSpeedMps + M1/M2 parity

autoc.ini / autoc-tracker.ini / autoc-eval*.ini / autoc-basic-m2.ini  # US1-US4: CraftDragSigma, RabbitSpeed*, anti-stall M1, fresh srctraj
docs/COORDINATE_CONVENTIONS.md           # US1: sync tables to Layout v7, estimated airspeed, 1.26 mm optic, flight log v9
scripts/check_input_layout_literals.py   # US1: add specs/047-sim-plant-m2-flight to SCAN_DIRS
```

**Structure Decision**: Preserve the repository's existing unified CMake (`autoc` + `crrcsim` + `tools` + `tests`) and PlatformIO (`xiao`) layout without adding new top-level projects or build systems (Constitution IV). Shared headers in `include/autoc/eval/` and `include/autoc/nn/` bridge desktop and Xiao so path generation, synthetic camera projection, tracker input gathering, and virtual-target unpacking have exactly one implementation.

## Phased Execution Overview (Causal Chain)

1. **Phase A — Sim Plant, Stall Damping, Layout v7 & Unified Pathgen (`US1` + `US2`):**
   - Implement `Cn_r2` quadratic yaw damping in `fdm_larcsim` + calibrate `hb1_streamer.xml` against Flights 1/2/4 (`SC-001`, preserving Flight 2+3 Bode within `±15%`), widen `CraftDragSigma`, and add `plant_cruise_and_stall_tests.cc`.
   - Bump `kCruiseSpeed_mps` & `kNNHistoryLayoutVersion` `6 → 7` atomically across headers/tests/configs.
   - Extract `include/autoc/eval/pathgen_core.h`, update `pathgen.h` + `embedded_pathgen_selector.h`, sync `RabbitSpeedNominal` (`~13.5–14.0 m/s`) with `kDefaultRabbitSpeedMps` in `msplink.cpp`, and pass `pathgen_unified_parity_tests.cc` (`SC-002`).
   - Run time-boxed advisory profiling (`FR-005`) and sync `docs/COORDINATE_CONVENTIONS.md` (`FR-006`).
2. **Phase B — Flight Log v9 & Dual Xiao Foundation (Parallel prep during/before M1 flight):**
   - Land Flight Log v9 (`flight_log_format.h`, `flight_log.cpp`, `flightlog_decode.py`, `flight_logger.html`, `renderer.cc`, `flightlog_roundtrip_tests.cc`) and remove retired `fitness_computer.cc` / `SCORE_GRAD_*` from Xiao before flashing the `047` M1 flight build so both `047` M1 and M2 flights share v9 cleanly.
3. **Phase C — Improved M1 Bake, Eval, Article 1 Flight & Source Export (`US3`):**
   - Enable `NNMultiScaleMutation = true` + `AddBestToNewPopulation = 5` in `autoc.ini`, clean `scripts/rebuild-perf.sh` + `ctest`, launch 800-gen M1 bake via `scripts/train.sh`.
   - Run 11-tier eval + `+30%` pitch-gain PIO stress gate, export `nn_program_generated.cpp`, bench-verify and fly Article 1 (`SC-003`), pin M1 checkpoint + `294`/`49` `.srctraj.zst` libraries `retain=keep`. *(Optional decision point here if Article 2 hardware is ready.)*
4. **Phase D — Big `PERFECT`-Vision M2 Bake & Validation (`US4`):**
   - Point `autoc-tracker*.ini` at US3's pinned `.srctraj.zst`, run fast smoke + detached 800-gen `PERFECT`-camera M2 bake via `scripts/train.sh`.
   - Pass hard flight-clearance gates (`≥ 98%` completion, `0` hull strikes, `≥ 90%` unseen retention, PIO stress check) + advisory spectral smoothness & `renderer` 3D/HUD review (`SC-004`), and pin `retain=keep` in `autoc-m2`.
5. **Phase E — Unified `nn2cpp --mode m2`, `xiaoblesense_m2_sim` Bench Gate & Real-Air M2 Flight (`US5`):**
   - Implement `nn2cpp --mode m2` (6-of-294 selection + `PackedTargetSample` + camera/airframe bake) and `xiaoblesense_m2_sim` in `platformio.ini` / `msplink.cpp` (shared engage-origin anchoring, portable `projectPerceptionTick` + `gather_tracker_inputs`, non-terminating `1.0 m` hull-contact bit 25).
   - Pass `nn2cpp_m2_export_tests`, `xiao_m2_synthetic_cam_tests` (`≤ 1e-5` MCO parity), dual `pio run` compile gates, and Article 1 powered props-off bench gate (`SC-005`).
   - Execute first real-air virtual-target M2 flight on Article 1, verify self-contained v9 decode + `renderer -x` 3D replay (`SC-006`), and write `specs/047-sim-plant-m2-flight/outcome.md`.

## Complexity Tracking

*No Constitution Check violations — table intentionally empty.*
