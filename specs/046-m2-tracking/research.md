# Phase 0 Research — 046 M2 Tracking

**Feature Branch**: `046-m2-tracking` · **Date**: `2026-12-07` · **Spec**: [spec.md](spec.md)

Every technical unknown and design fork from the `046` specification is resolved below from primary codebase and `042-camera-receiver` field-measurement evidence.

---

## R1 — Historical Audit of Auxiliary Span-Predictor Outputs (`out[3..6]`, `FR-007`)

- **Decision:** **Retire the auxiliary span-predictor head cleanly (`7 → 3` control-only outputs, `TRACKER_NN_OUTPUT_COUNT = 3`)** in Layout v5 before the Phase 3 `PERFECT`-camera bake, deleting the dead `prediction_score` lexicase axis and `F-13a` (`computeSpanPredictionError`) cleanly with zero compatibility shims (Constitution III).
- **Rationale (primary historical evidence):**
  - *Why it was originally added (`038` US3):* Added strictly as a training-time auxiliary side-channel ("world-model supervision", never driving servos) outputting predicted `beacon_pair_span` at `+50/+100/+150 ms` (`out[3..5]`) plus closure rate (`out[6]`), hoping to force the `16r` recurrent hidden state to represent target range and closure dynamics.
  - *What empirical measurement proved (`specs/BACKLOG.md:2289-2351`, `040` t1 gen 709, `132,690` ticks via `specs/040-camera-redo/predictor_signal.py`):*
    - Correlation with actual span change `r(Δspan)` was **`−0.024` (`+50 ms`), `+0.005` (`+100 ms`), `−0.008` (`+150 ms`), `−0.018` (`closure_rate`)** ⇒ **`r²(Δ) = 0.00%–0.06%`** (pure zero signal).
    - Best error occurred at **Generation 1 (random initialization)**; 709 generations produced random wander.
    - Even after **ideal offline linear recalibration**, the head remained **`4.6–8.5×` worse than persistence** ("assume no change").
    - *Active harm:* Because `EnablePredictorHead = 1` puts `prediction_score` into the lexicase pool as **1 of 3 axes × 294 scenarios** (`src/eval/selection.cc:95`), it stole **⅓ of all lexicase selection pressure** on pure noise (`r² ≈ 0`) and carried `119` dead output weights (plus the unscaled `F-13a` `tanh` clipping bug in `src/eval/fitness_decomposition.cc:93-98`).
  - *Note on `041` 1-tick alignment bug:* Verified already fixed in `041` T022 (`EvalTick` unified series in `fitness_decomposition.cc:48-60`).
- **Alternatives considered:**
  1. *Fix `F-13a` scaling and re-run E1/E2 before retiring:* Rejected as unnecessary overhead — `040` already proved even ideal recalibration loses `4.6–8.5×` to persistence, and retiring now gives a clean `3`-output controller matching M1 and Xiao's actuator interface directly.
  2. *Value-head replacement (`BACKLOG.md` § E4):* Remains a speculative future research item in `BACKLOG.md`, out of scope for `046`.

---

## R2 — Exact `042` `1.26 mm` Flight Optics, `CameraDegPerPixel` Consolidation & Renderer Frustum Safety (`FR-010`, `FR-011`, `FR-014`)

- **Decision:**
  1. **Consolidate `CameraDegPerPixel` to a single source of truth** in `include/autoc/eval/camera_config.h` (consumed by `config.h`, `WorkerInit`, `camera_projection.cc`, `signal_model.cc`, and `tools/renderer.cc`), removing duplicate hardcoded constants (`0.304`, `kCamOffsetY`, `kCamOffsetZ`, `kBeaconSepM`).
  2. **Primary `046` optic (`042` Field Session 1 on Raspberry Pi):** `1.26 mm` + `850 nm` bandpass on `OV9281` `640×400` M2-binned **`320 × 200`** at measured **`CameraDegPerPixel = 0.548`** (`specs/042-camera-receiver/results/stage1-indoor-range-ladder.md:114`, `stage1-pendulum.md:248`, `firmware/beacon-receiver/tools/pendulum_analyze.py:36`).
  3. **Fisheye usable-field clip (`CameraMaxHalfAngleDeg`):** At `320 × 0.548° = 175.36°` H × `109.6°` V, nominal corners reach `103.4°` off-axis (beyond the `x > 0` `90°` hemisphere), while `042` field clips measured **`~147° × 90°`** usable field (`event-camera-emulation.md:192`, `stage1-pend5-three-regimes.md:33`, `beacon-640x200.ini:11-12`). Add an explicit configurable circular off-axis vignette bound **`CameraMaxHalfAngleDeg`** (default **`73.5°`** ⇒ `147°` usable field for `1.26 mm`; set `90.0°` for unclipped `1.8 mm` `97.3° × 60.8°`) so pixel quantization stays exact (`0.548°/M2-px`) while field exits match `042`'s measured `~147°` envelope!
  4. **Renderer 3D frustum safety (`tools/renderer.cc:1896-1899`):** `renderer.cc` currently computes 3D pyramid half-extents as `tan(fov_h / 2) * length`, which explodes (`tan(87.7°) = 24.7×`) at ultra-wide FOVs. Clamp or draw the 3D frustum cone against `min(half_fov, CameraMaxHalfAngleDeg)` (and cap the 3D pyramid tan angle at `75°` while drawing the exact equidistant 2D HUD panel + circular FOV boundary + wing/nose/prop obstruction contour).
  5. **Airframe obstruction verified:** `AirframeObstructionEnabled = 1` is already active in `autoc-tracker.ini:546` / `autoc-eval-tracker.ini:496`, and `camera_projection.cc:210-211` already wires `obstruction.attenuation` into `computeSignal(...)` (correcting the stale `045` R12 note).
- **Alternatives considered:**
  - *Keep `1.8 mm` (`0.304°/px`, `97.3° × 60.8°`) as primary:* Rejected per operator clarification — train on the actual lens currently mounted on the Raspberry Pi from `042` Field Session 1, while keeping `CameraDegPerPixel` and `CameraMaxHalfAngleDeg` configurable so `1.8 mm` or any future optic is a 2-line `.ini` swap.
  - *Scale `CameraDegPerPixel` down to `0.459°/px` to force `320 × 0.459 = 147°`:* Rejected — `0.548°/M2-px` is the measured pixel quantization near center; `CameraMaxHalfAngleDeg = 73.5°` preserves both the true `0.548°/px` quantization AND the `147°` field boundary.

---

## R3 — `TrackerSignalMode` & Composable Realistic Signal Layers (`FR-012`, `FR-013`)

- **Decision:**
  - Add **`TrackerSignalMode = PERFECT | REALISTIC`** (no silent default — `ConfigManager` / startup validation fail-louds if missing or unrecognized, Constitution VII; logged at startup and recorded in as-run `.ini`; transmitted in `WorkerInit`, **zero `.dmp` cereal schema break**!).
  - **`PERFECT` mode (`tracker_tick_rule.cc:81-118`):** Every geometrically visible, unobstructed beacon within `CameraDetectionRangeM` (`100 m` default) forces `LockState::TRACKING`, `q = 9`, `CEP = 0.02`, zero CDMA penalty, zero emission-darkness cutoff; FOV bounds (`halfFovHRad/VRad` + `maxHalfAngleRad`), behind-camera culling (`x > 0`), 3-primitive chase-airframe obstruction, and `shared_element` geometry remain ON.
  - **`REALISTIC` mode (4 independent, deterministic, config-driven layers on top of the `100 m` geometric baseline):**
    1. **Layer 1 (`SignalLayerSnrQuality`):** `1/r²` link budget + emission aspect + prop attenuation + CDMA penalty + honest `q_fix` gate (`0.75` default on normalized `q ∈ [0,1]`, mapping to `CEP ∈ [0.02, 1.0]`). Includes `SignalHoldMode = SENTINEL | EXPANDING_CONE` (default `SENTINEL` per Q4; `EXPANDING_CONE` carries last bearing with monotonically growing `CEP` up to `hold_max_ms` for future all-attitude coasting tests).
    2. **Layer 2 (`SignalLayerAcquisition`):** `AcquisitionState` FSM with configurable `AcquisitionCodeWordMs` (`258 ms` `042` default), `AcquisitionColdMs` (`500 ms` dark/sky default, tunable to `1500–3000 ms`), `AcquisitionHoldMaxMs` (`150 ms` per `beacon-event.ini:112`), and **`AcquisitionCoastWindowMs`** (default `7000 ms` representing `5–10 s` phase-kept coast across LOS, sweepable down to `700 ms` to quantify the value of `042` clock-sync improvements!).
    3. **Layer 3 (`SignalLayerRateSmear`):** Image-plane angular-rate lock degradation computed deterministically from per-tick bearing change `‖Δθ‖ / dt` (rad/s → °/s, using the previous tick's geometric bearing in `PerceptionCarryState`, reset per scenario): smooth quality attenuation above `SignalRateKneeDps` (`35 °/s` default per `042` trail-search `stage1-pend5-three-regimes.md:17-36`) and decode cutoff above `SignalRateMaxDps` (`60 °/s` default), quantifying the payoff of higher fps / event-path tracking for `042`.
    4. **Layer 4 (`SignalLayerBackdropClutter`):** Sky-vs-terrain (look-down elevation) backdrop penalty computed deterministically from the world-frame ray elevation `sin(el) = -ray_world.z / ‖ray_world‖` (`NED` `+z` down ⇒ `ray_world.z > 0` looks below horizon into sunlit foliage!): `0 dB` penalty above horizon (`0–1.2 ADU` black sky per `stage1-outdoor-sky.md:15`), smooth ramp into `SignalTerrainPenaltyDb` (configurable, e.g. `6–12 dB` matching `042` Field Session 1's `~36 m` ground-backdrop ceiling vs `100 m` sky).
- **Rationale:** Every layer is pure deterministic math over quantities already in `projectPerceptionTick` / `PerceptionCarryState` (zero PRNG draws ⇒ bitwise replay preserved, Constitution I & VI), travels exclusively in `WorkerInit` (zero `.dmp` break), and lets us run a clean zero-bake sensitivity matrix (`PERFECT` vs each single layer vs combined) to generate the `042` hardware-pushback table (`SC-005`).
- **Alternatives considered:**
  - *Stochastic dropout sampling per tick:* Rejected — violates bitwise determinism and makes per-layer attribution noisy.
  - *Hardcoding `042` Field Session 1 `36 m` cutoff directly:* Rejected per operator direction — `042` hardware (emitter current, fps, clock sync) is still evolving; keeping `100 m` geometric range with toggleable layers cleanly separates geometry from evolving optics.

---

## R4 — Layout v5 (`CraftCommonInputs`), Input-Domain Scaling & Dual Xiao M1/M2 Images (`FR-008`, `FR-009`, `FR-017`)

- **Decision:**
  1. **Layout v5 (`kNNHistoryLayoutVersion = 5`):**
     - Remove `specific_energy` (`−1`) and `score_grad_x/y/z` (`−3`) from `CraftCommonInputs` (`28 → 24` slots).
     - Keep `craft_hist_8` (`gyro_p/q/r` and `accel_z` at `-100/-50 ms`) and `accel_x/y` (only `-5.3%` zero-shot in `T112e`, minimal weight savings; keep for now so Layout v5 changes only the `T112e`-proven dead/oracle slots!).
     - Resulting counts: **`NNInputs` (M1) = `49` inputs** (`25 + 24`, `3` outputs), **`TrackerInputs` (M2) = `70` inputs** (`46 + 24`, **`3` outputs** after R1 retires the 4 predictor outputs).
     - Clean-cut all consumers atomically (`nn_inputs.h`, `topology.h`, `evaluator.cc`, `inputdev_autoc.cpp`, `crrcsim_tracker_helper.cpp`, `tracker_stepper.cc`, `nn2cpp.cc`, `dmp_dump.cc`, `flightlog_decode.py`, `xiao/web/flight_logger.html`, `tests/nn_layout_tests.cc`, `tests/flightlog_roundtrip_tests.cc`, `xiao/src/msplink.cpp`), removing `FitnessComputer` / `ConeConstants` / `EnvelopeState` from Xiao (Constitution III).
     - `045-t3 g800` (Layout v4) remains intact on tag `045-final` for Article 1 Flight 2 and Article 2 initial M1 flights!
  2. **Data-gated M2 input scaling (`FR-008`):** Run a new `specs/046-m2-tracking/input_domain.py` on the first `PERFECT`-camera smoke tick dump (`--csv-only`) covering all 70 M2 slots. Apply isotropic bearing scaling (`÷ half_max_angle_rad`) and/or normalized `log(span)` (`Proposal C` from `046` README §3.3) **only** if `input_domain.py` confirms quiet dead bands (`std < 0.05`) on `beacon_pair_span` or bearings, before launching the 800-gen Phase 3 bake.
  3. **Cleanly separated Xiao M1 vs M2 firmware images (`FR-017`):**
     - In `xiao/platformio.ini`, define two explicit build environments sharing common base config while keeping Constitution II's canonical M1 target green:
       - `[env:xiaoblesense_arduinocore_mbed]` (`-DAUTOC_MODE=PATHGEN`, compiles `nn_program_generated.cpp` for M1 virtual-rabbit flights; preserves Constitution II's exact build command)
       - `[env:xiaoblesense_m2_sim]` (`-DAUTOC_MODE=TRACKER`, compiles `nn_program_m2.cpp`, includes portable `camera_projection.cc` + `derived_features.h` + `tracker_tick_rule.cc` running a virtual target path + `PERFECT` synthetic camera at 20 Hz, zero `FitnessComputer`!).
     - Both compile cleanly via `pio run -e xiaoblesense_arduinocore_mbed` and `pio run -e xiaoblesense_m2_sim`, with Mars Climate Orbiter host unit tests verifying Xiao's synthetic-camera projection matches desktop `projectPerceptionTick` bit-for-bit on test trajectories, followed by a powered props-off bench test on Xiao in `046` (actual M2 test flight deferred to `047`).
- **Alternatives considered:**
  - *Runtime M1/M2 mode switch in one Xiao image:* Rejected — wastes flash/RAM on dual NN weights and risks operator mode confusion; compile-time `-DAUTOC_MODE` separation was already designed into `include/autoc/nn/mode.h` and matches the operator's preference for two clean Xiao images.

---

## R5 — Supporting Fixes & Hardware Track (`FR-001`–`FR-006`)

- **Article 1 Flight 2 & `hb1_streamer.xml` (`FR-001`, `FR-002`):**
  - Flight 2 on Article 1 uses the already-flashed `045-t3 g800` (`f9e3217988972c2e`) with mechanical up-elevon reflex trim (clearing `−78 µs` manual glide trim) + INAV `fw_ff_pitch: 70 → 50` (optional `tpa_rate = 20–25` at `tpa_breakpoint = 1500`).
  - Once confirmed in flight, apply the exact 2-line update in `crrcsim/models/hb1_streamer.xml` (line 49: `Cm_a="-0.85"`, `Cm_de="-0.52"`; line 197: `kFF="1.613"`) and sync `xiao/inav-hb1.cfg`, verified by a unit/eval check confirming `0/294` crashes on `045-t3` and matching closed-loop pitch FRF (`H(0.5) ≈ 0.48`, `H(2.8–3.1) ≈ 1.3–1.4`).
- **`nav_heading_check.py` 59 Hz fix (`FR-003`):**
  - At `specs/045-m2-tracking/nav_heading_check.py:34`, `if m.sum() < 50:` assumes `240 Hz` blackbox (`0.5 s × 240 = 120` samples) and drops every block at `59 Hz` (`0.5 s × 59 = 29` samples). Replace with sample-rate-derived minimum (`min_n = max(10, int(0.35 * fs))`, ~`20` at `59 Hz`, `84` at `240 Hz`) verified against `flight-20261206` (`n = 27` blocks, `+0.66°` bias) and `flight-20261108`.
- **`tracker_dmp_inspect.cc` bucket + `.zst` fix (`FR-006`):**
  - Currently `loadEvalResultsDmp(pathOrKey)` uses `TrackerSourceBucket` or fails on raw `.dmp.zst` local files; update it to use `cfg.s3Bucket` (honoring `autoc-m2` when invoked with `-i autoc-tracker.ini`) and reuse the shared zstd magic-sniffing decompression helper from `s3_run_selector.cc` / `dmp_dump.cc` so both S3 keys and local `.dmp.zst` files load seamlessly with Constitution V fail-loud version checks.
- **Tracker source repoint & smoke config (`FR-005`):**
  - Export pinned `045-t3 g800` (`s3://autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/gen9200.dmp.zst`, already cached locally in `/tmp/autoc-dmp-cache/autoc-m1/` and pinned `retain=keep` in S3) and its 7×7 novel eval run into topology-independent `SourceTrajectoryLibrary` `.srctraj.zst` files before Layout v5 cutover (see R6 below).
  - Create `autoc-basic-m2.ini` (fast 50–100 gen / smaller pop smoke config mirroring `autoc-tracker.ini` parity + explicit `TrackerSignalMode = PERFECT`).

---

## R6 — Deep M1-vs-M2 Plumbing, Shared-Airspace, Alignment & 11-Panel PNG Audit (`FR-005a`, `FR-005b`, `FR-016a`)

A line-by-line audit of all M1 changes landed since `040` (`041`, `043`, `044`, `045`) against M2's runtime, scoring, `.ini`, and analytics paths surfaced six concrete M2 misses resolved here before implementation:

1. **Source dmp format lock-in (`include/autoc/eval/aircraft_state.h:851-895`, `FR-005a`):**
   - `AircraftState::serialize` fail-louds if `historyLayout != kNNHistoryLayoutVersion` or `inputCount != NN_INPUT_COUNT`. Bumping Layout v4 → v5 (`53 → 49` M1, `74 → 70` M2) directly would make `loadSourceDmp` reject `045-t3`'s `gen9200.dmp.zst` (`v4`, `53` inputs).
   - **Decision:** Add a small standalone, versioned, topology-independent `SourceTrajectoryLibrary` artifact (`.srctraj.zst`, carrying only `{scenarioList, trajectories[simTimeMsec, pos, quat, vel], runConfig}` — zero `NNInputs`/`NNOutputs`). Export `045-t3` (294 train + 49 novel eval) **before** the Layout v5 flip (`Phase B`), and teach `loadSourceDmp` to read `.srctraj.zst` natively alongside current-layout `.dmp.zst` (zero compatibility shims, Constitution III & V). Future M1 layout bumps will never orphan M2 source libraries again.
2. **Unified FC/IMU alignment vs. true airframe camera pose (`inputdev_autoc.cpp:864-865, 1071-1072, 1874-1877`, `FR-005b`):**
   - `cntrl_inavfwrate.cpp:85` and `inputdev_autoc.cpp:1875-1877` apply `Global::cachedImu` (`CraftImuMisalignSigma = 2.0°`, gyro/accel scale & bias) in **both** modes, whereas `aircraftState.setOrientation()` had a special case `trackerActiveTick ? q : applyBoardAlignToQuat(q)` — feeding M2 gyro/accel in the misaligned FC frame, attitude in the unaligned truth frame, and silently disabling `CraftCompassYawSigmaDeg = 4.0°`.
   - **Decision:** Remove the M1-vs-M2 special case so `aircraftState.setOrientation(applyBoardAlignToQuat(q))` is **identical** across both modes (matching real INAV MSP hardware where one FC supplies `q_obs`, `gyro_obs`, `accel_obs`), and pass `q_true` explicitly into `CrrcsimTrackerHelper::initScenario`/`tick` for wing-mounted camera projection and `lastCameraView_` (so `camera_variation` cleanly owns physical camera-to-wing glue tolerance). Verified by an MCO sign-and-magnitude test.
3. **Shared air-environment only + independent chase dither (`autoc.cc:236-241, 467-540`, `inputdev_autoc.cpp:620-635, 710-762`, `FR-005b`):**
   - Previously `TrackerChaseUseSourceScenarioSeed = 1` copied the **entire** M1 source `scenarioSeed` into chase, causing chase to draw the exact same `entry` pose (`045` added `EntryPositionRadiusSigma = 10 m`) and exact same airframe `craftDeltas` as the target (spawning deterministically `4.5 m` directly behind target with `0°` relative attitude error and identical airframe on all 294 scenarios!).
   - **Decision:** In real life, two aircraft share the **environment** (wind speed, direction, turbulence, gusts, thermals) but are **distinct craft** with independent entry offsets and tolerances. Keep `activeScenario.scenarioSeed` as the chase's own M2 seed (driving chase `entry`, `craft`, `camera`, `rabbit`/crash-hull, and `simNoise`), while both parent (`autoc.cc`) and worker (`inputdev_autoc.cpp`, reading `init_.sourceList[srcIdx].variation.scenarioSeed` already present in `WorkerInit` — zero `.dmp` break!) derive **`subseeds.wind`** from the source scenario's seed when `TrackerChaseUseSourceScenarioSeed = 1`. Anchor nominal chase spawn at `source[0].position - 1.5 * effectiveTrail_m * target_vel_unit` (`+4.5 m` behind target along its actual initial heading, falling back to `+X` North if speed `< 0.5 m/s`) plus chase's independent entry dither, clamped inside `computeEntrySafeBounds(init_.flightArena)`. Note `045-t3` `source[0]` spawns within `N=[-20.8, 23.5], E=[-24.7, 21.2], D=[-12.6, 12.6]` m flying South (`-12.16 m/s N`), so target-anchored spawn + arena clamp prevents 50 m blind double-variance starts while giving chase rich independent relative intercept geometry.
4. **Source-length crash-safe padding (`fitness_decomposition.cc:117-135`, `FR-005b`):**
   - `computeSingleScenarioScore` computed `steps_total` and `tick_horizon` from dummy `pathList[i]` (`aeroStandard` path) instead of the source trajectory length.
   - **Decision:** Carry per-scenario `sourceTickCount` (`min(source.samples.size(), maxSimTicks)`) into `computeSingleScenarioScore` (from `init_.sourceList[i]` on the worker `EvalResultsLite` path and `evalResults` on the parent path; bitwise parity asserted by CTest).
5. **Config parity (`autoc-tracker.ini`, `autoc-eval-tracker*.ini`, `FR-005`):**
   - Align `OobCrashPenaltyWeight = 10.0` (matches M1's gentle `29/30` per-OOB-crash slope at `scale=1.0`), keep `VariationRampStep = 0` (so chase sees the same full-strength wind as the M1 source from gen 1), add `ExpectedScenarioCount = 294`, `AeroStandardPath3 = randomA`, `RandomPathSeedA = 12345`, and retire `EnablePredictorHead` from all `.ini` files and `ini_pair_consistency_tests.cc`.
   - Verified `camera_projection.cc`, `derived_features.h` (`compute_pair_span`, `compute_tilt`), `airframe_occlusion.cc`, `EvalResultsLite`, `FcSensorFilterChain`, `craftClP`, `craft_hist_8`, `InavRcExpo = 65`, `ControlEffortTiebreak`, `NNWeightDecay = 0.003`, and `4:1` leaky streak signs and math line-by-line — zero sign or polarity defects found.
6. **11-panel M1 + M2 PNG & analytics parity (`tools/dmp_dump.cc`, `scripts/generate_pngs.sh`, `src/analytics/`, `FR-016a`):**
   - `dmp_dump.cc` tracker `--csv-only` currently omits `dist,along,mult` (causing `regime_control.py`, `g_load.py`, and `tracking_by_wind.py` to crash) and emits retired `spP1..spdR`. Emit `dist,along,mult` via the already-constructed `FitnessComputer`, drop `spP1..spdR`, keep unscaled `Es_m,Ps_mps,bClR_ms` (keeping `energy_progress.py` green), and wire `max_half_angle_deg` into `dmp-dump --obstruction-report`.
   - Update `input_investment.py` to parse both `kPathgenInputMeta` and `kTrackerInputMeta` (auto-selected by `n_in`) with Layout v5 `NEW_SLOTS`; fix `TimeLimit` non-crash check in `tracking_by_wind.py` and `tracking_by_path_progress.py`; retire `predictor_analysis.py` from `generate_pngs.sh`; update `3.048 m` `TrailDistance` refs in `intercept_analysis.py` & `score_by_path.py` to `3.0 m` (`FitGoalAlong`); forward `--variation-ramp` to `plot_gen_diag.py`; add `49`/`70` + `specs/046-m2-tracking` to `scripts/check_input_layout_literals.py`.
