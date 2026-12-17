# Contract — Unified `nn2cpp` (`--mode m1|m2`) Export & Dual Xiao Firmware

**Feature**: `047-sim-plant-m2-flight` · **Date**: `2026-12-16` · **Governs**: `tools/nn2cpp.cc`, `xiao/platformio.ini`, `xiao/src/msplink.cpp`, `xiao/include/nn_program.h`, `xiao/src/generated/`, `tests/xiao_m2_synthetic_cam_tests.cc`

---

## 1. Unified `nn2cpp` CLI Contract (`FR-018`)

One command generates onboard firmware artifacts for either mode:

```bash
# M1 (default — backward-compatible with all existing scripts/docs)
build/nn2cpp --mode m1 \
  -w nn_weights.dat \
  -i autoc.ini \
  -o xiao/src/generated/nn_program_generated.cpp

# M2 virtual-target mode (exports unrolled M2 NN + 6 embedded virtual targets + camera/airframe config)
build/nn2cpp --mode m2 \
  -w nn_weights_m2.dat \
  -i autoc-tracker.ini \
  --source <path-or-s3-key-to-m1-train.srctraj.zst> \
  [--scenarios s0,s1,s2,s3,s4,s5] \
  -o xiao/src/generated/nn_program_m2.cpp
```

### Fail-Loud CLI & Provenance Rules
1. `--mode` MUST be `m1` (default if omitted) or `m2`; any other value aborts with exit code 1.
2. In `--mode m1`: genome MUST match `NN_INPUT_COUNT` (`49`), `NN_OUTPUT_COUNT` (`3`), and `kNNInputLayoutSignature` (Layout v7). `--source` / `--scenarios` are rejected with a clear error.
3. In `--mode m2`:
   - Genome MUST match `TRACKER_NN_INPUT_COUNT` (`70`), `TRACKER_NN_OUTPUT_COUNT` (`3`), and `kTrackerInputLayoutSignature` (Layout v7).
   - `--source` is REQUIRED (or falls back only to `TrackerSourceRun` in `-i autoc-tracker.ini` if explicitly resolved; missing/unreadable source aborts loudly — Constitution VIII).
   - `-i autoc-tracker.ini` MUST specify `Mode = tracker` and `TrackerSignalMode = PERFECT` (aborts loudly otherwise).
   - `nn2cpp` MUST print a provenance summary listing: `weight_id`, `firmware_id`, `source_library_id`, `sourceRunKey`, and a 6-row table (`slot 0..5 → source_scenario_index, wind_variant, wind_speed_mps, sample_count`) so build logs record the exact embedded scenarios.

---

## 2. Deterministic 6-of-294 Selection Contract (`FR-018`, Clarification Q3)

1. Partition all trajectories in `SourceTrajectoryLibrary::trajectories` by `variation.pathVariantIndex ∈ {0..5}`.
2. For each slot `p ∈ {0..5}`:
   - Compute `slot_max_ticks = max(t.samples.size())` among candidates in slot `p`.
   - Retain only clean, full-length candidates: `t.samples.size() >= max(MIN_SCENARIO_TICKS, (int)(0.90 * slot_max_ticks))`.
   - If `--scenarios` is omitted: pick the candidate minimizing realized horizontal wind speed (`wind_speed_mps`, tie-break by smallest `sourceScenarioIndex`). **Do NOT filter on initial entry offset, and do NOT translate or rotate recorded trajectory coordinates.**
   - If `--scenarios s0,s1,s2,s3,s4,s5` is provided: select the exact trajectory with `sourceScenarioIndex == s_p` for each slot `p` (abort loudly if any index is missing or has `< MIN_SCENARIO_TICKS` samples).
3. If any slot `0..5` has no valid candidate, abort with exit code 1.
4. Pack each tick into `PackedTargetSample` (`int16_t pos_ned[3]` @ `128.0f` = `7.8 mm` resolution / `±256 m` range; `int16_t quat_wxyz[4]` @ `32767.0f`). Abort if any sample coordinate exceeds `±250 m` (impossible inside the `70 m` arena unless corrupted).

---

## 3. Dual PlatformIO Build Targets (`xiao/platformio.ini`, `FR-017`)

| Environment | Compile Define | Generated Unit | Linked Eval Sources | Purpose |
|---|---|---|---|---|
| `xiaoblesense_arduinocore_mbed` *(Constitution II canonical M1)* | `-DAUTOC_MODE_PATHGEN` | `nn_program_generated.cpp` | `evaluator.cc`, `sensor_math.cc`, `arena.cc` | Canonical M1 pathgen flight image (`49→32→16r→3`) |
| `xiaoblesense_m2_sim` | `-DAUTOC_MODE_TRACKER` | `nn_program_m2.cpp` | `evaluator.cc`, `sensor_math.cc`, `arena.cc`, `camera_projection.cc`, `airframe_occlusion.cc`, `signal_model.cc`, `acquisition_state.cc`, `tracker_tick_rule.cc` | Onboard virtual-target M2 flight image (`70→32→16r→3`, `PERFECT` synthetic camera) |

- Retired `src/eval/fitness_computer.cc`, `EnvelopeState`, and `SCORE_GRAD_*` are removed from BOTH Xiao build environments (Constitution III); header-only `ConeConstants` stays only for M1 `FileHeader` provenance.
- Both environments MUST compile with zero errors and stay within nRF52840 RAM/Flash budgets (`< 80%` RAM, `< 80%` Flash).

---

## 4. Shared Engage-Origin & Synthetic-Camera Parity Contract (`FR-019`, `FR-020`, `FR-024`)

1. **Shared engage-origin anchoring (`msplink.cpp`):** Both M1 and M2 invoke the exact same engage-anchoring helper:
   - `test_origin_offset = neuVectorToNedMeters(state.autoc_state.pos);`
   - `engage_arena = resolveEngageArena(generatedNNProgramArenaTemplate(), test_origin_offset);`
   - Craft virtual NED position = `neuVectorToNedMeters(state.autoc_state.pos) - test_origin_offset` (fixed NED orientation — zero extra offsets, sign inversions, or yaw rotations).
2. **M2 tick loop (`msplink.cpp` under `AUTOC_MODE_TRACKER`):**
   - Advances `virtual_tick_idx` 1-to-1 at 20 Hz; ends span cleanly (`kReasonPathComplete` + `StopFrameSender`) when `virtual_tick_idx >= target.sample_count`.
   - Checks `(target_pos - craft_pos).norm() < generatedNNProgramCrashHullRadiusM()` (baked from `autoc-tracker.ini` `CrashHullRadius`, Constitution VII) → sets `kStatusVirtualHullContact` bit 25 without disengaging (`FR-024`).
   - Calls shared `projectPerceptionTick()` + shared `gather_tracker_inputs()` + unrolled M2 forward pass (`generatedNNProgramM2()`).
3. **Mars Climate Orbiter desktop-vs-Xiao parity test (`tests/xiao_m2_synthetic_cam_tests.cc`):**
   - Feeds identical `(chase_state, target_pose)` pairs (covering level, ±45° roll, ±30° pitch, 90°/180° yaw, crossing, inverted target, wing/nose occlusion, circular `73.5°` vignette edge, >100 m out-of-range, and blind→visible transition) through desktop `projectPerceptionTick` + `gather_tracker_inputs` and the Xiao unpack + synthetic-camera gather path.
   - Asserts `≤ 1e-5` agreement on `beacon_l_{x,y,cep}`, `beacon_r_{x,y,cep}`, `beacon_pair_span`, `span_rate`, `target_tilt_{sin,cos}`, `time_since_seen`, and all 24 `CraftCommonInputs` slots (and bounded quantization error `≤ 0.005 rad` when round-tripping through `PackedTargetSample` at `≥ 3 m` range).
