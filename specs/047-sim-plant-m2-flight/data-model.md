# Data Model — 047 Refined Sim Plant, Speed-Aligned M1 & Virtual-Target M2 Real Flight

**Feature**: `047-sim-plant-m2-flight` · **Date**: `2026-12-16` · **Spec**: [spec.md](spec.md) · **Research**: [research.md](research.md)

---

## 1. Layout v7 (`include/autoc/nn/nn_inputs.h`)

Atomic greenfield cutover from Layout v6 → **v7** (`FR-004`, Constitution III & V). Slot counts and order remain unchanged (`49` M1 / `70` M2 inputs, `3` control outputs); `kCruiseSpeed_mps` updates from `13.0f` to the ballpark multi-flight cruise scale (`15.5f` or `16.0f`, locked by R1 calibration).

| Symbol | v6 Value | **v7 Value** | Impact |
|---|---:|---:|---|
| `kNNHistoryLayoutVersion` | `6` | **`7`** | Changes FNV-1a 64 `kNNInputLayoutSignature` and `kTrackerInputLayoutSignature` |
| `kCruiseSpeed_mps` | `13.0f` | **`15.5f` (or `16.0f` per R1)** | `AIRSPEED = relVel / kCruiseSpeed_mps` sits `≈ 1.0` at multi-flight cruise |
| `NN_INPUT_COUNT` (`PathgenInput::COUNT`) | `49` | **`49`** (unchanged) | `25` target + `24` `CraftCommonInputs` |
| `TRACKER_NN_INPUT_COUNT` (`TrackerInput::COUNT`) | `70` | **`70`** (unchanged) | `46` beacon/derived + `24` `CraftCommonInputs` |
| `NN_OUTPUT_COUNT` / `TRACKER_NN_OUTPUT_COUNT` | `3` / `3` | **`3` / `3`** (unchanged) | `[pitch, roll, throttle]` |

**Validation Rules:**
- Every NN01 weight file, `nn2cpp`-generated `static_assert`, and Flight Log v9 `FileHeader` carries `layout_version = 7` and the recomputed 64-bit FNV-1a signature plus `static_assert(kCruiseSpeed_mps == ...)`.
- Loading a v6 genome or v6 `.dmp` in a v7 binary MUST fail loudly with both versions/signatures printed.
- `.srctraj.zst` (`SourceTrajectoryLibrary`, `formatVersion = 1`) carries zero NN inputs/outputs and remains topology/layout-independent.

---

## 2. Calibrated Aircraft Plant & Post-Stall Yaw Damping (`crrcsim`)

### 2.1 XML Aerodynamic & Propulsion Parameters (`crrcsim/models/hb1_streamer.xml`)

| Element / Attribute | Role | Validation Rule |
|---|---|---|
| `<aero><drag CD_prof Uexp_CD CD_CLsq CD_stall ...>` | Profile, Reynolds, induced, and stall drag | Calibrated with `<power>` so calm steady flight matches Flights 1/2/4 center (`~12 m/s` idle glide, `~15–16 m/s` mid cruise, `~19–21 m/s` level Vmax within `±10%`) |
| `<aero><n Cn_b Cn_p Cn_r Cn_r2 Cn_dr Cn_da>` | Yaw moments including new optional **`Cn_r2`** (default `0.0` if omitted in other models) | Dimensional quadratic yaw moment `M_z,quad = Cn_r2 · (0.125 · Density · S_ref · B_ref³) · r · |r|` (`Cn_r2 < 0`). `V_rel_wind` cancels identically → finite and singularity-free as `V → 0`. Perturbs normal low-rate turns (`|Rhat| < 0.05`) by `< 1%`; caps deep-stall flat-spin yaw rate well below `1,000 °/s` (eliminating `~3,800 °/s` runaway) |
| `<aero><m Cm_0 Cm_a Cm_q Cm_de>` & `<l Cl_b Cl_p Cl_r Cl_da>` | Pitch & roll authority/damping | Must preserve Flight 2+3 closed-loop pitch/roll Bode within `±15%` at the new cruise speed |
| `<power><automagic F V ...>` | Thrust & prop curve | Calibrated jointly with drag to match multi-flight `motor → vAir` |

### 2.2 Multi-Flight Drag Spread (`autoc.ini`, `autoc-tracker.ini`, `craft_variation.h`)

| Key | Prior Value | `047` Target | Purpose |
|---|---:|---:|---|
| `CraftDragSigma` | `0.05` (`±12.5%` @ 2.5σ) | **`0.14–0.16`** (`±35–40%` @ 2.5σ) | Spans Flight 2 heavy fresh-streamer drag (`13.5–18 m/s`) through Flight 4 lighter drag (`17–21 m/s`) |
| `CraftPitchEffSigma` / `CraftCmQSigma` | `0.18` / `0.40` | Retained | Preserves 046 Flight 2+3 anti-PIO robustness |

---

## 3. Unified Path Definition & Achievable M1 Speed Envelope (`include/autoc/eval/pathgen_core.h`)

Single header-only definition of all six `AeroStandard` courses (`StraightAndLevel`, `SpiralClimb`, `HorizontalFigureEight`, `FortyFiveDegreeAngledLoop` / `SeededRandomA`, `HighG`, `SeededRandomB`), parameterized by a segment-sink functor/adapter:

| Consumer | Storage Backing | Seeds | Nominal Rabbit Speed |
|---|---|---|---|
| Desktop (`include/autoc/eval/pathgen.h`) | `std::vector<Path>` | `RandomPathSeedA = 12345`, `RandomPathSeedB = 13337` | `autoc.ini` `RabbitSpeedNominal` (`~13.5–14.0 m/s`), `Sigma ≈ 1.5`, `[10.0, 18.0]` |
| Onboard Xiao (`xiao/include/embedded_pathgen_selector.h`) | Fixed `Path[MAX_EMBEDDED_PATH_SEGMENTS]` (`0` heap alloc) | `EMBEDDED_PATH_SEED_A = 24680`, `EMBEDDED_PATH_SEED = 67890` (flight generalization) | Shared constant `kDefaultRabbitSpeedMps` (`== autoc.ini RabbitSpeedNominal`, pinned by unit test) |

**Validation Rules:**
- Identical canonical `(0, 0, 0)` origin and fixed NED orientation; unchanged course geometries (`FR-007`).
- Cross-check test instantiating desktop and embedded adapters with the same seed MUST produce identical waypoint counts, 3D coordinates, and cumulative odometer distances for all 6 courses (`FR-010`, `SC-002`).
- `tests/ini_pair_consistency_tests.cc` asserts `autoc.ini` `RabbitSpeedNominal == kDefaultRabbitSpeedMps` (`FR-009`).

---

## 4. Embedded Virtual Target Set (6-of-294, Flash-Resident in `nn_program_m2.cpp`)

Generated by `tools/nn2cpp --mode m2` from a pinned M1 `.srctraj.zst` library (`FR-018`):

```cpp
// Compact, Flash-only (const) per-tick target pose — 14 B/sample (0 B RAM)
struct PackedTargetSample {
    int16_t pos_ned[3];    // virtual NED m × kPackedTargetPosScale (128.0f => 7.8 mm res, ±256 m)
    int16_t quat_wxyz[4];  // unit Hamilton quat × 32767.0f (3e-5 res)
};

struct EmbeddedVirtualTarget {
    int32_t  source_scenario_index;     // exact M1 scenario/arena index in 0..293 (e.g. 33, 272)
    int16_t  path_variant_index;        // course slot 0..5
    int16_t  wind_variant_index;        // source wind variant index
    float    wind_speed_mps;            // recorded scenario horizontal wind speed (provenance)
    uint16_t sample_count;              // number of 20 Hz ticks (typically ~300..900)
    const PackedTargetSample* samples;  // pointer to const Flash array
};
```

**Aggregate Metadata Symbols (emitted alongside the 6 slots):**
- `constexpr int kEmbeddedVirtualTargetCount = 6;`
- `extern const uint8_t generatedM2SourceLibraryId[8];` (first 8 bytes of SHA-256 of source `.srctraj.zst`)
- `extern const char* generatedM2SourceRunKey;` (human-readable run key / file path)
- `extern const EmbeddedVirtualTarget generatedM2VirtualTargets[6];`
- `extern const autoc::eval::CameraConfig& generatedNNProgramCameraConfig();`
- `extern const autoc::eval::BeaconConfig& generatedNNProgramBeaconLeft();`
- `extern const autoc::eval::BeaconConfig& generatedNNProgramBeaconRight();`
- `extern const autoc::eval::AirframeGeometry& generatedNNProgramAirframeGeometry();`
- `extern const autoc::eval::TickRuleConfig& generatedNNProgramTickRuleConfig();`
- `extern gp_scalar generatedNNProgramCrashHullRadiusM();` (baked from `autoc-tracker.ini` `CrashHullRadius`, Constitution VII)

**Validation Rules:**
- Auto-selection picks exactly 1 zero-crash, full-length (`samples.size() >= max(MIN_SCENARIO_TICKS, 0.9 * slot_max_ticks)`) scenario per path slot `0..5`, minimizing horizontal wind speed (`sourceScenarioIndex` tie-break), keeping recorded arena positions verbatim (Clarification Q3).
- Missing slot or explicit `--scenarios` index referencing an absent/short trajectory aborts `nn2cpp` loudly.
- Unpacking `PackedTargetSample` re-normalizes `gp_quat(w, x, y, z)` so unit-norm invariants hold to float precision (`≤ 1e-6`).
- Flash footprint: ~`6 × 600 × 14 B ≈ 50.4 KB` (`0 B` RAM).

---

## 5. Shared Engage Origin Frame & M2 Onboard Span Lifecycle (`xiao/src/msplink.cpp`)

**Shared Engage-Anchoring Function (`FR-019`):** Both `AUTOC_MODE_PATHGEN` and `AUTOC_MODE_TRACKER` execute the exact same engage-origin logic:
1. `test_origin_offset = neuVectorToNedMeters(state.autoc_state.pos);`
2. `test_origin_set = true;`
3. `engage_arena = resolveEngageArena(generatedNNProgramArenaTemplate(), test_origin_offset);`
4. `wind_snapshot_latch.onAutocEngage(isPosholdNow, windValid, windN, windE);`
5. Virtual craft position every tick: `craft_pos_virtual = neuVectorToNedMeters(state.autoc_state.pos) - test_origin_offset;` (fixed NED orientation — zero extra offset, sign flip, or yaw rotation).

**M2 Span State Transitions:**
- **Engage edge:** Reset `PerceptionCarryState` (`resetPerceptionState`), reset `TrackerHistoryWindow`, reset NN recurrent state (`generatedNNProgramReset`), select `slot = selected_path_index % 6`, set `virtual_tick_idx = 0`, write `EngageHeader` v9 (recording `source_scenario_index` and `source_library_id[8]`).
- **Active tick (20 Hz):**
  1. If `virtual_tick_idx >= target.sample_count` → `stopAutoc(kReasonPathComplete, true)` (clean neutral stop frames).
  2. Unpack `target_sample = unpack(target.samples[virtual_tick_idx])` (virtual NED `pos`, `quat`).
  3. Compute `dist = (target_sample.position - craft_pos_virtual).norm()`; if `dist < generatedNNProgramCrashHullRadiusM()`, set `kStatusVirtualHullContact` bit 25 (do **not** disengage — `FR-024`).
  4. Run shared `projectPerceptionTick(aircraft_state, aircraft_state.getOrientation(), target_sample, tick_rule_cfg, perception_carry)` (`PERFECT` mode, 1.26 mm circular `73.5°` optic, 3-primitive airframe occlusion).
  5. Run shared `gather_tracker_inputs(aircraft_state, tracker_history, nnActiveArena(), inputs)` + unrolled `70→32→16r→3` inference.
  6. Log `TickRecord` v9 (`inputs[70]`, `outputs[3]`, `pos`, `vel`, `rabbit = target_sample.position`, `target_quat = target_sample.orientation`, `status_flags` with bit 25).
  7. Increment `virtual_tick_idx++`.
- **Disengage edge (RC9 off, failsafe, timeout, stale MSP, path complete):** Emit neutral stop frames (`StopFrameSender`), write `SpanSummary`, preserve `wind_snapshot_latch` until disarm.

---

## 6. Flight Log v9 Binary Model (`xiao/include/flight_log_format.h`)

Full wire contract in [contracts/flight-log-v9.md](contracts/flight-log-v9.md). Key deltas vs v8:
- `kFormatVersion`: `8 → 9` (`kMinSupportedVersion` remains `6`; `flightlog_decode.py` reads `v5..v9`).
- `FileHeader`: mode-parameterized `kNumInputs` (`49` M1 / `70` M2), `layout_version = 7`, `layout_signature`, and enum-indexed `defaultScaleTable()` covering both `PathgenInput` and `TrackerInput`.
- `EngageHeader` (`38 → 50 B`, `+12 B`/span): appends `int32_t source_scenario_index` and `uint8_t source_library_id[8]`.
- `TickRecord` (`+8 B`/tick): appends `int16_t target_quat[4]` (scale `kScaleUnit`). `rabbit[3]` holds virtual target NED position in both modes; `status_flags` bit 25 (`kStatusVirtualHullContact`) flags `< 1.0 m` virtual hull contact (`0 B` extra).
- **QSPI Budget (`7,200` ticks ≤ `70%` of `2 MB`):** M1 v9 = `156 B` (`53.6%`), M2 v9 = `198 B` (`68.0%`) — both PASS the compile-time `static_assert`.
