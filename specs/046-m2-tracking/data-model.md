# Phase 1 Data Model — 046 M2 Tracking

**Feature Branch**: `046-m2-tracking` · **Date**: `2026-12-07` · **Spec**: [spec.md](spec.md) · **Research**: [research.md](research.md)

---

## 1. NN Input/Output Layout v5 (`include/autoc/nn/nn_inputs.h`, `topology.h`)

`kNNHistoryLayoutVersion` bumps `4 → 5`. All structs remain contiguous `float` arrays (`// raw-ok: NN-byte-format`), verified by `static_assert` and FNV-1a 64 `nnLayoutSignature(...)` (Constitution V).

### `CraftCommonInputs` (28 → **24 slots**, shared tail of both M1 & M2)

| Offset (in common) | Field | Units / Scale | Change vs v4 |
|---:|---|---|---|
| `0..3` | `quat_w, quat_x, quat_y, quat_z` | unit quaternion `q_EB` (FRD) | Unchanged |
| `4` | `airspeed` | `m/s ÷ 13.0` (`kCruiseSpeed_mps`) | Unchanged |
| `5..13` | `gyro_{p,q,r}_{tm2,tm1,now}` | `rad/s ÷ 6.0` (`-100/-50/0 ms`, FC-filtered) | **Kept** (`045` `T112e`: `-38.6%` if zeroed) |
| `14..15` | `accel_x, accel_y` | `g ÷ 8.0` (specific force) | Kept |
| `16..18` | `accel_z_{tm2,tm1,now}` | `g ÷ 8.0` (`-100/-50/0 ms`) | **Kept** (`T112e`) |
| `19` | `boundary_closure_rate` | `(p̂·v) ÷ 13.0` | Unchanged (`-1` shift after removing `specific_energy`) |
| `20` | `dist_to_boundary` | `tanh(d / 20.0)` | Unchanged |
| `21..23` | `inward_body_{x,y,z}` | body-frame unit vector to arena center | Unchanged |
| *(removed)* | ~~`specific_energy`~~ | — | **Cut** (`T112e`: `+2.0%` better when zeroed) |
| *(removed)* | ~~`score_grad_{x,y,z}`~~ | — | **Cut** (eliminates M2 oracle + Xiao `FitnessComputer`) |

### Mode Structs & Topologies

| Mode | Struct | Input Count | Hidden Layers | Output Count | Notes |
|---|---|---:|---|---:|---|
| **M1 (`PATHGEN`)** | `NNInputs` | **49** (`25` target + `24` common) | `32 → 16r` | **3** (`pitch, roll, throttle`) | `045-t3 g800` stays Layout v4 on `045-final` tag for Article 1/2 M1 flights |
| **M2 (`TRACKER`)** | `TrackerInputs` | **70** (`46` beacon/derived + `24` common) | `32 → 16r` | **3** (`pitch, roll, throttle`) | Auxiliary span-predictor outputs (`out[3..6]`) retired per R1 (`r² = 0.00–0.06%`) |

*M2 Target Representation (`46` slots, offsets `0..45`):*
- `beacon_l_{x,y,cep}[6]` (`0..17`), `beacon_r_{x,y,cep}[6]` (`18..35`) at `[-0.8, -0.4, -0.2, -0.1, -0.05, 0] s` — port (`-y`, Code A) and starboard (`+y`, Code B) identity-stable, **never sorted by screen `x`**.
- `beacon_pair_span[6]` (`36..41`), `span_rate` (`42`), `target_tilt_sin` (`43`), `target_tilt_cos` (`44`), `time_since_seen` (`45`).
- *Data-gated scaling (FR-008):* If `input_domain.py` on the first `PERFECT` smoke flags a quiet dead band (`std < 0.05`) on `beacon_pair_span` or bearings, normalize bearings isotropically (`÷ max_half_angle_rad`) and/or `beacon_pair_span` via `Proposal C` (`log(span)` normalized with explicit invisible sentinel) before Phase 3 bake — recorded as a single layout constant update.

---

## 2. Consolidated Camera & Obstruction Model (`include/autoc/eval/camera_config.h`)

Single source of truth consumed by `ConfigManager`, `WorkerInit`, `camera_projection.cc`, `signal_model.cc`, `tools/renderer.cc`, and Xiao M2 synthetic-camera code (Constitution VII: no in-class defaults on `WorkerInit`-carried structs; named factory `hb1CameraConfig()` provides the canonical values):

| Field | Type | `046` Primary (`042` `1.26 mm` Pi optic) | Alternate (`1.8 mm` optic) | Validation Rule |
|---|---|---|---|---|
| `pixels_h` | `int` | `320` (`640×400` 2×2 M2-binned) | `320` | `> 0` |
| `pixels_v` | `int` | `200` | `200` | `> 0` |
| `deg_per_px` | `gp_scalar` | **`0.548`** (`042` measured) | `0.304` | `> 0` |
| `max_half_angle_deg` | `gp_scalar` | **`73.5`** (`147°` `042` usable circle) | `90.0` (unclipped `97.3°×60.8°`) | `(0, 90.0]` |
| `mount_offset_body` | `gp_vec3` | `(-0.1504, +0.2032, -0.03175)` m | same (wing LE, 8" outboard, outside prop disc) | finite |
| `mount_orientation_body` | `gp_quat` | identity (forward `+x`, per-scenario boresight/roll variation applied) | same | unit norm |
| `beacon_left.mount_body` | `gp_vec3` | `(0, -0.386, 0)` m (port, Code A) | same (`0.772 m` separation) | finite |
| `beacon_right.mount_body` | `gp_vec3` | `(0, +0.386, 0)` m (starboard, Code B) | same | finite |

- **Derived FOV bounds:** A ray with `beacon_in_camera.x() > 0` and equidistant bearing `(θx, θy)` is in-FOV iff `|θx| ≤ halfFovHRad()`, `|θy| ≤ halfFovVRad()`, **and** `sqrt(θx² + θy²) ≤ maxHalfAngleRad()`.
- **Airframe Obstruction (`AirframeObstruction`):** 3-primitive geometry (`wing` thin slab, `nose` box, `prop` disc) enabled via `AirframeObstructionEnabled = 1`; opaque primitives block, prop disc attenuates (`obstruction.attenuation` wired into `computeSignal`).

---

## 3. Layered Signal Configuration & Carry State (`tracker_tick_rule.h`, `signal_model.h`, `acquisition_state.h`)

Travels exclusively in `WorkerInit` (RPC-only) and recorded in as-run `.ini` / startup logs — **zero `.dmp` cereal schema break**.

### `TrackerSignalMode` & `SignalHoldMode`

```text
enum class TrackerSignalMode : uint8_t { PERFECT = 0, REALISTIC = 1 };   // NO silent default in .ini
enum class SignalHoldMode    : uint8_t { SENTINEL = 0, EXPANDING_CONE = 1 };
```

### `SignalLayerConfig` (Active when `TrackerSignalMode == REALISTIC`)

| Layer | Config Key | Type | Default (`REALISTIC`) | Semantics |
|---|---|---|---|---|
| **Mode** | `TrackerSignalMode` | enum string | **REQUIRED** (fail-loud) | `PERFECT` bypasses all 4 layers (`TRACKING`, `q=9`, `CEP=0.02`, no CDMA/aspect cutoff) |
| **L1: SNR & `q_fix`** | `SignalLayerSnrQuality` | `bool` | `false` (opt-in per layer) | Enables `1/r²` link budget, emission aspect, prop attenuation, CDMA penalty, `SignalQFixThreshold` (`0.75` normalized), and `SignalHoldMode` (`SENTINEL` default) |
| **L2: Acquisition & Coast** | `SignalLayerAcquisition` | `bool` | `false` | Enables `AcquisitionState` FSM (`AcquisitionCodeWordMs=258`, `AcquisitionColdMs=500`, `AcquisitionHoldMaxMs=150`, `AcquisitionCoastWindowMs=7000` [sweepable `700..10000` ms]) |
| **L3: Angular-Rate Smear** | `SignalLayerRateSmear` | `bool` | `false` | Deterministic quality ramp-down above `SignalRateKneeDps` (`35 °/s`), decode cutoff at `SignalRateMaxDps` (`60 °/s`) using per-tick geometric bearing rate `‖Δθ‖ / dt` |
| **L4: Sky/Terrain Backdrop** | `SignalLayerBackdropClutter` | `bool` | `false` | Deterministic SNR penalty `0 dB` above horizon (`ray_world.z ≤ 0`, black `850 nm` sky), smoothly ramping to `SignalTerrainPenaltyDb` (`8.0 dB` default) when looking below horizon (`ray_world.z > 0`, sunlit foliage) |

### `PerceptionCarryState` Extensions (Reset at Every Scenario Boundary)

Per beacon (`left` and `right`):
- Existing `AcquisitionState` (`state`, `time_in_state_ms`, `time_since_loss_ms`, `credit_ms`, `q`, `ever_locked`, `blob_present`).
- **New for L3 (rate smear):** `bool has_prev_geom_bearing`, `gp_scalar prev_geom_bearing_x_rad`, `gp_scalar prev_geom_bearing_y_rad` (pure geometric bearing before noise/sentinel, reset on `reset()`).
- **New for L1 `EXPANDING_CONE` `HOLD`:** `gp_scalar hold_bearing_x_rad`, `gp_scalar hold_bearing_y_rad` (last locked bearing carried while in `HOLD` when `SignalHoldMode == EXPANDING_CONE`, emitting `cep = lerp(confident_cep, tentative_cep, time_in_state_ms / hold_max_ms)`).

### Acquisition State Transitions (Deterministic, Zero PRNG)

```text
SEARCHING ──(visible & signal_pass)──▶ ACQUIRING ──(credit ≥ requiredCreditMs)──▶ TRACKING
    ▲                                       │                                        │
    │                                 (signal lost)                            (signal lost)
    │                                       ▼                                        ▼
    └──────────────(time_in_state ≥ hold_max_ms)────────────── HOLDING ◀─────────────┘
                                                                  │
                                                         (visible & signal_pass)
                                                                  ▼
                                                 re-integrates toward TRACKING
                                              (warm: code_word_ms if time_since_loss ≤ coast_window_ms,
                                               else cold: cold_acquire_ms)
```

---

## 4. Dual Xiao Firmware Target Model (`xiao/platformio.ini`)

| PlatformIO Env | Compile Flag | NN Source | Included Eval Sources | Target Use |
|---|---|---|---|---|
| `xiaoblesense_arduinocore_mbed` *(canonical M1 env per Constitution II)* | `-DAUTOC_MODE=PATHGEN` | `nn_program_generated.cpp` (Layout v5 M1, `49→32→16r→3`; `045-final` tag stays Layout v4 for Art1/Art2 M1 flights) | `evaluator.cc`, `sensor_math.cc`, `arena.cc` | M1 flights & Constitution II build gate (`pio run -e xiaoblesense_arduinocore_mbed`) |
| `xiaoblesense_m2_sim` | `-DAUTOC_MODE=TRACKER` | `nn_program_m2.cpp` (Layout v5 M2, `70→32→16r→3`) | `evaluator.cc`, `sensor_math.cc`, `arena.cc`, `camera_projection.cc`, `signal_model.cc`, `acquisition_state.cc`, `airframe_occlusion.cc`, `tracker_tick_rule.cc` | Virtual-target + synthetic-camera M2 bench prototype (`046`) → M2 Flight Phase 1 (`047`) |

*Note:* Neither Layout v5 Xiao image links `fitness_computer.cc`, `ConeConstants`, or `EnvelopeState` (`SCORE_GRAD_*` deleted).

---

## 5. Topology-Independent `SourceTrajectoryLibrary` & Shared-Airspace Plumbing (`FR-005a`, `FR-005b`)

### `SourceTrajectoryLibrary` (`.srctraj.zst`)

Decouples M2 source trajectories from M1's `NNInputs` layout version so Layout v5 (and any future M1 input change) never orphans pinned M1 baselines (Constitution III & V):

```text
struct SourceTrajectoryLibrary {
    static constexpr uint32_t kFormatVersion = 1;
    uint32_t formatVersion = kFormatVersion;
    uint64_t effectiveMasterSeed = 0;
    std::string sourceRunKey;                           // provenance (e.g. s3://autoc-m1/.../gen9200.dmp.zst)
    RecordedRunConfig runConfig;                        // source arena, cadence, fitness params
    std::vector<SourceScenarioTrajectory> trajectories; // index, ScenarioMetadata, samples[simTimeMsec, pos, quat, vel]
};
```
- Serialized via cereal + zstd (`*.srctraj.zst`); `loadSourceDmp` sniffs format or extension and fail-louds on version mismatch (`formatVersion != kFormatVersion`).
- Exported once from `045-t3` (`294` train scenarios + `49` novel eval scenarios) using a small `extract-source-traj` tool **before** flipping Layout v4 → v5.

### Shared-Wind / Independent-Chase Seed Split & Target-Anchored Spawn

| Stream / Quantity | Source when `TrackerChaseUseSourceScenarioSeed = 1` | Notes |
|---|---|---|
| `subseeds.wind` (`windDirectionOffset`, `CRRC_Random` gust/thermal seed, `WindDraws` speed/turb/gust/thermal) | **`source.variation.scenarioSeed`** | Exact same sky/airspace for target and chase (`VariationRampStep = 0` ⇒ `scale = 1.0` both sides) |
| `subseeds.entry`, `subseeds.craft`, `subseeds.camera`, `subseeds.rabbit` (hull PRNG), `subseeds.simNoise` (gyro bias, compass yaw, latency jitter) | **Chase M2 `activeScenario.scenarioSeed`** | Distinct craft tolerances, IMU misalignment, camera mount, and independent entry dither |
| Chase spawn position (`Global::entry{North,East,Alt}Offset`) | `clamp(source[0].pos - 1.5 * effectiveTrail_m * target_vel_unit + chase_entry_dither, computeEntrySafeBounds(flightArena))` | Anchored `4.5 m` behind target's actual launch pose + full independent dither, guaranteed inside arena safe bounds |
| Chase attitude (`aircraftState.orientation` vs camera raycast) | `aircraftState`: `applyBoardAlignToQuat(q_true)` (unified M1/M2); `CrrcsimTrackerHelper`: explicit `q_true` | Removes M2 special-case; gyro/accel/quat share one FC frame, camera rides true airframe + `camera_variation` |
| Tracker `steps_total` / `tick_horizon` crash padding | `min(source.samples.size(), maxSimTicks)` | Replaces dummy `pathList[i]` arc-length in `computeSingleScenarioScore` (worker `EvalResultsLite` + parent bitwise identical) |
