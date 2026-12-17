# AutoC / CRRCSim / INAV Coordinate & Control Conventions

This note is the canonical reference for frames, units, quaternion conventions, NN input/output layouts, control polarity, and bench verification across the AutoC training stack (`autoc`), simulator (`crrcsim`), flight companion (`xiao`), and flight controller (`INAV` fork, branch `autoc`).

Last audited end-to-end against source and configs: **2026-12-16** (047 Layout v7 sync; prior deep audit [`specs/045-m2-tracking/coordinate-audit.md`](../specs/045-m2-tracking/coordinate-audit.md)).

---

## 1. Frames & Axes

- **World frame (AutoC / CRRCSim):** North–East–Down (**NED**), right-handed.
  - `+X` points geographic North.
  - `+Y` points geographic East.
  - `+Z` points Down toward the centre of the Earth.
  - *(Note: INAV navigation positions/velocities arrive in **NEU** cm / cm/s and are converted to NED m / m/s at the `msplink.cpp` boundary by negating Z and multiplying by `0.01`.)*
- **Body frame (AutoC / CRRCSim):** Aerospace Forward–Right–Down (**FRD**), right-handed.
  - `+x_b` forward through the nose.
  - `+y_b` out the right (starboard) wing.
  - `+z_b` downward through the belly.
  - Right-hand rule angular rates `(p, q, r)` and Euler angles `(φ, θ, ψ)`:
    - Roll `φ` / rate `p` (about `+x_b`): **positive = right wing down (RWD)**.
    - Pitch `θ` / rate `q` (about `+y_b`): **positive = nose UP**.
    - Yaw `ψ` / rate `r` (about `+z_b`): **positive = nose RIGHT (clockwise viewed from above, N→E)**.
- **Camera frame (M2):** Body-like **FRD** (`+x` forward along optical axis, `+y` right, `+z` down).
- **INAV native body frame:** Forward–Left–Up (**FLU**), right-handed, paired with world **NWU** (`+X` North, `+Y` West, `+Z` Up) inside INAV's AHRS (`~/inav/src/main/flight/imu.c`).
  - `+x` forward, `+y` **left** wing, `+z` **up**.
  - Consequently INAV's roll (`+x`) matches aerospace FRD, while pitch (`+y` = nose **down**) and yaw (`+z` = nose **left** / N→W) have opposite signs to aerospace FRD.

---

## 2. Position & Velocity Units

- **CRRCSim FDM (`EOM01`)** is native **feet / feet-per-second** in NED (`v_P_CG_Rwy`, `v_V_local_rel_ground`).
- The AUTOC bridge (`inputdev_autoc.cpp`) converts to **metres / metres-per-second** (`FEET_TO_METERS = 0.3048`) before storing in `AircraftState`.
- **INAV MSP** publishes `nav->pos` (cm NEU) and `nav->vel` (cm/s NEU); `msplink.cpp` converts to NED m and m/s via `(x, y, -z) * 0.01`.
- Downstream autoc code (pathgen, NN evaluator, fitness, arena) operates strictly in **metres, metres/second, and radians**.

### Semantic Note (046 Phase 5B / 047 Layout v7): `AIRSPEED` Is Frozen-Wind Estimated Airspeed on BOTH Sim & Real

The NN slot named `AIRSPEED` (and `AircraftState::getRelVel()`) carries **estimated 3D airspeed magnitude** `‖v_ground − w_snap‖` using a **span-frozen horizontal wind snapshot** (`w_snap_z = 0`, `include/autoc/eval/airspeed_estimator.h`) on **both** sides:
- **CRRCSim:** `estimatedAirspeedMps(v_ground, latched_wind_ned)` (`inputdev_autoc.cpp`), where the engage wind snapshot is drawn from the scenario wind plus realistic estimator error (`046` Phase 5B).
- **Real craft (INAV/Xiao):** `estimatedAirspeedMps(v_ground, wind_snapshot_latch)` (`msplink.cpp`), where `wind_snapshot_latch` latches INAV's horizontal `wind[0..1]` when engaging from `LOITER → AUTOC=Y` (with `pitot_hardware = NONE`, `xiao/inav-hb1.cfg`, `wind_z` zeroed).
- **Shared downstream (Layout v7):** `AIRSPEED = relVel / 15.5f` (`kCruiseSpeed_mps = 15.5f` in `include/autoc/nn/nn_inputs.h`, centered on Article 1's multi-flight cruise envelope). `SPECIFIC_ENERGY` and `SCORE_GRAD_*` were retired in Layout v5 (046).

Sim and real remain **parity-matched** on frozen-wind estimated airspeed. Do **not** feed raw groundspeed or pitot airspeed on only one side without changing both sides together and retraining.

---

## 3. Orientation Representation & INAV Quaternion Boundary

### Canonical Quaternion Convention (Vector Operator)

- **Canonical state:** Unit Hamilton quaternion `q = (w, x, y, z)` (scalar-first), carried identically by CRRCSim `EOM01::getQuatW/X/Y/Z()`, `AircraftState::getOrientation()`, and Xiao post-boundary `inavQuatToAerospaceEB()`.
- **Vector transformation rule (used everywhere in code and Eigen):**
  - **Body → World:** `v_world = q * v_body = q ⊗ (0, v_body) ⊗ q⁻¹`
  - **World → Body:** `v_body = q.inverse() * v_world = q⁻¹ ⊗ (0, v_world) ⊗ q`
  - Example (M1 target direction): `target_body = q.inverse() * (rabbit_world - aircraft_world)` (`include/autoc/nn/nn_input_computation.h`, `src/nn/evaluator.cc`).
  - Example (specific force): `f_body = (q.inverse() * (a_world - g_world)) / g` (`include/autoc/eval/specific_force.h`).
  - Example (renderer ribbon up-vector): `up_world = q * (-UnitZ)` (`tools/renderer.cc`).
- **Nomenclature note:** In flight-dynamics textbooks (Stevens & Lewis, Zipfel) and CRRCSim's `EOM01`, the same quaternion formed by the ZYX (3-2-1) yaw→pitch→roll frame rotation is often called `q_EB` ("earth-to-body frame orientation"). In vector-operator terms, multiplying a vector by `q` maps **body-frame coordinates to world-frame coordinates** (`v_world = q * v_body`), and multiplying by `q.inverse()` maps **world-frame coordinates to body-frame coordinates** (`v_body = q.inverse() * v_world`). Always follow the explicit `q * v_body` / `q.inverse() * v_world` formulas above.

### INAV `q_{NWU ← FLU}` → Aerospace `q_{NED ← FRD}` Boundary (`msplink.cpp`)

Reading `~/inav/src/main/flight/imu.c` (`imuComputeRotationMatrix`, `imuTransformVectorBodyToEarth`, `imuUpdateEulerAngles`) proves INAV's native quaternion `orientation` represents **`q_{NWU ← FLU}`** (mapping FLU body vectors to NWU earth vectors, using standard Hamilton kinematics `dq/dt = ½ q ⊗ ω_FLU`).

Rotating both the world frame (`NWU → NED`) and the body frame (`FLU → FRD`) by **180° about the shared `+X` axis** is a **proper SO(3) rotation** represented by the unit quaternion `i = (0, 1, 0, 0)` (`det(R_x(π)) = +1`, `i⁻¹ = -i`):

```cpp
// include/autoc/util/inav_quat_convention.h (inavQuatToAerospaceEB)
// q_aerospace = i ⊗ q_inav ⊗ i⁻¹  (proper 180° X-axis similarity transform)
return gp_quat(q[0], q[1], -q[2], -q[3]);   // maps q_{NWU←FLU} → q_{NED←FRD}
```

The **exact same** 180° X-axis rotation transforms INAV's FLU gyro and accelerometer vectors to FRD:

```cpp
// Gyro (deg/s*10 FLU → rad/s FRD):   ω_FRD = i ⊗ ω_FLU ⊗ i⁻¹ = ( p, -q, -r)
gp_scalar p =  gyro_inav[0] * deciDegToRadS;
gp_scalar q = -gyro_inav[1] * deciDegToRadS;
gp_scalar r = -gyro_inav[2] * deciDegToRadS;

// Accel (milli-g FLU → g FRD):       a_FRD = i ⊗ a_FLU ⊗ i⁻¹ = (ax, -ay, -az)
gp_scalar ax =  acc_inav[0] * 0.001f;
gp_scalar ay = -acc_inav[1] * 0.001f;
gp_scalar az = -acc_inav[2] * 0.001f;
```

**Why this IS proper SO(3) and IS kinematically valid:**
- Conjugation `q' = i ⊗ q ⊗ i⁻¹` is an inner automorphism of `SU(2) → SO(3)` (not a reflection!).
- **Composition is preserved:** `(i ⊗ q₁ ⊗ i⁻¹) ⊗ (i ⊗ q₂ ⊗ i⁻¹) = i ⊗ (q₁ ⊗ q₂) ⊗ i⁻¹`.
- **Quaternion kinematics are preserved:** differentiating `q' = i ⊗ q ⊗ i⁻¹` yields:
  ```
  dq'/dt = i ⊗ (½ q ⊗ ω_FLU) ⊗ i⁻¹
         = ½ (i ⊗ q ⊗ i⁻¹) ⊗ (i ⊗ ω_FLU ⊗ i⁻¹)
         = ½ q' ⊗ ω_FRD
  ```
  So `(q', ω_FRD)` satisfies the exact aerospace differential equation `dq'/dt = ½ q' ⊗ ω_FRD` and **is** valid for attitude extraction, Hamilton composition, and kinematic integration / filtering. *(Earlier versions of this document erroneously called `(w, x, -y, -z)` a reflection and forbade composition/integration; that warning was mathematically false and has been retired.)*

Board alignment (`align_board_roll/pitch/yaw`) is applied **inside INAV** at the raw sensor stage (`gyro.c`, `acceleration.c`) before IMU fusion and before MSP serialization. Covered by contract tests in `tests/msplink_quat_convention_tests.cc`.

### Euler Angle Extraction (Avoid Eigen `eulerAngles(2, 1, 0)`)

⚠️ **Do NOT use Eigen's `q.toRotationMatrix().eulerAngles(2, 1, 0)`** for logging or diagnostics: Eigen restricts the first angle (`yaw`) to `[0, π]` and flips `pitch` outside `[-π/2, +π/2]` whenever `yaw < 0` (and returns `[yaw, pitch, roll]`, which is easily mislabeled as RPY).

Instead, extract ZYX Tait-Bryan `[roll, pitch, yaw]` directly from the unit quaternion `(w, x, y, z)` (matching `tools/dmp_dump.cc`, `tools/renderer.cc`, and `include/autoc/rpc/protocol.h`):

```cpp
// Direct Tait-Bryan ZYX extraction: roll ∈ [-π, π], pitch ∈ [-π/2, π/2], yaw ∈ [-π, π]
double sinr_cosp = 2.0 * (w * x + y * z);
double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
double roll  = std::atan2(sinr_cosp, cosr_cosp);

double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
double pitch = std::asin(sinp);

double siny_cosp = 2.0 * (w * z + x * y);
double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
double yaw   = std::atan2(siny_cosp, cosy_cosp);
```

---

## 4. NN Input Layout v7 (49 M1 / 70 M2, 3 Outputs, 20 Hz / 50 ms)

Canonical definition: [`include/autoc/nn/nn_inputs.h`](../include/autoc/nn/nn_inputs.h) (`kNNHistoryLayoutVersion = 7`, `kCruiseSpeed_mps = 15.5f`), populated by one shared implementation in [`src/nn/evaluator.cc`](../src/nn/evaluator.cc) compiled into desktop `autoc`, `crrcsim`, and `xiao` (pinned by `static_assert`s on all scale constants and the 64-bit FNV-1a layout signature `nnLayoutSignature`).

- **Control cadence:** 20 Hz (**50 ms** per tick).
- **Target/beacon history lags:** `kNNHistoryLagsMsec[6] = {800, 400, 200, 100, 50, 0}` ms (oldest = `_TM5` / index 0, newest = `_NOW` / index 5; ticks `{16, 8, 4, 2, 1, 0}`).
- **Craft-sensor history lags (044):** `kNNCraftHistoryLagsMsec[3] = {100, 50, 0}` ms (`_TM2`, `_TM1`, now; ticks `{2, 1, 0}`).
- **Shared tail:** Both `NNInputs` (M1, 49 floats) and `TrackerInputs` (M2, 70 floats) end with the identical 24-float `CraftCommonInputs` sub-struct written unconditionally by `writeCraftCommonInputs()`. (`SPECIFIC_ENERGY`, `SCORE_GRAD_{X,Y,Z}`, and the M2 auxiliary predictor head `out[3..6]` were retired in Layout v5.)

### 4.1 M1 Pathgen Target Block (Slots 0–24, `NNInputs`)

| Slots | Field | Meaning | Units / Normalization | Source |
|---|---|---|---|---|
| 0–5 | `target_x[6]` | Unit direction cosine to rabbit, body `+x`, lags `{-800..-50, 0}` ms | unitless `[-1, +1]` | `q.inverse() * (rabbit - pos)` normalized (`nn_input_computation.h`); fallback `tangent_body` |
| 6–11 | `target_y[6]` | Unit direction cosine to rabbit, body `+y` (right) | unitless `[-1, +1]` | same |
| 12–17 | `target_z[6]` | Unit direction cosine to rabbit, body `+z` (down) | unitless `[-1, +1]` | same |
| 18–23 | `dist[6]` | Distance to rabbit, 6-lag history | `m ÷ 26.0` (`kTargetDistScale_m`) | `evaluator.cc` |
| 24 | `closing_rate` | `(dist[tm1] - dist[now]) / 0.05s` (`+` = approaching) | `(m/s) ÷ 16.0` (`kClosingRateScale_mps`) | `evaluator.cc` |

### 4.2 M2 Tracker Target Block (Slots 0–45, `TrackerInputs`)

*(Shared between Desktop/CRRCSim and Xiao `[env:xiaoblesense_m2_sim]` `-DAUTOC_MODE_TRACKER` in 047.)*

| Slots | Field | Meaning | Units / Range | Source |
|---|---|---|---|---|
| 0–5 | `beacon_l_x[6]` | Port (red, target `-y`) beacon bearing `x`, lags `{-800..0}` ms | equidistant `f·θ` **rad**, `256×256` @ `0.548°/px`, circular `73.5°` half-angle vignette (`1.283 rad`, `1.26 mm` lens), `+x` = right | `camera_projection.cc` |
| 6–11 | `beacon_l_y[6]` | Port beacon bearing `y` | equidistant `f·θ` **rad**, circular `73.5°` vignette (`1.283 rad`), `+y` = down | `camera_projection.cc` |
| 12–17 | `beacon_l_cep[6]` | Port beacon uncertainty (CEP) | `[0, 1]`; `1.5` = invisible sentinel (`CepGateThreshold = 1.25`) | `tracker_tick_rule.cc` |
| 18–23 | `beacon_r_x[6]` | Starboard (green, target `+y`) beacon bearing `x` | same as `beacon_l_x` | `camera_projection.cc` |
| 24–29 | `beacon_r_y[6]` | Starboard beacon bearing `y` | same as `beacon_l_y` | `camera_projection.cc` |
| 30–35 | `beacon_r_cep[6]` | Starboard beacon CEP | same as `beacon_l_cep` | `tracker_tick_rule.cc` |
| 36–41 | `beacon_pair_span[6]` | Normalized log great-circle angular separation between port & starboard (`log(span / ref)`) | unitless normalized log-span; `0.0` if either CEP ≥ `1.25` or `px_gap < 2.0` px (`CameraDetectionRangeM = 100 m`) | `derived_features.h`, `tracker_tick_rule.cc` |
| 42 | `span_rate` | `(span[5] - span[4]) / 0.05s` (`+` = closing) | normalized log-span / s | `evaluator.cc` |
| 43 | `target_tilt_sin` | `sin(θ)` where `θ = atan2(y_r - y_l, x_r - x_l)`; neutral `0` when gated or `< 1e-4` rad | `[-1, +1]` | `derived_features.h` |
| 44 | `target_tilt_cos` | `cos(θ)`; neutral `1` when gated or degenerate | `[-1, +1]` | `derived_features.h` |
| 45 | `time_since_seen` | Blind duration cue (`0.0` when visible now) | `tanh(t_blind / 2.0)` (`kTimeSinceSeenScale_s`), `[0, 1)` | `evaluator.cc` |

### 4.3 Shared Craft Block — `CraftCommonInputs` (24 floats: M1 Slots 25–48, M2 Slots 46–69)

| M1 | M2 | Field | Meaning | Units / Normalization | Source |
|---:|---:|---|---|---|---|
| 25–28 | 46–49 | `quat_w/x/y/z` | Unit Hamilton quaternion (`v_world = q * v_body`) | unit-norm `[-1, +1]` | EOM01 direct / INAV `inavQuatToAerospaceEB` |
| 29 | 50 | `airspeed` | **Frozen-wind estimated airspeed** `‖v_ground − w_snap‖` (see §2) | `(m/s) ÷ 15.5` (`kCruiseSpeed_mps`, Layout v7), cruise ≈ 1.0 | `relVel / 15.5f` |
| 30–32 | 51–53 | `gyro_p_{tm2,tm1,}` | Body roll rate `p` (RHR, `+` = RWD) at `-100, -50, 0` ms | `(rad/s) ÷ 6.0` (`kGyroScale_radps`) | 25 Hz PT1 filtered gyro (sim & real) |
| 33–35 | 54–56 | `gyro_q_{tm2,tm1,}` | Body pitch rate `q` (RHR, `+` = nose UP) at `-100, -50, 0` ms | `(rad/s) ÷ 6.0` (`kGyroScale_radps`) | same |
| 36–38 | 57–59 | `gyro_r_{tm2,tm1,}` | Body yaw rate `r` (RHR, `+` = nose RIGHT) at `-100, -50, 0` ms | `(rad/s) ÷ 6.0` (`kGyroScale_radps`) | same |
| 39 | 60 | `accel_x` | Body FRD longitudinal proper accel (specific force), current tick | `g ÷ 2.0` (`kAccelXScale_g`) | 15 Hz BIQUAD filtered accel (sim & real) |
| 40 | 61 | `accel_y` | Body FRD lateral proper accel (specific force), current tick | `g ÷ 1.0` (`kAccelYScale_g`) | same |
| 41–43 | 62–64 | `accel_z_{tm2,tm1,}` | Body FRD normal proper accel (`-1 g` = level ⇒ `-0.125`) at `-100, -50, 0` ms | `g ÷ 8.0` (`kAccelScale_g`) | same |
| 44 | 65 | `boundary_closure_rate` | Outward horizontal radial velocity `(p_x·v_x + p_y·v_y) / ‖p_xy‖` (`+` = outward) | `(m/s) ÷ 26.0` (`kBoundaryClosureRateScale_mps`) | `craft_observations.h` |
| 45 | 66 | `dist_to_boundary` | Zero-when-safe exponential proximity to arena cylinder/floor/ceiling | `exp(-d / 25.0)` (`kDistToBoundaryScale_m`), `(0, 1]` (`0` = safe, `1` = wall) | `arena.cc` |
| 46–48 | 67–69 | `inward_body_{x,y,z}` | Unit vector toward arena horizontal center in body FRD | `q.inverse() * (-p_x/r, -p_y/r, 0)` | `arena.cc` |

### 4.4 Beacon Identity-Stable Ordering, Tilt & Camera HUD (M2)

- **Identity-stable ordering invariant:** `beacon_l_*` ALWAYS carries the port beacon (target body `-y`, red wingtip); `beacon_r_*` ALWAYS carries the starboard beacon (target body `+y`, green wingtip), regardless of image-plane left/right swap. Xiao tracker firmware MUST map FPGA `code_id → {port, starboard}` and NEVER sort by image `x`.
- **Equidistant projection (`camera_projection.cc`, 1.26 mm circular optic):** Camera frame is FRD (`+x` forward, `+y` right, `+z` down). Rays at polar angle `θ` from `+x` project with equidistant scale `r = θ` (radians) onto a `256×256` sensor at `0.548°/px` with circular vignette half-angle **`73.5°`** (`1.283 rad`, `CameraMaxHalfAngleDeg = 73.5`), `100 m` max detection range, `2.0 px` minimum pair-span resolution (`046` US3), and 3-primitive chase airframe self-occlusion (`airframe_occlusion.cc`). `+screen_x` = right, `+screen_y` = down. Both axes share the same angular scale (isotropic).
- **Tilt convention:** `θ = atan2(y_r - y_l, x_r - x_l)`. `θ = 0` ⇔ wings level relative to chase (port left, starboard right); `θ = +π/2` ⇔ target rolled 90° CW relative to chase.
- **Renderer Camera-POV HUD (`tools/renderer.cc`):** Maps `screen_x ∈ [-fov_h/2, +fov_h/2]` left→right and `screen_y ∈ [-fov_v/2, +fov_v/2]` top→bottom (target below chase optical axis has `camera.z > 0` ⇒ positive `screen_y` ⇒ drawn below HUD crosshair). Red = port, green = starboard.

### 4.5 Deprecated Inputs (Reference Only)

- `GETALPHA` and `GETBETA` were removed from the NN input path in 023. If ever reintroduced, use standard aerospace FRD forms with **no** sign negation:
  - `α = atan2(v_body_z, v_body_x)` (`+` when relative wind comes from below the nose).
  - `β = atan2(v_body_y, v_body_x)` (`+` when relative wind comes from the right).

---

## 5. Control Command Polarity & 043/044 ACRO Rate Loop

Since 043, the NN commands **body rotation rates** into INAV's 2 kHz fixed-wing **ACRO** rate loop (matched by `Cntrl_InavFwRate` in CRRCSim), **not** surface deflections.

### 5.1 NN Output Vector (Pitch-First Order)

NN outputs are clamped in `[-1, +1]` in order **`[0] = pitch`, `[1] = roll`, `[2] = throttle`** (`NN_OUTPUT_COUNT = TRACKER_NN_OUTPUT_COUNT = 3`; `nn_program_generated.cpp`, `evaluator.cc`). *(Note: Xiao's `rc_sent[3]` log field is `[roll, pitch, throttle]` in AETR channel order. The M2 auxiliary predictor head `out[3..6]` was retired in 046 Layout v5.)*

### 5.2 End-to-End Command Mapping (Sim vs Real)

| Axis | NN Output (`[-1, +1]`) | CRRCSim (`inputdev_autoc.cpp` → `Cntrl_InavFwRate` → LaRCSim) | INAV + Xiao (`msplink.cpp` → `inav-hb1.cfg` ACRO) | Physical Effect |
|---|---|---|---|---|
| **Roll** (`out[1]`) | `+1` = RWD (`+p`) | `inputs->aileron = +roll / 2` → `rollCmd = +2·aileron` (`rc_expo = 65`) × **`360 °/s`** (`σ = 61.15 °/s`) → `outRoll/500 * 0.5` → elevon `smix ±100` clip → 50 Hz servo latch/slew → `Cl_da = +0.0633` | `ch[0] = 1500 + roll*500` (`map AETR` ROLL, `rc_expo = 65`) → `roll_rate = 36` (**`360 °/s`**, `σ = 61.15 °/s`, `kFF = 50/31`, `kP = 15/31`, `kI = 3/4`, `kD = 7/1905`) → `smix ±100` | Right elevon UP, left elevon DOWN → **`+p` (RWD)** |
| **Pitch** (`out[0]`) | `+1` = nose UP (`+q`) | `inputs->elevator = -pitch / 2` → `pitchCmd = -2·elevator` (`rc_expo = 65`) × **`240 °/s`** (`σ = 40.77 °/s`) → `-outPitch/500 * 0.5` → elevon `smix ±100` clip → 50 Hz servo latch/slew → **`Cm_a = -0.60, Cm_de = -0.63, Cm_q = -1.0`** (`+elevator` = trailing edge down = **nose DOWN**!) | `ch[1] = 1500 - pitch*500` (`map AETR` PITCH, **inverted**: `1000 µs` = nose UP, `rc_expo = 65`) → `pitch_rate = 24` (**`-240 °/s` INAV FLU**, `σ = 40.77 °/s`, **`fw_ff_pitch = 50` / `kFF = 50/31`**, `kP = 15/31`, `kI = 5/4`, `kD = 5/1905`) → `smix ±100` | Both elevons UP → **`+q` (nose UP)** / INAV **`-gyro[1]`** |
| **Throttle** (`out[2]`) | `+1` = full power | Matched INAV curve (045 F-08): `thr < -0.80` → `0.0` (motor OFF); `thr >= -0.80` → `0.05 + 0.95*(thr + 0.80)/1.80` into `Engine_DCM` (`F = 3.2, V = 15.5, eta = 0.35`, `thrustTau = 0.150 s`) | `ch[2] = 1500 + thr*500` → `min_check = 1100`, `motorstop_on_low = ON`, `throttle_idle = 5%`: `[-1.0, -0.80)` = `1000 µs` OFF, step to `1050 µs` at `-0.80`, linear to `2000 µs` (`thr=0` → `1472 µs`) | Increasing forward thrust (`+F_X`) & left-roll prop torque (`-X`) |
| **Yaw / Rudder** | Not actuated | Forced `rudder = 0.0f` (`Cl_dr = Cn_dr = CY_dr = 0`); quadratic post-stall yaw damping `Cn_r2 = -0.5` (`047` FR-002) | `ch[3] = 1500`; no rudder in `smix` | Neutral |
| **Mode / Escape** | N/A | Always pure ACRO (`Cntrl_InavFwRate`, no self-leveling) | `ch[5] = 1500` + `ch[7] = 1500` (**`msp_override_channels = 175`** = CH1–4, CH6 mode, CH8 POSHOLD/RTH) = pure ACRO even when engaging from `LOITER`. **Pilot escape = RC9 override OFF** (`BOXMSPRCOVERRIDE`), NOT RC6 MANUAL or RC8 LOITER/RTH. | Pure rate control; RC9 OFF hands sticks straight back to pilot |

- **LaRCSim elevator sign note:** In `crrcsim/models/hb1_streamer.xml`, `Cm_de = -0.63` (047 calibrated from `-0.68` at higher cruise `q̄`), meaning **`+elevator` = trailing edge down = nose DOWN (`-q`)**. That is why `inputdev_autoc.cpp` negates `inputs->elevator = -pitch / 2` and `Cntrl_InavFwRate` negates back for pitch-rate setpoint. *(Earlier versions of this doc falsely wrote "+elevator = trailing edge down (nose up)".)*
- **Elevon mixer saturation (`smix ±100`):** Flight (`xiao/inav-hb1.cfg`) and bench (`xiao/inav-bench.cfg` post-045) use `±100` elevon weights clipped to `±500`, so `|roll_out| + |pitch_out| > 500` saturates one elevon. CRRCSim models the same clipping in `Cntrl_InavFwRate` (045 F-09).
- **ACRO sensor LPF:** Real INAV filters `gyroADCf` upstream (250 Hz AA + 25 Hz PT1 + 2D dynamic notch ≥ 30 Hz) before P, I, and D. CRRCSim `Cntrl_InavFwRate` mirrors the 25 Hz PT1 upstream on gyro rate before P, I, and D (045 F-10) so setpoint steps are not low-pass filtered.

---

## 6. Propeller Rotation & Reaction Torque (CRRCSim FDM)

Per [`crrcsim/src/mod_fdm/power/propeller.h:168`](../crrcsim/src/mod_fdm/power/propeller.h):
> *"Direction of rotation (view from behind): +1 = cw, -1 = ccw."*

- `<propeller rotation="+1">` (the default in `hb1_streamer.xml`, parsed at `propeller.cpp:130`): **CW viewed from behind** = **CCW viewed from in front** (standard US engine convention).
- Prop angular momentum points along `+X`; Newton's 3rd-law reaction torque acts along **`-X`**, rolling the craft **left** (port wing down), requiring right roll compensation.
- Torque application (`propeller.cpp:219`): `*values->moment += mulMoment * F_X - dirThrust * (rot * M) + mulPfac * (rot * M_Pfac);`
- The `<graphics model="zagi-xs.ac">` visual mesh is independent of the aero/torque model; `+X` reaction torque is identical for tractor or pusher visuals.

---

## 7. Virtual Frame & Altitude Datum

### 7.1 Virtual Frame (Engage-Relative Coordinates)

Position data in the autoc pipeline uses a **virtual NED frame** with origin `(0, 0, 0)` at the canonical start/engage point. Raw world coordinates are converted once at the producer boundary:

| Producer | Boundary | Raw → Virtual |
|---|---|---|
| CRRCSim | `inputdev_autoc.cpp` | `setPosition(fdmPos - pathOriginOffset)` where `pathOriginOffset = (0, 0, SIM_INITIAL_ALTITUDE = -55.0f)` |
| Xiao (M1 & M2) | `msplink.cpp` (shared engage helper, 047 FR-019) | `setPosition(inavPos - test_origin_offset)` (captured at engage; identical fixed-NED zero-offset anchoring for BOTH M1 and M2) |

**Invariant:** `AircraftState::getPosition()` ALWAYS returns virtual NED coordinates in metres. `pathOriginOffset` in sim is **canonical** (`(0, 0, -55.0)`), NOT the actual dithered FDM start position, so `EnableEntryVariations` offsets appear as genuine initial deviations from `(0, 0, 0)`.

- **xiao flash log (Flight Log v9, `xiao/include/flight_log_format.h`):** Self-contained binary format (`kFormatVersion = 9`, `kMinSupportedVersion = 6`; `49` M1 / `70` M2 inputs, `3` outputs). Records engage wind snapshot + `source_scenario_index` + `source_library_id[8]` in `EngageHeader` (`50 B`), virtual craft `pos[3]`/`vel[3]`, virtual target `rabbit[3]` + `target_quat[4]` (`156 B` M1 / `198 B` M2 per tick), and `kStatusVirtualHullContact` (bit 25 of `status_flags`).
- **Renderer display:** Shifts virtual paths and aircraft by `SIM_INITIAL_ALTITUDE` (`-55 m`) so `display z = -AGL` and the arena floor lands on the ground plane; `-x` plays back Flight Log v6–v9 self-contained without S3 lookups.

### 7.2 Altitude Datum (Hard Deck) & Arena Band

- **ONE arena everywhere (since 041):** radius **70 m**, vertically asymmetric **`+50 m up / -30 m down`** about the engage point (**80 m total band**).
- **In sim:** floor **25 m AGL**, engage/origin **55 m AGL** (`SIM_INITIAL_ALTITUDE = -55.0`), ceiling **105 m AGL**.
- **In flight:** `resolveEngageArena` places `floor_z_ned = z_engage + 30 m` and `ceiling_z_ned = z_engage - 50 m`, yielding an exact identity with the training `FlightArena` at any engage altitude (tested by `tests/arena_tests.cc` and `tests/arena_recenter_tests.cc`).
- Keeping the band above terrain and inside the site's 400 ft envelope is an arm-time operator responsibility.

### 7.3 Units at the CRRCSim Boundary (Worked Example)

CRRCSim is **foot-native** (`v_P_CG_Rwy`, `v_V_local_rel_ground`, `getAccel`, `getGravity`, wind velocity `flWindVel`); autoc is **metre-native** (`FEET_TO_METERS = 0.3048`). Both directions convert at the bridge:
- FDM → autoc multiplies by `0.3048`; autoc → FDM divides by `0.3048`.
- **Worked example — launch altitude:**
  ```
  crrc_main.cpp:  Altitude = launch.altitude + zLow + groundHeight       (all FEET)
                  zLow         =  0.125 ft  (hb1_streamer.xml <wheels units="0">)
                  groundHeight = -0.100 ft  (BuiltinSceneryDavis::getHeight())
      180.421 + 0.125 - 0.100 = 180.446 ft × 0.3048 = 54.99994 m  ≈  55.0 m (= -SIM_INITIAL_ALTITUDE)
  ```
  Both `crrcsim/autoc_config.xml` and `crrcsim/autoc_config-eval.xml` (and `autoc_config-manual.xml`) carry `<launch altitude="180.421">` (verified by `ArenaDatum.EveryCrrcsimLaunchAltitudeMatchesTheVirtualOrigin`).
- **Unit-free specific force:** `autoc/eval/specific_force.h` takes gravity in the caller's units so `(a_world - g_world) / g` is dimensionless in feet or metres.

---

## 8. INAV ↔ AutoC Interface Transform Summary

All transforms are applied once at the INAV ↔ Xiao boundary (`xiao/src/msplink.cpp`). Downstream code uses standard aerospace NED/FRD with RHR only.

| Signal | INAV Native Convention | AutoC Convention (Aerospace) | Boundary Transform (`msplink.cpp`) |
|---|---|---|---|
| Position XY | North+, East+ (NEU cm) | North+, East+ (NED m) | `* 0.01f` (`neuVectorToNedMeters`) |
| Position Z | **Up+** (NEU cm) | **Down+** (NED m) | **`* -0.01f`** (`neuVectorToNedMeters`) |
| Velocity XYZ | NEU cm/s | NED m/s | `(vx, vy, -vz) * 0.01f` |
| Quaternion | `q_{NWU ← FLU}` `(w, x, y, z)` | `q_{NED ← FRD}` `(w, x, y, z)` | **Proper 180° X-conj:** `(w, x, -y, -z)` (`inavQuatToAerospaceEB`) |
| Gyro `(p, q, r)` | FLU deg/s × 10 (`+roll` RWD, `+pitch` nose DOWN, `+yaw` nose LEFT) | FRD rad/s (`+p` RWD, `+q` nose UP, `+r` nose RIGHT) | `(g0, -g1, -g2) * (π / 1800)` |
| Accel `(ax, ay, az)` | FLU proper accel (milli-g, level `[0, 0, +1g]`) | FRD proper accel (g, level `[0, 0, -1g]`) | `(a0, -a1, -a2) * 0.001f` |
| Cmd roll (out) | MSP `2000 µs` = RWD (`ch[0]`, `map AETR`) | NN `out[1] = +1` = RWD | Direct: `1500 + roll * 500` |
| Cmd pitch (out) | MSP **`1000 µs`** = nose UP (`ch[1]`, `map AETR`) | NN `out[0] = +1` = nose UP | **Invert:** `1500 - pitch * 500` |
| Cmd throttle (out) | MSP `2000 µs` = full (`ch[2]`, `map AETR`) | NN `out[2] = +1` = full | Direct: `1500 + throttle * 500` |
| Mode (CH6) | `1500 µs` = pure ACRO (`ch[5]`) | Pure ACRO rate control | Constant `1500 µs` while engaged |

---

## 9. Sensor Processing, Filtering & Verified Hardware Tables

### 9.1 INAV Sensor Pipeline & Sim Filter Parity

```
Raw ADC → Zero calibration → Sensor alignment → Board alignment → LPF → Output (MSP / Blackbox / PID)
```

Board alignment (`align_board_roll/pitch/yaw`) runs at the raw sensor level (`gyro.c`, `acceleration.c`) BEFORE filtering and BEFORE IMU fusion, so `gyroADCf`, `accADCf`, and `orientation` arrive in airframe FLU frame regardless of board mounting.

**Filter parity (sim vs real, verified 044/045):**
- **Gyro:** Real INAV runs 250 Hz AA + **25 Hz PT1** (`gyro_main_lpf_hz = 25`) + 2D dynamic notch ≥ 30 Hz (`inav-hb1.cfg`). CRRCSim runs a **25 Hz PT1** at the 5 ms FDM sub-step (`sensor_lpf.h`), feeding both the NN craft inputs and (post-045 F-10) the `Cntrl_InavFwRate` ACRO inner loop.
- **Accel:** Real INAV runs **15 Hz BIQUAD** unconditionally (`acc_lpf_hz = 15, acc_lpf_type = BIQUAD`, `inav-hb1.cfg`, `acceleration.c`). CRRCSim runs a matching **15 Hz Butterworth biquad** at the 5 ms FDM sub-step (`sensor_lpf.h`).
- **NN input scaling:** Gyro slots divide by `kGyroScale_radps = 6.0f`; accel slots divide by `kAccelXScale_g = 2.0f` (`accel_x`), `kAccelYScale_g = 1.0f` (`accel_y`), and `kAccelScale_g = 8.0f` (`accel_z_*`, level flight `-1 g` reaches NN as `-0.125`).
- **⚠️ External compass alignment trap (F-02):** In INAV `sensors/compass.c`, `mag.dev.magAlign.useExternal` is `true` **only if at least one of `align_mag_roll/pitch/yaw` is non-zero**. Leaving all three `0` causes INAV to apply `applyBoardAlignment()` to the external GPS-puck QMC5883. Always set explicit non-zero external alignment (e.g., `align_mag_yaw = 3600` or measured external angles) on external compasses.

### 9.2 Verified Accelerometer Bench & Flight Measurements (2026-08-22)

Both bench (`MAMBAF722_2022A`, `align_board_roll = -16`) and flight (`MATEKF722MINI`, `align_board = 1700/0/900`) FCs were verified directly off USB VCP (`msp_state_probe.py`) and independently through Xiao firmware:

| Physical Attitude | Axis Pointing Up | INAV FLU (`acc.accADCf`, g) | Flight Article FRD (g) | Bench Article FRD (g) | Expected FRD (g) |
|---|---|---|---|---|---|
| Level | `+z` (FLU up) | `[0, 0, +1]` | `[+0.009, +0.038, -0.997]` | `[-0.011, -0.032, -0.997]` | `[0, 0, -1]` ✅ |
| Nose up 90° | `+x` (forward) | `[+1, 0, 0]` | `[+1.003, +0.048, -0.014]` | `[+0.998, -0.023, -0.091]` | `[+1, 0, 0]` ✅ |
| Right wing down 90° | `+y` (FLU left) | `[0, +1, 0]` | `[+0.029, -1.003, -0.043]` | `[+0.001, -1.000, +0.003]` | `[0, -1, 0]` ✅ |

*(Human-facing load factor `nz = -ACCEL_Z` is negated for reports only; the NN input is un-negated FRD `accel_z / 8.0`.)*

### 9.3 Verified Gyro & Quaternion Bench Measurements (2026-03-30 & 2026-04-19)

**Blackbox gyro & accel (`MAMBAF722_2022A`, near-identity alignment, 2026-03-30):**

| Physical Maneuver | `gyroADC[0]` (FLU) | `gyroADC[1]` (FLU) | `gyroADC[2]` (FLU) | `accSmooth` at Hold (FLU, `1G ≈ 2050`) |
|---|---|---|---|---|
| Level (start) | ~0 | ~0 | ~0 | `[~0, ~0, +2050]` |
| Roll right (RWD 90°) | **`+156`** | ~0 | ~0 | `[~0, +2060, ~0]` |
| Roll back level | **`-166`** | ~0 | ~0 | — |
| Pitch nose UP 90° | ~0 | **`-136`** | ~0 | `[+2050, ~0, ~0]` |
| Pitch back level | ~0 | **`+149`** | ~0 | — |
| Yaw right (N→E) | ~0 | ~0 | **`-113`** | `[~0, ~0, +2050]` |
| Yaw back (E→N) | ~0 | ~0 | **`+100`** | — |

**Quaternion poses (`inavQuatToAerospaceEB`, flight board `1700/0/900`, 2026-04-19):**

| Physical Orientation | INAV Raw (`q_{NWU←FLU}`) | Post-Boundary (`q_{NED←FRD}`) | Validates |
|---|---|---|---|
| Level, nose North | `[1, 0, 0, 0]` | `[1, 0, 0, 0]` | ✅ identity |
| Nose UP 30° | `[.97, 0, -.26, 0]` | `[.97, 0, +.26, 0]` | ✅ `+qy` = nose up |
| Nose DOWN 30° | `[.97, 0, +.25, 0]` | `[.97, 0, -.25, 0]` | ✅ `-qy` = nose down |
| Right wing down 30° | `[.97, +.26, 0, 0]` | `[.97, +.26, 0, 0]` | ✅ `+qx` = RWD |
| Right wing up 30° | `[.97, -.26, 0, 0]` | `[.97, -.26, 0, 0]` | ✅ `-qx` = RWU |
| Nose East 90° | `[.71, 0, 0, -.71]` | `[.71, 0, 0, +.71]` | ✅ `+qz` = N→E |
| Nose West 90° | `[.71, 0, 0, +.71]` | `[.71, 0, 0, -.71]` | ✅ `-qz` = N→W |
| Compound: nose up 30° + RWD 30° | `[.93, +.25, -.25, +.07]` *(ideal)* | `[.93, +.25, +.25, -.07]` | ✅ combined axes (`qy, qz` flipped) |
| Inverted (180° roll) | `[0, -1, 0, 0]` | `[0, -1, 0, 0]` | ✅ 180° roll (`q ≡ -q`) |

### 9.4 CRRCSim EOM01 Body Rates & Kinematics

LaRCSim / EOM01 (`crrcsim/src/mod_fdm/eom01/eom01.cpp`) stores body-frame angular rates in **aerospace FRD RHR** (rad/s) as `v_R_omega_body(0..2)` (`getOmegaBody()`):
- `v_R_omega_body(0)` = `p` (roll rate, rad/s, `+` = RWD)
- `v_R_omega_body(1)` = `q` (pitch rate, rad/s, `+` = nose UP — **opposite** INAV `gyroADC[1]`)
- `v_R_omega_body(2)` = `r` (yaw rate, rad/s, `+` = nose RIGHT — **opposite** INAV `gyroADC[2]`)

EOM01 integrates `q̇ = ½ q ⊗ ω_body` directly in NED/FRD and exposes `(e_0, e_1, e_2, e_3)` via `getQuatW/X/Y/Z()` with no transformation required at the CRRCSim bridge.

---

## 10. Ground Verification Protocol (Pre-Flight Bench Sign Checks)

Before flying any new build, board remount, or config change, verify **both** raw INAV signs and post-msplink Xiao/NN signs on the bench (motor disconnected / props off):

1. **Roll right (RWD):**
   - INAV `gyroADC[0]` **POSITIVE** (`+`)
   - Xiao post-msplink `gyrP` **POSITIVE** (`+`), `quat.x` **POSITIVE** (`+`)
   - Static 90° RWD hold: INAV `accSmooth[1]` **POSITIVE** (`+1G`), Xiao `acY` **NEGATIVE** (`-1 g`, NN `-0.125`)
2. **Pitch nose UP:**
   - INAV `gyroADC[1]` **NEGATIVE** (`-`) *(INAV Configurator also displays negative pitch for nose up)*
   - Xiao post-msplink `gyrQ` **POSITIVE** (`+`), `quat.y` **POSITIVE** (`+`)
   - Static 90° nose-up hold: INAV `accSmooth[0]` **POSITIVE** (`+1G`), Xiao `acX` **POSITIVE** (`+1 g`, NN `+0.125`)
3. **Yaw nose RIGHT (CW from above, N→E):**
   - INAV `gyroADC[2]` **NEGATIVE** (`-`)
   - Xiao post-msplink `gyrR` **POSITIVE** (`+`), `quat.z` **POSITIVE** (`+`)
4. **Level at rest (nose North):**
   - INAV `accSmooth[2]` **POSITIVE** (`+1G`), Xiao `acZ` **NEGATIVE** (`-1 g`, NN `-0.125`)
   - INAV Configurator shows near-zero roll/pitch/yaw; Xiao `quat ≈ [1, 0, 0, 0]`
5. **External compass alignment (F-02):**
   - Confirm at least one `align_mag_roll/pitch/yaw` is non-zero (`useExternal = true`) so board alignment is NOT double-applied to the external QMC5883.
   - Verify heading at N / E / S / W and under ±30° roll/pitch tilts stays accurate (< 5°).
6. **Control surface & throttle polarity (motor disconnected / restrained prop check):**
   - Command `+roll` (`out[1] > 0`, `ch[0] > 1500`): right elevon moves **UP**, left elevon moves **DOWN** (RWD).
   - Command `+pitch` (`out[0] > 0`, `ch[1] < 1500`): **both** elevons move **UP** (nose UP).
   - Command throttle `< -0.80` (`ch[2] < 1100`): motor stays **OFF** (`1000 µs`). Command throttle `≥ -0.80`: motor steps to idle (`1050 µs`) and rises smoothly to `2000 µs` at `+1.0`.
7. **Failsafe & escape (F-01 / RC9):**
   - With TX OFF during bench test, verify INAV asserts `FAILSAFE` and Xiao's `isFailsafe()` (via semantic flags in `MSP2_INAV_LOCAL_STATE`) immediately detects it and triggers `stopAutoc()` with neutral zero-rate / motor-off frames.
   - With TX ON, verify flipping **RC9 override OFF** immediately returns stick control to pilot regardless of Xiao state.

---

## 11. Quick Reference Summary Table

| Aspect | AutoC / NN / Xiao (post-boundary) | CRRCSim FDM (`EOM01`) | INAV Native (pre-boundary) |
|---|---|---|---|
| World frame | NED (m, m/s), virtual engage origin | NED (ft, ft/s), launch `180.421 ft` | NEU (cm, cm/s); AHRS world NWU |
| Body frame | FRD (`+x` fwd, `+y` right, `+z` down) | FRD | FLU (`+x` fwd, `+y` left, `+z` up) |
| Quaternion | Hamilton `(w,x,y,z)`, `v_w = q*v_b` | Direct from `EOM01` | `q_{NWU←FLU}` → `(w, x, -y, -z)` |
| Gyro `(p,q,r)` | FRD rad/s (`÷ 6.0` in NN), 25 Hz PT1 | FRD rad/s (`v_R_omega_body`), 25 Hz PT1 | FLU deg/s×10 (`gyroADCf`), 25 Hz PT1 + AA + notch |
| Accel `(ax,ay,az)` | FRD proper accel g (`ax÷2, ay÷1, az÷8` in NN), level `[0,0,-1]`, 15 Hz biquad | FRD proper accel g (`specific_force.h`), 15 Hz biquad | FLU proper accel milli-g (`accADCf`), level `[0,0,+1]`, 15 Hz biquad |
| Speed (`AIRSPEED`) | Frozen-wind estimated airspeed `‖v−w_snap‖ ÷ 15.5` (Layout v7) | Frozen-wind estimated airspeed `‖v−w_snap‖ ÷ 15.5` | `LOITER→AUTOC` wind latch (`pitot = NONE`) |
| Roll cmd (`out[1]`) | `[-1,+1]`, `+1` = RWD `360 °/s` (`rc_expo=65`) | `aileron = +roll/2` → ACRO `360 °/s` (`rc_expo=65`) | `ch[0] = 1500 + roll*500`, `roll_rate=36`, `rc_expo=65` |
| Pitch cmd (`out[0]`) | `[-1,+1]`, `+1` = nose UP `240 °/s` (`rc_expo=65`) | `elevator = -pitch/2` → ACRO `240 °/s` (`Cm_de=-0.63`, `+elev` = nose DOWN) | `ch[1] = 1500 - pitch*500`, `pitch_rate=24`, `fw_ff_pitch=50`, `rc_expo=65` |
| Throttle (`out[2]`) | `[-1,+1]`, `+1` = full | INAV-matched deadzone `< -0.80` OFF, `[0.05..1.0]` | `ch[2] = 1500 + thr*500`, `min_check=1100`, `idle=5%` |
| Mode / Override | Pure ACRO (`msp_override_channels=175`) | Pure ACRO (`Cntrl_InavFwRate`) | CH6+CH8 overridden (`175`); escape = RC9 OFF |
| Arena | `R = 70 m`, `+50 / -30 m` (80 m band), shared M1/M2 engage origin | Floor `25` / arm `55` / ceil `105` m AGL | Relative to engage (`resolveEngageArena`) |
