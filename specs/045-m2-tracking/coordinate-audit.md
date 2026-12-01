# End-to-End Coordinate, Unit, Polarity & Sim-vs-Real Parity Audit

**Date:** 2026-11-30  
**Scope:** Full autoc stack pre-045 M2 implementation — `docs/COORDINATE_CONVENTIONS.md`, `~/autoc` core & configs (`autoc*.ini`), `~/autoc/crrcsim` (`EOM01`/LaRCSim, `Cntrl_InavFwRate`, `autoc_config*.xml`, `models/hb1_streamer*.xml`), `~/autoc/xiao` firmware & configs (`inav-hb1.cfg`, `inav-bench.cfg`, `inav-hb1-art2.cfg`), and `~/inav` (`autoc` branch @ `1fc3b257c`).  
**Method:** Independent three-domain source/config audit (`sim-audit`, `flight-audit`, `autoc-audit`) cross-verified line-by-line against code and configs.

---

## 1. Executive Summary & Risk Scorecard

### Bottom Line
**Core flight control polarity and primary inertial/spatial frames are CLEAN and PARITY-MATCHED across CRRCSim and INAV/Xiao.** Roll, pitch, throttle signs, world NED / body FRD axes, quaternion handling (`q * v_body = v_world`, `q.inverse() * v_world = v_body`), gyro/accel FLU→FRD conversions, 25 Hz / 15 Hz sensor LPF cutoffs, arena engage-relative datum (`R=70 m`, `-30/+50 m`), and the 53-input M1 NN gather (compiled from the exact same `src/nn/evaluator.cc` on both desktop and Xiao with FNV-1a layout signature `static_assert`s) all agree end-to-end.

Two major cross-audit resolutions also clear longstanding confusion:
1. **Pitch ACRO `maxRate` IS matched at 240 °/s (`σ = 40.77 °/s`) on both sim and real flight hardware** (`crrcsim/models/hb1_streamer.xml:200` `maxRate="240"` and `xiao/inav-hb1.cfg:1918` `pitch_rate = 24`). Earlier fears of a 2× pitch rate gap came from **stale comments/defaults** (`hb1_streamer.xml:186-188` claiming "SIM-ONLY SO FAR", `include/autoc/control/inav_fw_rate.h:160` default `120.0`, `AGENTS.md` quoting `σ = 20.4 °/s`, `inputdev_autoc.h:78-79` quoting `430/300`).
2. **The `(w, x, -y, -z)` INAV→aerospace quaternion transform IS a proper SO(3) rotation and IS kinematically valid** (not a reflection). Reading `~/inav/src/main/flight/imu.c:148-159, 215-231` proves INAV's native quaternion is `q_{NWU ← FLU}`; conjugating by the unit quaternion `i = (0,1,0,0)` (a proper 180° X-axis rotation, `det = +1`) simultaneously maps `NWU→NED` and `FLU→FRD`, yielding `i ⊗ q ⊗ i⁻¹ = (w, x, -y, -z)` and `i ⊗ ω_FLU ⊗ i⁻¹ = (p, -q, -r)`, preserving both Hamilton composition and `dq'/dt = ½ q' ⊗ ω_FRD`.

However, the audit uncovered **1 critical flight-safety bug**, **3 high-severity bugs/risks** (including an external compass alignment hazard, dead IMU domain-randomization code, and pre-045 tracker `.ini` config drift), **2 medium-high masked sign/unit bugs in CRRCSim**, and several **sim-vs-real dynamics parity gaps** and **doc/diagnostic defects** that should be addressed before 045 M2 training and flight tests.

### Risk Scorecard

| Severity / Category | Count | Key Items |
|---|---:|---|
| **Critical Bugs (Flight Safety)** | 1 | **F-01:** `state.isFailsafe()` on Xiao can NEVER detect INAV failsafe (`BOXFAILSAFE` sits at bit 33, truncated off 32-bit `flightModeFlags`; bit 19 is `BOXPLANWPMISSION`). |
| **High Risk / Masked Hardware & Training Defects** | 3 | **F-02:** External QMC5883 compass in `xiao/inav-hb1.cfg` falls into on-board branch (`applyBoardAlignment` with `roll=1700, yaw=900`).<br>**F-03:** All 12 IMU imperfection craft-variation globals (`craftImuMisalign*`, `craftGyroScale*`, `craftAccelScale/Bias*`) are **dead code** in `crrcsim/`.<br>**F-04:** Pre-045 `.ini` drift: tracker & eval-visual `.ini` files silently drop 043/044 wind-envelope keys and inherit wrong `CraftCmQSigma` defaults (`0.6`/`0.32` vs `0.5`). |
| **Masked Inversions & Unit Bugs** | 3 | **F-05:** `crrc_main.cpp:258-260` inverts BOTH `entryNorthOffset` (+N moves South) and `entryAltOffset` (+Down moves Up), partially masked by symmetric M1 draws and a compensating negation in tracker mode.<br>**F-06:** Double `M_TO_FT` (3.28×) conversion on arena thermal wind drift (`windfield.cpp:580` → `arena_thermal.cpp:327`).<br>**F-07:** Stale `ENTRY_SAFE_ALT_MIN/MAX (+3/-80)` (`autoc.h:21-22`), stale `beaconLeft/RightMountY (±0.45)` (`config.h:346,349`), and dead `AccelScaleG` config knob (`config.h:249`). |
| **Sim-vs-Real Parity Gaps** | 6 | **F-08:** Real throttle has 10% deadzone `[-1.0, -0.80)`, +50 µs jump at `-0.80`, and compressed slope (`1472 µs` at `0.0`); sim is smooth `[0,1]` (and `craftThrustTau` is a no-op at nominal thrust scale).<br>**F-09:** Flight elevon `smix` (`±100` weights) clips combined roll+pitch `>500`; sim has independent surfaces (`inav-bench.cfg` uses `±50`).<br>**F-10:** `Cntrl_InavFwRate` filters `rateError` on P (filtering setpoint too) and omits 25 Hz gyro LPF from D/I; real INAV filters `gyroADCf` upstream of P, I, D (+ 2D dynamic notch).<br>**F-11:** `fdm_larcsim.cpp:200` unconditionally overwrites `CD_stall = 0.05` on reset (halving `hb1_streamer.xml`'s `0.10`).<br>**F-12:** `AIRSPEED`/`relVel` is 3D **groundspeed** on BOTH sim and real (parity-matched, but wind shifts perceived airspeed & `Es = h + v²/2g`).<br>**F-13:** M2 aux `SPAN_RATE` predictor (`fast_tanh ∈ [-1,+1]`) compared directly to unscaled `rad/s` closure rate; 1-tick stale orientation in Xiao `resetHistory()`; 5 ms `a_world`/`q` substep skew in sim. |
| **Renderer, Telemetry & Diagnostic Bugs** | 4 | **F-14:** Inverted pitch stick on Xiao playback (`renderer.cc:2650, 2874`) and missing 26×/16× unscaling in text Xiao loader (`renderer.cc:2490, 2507`).<br>**F-15:** `EvalResults::dump()` (`protocol.h:786-797`) prints `[yaw, pitch, roll]` labeled `orientRPY` with Eigen branch-flip hazard.<br>**F-16:** `capturePhysicsTrace` packs `[x,y,z,w]` scalar-last quat and swaps `(inputs->pitch, inputs->elevator)` into `(pitchCommand, rollCommand)`; `DebugSample` mixes slugs, ft/s, and `lbf × 0.3048`.<br>**F-17:** `inputdev_autoc.cpp:922` resets `inputs->pitch` (prop pitch) instead of `inputs->elevator`; `flight_log_format.h:312` comment swaps `(roll, pitch)` vs actual `[pitch, roll, throttle]`; `msplink.cpp:1074-1076` hardcodes `AETR` indices. |
| **Documentation Drift** | 9 items | `docs/COORDINATE_CONVENTIONS.md` has internal contradictions on `q_EB`/`q_BE` formula direction, a false "reflection / kinematically invalid" warning, inverted Ground Verification Protocol gyro signs, and pre-037/040/041/043/044 stale sections (see §4). |
| **Verified Clean Paths** | 10 chains | EOM01 kinematics, launch datum chain (0.06 mm agreement), FLU→FRD inertial boundary, shared NN gather + FNV-1a layout signature, roll/pitch ACRO polarity & 360/240 °/s rate parity, specific force math, arena & energy math, LaRCSim aero signs, servo v2 slew, M2 camera projection & identity-stable beacon ordering (see §6). |

---

## 2. End-to-End Signal Parity Matrix

### 2.1 Telemetry & NN Inputs (Layout v4: 53 M1 / 74 M2 slots, 20 Hz / 50 ms cadence)

**Shared conventions verified in code:**
- **World frame:** NED (`+X` North, `+Y` East, `+Z` Down), virtual origin at engage/arm (`SIM_INITIAL_ALTITUDE = -55.0f` m in sim, `aircraft_state.h:97`).
- **Body frame:** Aerospace FRD (`+x` forward, `+y` right, `+z` down), RHR (`+p` RWD, `+q` nose-up, `+r` nose-right).
- **Camera frame (M2):** FRD (`+x` optical axis, `+y` right, `+z` down).
- **Quaternion:** Unit Hamilton `(w, x, y, z)`, scalar-first. Vector operator: **`v_world = q * v_body`** (body→earth), **`v_body = q.inverse() * v_world`** (earth→body).
- **History lags:** Target/beacon `kNNHistoryLagsMsec = {800, 400, 200, 100, 50, 0}` ms (ticks `{16, 8, 4, 2, 1, 0}`, `nn_inputs.h:170`); craft `kNNCraftHistoryLagsMsec = {100, 50, 0}` ms (ticks `{2, 1, 0}`, `nn_inputs.h:193`).

| Signal / NN Slot(s) | Doc Convention (`COORDINATE_CONVENTIONS.md`) | CRRCSim + `autoc` | INAV + Xiao | Status / Risk |
|---|---|---|---|---|
| **Position (virtual)** (`AircraftState::position`) | Virtual NED (m), origin at engage (`:8-11, 324-371`) | `EOM01::v_P_CG_Rwy` (ft NED) × `0.3048` − `(0, 0, -55.0)` (`inputdev_autoc.cpp:963-965, 995`) | `nav->pos` (cm NEU, `fc_msp.c:676-678`) → `(x, y, -z)*0.01` − `test_origin_offset` (`msplink.cpp:283-290, 790, 1134`) | **CLEAN** (parity-matched). Note `entryNorthOffset` & `entryAltOffset` sign flips in sim init (**F-05**). |
| **Velocity 3D** (`AircraftState::velocity`) | NED (m/s) (`:17-20, 320`) | `EOM01::v_V_local_rel_ground` (ft/s NED) × `0.3048` (`inputdev_autoc.cpp:929-934, 993`) | `nav->vel` (cm/s NEU, GPS+IMU fused, `fc_msp.c:680-682`) → `(vx, vy, -vz)*0.01` (`msplink.cpp:283-290, 1126`) | **CLEAN** (both 3D NED ground velocity). |
| **M1 `target_x/y/z[0..5]`** (`0..17`) | Body FRD unit dir cosines (`:125-130`, formula `:127` wrong) | `q.inverse() * (rabbit - pos)` normalized; fallback `tangent_body` (`nn_input_computation.h:10-16`, `evaluator.cc:451-456`) | **Exact same compiled code** (`msplink.cpp:461`, `evaluator.cc:451-456`). *Minor:* 1-tick stale `q` in `resetHistory()` at engage (**F-13b**). | **CLEAN** (doc `:127` wrong; minor engage-tick lag in Xiao). |
| **M1 `dist[0..5]`** (`18..23`) | Unmentioned scaling in doc | Raw m ÷ `kTargetDistScale_m (26.0f)` (`evaluator.cc:462-464`) | **Exact same compiled code** (`evaluator.cc:462-464`, pinned by `static_assert`). | **CLEAN** (text log loader in `renderer.cc:2507` misses ×26 unscale, **F-14**). |
| **M1 `closing_rate`** (`24`) | Unmentioned in doc | `(dist_tm1 - dist_now) / 0.05s / 16.0f`, `+` approaching (`evaluator.cc:475-478`) | **Exact same compiled code** (`evaluator.cc:475-478`). | **CLEAN** (text log loader in `renderer.cc:2490` misses ×16 unscale, **F-14**). |
| **M2 `beacon_{l,r}_{x,y,cep}[0..5]`** (`0..35`) | Stale doc: NDC `[-1,+1]`, 100 ms, rectilinear (`:143-179, 204-216`) | Equidistant `f·θ` rad (`+x` right, `+y` down, `320×200 @ 0.304°/px`, `±0.849/±0.531` rad); CEP `[0,1]` / `1.5` sentinel; identity-stable port(`-y`)/stbd(`+y`) (`camera_projection.cc:174-232`, `tracker_tick_rule.cc:130-135`) | Not yet implemented on Xiao (045 M2 target; `#ifndef ARDUINO`). | **CLEAN in sim**; **DOC STALE** (NDC vs rad). Note `config.h:346,349` stale `±0.45 m` default (**F-07**). |
| **M2 `beacon_pair_span[0..5]`** (`36..41`) | Stale doc: NDC `[0,2.83]` (`:155`) | Great-circle `2·asin(half_chord)` rad; `0.0` if CEP ≥ 1.25 or `px_gap < 5.0` (`derived_features.h:114-126`, `tracker_tick_rule.cc:150-159`) | Not yet implemented on Xiao. | **CLEAN in sim**; **DOC STALE**. |
| **M2 `span_rate`** (`42`) | Stale doc: raw 1-tick NDC diff (`:156`) | `(span[5] - span[4]) / 0.05s` rad/s, `+` closing (`evaluator.cc:628`) | Not yet implemented on Xiao. | **CLEAN** as input; aux predictor `out[6]` clips at `±1` (**F-13a**). |
| **M2 `target_tilt_{sin,cos}`** (`43..44`) | `sin/cos(atan2(ry-ly, rx-lx))`, `+π/2` = 90° CW (`:157-158, 168-176`) | `compute_tilt`: planar atan2 on bearings; neutral `(0, 1)` if CEP-gated or `<1e-4 rad` (`derived_features.h:144-155`, `evaluator.cc:634-650`) | Not yet implemented on Xiao. | **CLEAN** (note planar bearing approximation at wide FOV is consistent with tilt definition). |
| **M2 `time_since_seen`** (`45`) | Missing from doc | `tanh(t_blind / 2.0f)` (`nn_inputs.h:127`, `evaluator.cc:653`) | Not yet implemented on Xiao. | **CLEAN**; **DOC MISSING**. |
| **`QUAT_W/X/Y/Z`** (M1 `25..28` / M2 `46..49`) | Hamilton `(w,x,y,z)`; doc contradicts self on `q_EB` vs `q_BE` & claims `(w,x,-y,-z)` invalid (`:56-106, 151`) | `EOM01::getQuatW/X/Y/Z()` direct (`inputdev_autoc.cpp:954, 960`); `q * v_b = v_w`, `q⁻¹ * v_w = v_b` | `INAV orientation` (`q_{NWU←FLU}`, `fc_msp.c:694`) → `inavQuatToAerospaceEB` `(w, x, -y, -z) = i ⊗ q ⊗ i⁻¹ = q_{NED←FRD}` (`msplink.cpp:305-308, 1127`) | **CLEAN in code** (exact SO(3) parity); **HIGH DOC DRIFT** + **F-02** compass alignment risk feeds AHRS yaw. |
| **`AIRSPEED`** (`29` / `50`) | Doc calls it "Chase airspeed" ÷ `13.0` (`:152, 182`) | `velocity_vector.norm() / 13.0f` — **3D groundspeed**, NOT `getVRelWind()` (`inputdev_autoc.cpp:941, 992`, `evaluator.cc:355`) | `velocity.norm() / 13.0f` (`pitot_hardware = NONE`, `inav-hb1.cfg:1390`, `msplink.cpp:1144, 1149`) — **3D groundspeed** | **PARITY-MATCHED** (both groundspeed), **MISNAMED** (**F-12**): wind shifts slot & `Es`. |
| **`GYRO_{P,Q,R}` + `_TM2/_TM1`** (`30..38` / `51..59`) | Doc stale: says "unscaled rad/s" (`:903-909`) and inverts protocol (`:645, 651-652`) | `EOM01::getOmegaBody()` (rad/s FRD RHR) → 25 Hz PT1 at 5 ms sub-step (`sensor_lpf.h:98,109`) → ÷ `6.0f` (`evaluator.cc:362-381`) | `gyro.gyroADCf` (deg/s FLU, post-board-align, 250 Hz AA + 25 Hz PT1 + 2D dyn notch) × 10 `int16` → `(p, -q, -r) * π/1800` → ÷ `6.0f` (`msplink.cpp:1158-1162`, `evaluator.cc:362-381`) | **CLEAN polarity & scale**; minor filter parity gap (2D dyn notch + 250 Hz AA on real; **F-03** dead IMU variation in sim). |
| **`ACCEL_X/Y` + `ACCEL_Z{_TM2,_TM1,}`** (`39..43` / `60..64`) | Body FRD proper accel (g), level `[0,0,-1]` (`:410-574`); doc stale saying sim unfiltered (`:565`) | `bodySpecificForce(a_world, q, g)` (unit-free FRD g) → 15 Hz Butterworth biquad at 5 ms (`sensor_lpf.h:99,110`) → ÷ `8.0f` (`evaluator.cc:382-391`) | `acc.accADCf` (g FLU, post-board-align, 15 Hz BIQUAD `inav-hb1.cfg:1362-1363`) × 1000 `int16` → `(ax, -ay, -az) * 0.001` → ÷ `8.0f` (`msplink.cpp:1173-1177`) | **CLEAN polarity, scale & 15 Hz biquad**; minor 5 ms `a_world`/`q` skew in sim (**F-13c**); dead `AccelScaleG` knob (**F-07**). |
| **`SPECIFIC_ENERGY`** (`44` / `65`) | `Es = h_hd + v²/2g` above 25 m deck (`:911-977`) | `writeCraftObservations` (`craft_observations.h:51-59`), `h_hd` from arena floor (`-30 m` below engage), ÷ `145.0f` (`evaluator.cc:395-396`) | **Exact same compiled code** (`msplink.cpp:478`, `resolveEngageArena` `down=30, up=50`, `nn_program_generated.cpp:403`) | **CLEAN** (uses groundspeed `v` on both sides, **F-12**). |
| **`BOUNDARY_CLOSURE_RATE`** (`45` / `66`) | Not in doc | `(p_x·v_x + p_y·v_y) / ‖p_xy‖ / 13.0f`, `+` outward (`craft_observations.h:42-46`, `evaluator.cc:399-400`) | **Exact same compiled code** (`msplink.cpp:478`, `evaluator.cc:399-400`) | **CLEAN**; **DOC MISSING**. |
| **`DIST_TO_BOUNDARY`** (`46` / `67`) | `tanh(d / 20.0)` along velocity ray (`:154, 183`) | `distanceToBoundary(pos, vel, arena)` → `tanh(d / 20.0f)` (`arena.cc:46-87`, `evaluator.cc:409-412`) | **Exact same compiled code** (`evaluator.cc:409-412`, `nnActiveArena()`) | **CLEAN**. |
| **`INWARD_BODY_X/Y/Z`** (`47..49` / `68..70`) | Not in doc | `q.inverse() * (-p_x/r, -p_y/r, 0)` (`arena.cc:89-103`, `evaluator.cc:415-420`) | **Exact same compiled code** (`evaluator.cc:415-420`) | **CLEAN**; **DOC MISSING**. |
| **`SCORE_GRAD_X/Y/Z`** (`50..52` / `71..73`) | Not in doc | M1: `q.inverse() * (∇score_world · streak)` → `ĝ·tanh(‖g‖/0.78f)` (`fitness_computer.cc:84-127`, `evaluator.cc:429-443`). M2: forced `0` (`tracker_stepper.cc:283`). | M1: **Exact same compiled code** (`msplink.cpp:523-524`, `evaluator.cc:429-443`). | **CLEAN**; **DOC MISSING**. |
| **Flight mode flags (`isArmed` / `isFailsafe`)** | Not in doc | N/A | `fc_msp.c:697-699` sends 32 bits of dynamic `packBoxModeFlags`; bit 0 = `BOXARM` (OK), **bit 19 = `BOXPLANWPMISSION`**, **`BOXFAILSAFE` = bit 33 (truncated!)** | **CRITICAL BUG (F-01)** — Xiao failsafe detection is dead. |

---

### 2.2 Commands & NN Outputs (Pitch-first NN vector `[0]=pitch, [1]=roll, [2]=throttle`)

| Signal / Channel | Doc Convention (`COORDINATE_CONVENTIONS.md`) | CRRCSim + `autoc` | INAV + Xiao | Status / Risk |
|---|---|---|---|---|
| **Roll Command** (`out[1]`, `[-1, +1]`, `+1` = RWD) | Stale: surface deflection `roll/2` (`:225, 316, 403`) | `inputs->aileron = +roll/2` (`inputdev_autoc.cpp:1663`) → `Cntrl_InavFwRate` `rollCmd = +2·aileron` × `maxRate=360 °/s` (`hb1_streamer.xml:182`, `σ=61.15 °/s`) → `outRoll/500 * 0.5` → 50 Hz servo latch + slew → `Cl_da = +0.0633` → **`+p` (RWD)** | `1500 + roll*500` on `ch[0]` (`msplink.cpp:1205, 1074`) → `map AETR` `ROLL` → `rcCmd ∈ [-500,+500]` → `roll_rate=36` (**360 °/s**, `σ=61.15 °/s`, `kP=15/31, kI=3/4, kD=7/1905, kFF=50/31`) → `smix 0/2 (-100)` → elevons → **`+gyro[0]` (RWD)** | **CLEAN polarity, gains & maxRate (360 °/s)**; minor LPF placement (**F-10**) & elevon clipping (**F-09**). |
| **Pitch Command** (`out[0]`, `[-1, +1]`, `+1` = nose UP) | Stale & inverted prose: says `+elevator = nose up` (`:223-224, 315, 404`) | `inputs->elevator = -pitch/2` (`inputdev_autoc.cpp:1662`) → `Cntrl_InavFwRate` `pitchCmd = -2·elevator` × **`maxRate=240 °/s`** (`hb1_streamer.xml:200`, **`σ=40.77 °/s`**) → `-outPitch/500 * 0.5` → 50 Hz servo latch + slew → `Cm_de = -0.36` (`-elev → +Cm`) → **`+q` (nose UP)** | **`1500 - pitch*500`** on `ch[1]` (`msplink.cpp:1212, 1075`) → `map AETR` `PITCH` → `rcCmd = -500` for `+1` → `pitch_rate=24` (**`-240 °/s` in INAV FLU**, **`σ=40.77 °/s`**, `kP=15/31, kI=5/4, kD=5/1905, kFF=70/31`) → `smix 1 (+100) / smix 3 (-100)` → elevons UP → **`-gyro[1]` (nose UP)** | **CLEAN polarity, gains & maxRate (240 °/s MATCHED!)**; stale comments/defaults; LPF placement (**F-10**), elevon clipping (**F-09**), renderer playback inverted (**F-14**). |
| **Throttle Command** (`out[2]`, `[-1, +1]`, `+1` = full) | Direct: `(thr/2)+0.5` sim, `1500+thr*500` MSP (`:226-227, 230, 317, 405`) | `inputs->throttle = thr/2 + 0.5 ∈ [0.0, 1.0]` (`inputdev_autoc.cpp:1664`) → bypasses `Cntrl_InavFwRate` & servo latch → `Engine_DCM` `THR_P_S = 3.0/s` ramp → `+F_X` fwd thrust, `rot=+1` `-X` left-roll torque | `1500 + thr*500` on `ch[2]` (`msplink.cpp:1219, 1076`) → `min_check=1100` + `motorstop_on_low=ON` + `throttle_idle=5%` → **`[-1.0, -0.80)` = motor OFF (`1000 µs`)**, **+50 µs jump at `-0.80`**, linear `1050..2000 µs` (`thr=0 → 1472 µs`) | **MEDIUM PARITY GAP (F-08)**: deadzone + step + slope compression on real craft; `craftThrustTau` no-op in sim. |
| **Yaw / Rudder** | Neutral (`:231`) | Forced `rudder = 0.0f` (`cntrl_inavfwrate.cpp:92`); `Cl_dr=Cn_dr=CY_dr=0` | `ch[3] = 1500` (`msplink.cpp:619`), no rudder in `smix` | **CLEAN**. |
| **Mode / Override (CH6 / CH9)** | Missing from doc | Always runs `Cntrl_InavFwRate` (pure ACRO rate, no attitude term) | `ch[5] = 1500` (`msplink.cpp:1101`, `msp_override_channels=47`) → mid-band between MANUAL (`900-1200`) and ANGLE (`1800-2100`) = **pure ACRO**. Escape = RC9 (`aux 6 50 4`, `BOXMSPRCOVERRIDE`). | **CLEAN** (hardcoded `AETR` index coupling noted in **F-17**). |
| **M2 Aux Predictor** (`out[3..6]`) | Missing from doc | `out[3..5]` = pred span (+50/100/150 ms) vs `span` (rad); `out[6]` = pred `span_rate` (`fast_tanh ∈ [-1,+1]`) vs unscaled `rad/s` (`fitness_decomposition.cc:84-98`) | Not actuated (training-only aux head) | **RANGE-CLIPPING BUG (F-13a)** on `out[6]`. |

---

## 3. Detailed Findings & Remediations

### F-01 [CRITICAL — Flight Safety]: `state.isFailsafe()` on Xiao Can Never Detect INAV Failsafe

- **Files & Lines:**
  - `~/inav/src/main/fc/fc_msp.c:697-699`
  - `~/inav/src/main/fc/fc_msp_box.c:185-326, 470-474`
  - `xiao/include/MSP.h:96` (`MSP_MODE_FAILSAFE = 19`), `xiao/include/state.h:27`
  - `xiao/src/msplink.cpp:390-404, 719, 743`
  - `xiao/include/main.h:44` (`MSP_MODE_MSPRCOVERRIDE = 30`)
- **Mechanism:** `MSP2_INAV_LOCAL_STATE` (`fc_msp.c:697-699`) calls `packBoxModeFlags(&mspBoxModeFlags)` and serializes only the **first 4 bytes (bits 0..31)** into `flightModeFlags`. Unlike static Cleanflight bit constants, INAV's `packBoxModeFlags` packs bits in **dynamic `initActiveBoxIds()` registration order** (`fc_msp_box.c:470-474`). Tracing `initActiveBoxIds()` (`fc_msp_box.c:191-326`) on `MATEKF722MINI` with `xiao/inav-hb1.cfg` (note `mixer_profile 2` has `platform_type = MULTIROTOR` at line 2228, activating `platformTypeConfigured(PLATFORM_MULTIROTOR)`):
  - Bit 0 = `BOXARM` (matches `MSP_MODE_ARM = 0` only because `BOXARM` is always registered first).
  - **Bit 19** (`MSP_MODE_FAILSAFE` checked by `state.isFailsafe()`) is actually **`BOXPLANWPMISSION`**.
  - **`BOXFAILSAFE` lands at bit 33** (after `BOXOSD` at 31 and `BOXBLACKBOX` at 32) — **completely truncated off the 32-bit wire field**.
- **Why it still flies / Masking:** Normal RC flights do not trigger failsafe, and arming (`bit 0`) works, so the broken failsafe check has never fired falsely or been caught on the bench. On a real RX failsafe, Xiao will **not** detect failsafe via `isFailsafe()` (it relies solely on INAV's own failsafe overriding MSP).
- **Remediation:** Do NOT rely on dynamic `packBoxModeFlags` bit positions in `MSP2_INAV_LOCAL_STATE`. Either (a) send explicit semantic status bits (e.g., `ARMING_FLAG(ARMED)`, `failsafeIsActive()`, `FLIGHT_MODE(ANGLE_MODE)`, `IS_RC_MODE_ACTIVE(BOXMSPRCOVERRIDE)`) in a dedicated `uint32` flags word in `MSP2_INAV_LOCAL_STATE` (versioned / clean contract), or (b) send the full `boxBitmask_t` and resolve `BOXFAILSAFE` via `MSP_BOXIDS` at boot. Option (a) is far simpler, deterministic, and immune to mixer-profile/feature shifts.

---

### F-02 [HIGH — Masked Hardware Alignment Coincidence]: External QMC5883 Compass on `inav-hb1.cfg` Uses On-Board Alignment Branch

- **Files & Lines:**
  - `xiao/inav-hb1.cfg:1375-1387` (`align_mag = CW0`, `mag_hardware = QMC5883`, `align_mag_roll/pitch/yaw = 0`)
  - `xiao/inav-hb1.cfg:1432-1434` (`align_board_roll = 1700`, `align_board_pitch = 0`, `align_board_yaw = 900`)
  - `~/inav/src/main/sensors/compass.c:312-332, 470-485`
  - `xiao/inav-hb1-art2-NOTES.md:17-37` (same bug already documented for Article 2)
- **Mechanism:** In `sensors/compass.c:312-326`, INAV sets `mag.dev.magAlign.useExternal = true` **only if at least one of `align_mag_roll/pitch/yaw` is non-zero**. Because `inav-hb1.cfg:1385-1387` leaves all three at `0`, `useExternal` is `false`, so `compassUpdate()` (`:480-484`) executes the **on-board compass path**: `applySensorAlignment(CW0)` followed by **`applyBoardAlignment()` (`roll=1700, pitch=0, yaw=900`)**. `MATEKF722MINI` has no onboard compass (`target.h:69-71`).
- **Why it still flies / Masking:** Either the external GPS-puck QMC5883 happens to sit inverted such that `roll=1700 + yaw=900` approximates its physical orientation (while silently baking in a **10° roll tilt** from `1700` vs `1800`!), or GPS course-over-ground yaw fusion (`ahrs_gps_yaw_weight = 100`) overpowers the compass once moving — creating heading drift on launch/slow turns that directly rotates `QUAT_W/X/Y/Z` and `q.inverse()` target/camera projections.
- **Remediation:** Verify physical compass heading on Article 1 (`hb1`) on the bench (compare INAV heading vs magnetic compass across N/E/S/W and roll/pitch tilts) and switch to explicit external alignment (`align_mag_yaw = 3600` or the measured external angles, matching `inav-hb1-art2-NOTES.md:17-33`). Also verify Article 2 has `set align_mag_yaw = 3600` applied on hardware.

---

### F-03 [HIGH — Silent Dead Domain Randomization]: All 12 IMU Imperfection Craft Variations Are Dead Code in CRRCSim

- **Files & Lines:**
  - `crrcsim/src/global.h:140-151`, `crrcsim/src/global.cpp:95-106`
  - `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp:619-630` (writes all 12 globals)
  - `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp:1701-1718` (`rawImuSample()` — never reads them)
- **Mechanism:** `inputdev_autoc.cpp:619-630` faithfully copies `craftImuMisalignRoll/Pitch/Yaw`, `craftGyroScaleX/Y/Z`, `craftAccelScaleX/Y/Z`, and `craftAccelBiasX/Y/Z` from `activeScenario` into `Global::*`, **and nothing in `crrcsim/` ever reads any of those 12 globals** (verified by full-tree grep). Neither `rawImuSample()`, `sensorSubstep()`, `getInputData()`, nor `Cntrl_InavFwRate::Calc()` applies them.
- **Impact / Masking:** Training runs configured with `CraftImuMisalignSigma`, `CraftGyroScaleSigma`, `CraftAccelScaleSigma`, or `CraftAccelBiasSigma` record non-zero draws in `ScenarioMetadata` while simulating a **100% ideal, zero-bias, perfectly aligned IMU**. Especially risky moving into 045 M2 where camera-to-IMU mount misalignment and accel/gyro biases matter.
- **Remediation:** Either wire the 12 `Global::craft*` IMU perturbation transforms into `rawImuSample()` (rotating `gyroRadS` and `specificForceG` by the misalignment quaternion, then applying per-axis scale and accel bias before `fcSensors_->step()` — and also decide whether `Cntrl_InavFwRate` sees the perturbed gyro as the real FC does!) with a unit test asserting non-zero output shift, OR remove the dead parameters if intentionally unused.

---

### F-04 [HIGH — Pre-045 Config Drift]: Sibling `.ini` Files Silently Drop 043/044 Wind Envelope & Inherit Wrong `CraftCmQSigma`

- **Files & Lines:**
  - `autoc.ini`, `autoc-eval.ini` (current 044 baseline)
  - `autoc-tracker.ini`, `autoc-eval-tracker.ini`, `autoc-eval-tracker-visual.ini` (M2 configs)
  - `autoc-eval-visual.ini`, `autoc-basic-m1.ini`, `autoc-basic-m1-eval.ini`
  - `include/autoc/util/config.h:214-219, 271`
- **Mechanism:**
  1. All 3 tracker `.ini` files (and `autoc-basic-m1*.ini`) set `EnableCraftVariations = 1` but **omit** `CraftCmQSigma`, `CraftClPSigma`, `CraftImuMisalignSigma`, `CraftGyroScaleSigma`, `CraftAccelScaleSigma`, `CraftAccelBiasSigma` — silently falling back to `config.h:214-219` defaults where **`CraftCmQSigma = 0.6`** (vs `autoc.ini`'s **`0.5`**, causing heavier clamping against `[-3.5, -1.0]`).
  2. All 043 t4 wind-envelope keys (`WindSpeedMin/MaxMps=0..8`, `WindTurbIntensityMin/Max=0.5..2.0`, `WindGustLengthScaleMin/Max=0.25..1.0`, `ThermalStrengthScaleMin/Max=0.5..1.5`, `ThermalCountMax=8`) exist **only** in `autoc.ini` and `autoc-eval.ini` — they are absent (OFF) in all 3 tracker `.ini` files and `autoc-eval-visual.ini`.
  3. `autoc-eval-visual.ini` has stale `CraftCmQSigma=0.32`, `WindDirectionSigma=45` (vs `60`), `VariationRampStep=0` (vs `40`), `OobCrashPenaltyWeight=0.0` (vs `10.0`), and omits `LexicaseEpsilonMode` (defaults `"constant"` vs `"mad"`), `AeroStandardPath3` (defaults `"fortyFive"` vs `"randomA"`), and `CraftClPSigma`.
  4. Tracker `.ini` files still point `TrackerSourceRun` to pre-044 dmps (will fail-loud on schema v6), and `autoc-eval-tracker-visual.ini` omits `EnablePredictorHead` (`0` vs `1` in `autoc-tracker.ini`).
- **Remediation:** Sync all 043/044 craft-variation, wind-envelope, and lexicase keys across `autoc-tracker.ini`, `autoc-eval-tracker.ini`, `autoc-eval-tracker-visual.ini`, and `autoc-eval-visual.ini` before starting 045 M2 training, and update `tests/ini_pair_consistency_tests.cc` (removing dead `EnableEnvelopeInputs` at `:82` and asserting key parity on active 043/044 keys).

---

### F-05 [MEDIUM-HIGH — Masked Sign Inversions]: `entryNorthOffset` & `entryAltOffset` Both Negated in `crrc_main.cpp`

- **Files & Lines:**
  - `include/autoc/rpc/scenario_metadata.h:51-53`, `include/autoc/eval/variation_generator.h:63-65`, `crrcsim/src/global.h:99-101` (define NED: `+N` North, `+E` East, `+Alt` Down)
  - `crrcsim/src/crrc_main.cpp:257-260, 277-279`
  - `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp:567-583`
- **Math / Sign Trace:**
  - `fdm_larcsim.cpp:181` & `eom01.cpp:405` map `posX → v_P_CG_Rwy(0)` (**+North**), `posY → (1)` (**+East**), and `posZ = -Altitude → (2)` (**+Down**).
  - Yet `crrc_main.cpp:258-260` computes:
    ```cpp
    posX += -Global::entryNorthOffset;   // +entryNorthOffset moves SOUTH (-X)!
    posY +=  Global::entryEastOffset;    // +entryEastOffset moves EAST (+Y) [OK]
    Altitude += Global::entryAltOffset;  // +entryAltOffset increases Altitude → moves UP (-Z)!
    ```
    (Line 257's comment `"crrcsim uses -Z for North"` conflated OpenGL scenery axes with EOM01's NED `posX`.)
- **Why it still flies / Masking:**
  - In M1, `entryNorthOffset` and `entryAltOffset` are symmetric zero-mean Gaussian draws (and `EntryPositionAltSigma = 0.0` in all `.ini` files), so negating them produces an identical distribution.
  - In tracker mode, `inputdev_autoc.cpp:567-577` adds a **compensating negation** (`trackerInitBiasNorth_m = -1.5 * init_.trailDistance`) specifically to undo `crrc_main.cpp:258`!
  - **Hazard:** Any asymmetric NED offset (e.g., 045 M2 launch geometry) or offline check comparing `ScenarioMetadata.entryNorthOffset`/`entryAltOffset` against tick-0 `AircraftState.position` sees inverted X and Z.
- **Remediation:** Fix `crrc_main.cpp:258` to `posX += Global::entryNorthOffset;` and `:260` to `Altitude -= Global::entryAltOffset;` (so `+entryAltOffset` = +Down NED, matching `scenario_metadata.h`), remove the compensating minus sign at `inputdev_autoc.cpp:576`, and add a contract test asserting tick-0 `AircraftState.position` matches `(entryNorthOffset, entryEastOffset, entryAltOffset)` in sign and magnitude.

---

### F-06 [MEDIUM-HIGH — Double Unit Conversion]: Arena Thermal Wind Drift Multiplied by `M_TO_FT` Twice (3.28× Fast)

- **Files & Lines:**
  - `crrcsim/src/mod_windfield/windfield.cpp:566, 580`
  - `crrcsim/src/mod_windfield/arena_thermal.cpp:319-330`
- **Mechanism:** `cfg->wind->getVelocity()` is stored and used throughout CRRCSim in **ft/s** (`config.cpp:251`, `crrc_builtin_scenery.cpp:739`, `inputdev_autoc.cpp:676,689`). `windfield.cpp:580` passes `flWindVel` (already ft/s) to `g_arenaThermalField->update(flDeltaT, flWindVel, effectiveWindDir)`. `arena_thermal.cpp:326-327` assumes `wind_vel` is in m/s (`// wind_vel is in m/s from config, convert to ft/s`) and multiplies by `M_TO_FT (3.28084)` **a second time**.
- **Impact:** Arena thermals drift across the flight arena at **3.28×** the actual ambient wind speed (e.g., 12 m/s drift in a 3.66 m/s breeze).
- **Remediation:** Remove `* M_TO_FT` in `arena_thermal.cpp:327` (rename parameter `wind_vel_ftps` to make the unit explicit).

---

### F-07 [MEDIUM — Masked Dead/Stale Constants]: `AccelScaleG` Dead Knob, Stale `beaconMountY` Default, Stale `ENTRY_SAFE_ALT` Clamps

- **Files & Lines:**
  1. `include/autoc/util/config.h:249`, `src/autoc.cc:172, 1052`, `src/nn/evaluator.cc:382-391`: `AccelScaleG = 8.0` is parsed from `.ini` and stamped into `RecordedRunConfig` and `WorkerInit`, but `evaluator.cc` uses compile-time `kAccelScale_g = 8.0f` and `config.cc` never validates `cfg.accelScaleG == kAccelScale_g`. Changing `AccelScaleG` in `.ini` silently corrupts `RecordedRunConfig` and downstream analytics while the NN stays on `8.0f`.
  2. `include/autoc/util/config.h:346, 349` vs `include/autoc/eval/beacon_config.h:33-34`: `config.h` defaults `beaconLeftMountY = -0.45`, `beaconRightMountY = +0.45` (0.90 m retired span) instead of measured `±0.386` (0.772 m). Masked because all 3 tracker `.ini` files override it; omitting the keys injects a **+16.6% range bias**.
  3. `include/autoc/autoc.h:21-22`, `include/autoc/eval/scenario_meta_apply.h:47-49`: `ENTRY_SAFE_ALT_MIN = +3.0f`, `ENTRY_SAFE_ALT_MAX = -80.0f` are stale from `SIM_INITIAL_ALTITUDE = -25 m`. Against the current `-55 m` / `[25, 105] m AGL` arena (`+50 m up / -30 m down`), `-80.0f` allows spawning at **135 m AGL** (30 m above ceiling → instant egress) while `+3.0f` clips downward entry offsets to 3 m despite 30 m floor clearance. Masked because `EntryPositionAltSigma = 0.0` in all `.ini` files.
- **Remediation:** Validate `cfg.accelScaleG == kAccelScale_g` (fail-loud in `config.cc`), update `config.h:346,349` defaults to `±0.386` (sourced from `kBeaconMountY`), and derive entry altitude clamps from the active `FlightArena` (`floor_agl_m` / `ceiling_agl_m` + margin) instead of hardcoded constants in `autoc.h`.

---

### F-08 [MEDIUM — Sim-vs-Real Parity]: Throttle Deadzone, +50 µs Step Jump & Slope Compression on Real Craft (+ Dead `craftThrustTau` in Sim)

- **Files & Lines:**
  - Real: `xiao/inav-hb1.cfg:1394` (`min_check = 1100`), `:2204` (`motorstop_on_low = ON`), `:2259` (`throttle_idle = 5.000`), `~/inav/src/main/fc/rc_controls.c:122, 134-141`, `~/inav/src/main/flight/mixer.c:111, 256-257, 509-515, 683, 702`
  - Sim: `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp:1664`, `crrcsim/src/mod_fdm/power/engine_dcm.cpp:30, 144`, `crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.cpp:730-747`
- **Trace:**
  - **Real craft:** Xiao sends `ch[2] = 1500 + thr * 500 ∈ [1000, 2000] µs`. Because `min_check = 1100` and `motorstop_on_low = ON`:
    - For `thr ∈ [-1.0, -0.80)` (`1000..1099 µs`): `getMotorStatus()` returns `MOTOR_STOPPED_USER` → **`motor[0] = 1000 µs` (motor OFF)** — a 10% deadzone.
    - At `thr = -0.80` (`1100 µs`): motor **steps +50 µs** to `throttleIdleValue = 1050 µs` (`5%`).
    - For `thr ∈ [-0.80, +1.0]` (`1100..2000 µs`): `rcLookupThrottle` maps linearly to `1050..2000 µs` (slope `950/900 = 1.0556×`; `thr = 0.0` produces **`1472 µs`**, not `1500 µs`).
  - **Sim:** Smooth linear `thr/2 + 0.5 ∈ [0.0, 1.0]` into `Engine_DCM` (`THR_P_S = 3.0/s` ramp). In addition, `fdm_larcsim.cpp:730-747` relaxes `thrustStateScale` toward the per-scenario constant `Global::craftThrustScale` (not commanded throttle!) with `dt / thrustTau` — so when `craftThrustScale == 1.0`, `thrustStateScale ≡ 1.0` forever and `craftThrustTau` has **zero effect on throttle transients**.
- **Remediation:** Decide whether to match INAV's `min_check`/`throttle_idle` curve in CRRCSim (or adjust Xiao's `convertThrottleToMSPChannel` / INAV `motorstop_on_low` if idle-spin is desired), and fix `fdm_larcsim.cpp:730-747` if `craftThrustTau` is intended to lag throttle/thrust transients rather than only the constant scenario scale factor.

---

### F-09 [MEDIUM — Sim-vs-Real Parity]: Elevon `smix` Saturation (`±100` Weights) on Flight vs Uncoupled Surfaces in Sim

- **Files & Lines:**
  - `xiao/inav-hb1.cfg:2219-2222` (`smix 0..3` all `±100` weight) vs `xiao/inav-bench.cfg:2220-2223` (`±50` weight)
  - `~/inav/src/main/flight/servos.c:429-460` (`constrain(..., -500, +500)`)
  - `crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.cpp:85-88` (independent `aileron` and `elevator` clamps `[-0.5, +0.5]`)
- **Mechanism:** On the flight aircraft (`inav-hb1.cfg`), each elevon receives `±1.0 * axisPID[ROLL] ± 1.0 * axisPID[PITCH]`, clipped to `±500`. Whenever `|axisPID[ROLL]| + |axisPID[PITCH]| > 500` (e.g., 50% roll + 50% pitch), one elevon saturates and roll/pitch cross-couple. In CRRCSim, `aileron` and `elevator` are independent surfaces clamped separately to `±0.5`, so full roll + full pitch never clips.
- **Remediation:** Model elevon mixer saturation in `Cntrl_InavFwRate` (or `fdm_larcsim` servo stage): `left = clamp(elev + ail, -0.5, 0.5)`, `right = clamp(elev - ail, -0.5, 0.5)`, recovering effective `elev = 0.5*(left+right)`, `ail = 0.5*(left-right)`. This is a 4-line addition with immediate high-maneuver parity benefit.

---

### F-10 [MEDIUM — Sim-vs-Real Parity]: `Cntrl_InavFwRate` LPF Placement vs Real INAV ACRO Loop

- **Files & Lines:**
  - Sim: `include/autoc/control/inav_fw_rate.h:130-149`, `crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.cpp:64, 76-79`
  - Real: `~/inav/src/main/sensors/gyro.c:435-513, 555-568`, `~/inav/src/main/flight/pid.c:791-843`, `xiao/inav-hb1.cfg:1330, 1335-1338, 1401, 1487`
- **Mechanism:**
  - Real INAV filters `gyroADCf` **once upstream** (250 Hz AA + 25 Hz PT1 + 2D dynamic notch ≥30 Hz), then feeds that filtered `gyroADCf` into **all three** of P, I, and D (while setpoint is unfiltered except for 250 Hz PT3 RC smoothing + `deadband = 2`).
  - `Cntrl_InavFwRate::Calc` feeds raw unfiltered `fdm->getPQR()` into `inavFwRateStep()`, where `gyroLpfHz = 25` filters `pRaw = (rateTarget - gyroRateDps) * kP` (low-pass filtering **setpoint steps** on P!), while **D-term and I-term see unfiltered raw FDM gyro** (missing ~6.4 ms of 25 Hz PT1 lag on D).
- **Remediation:** Feed the 25 Hz PT1-filtered gyro (`fcSensors_->gyro()`, already computed at 5 ms sub-step in `inputdev_autoc.cpp:1731` — or an internal gyro PT1 in `inavFwRateStep`) into `rateError` and `dRaw` instead of filtering `pRaw`. This aligns P, I, D phase lag with INAV and removes artificial setpoint smoothing on P.

---

### F-11 [MEDIUM — Sim Physics Bug]: `CD_stall` Unconditionally Overwritten to `0.05` on Every Reset

- **Files & Lines:**
  - `crrcsim/models/hb1_streamer.xml:89` (`CD_stall="0.10"`)
  - `crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.cpp:486` (loads `0.10` from XML) vs `:200` (`CD_stall = 0.05;` inside `initAirplaneState()`)
- **Mechanism:** Every scenario reset calls `initAirplaneState()`, which unconditionally overwrites the XML-configured `CD_stall = 0.10` with hardcoded `0.05`, silently halving post-stall drag penalty.
- **Remediation:** Remove `CD_stall = 0.05;` from `initAirplaneState()` (keep XML default in the constructor / `LoadFromXML`).

---

### F-12 [MEDIUM — Semantic / Naming Risk]: `AIRSPEED` / `relVel` Is 3D Groundspeed on BOTH Sim & Real

- **Files & Lines:**
  - Sim: `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp:929-945, 992` (`velocity_vector.norm()`, NOT `eom01->getVRelWind()`)
  - Real: `xiao/inav-hb1.cfg:1390` (`pitot_hardware = NONE`), `xiao/src/msplink.cpp:1144, 1149` (`velocity.norm()`)
  - Shared: `src/nn/evaluator.cc:355` (`out.airspeed = relVel / 13.0f`), `include/autoc/eval/craft_observations.h:56` (`specificEnergy` uses `relVel`)
- **Assessment:** **Sim and real are parity-matched** (both feed 3D NED groundspeed magnitude `‖v_ground‖`). However, labeling the slot `AIRSPEED` and feeding groundspeed into `Es = h_hd + v²/2g` means ambient wind (`3.66 m/s` base in `autoc_config.xml:100`, up to `8 m/s` in 043 t4) causes groundspeed to differ from aerodynamic airspeed by ±28–60% upwind vs downwind. Because sim trains with wind variations on groundspeed too, the NN sees the same distribution, **but** any future pitot addition or wind-relative energy calculation must not assume `relVel` is true airspeed.
- **Remediation:** Document explicitly in `docs/COORDINATE_CONVENTIONS.md` and `nn_inputs.h` that `AIRSPEED` / `relVel` is **3D groundspeed** (`‖v_NED‖`), not pitot airspeed, so future hardware/M2 work does not accidentally feed pitot airspeed on one side while the other remains groundspeed.

---

### F-13 [LOW–MEDIUM — Subtle Edge-Case / Range / Timing Bugs]

1. **F-13a — M2 Aux `SPAN_RATE` predictor range clipping (`src/eval/fitness_decomposition.cc:93-98`, `include/autoc/nn/nn_inputs.h:143-150`):**  
   Aux output `out[6]` passes through `fast_tanh ∈ [-1, +1]`, yet `computeSpanPredictionError()` compares it directly against unscaled `realRate = (span[t+1] - span[t]) / 0.05` in `rad/s`. Close-in closure (`<3 m`) and beacon visibility transitions easily exceed `±1 rad/s`, making true `realRate` mathematically unreachable by `tanh`. (Also `:33` comment still says `NDC/s`.)  
   *Remediation:* Scale `realRate` by a fixed constant (e.g., `kSpanRatePredScale_radps`) or apply `tanh(realRate / scale)` to the target before computing MAE.
2. **F-13b — 1-tick stale orientation in Xiao `resetHistory()` at engage (`xiao/src/msplink.cpp:893-906` vs `:947`):**  
   Line 893 updates `aircraft_state.setPosition(...)` before calling `resetHistory()` to avoid the 162–210 m raw-origin bug, **but `convertMSPStateToAircraftState()` (which updates `orientation`) does not run until line 947**. Thus `resetHistory()` pre-fills the 5 historical direction-cosine slots (`-800..-50 ms`) with the previous tick's (50 ms stale) quaternion.  
   *Remediation:* Call `aircraft_state.setOrientation(neuQuaternionToNed(state.autoc_state.q))` alongside `setPosition()` before `resetHistory()`.
3. **F-13c — 1-substep (5 ms) timestamp skew in sim `bodySpecificForce` (`crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.cpp:270, 289, 397`):**  
   `autoc_sensor_substep(dt)` runs at `:289` after `ls_step(dt)` updates `q(t)` and `omega(t)` but before `ls_accel()` at `:397` updates `v_V_dot_local(t)`. Thus `rawImuSample()` rotates `a_world(t - 5 ms)` by `q(t)`.  
   *Remediation:* Move `autoc_sensor_substep(dt)` after `ls_accel()` (or sample `q` consistently with `a_world`).

---

### F-14 [MEDIUM — Renderer / Playback Bugs]: Inverted Pitch Stick & Missing 26×/16× Unscaling on Xiao Logs

- **Files & Lines:**
  - `tools/renderer.cc:2650` (text Xiao log) & `:2874` (binary v6 Xiao log)
  - `tools/renderer.cc:2490, 2507` (text Xiao log `closing_rate` & `dist`)
  - `tools/renderer.cc:4528` (`updateControlsOverlay`), `xiao/src/msplink.cpp:560, 573, 1208-1213`
- **Mechanism:**
  1. Xiao writes inverted pitch PWM `1500 - gp_command * 500` into `rc_sent[1]`. Both `renderer.cc:2650` and `:2874` decode `pitchCmd = (rc_sent[1] - 1500.0f) / 500.0f` **without negating**, producing `-gp_command`. Because `updateControlsOverlay` (`:4528`) expects `+1` = pull up (matching sim `EvalResults`), **Xiao flight-log playback renders the pitch stick backwards** relative to sim playback and NN `out[0]`.
  2. The binary loader (`renderer.cc:2836, 2869-2870`) multiplies `DIST_NOW * kTargetDistScale_m (26.0f)` and `CLOSING_RATE * kClosingRateScale_mps (16.0f)`, but the text loader (`:2507, 2490`) omits both multiplications — shrinking reconstructed chase vectors by 26× on post-P2-8 text logs. (Both loaders also populate `AircraftState::dRelVel` from `|closing_rate|` instead of `AIRSPEED * kCruiseSpeed_mps`.)
  3. Also note `tools/renderer.cc:3814-3816, 4021-4025` hardcodes `kCamOffsetY=0.2032`, `kCamOffsetZ=-0.03175`, `kBeaconSepM=0.772`, and default `CameraConfig{}` (silent visual drift if 045 changes camera mount/lens).
- **Remediation:** Negate pitch in `renderer.cc:2650, 2874` (`-(rc_sent[1] - 1500.0f) / 500.0f`), apply `kTargetDistScale_m` / `kClosingRateScale_mps` in the text loader (`:2490, 2507`), and read `AIRSPEED * kCruiseSpeed_mps` for `speed`.

---

### F-15 [LOW–MEDIUM — Diagnostic Bug]: Swapped `orientRPY` Label & Eigen Euler Branch Flip in `EvalResults::dump()`

- **Files & Lines:** `include/autoc/rpc/protocol.h:786-797`
- **Mechanism:** `eulerAngles(2, 1, 0)` returns `[yaw, pitch, roll]` (with Eigen restricting `yaw ∈ [0, π]` and flipping pitch outside `[-π/2, π/2]` when yaw < 0), yet `EvalResults::dump()` prints `[x, y, z]` labeled `orientRPY[...]`.
- **Remediation:** Compute Tait-Bryan roll/pitch/yaw directly (as `tools/dmp_dump.cc:339-347` and `tools/renderer.cc:4584-4588` already do) and print in `[roll, pitch, yaw]` order (or relabel `orientYPR`).

---

### F-16 [LOW–MEDIUM — Diagnostic / Trace Bugs in CRRCSim]: `PhysicsTraceEntry`, `DebugSample`, and `PidInternals`

- **Files & Lines:**
  - `crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.cpp:996` & `include/autoc/eval/aircraft_state.h:956`: `capturePhysicsTrace` packs `quat[4] = {getQuatX(), getQuatY(), getQuatZ(), getQuatW()}` (**scalar-last `[x,y,z,w]`**), while `quatDotPast` (`:998`) and all other autoc structs use **`(w,x,y,z)`** scalar-first. (`tools/dmp_dump.cc:220-222` adapts for this, but it is a trap for any new reader.)
  - `crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.cpp:1046-1048`: passes `(inputs->pitch, inputs->elevator, inputs->throttle)` into `(pitchCommand, rollCommand, throttleCommand)` — writing propeller pitch into pitch and elevator into roll!
  - `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp:1493, 1498, 1532-1541`: `DebugSample` stores `massKg = eom01->getMass()` (actually **slugs**, 14.59× off), `vRelWind` in **ft/s**, and `forceBody = forceBody_lbf * FEET_TO_METERS` (multiplies **lbf** by `0.3048` instead of `LBF_TO_N = 4.44822`!).
  - `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.h:78-79` & `inputdev_autoc.cpp:1646-1658`: `PidInternals` logs `rateCmdP/Q` using stale `ACRO_MAX_RATE_ROLL=430 / PITCH=300` instead of `InavFwRate`'s `360 / 240`, and logs raw NN commands as `ffP/ffQ`.
- **Remediation:** Fix the `DebugSample` unit conversions (`SLUGS_TO_KG`, `FEET_TO_METERS`, `LBF_TO_N`), fix `capturePhysicsTrace` input arguments (`inputs->elevator`, `inputs->aileron`), and source `PidInternals` rates from `InavFwRate` (or `360/240`).

---

### F-17 [LOW–MEDIUM — Coupling / Trap Hazards]

1. **`inputdev_autoc.cpp:922-924` scenario reset writes `inputs->pitch` (propeller pitch) instead of `inputs->elevator`** and sets `inputs->throttle = 0` (0% power on tick 0 vs 50% for `throttleCommand = 0` on subsequent frames). Currently masked because `SimStateHandler.cpp:201` already zeroed `Global::inputs = TSimInputs()`.
2. **`xiao/include/flight_log_format.h:312` comment swaps NN output order:** Comment says `outputs[kNumOutputs]; // NN outputs (roll, pitch, throttle)`, whereas `nn_program_generated.cpp:478-483` writes **`[pitch, roll, throttle]`** while `rc_sent[3]` (`:320`) is **`[roll, pitch, throttle]`**. (`flight_logger.html:589,713-715` already decodes pitch-first; the header comment is a trap for v7/new decoders.)
3. **`xiao/src/msplink.cpp:1074-1076` hardcodes `AETR` channel indices** (`[0]=roll, [1]=pitch, [2]=throttle`). Works only because `inav-hb1.cfg:155` sets `map AETR` (`msp_override.c:164` applies `rcmap`). Changing INAV's `map` (e.g., to `TAER`) would silently swap throttle and yaw/pitch.
4. **Board alignment R↔P axis coupling (`inav-hb1.cfg:1432-1434`, `inav-hb1-art2-NOTES.md:63-70`):** Because `align_board_yaw = 900`, `align_board_roll` tilts the airframe's **pitch (X–Z)** plane. Current static residual on Article 1 is verified `<3°` (`COORDINATE_CONVENTIONS.md:528-540`), but any physical re-mount must account for this R↔P swap.
5. **Minor code/test comments & helpers:**
   - `tests/msplink_quat_convention_tests.cc:29-33`: Unused helper `bodyGravityZFromQuat` uses `q_EB * world_gravity` (wrong direction; should be `q_EB.inverse() * world_gravity`).
   - `include/autoc/eval/aircraft_state.h:27-28`: Test-only `advanceState()` uses `SIM_MAX_{ROLL,PITCH}_RATE_RADSEC = M_PI` (180°/s both axes), not 360/240°/s.
   - `src/eval/tracker_tick_rule.cc:166-178`: Comment says `"roll then pitch then yaw"`, code applies `yaw * pitch * roll` (correct aerospace ZYX, wrong comment).
   - `include/autoc/eval/pathgen.h:583, 619`: Comment says `"rotate (x,y) by -90° = (y, -x)"`, code writes `(-headingXY[1], headingXY[0], 0)` (correct right-perpendicular in NED, wrong comment).
   - `xiao/platformio.ini:28-29`: `-Ofast -ffast-math` can optimize away `std::isnan`/`std::isfinite` guards in `sensor_math.cc:27` and `aircraft_state.h:227`.

---

## 4. Audit of `docs/COORDINATE_CONVENTIONS.md`

`docs/COORDINATE_CONVENTIONS.md` has accumulated major drift across features 037–044 and contains several **actively misleading mathematical and operational errors**:

| Section / Lines | Error Type | What the Doc Says | Actual Code / Math Truth |
|---|---|---|---|
| **INAV Quat Transform (`:56-77, 105-106, 676-678, 838, 842`)** *(also `inav_quat_convention.h:29-37, 53`, `msplink.cpp:295-298`, `MSP.h:265`)* | **Mathematically FALSE** | Claims `(w, x, -y, -z)` is a reflection, "NOT KINEMATICALLY VALID", breaks `dq/dt = ½ q ⊗ ω`, and forbids Hamilton composition. (`MSP.h:265` calls INAV quat `body->NEU`.) | INAV `orientation` is `q_{NWU ← FLU}` (`imu.c:148-159, 215-231`). `(w, x, -y, -z) = i ⊗ q ⊗ i⁻¹` is conjugation by unit quaternion `i = (0,1,0,0)` (proper 180° X-rotation, `det = +1`, mapping `NWU→NED` & `FLU→FRD`). It IS proper SO(3), preserves composition, and satisfies `dq'/dt = ½ q' ⊗ ω_FRD` with `(p, -q, -r)`. |
| **Orientation Representation (`:87-89, 127, 151, 810-814, 849-852`)** | **Internal self-contradiction** | `:87-89` writes `v_b = q_EB * v_w * q_EB⁻¹ (or in Eigen, v_b = q.inverse() * v_w)`. `:127` writes `target_body = q_EB * (rabbit - pos)`. `:151` calls `getOrientation()` "body→world". | In Eigen, `q * v = q ⊗ v ⊗ q⁻¹` (**body→world**, `q_BE`) and `q.inverse() * v = q⁻¹ ⊗ v ⊗ q` (**world→body**, `q_EB`). Actual code uses `q * v_body = v_world` and `q.inverse() * v_world = v_body` everywhere. |
| **030/032 Tracker NN Inputs & HUD (`:132-216`)** | **Severely stale (pre-037/040/041/044)** | Lists 54 floats (`:185` says "still 45×float"), 100 ms cadence, uniform `[-0.5s..now]` lags, rectilinear pinhole NDC `[-1,+1]`, raw 1-tick `span_rate`, unscaled rad/s gyro, stale `renderer.cc:2915-3090`. | Layout v4 (`nn_inputs.h:170-626`) is **53 M1 / 74 M2**, 50 ms (20 Hz), log-spaced lags `{800,400,200,100,50,0}` ms + craft history `{100,50,0}` ms, shared 28-slot `CraftCommonInputs` tail, equidistant `f·θ` bearings in **radians** (`320×200 @ 0.304°/px`), great-circle `span`, `rad/s` `span_rate`, and normalized channels (`÷6` gyro, `÷8` accel, `÷13` speed, `÷26` dist, `÷16` closing rate, `÷145` Es). |
| **Control Command Polarity & Summary (`:218-232, 315-317, 403-405`)** | **Wrong sign prose + stale (pre-043)** | `:223-224` claims `+elevator = trailing edge down (nose up)`; omits 043 ACRO rate loop (`360 °/s` roll, `240 °/s` pitch, `ch[5]=1500`); stale `msplink.cpp` line numbers. | In LaRCSim (`Cm_de = -0.36`), `+elevator` = trailing edge down = **NOSE DOWN** (`-q`), which is *why* `inputdev_autoc.cpp:1662` negates `-pitch/2`. NN pitch/roll now command angular rates into ACRO (`360/240 °/s`), not surface deflections. |
| **Ground Verification Protocol & CRRCSim Rates (`:638-654`)** | **Directly INVERTED instructions** | `:645` says CRRCSim rates are "Same right-hand convention as INAV gyroADC"; `:651-652` instructs "Pitch nose up → `gyroADC[1]` positive; Yaw nose right → `gyroADC[2]` positive." | Opposite of verified bench table (`:592-596, 886, 888`) and `gyro.c`: INAV `gyroADC[1]` is **NEGATIVE** for nose-up and `gyroADC[2]` is **NEGATIVE** for nose-right. Also `:641-643` cites obsolete `v_R_omega_total.r[0..2]` (now `v_R_omega_body(0..2)`). |
| **Gyro NN Input Scaling (`:903-909`)** | **Stale (pre-041 P2-8)** | States `"Gyro rates are in rad/s, unscaled."` | `src/nn/evaluator.cc:363-381` divides all gyro slots by `kGyroScale_radps = 6.0f`. |
| **Accel Filtering & Bench-Only Note (`:546-574`)** | **Stale (pre-044 FR-008)** | `:546-549` warns "certifies BENCH board only" directly below `:523-544` ("FLIGHT ARTICLE VERIFIED"). `:557-574` marks `acc_lpf_hz` OPEN and says sim accel filtering is `"none"`. | Flight board verified (`:523-544`). `inav-hb1.cfg:1362-1363` confirms `acc_lpf_hz = 15, BIQUAD` (unconditional in `acceleration.c:592-594`), and sim runs 15 Hz Butterworth biquad + 25 Hz PT1 at 5 ms sub-step (`sensor_lpf.h:98-134`). |
| **Euler Readout & Deleted Files (`:107-109, 742-744, 799-829, 854-872`)** | **Stale / unsafe** | Recommends Eigen `eulerAngles(2,1,0)` (flips pitch outside `±π/2` when yaw < 0); cites deleted `gp_evaluator_portable.cc` with `atan2(-velocity_body.z(), ...)` contradicting `:122`; documents removed renderer INAV blackbox CSV loader. | Use direct Tait-Bryan extraction (`dmp_dump.cc:339-347`, `renderer.cc:4584-4588`). `GETALPHA` (if ever revived) uses `+v_body_z`. Renderer blackbox CSV loader was removed. |
| **Altitude Standing Guidance & Bench Typo (`:723, 978-981`)** | **Stale / minor** | `:978-981` retains "Standing guidance until resolved" citing a 95 m band below `:956`'s resolved 80 m (`105-25`) band. `:723` lists compound pose post-flip `[.93, +.25, +.25, -.07]` not matching literal flip of raw `[.92, +.26, -.3, 0]`. | Arena band is 80 m (`25..105` m AGL) and `SpecificEnergy` normalizes by `kEnergyScale_m = 145.0f`. |

---

## 5. Config Cross-Check Summary

### 5.1 ACRO Rate Loop & Sensor Filters: `crrcsim/models/hb1_streamer.xml` vs `xiao/inav-hb1.cfg`

| Parameter | `crrcsim/models/hb1_streamer.xml` | `xiao/inav-hb1.cfg` (`control_profile 1`, `mixer_profile 1`, `battery_profile 1`) | Parity Status |
|---|---|---|---|
| **Roll `maxRate` / `roll_rate`** | `360` °/s (`:182`), `commandScale="1.0"` | `roll_rate = 36` → `360` °/s (`:1917`), `rc_expo = 0` (`:1915`) | **MATCH** (`σ = 61.15 °/s`) |
| **Pitch `maxRate` / `pitch_rate`** | `240` °/s (`:200`), `commandScale="1.0"` *(comment `:186-188` stale!)* | `pitch_rate = 24` → `240` °/s (`:1918`), `rc_expo = 0` | **MATCH** (`σ = 40.77 °/s`) *(stale default `120` in `inav_fw_rate.h:160` & `AGENTS.md`)* |
| **Roll P / I / D / FF** | `0.484 / 0.750 / 0.003675 / 1.613` (`:182`) | `fw_p=15` (`0.4839`), `fw_i=3` (`0.75`), `fw_d=7` (`0.003675`), `fw_ff=50` (`1.6129`) (`:1838-1841`), `tpa_rate=0` (`:1911`) | **MATCH** |
| **Pitch P / I / D / FF** | `0.484 / 1.250 / 0.002625 / 2.258` (`:200`) | `fw_p=15` (`0.4839`), `fw_i=5` (`1.25`), `fw_d=5` (`0.002625`), `fw_ff=70` (`2.2581`) (`:1834-1837`), `tpa_rate=0` | **MATCH** |
| **I-term lock & limits** | `thresh=40%`, `engage=10%`, `maxMs=500`, `iLimit=33%`, `pidSum=500` (`:183-185, 201-203`) | `fw_iterm_lock_rate_threshold=40`, `engage=10`, `time_max_ms=500`, `pid_iterm_limit_percent=33` (`:1859, 1906-1908`) | **MATCH** |
| **D-term LPF** | `10 Hz` PT2 (`:183, 201`) | `dterm_lpf_hz = 10`, `dterm_lpf_type = PT2` (`:1851-1852`) | **MATCH** |
| **Gyro LPF** | `25 Hz` PT1 (`sensor_lpf.h:98`; in rate loop filters `pRaw` only, **F-10**) | `gyro_main_lpf_hz = 25` PT1 + 250 Hz AA + 2D dynamic notch ≥30 Hz (`:1330, 1335-1338`) | **MINOR GAP (F-10)** |
| **Accel LPF** | `15 Hz` Butterworth biquad (`sensor_lpf.h:99`) | `acc_lpf_hz = 15`, `acc_lpf_type = BIQUAD`, `acc_notch_hz = 0` (`:1362-1363`) | **MATCH** |
| **Servo PWM rate & Mixer** | 50 Hz latch + slew (`fdm_larcsim.cpp:339-373`), independent aileron/elevator | `servo_pwm_rate = 50` (`:1451`), elevon `smix` weights `±100` (`:2219-2222`; `inav-bench.cfg` uses `±50`) | **GAP (F-09)** on combined roll+pitch clipping |
| **Throttle curve** | Linear `[-1,+1] → [0,1]`, `Engine_DCM` `3.0/s` ramp | `min_check=1100`, `motorstop_on_low=ON`, `throttle_idle=5%`, `throttle_scale=1.0` (`:1394, 2204, 2258-2259`) | **GAP (F-08)** deadzone + step + slope |
| **Rabbit nominal speed** | `autoc*.ini`: `RabbitSpeedNominal = 12.0` m/s (all 8 `.ini` files) | `msplink.cpp:71`: `XIAO_RABBIT_SPEED_MPS = 12.0f` | **MATCH** |
| **Board / Compass Alignment** | N/A | `align_board_roll=1700, pitch=0, yaw=900` (`:1432-1434`); `mag_hardware=QMC5883, align_mag=CW0, align_mag_*=0` (`:1375-1387`) | **HIGH RISK (F-02)** on compass |

### 5.2 CRRCSim XML Configs (`autoc_config*.xml` & `models/hb1_streamer*.xml`)

- **`autoc_config.xml` vs `autoc_config-eval.xml`:** Identical except `video.enabled` (0 vs 1) and window size (`320×240` vs `1600×1200`). Both set `launch altitude="180.421"` ft (`180.421 + 0.125 - 0.1 = 180.446 ft = 54.99994 m ≈ 55.0 m = -SIM_INITIAL_ALTITUDE`), `heading_deg="180"` (South, `-X` NED), `flightModel dt="0.005"`, `fps="20"`, `file="models/hb1_streamer.xml"`, base wind `velocity="12"` ft/s (`3.66 m/s`), `direction="330"`.
- **`autoc_config-manual.xml`:** Matches `altitude="180.421"`, `heading_deg="180"`, `file="models/hb1_streamer.xml"`; uses Joystick (`aileron polarity="1"`, `elevator polarity="-1"`, `throttle polarity="-1"`).
- **`autoc_config.xml` `<mouse>` mixer:** Has `dr_enabled="1"`, `aileron srate="0.80000001"` — harmless under `-i AUTOC` (bypasses mixer), active only in Mouse mode.
- **`models/hb1_streamer_stallprobe.xml`:** Still carries stale pre-044 aero/inertia (`Cm_q="-4.2"`, `Cl_p="-0.47"`, `Cl_da="0.22"`, `I_xx="0.024"`, `I_yy="0.0013"`) vs `hb1_streamer.xml` (`Cm_q="-1.0"`, `Cl_p="-0.135"`, `Cl_da="0.0633"`, `I_xx="0.0069"`, `I_yy="0.0094"`).

### 5.3 `autoc*.ini` Cross-Check (All 8 `.ini` Files)

- **Uniform across all 8 `.ini` files:** `ControlIntervalMsec=50`, `ServoModelEnabled=1`, `FlightArenaRadius=70.0`, `FlightArenaFloorAGL=25.0`, `FlightArenaCeilingAGL=105.0`, `RabbitSpeedNominal=12.0`, `FitDistScaleBehind=7.0`, `FitDistScaleAhead=2.0`, `FitConeAngleDeg=45.0`, `FitStreakThreshold=0.5`, `FitStreakRampSec=5.0`, `FitStreakMultiplierMax=5.0`, `EnableAccelInputs=1`, `AccelScaleG=8.0` (dead knob, **F-07**), and `Airframe*` dims.
- **Uniform across all 3 tracker `.ini` files:** `CameraPixelsH/V=320/200`, `CameraDegPerPixel=0.304`, `CameraMountOffsetX/Y/Z=-0.1504/0.2032/-0.03175`, `BeaconLeft/RightMountY=-0.386/+0.386`, `TrailDistance=3.048`, `CepGateThreshold=1.25`.
- **Drift gaps to fix before 045 M2 (F-04):**
  - `autoc-tracker.ini`, `autoc-eval-tracker.ini`, `autoc-eval-tracker-visual.ini`, `autoc-basic-m1*.ini` omit `CraftCmQSigma` (inherits `0.6` vs `0.5`), `CraftClPSigma`, IMU variation sigmas, and **all** 043 t4 wind-envelope keys (`WindSpeedMin/MaxMps`, turbulence, gust length scale, thermal strength/count).
  - `autoc-eval-visual.ini` has stale `CraftCmQSigma=0.32`, `WindDirectionSigma=45`, `VariationRampStep=0`, `OobCrashPenaltyWeight=0.0`, and omits `LexicaseEpsilonMode`, `AeroStandardPath3`, `CraftClPSigma`, and 043 t4 wind keys.
  - `autoc-eval-tracker-visual.ini` omits `EnablePredictorHead` (`0` vs `1`). All tracker `.ini` files still reference pre-044 `TrackerSourceRun` dmps.

---

## 6. Verified-Clean Paths

The following end-to-end chains were independently audited across source files and configs and verified free of sign, axis, unit, or framing bugs:

1. **EOM01 Core Kinematics & Frames** (`crrcsim/src/mod_fdm/eom01/eom01.cpp:150-166, 279-337, 373-408, 491-536`): World NED, Body FRD, ZYX Euler init/extract, `q̇ = ½ q ⊗ ω_b`, `LocalToBody = R(q)^T`, and `multrans(LocalToBody, v_F)` are algebraically consistent.
2. **Launch Altitude Datum Chain** (`autoc_config.xml:21`, `autoc_config-eval.xml:22`, `crrc_main.cpp:226-245, 279`, `hb1_streamer.xml:229`): `180.421 + 0.125 - 0.1 = 180.446 ft × 0.3048 = 54.99994 m` matches `-SIM_INITIAL_ALTITUDE = 55.0 m` to 0.06 mm.
3. **INAV NEU→NED Position/Velocity & FLU→FRD Inertial Boundary** (`navigation_geo.c:122-135`, `navigation_pos_estimator.c:234-244, 407`, `imu.c:148-159, 215-231, 483-545`, `gyro.c:438-442`, `acceleration.c:563-569`, `fc_msp.c:676-724`, `inav_quat_convention.h:54-62`, `msplink.cpp:283-308, 1125-1177`): Single consistent proper SO(3) 180°-about-X transform across quat `(w,x,-y,-z)`, gyro `(p,-q,-r)`, and accel `(ax,-ay,-az)`, post sensor+board alignment inside INAV.
4. **Specific Force Computation** (`include/autoc/eval/specific_force.h:55-70`, `inputdev_autoc.cpp:1701-1718`, `src/analytics/g_load.py:126-131`): Unit-free `(q.inverse() * (a_world - (0,0,+g))) / g` produces identical FRD g (`level=[0,0,-1]`, `nose-up=[+1,0,0]`, `RWD=[0,-1,0]`) on sim and real.
5. **Single-Source-of-Truth NN Gather & Compile-Time Contract Guards** (`xiao/platformio.ini:33-37`, `src/nn/evaluator.cc:337-483, 593-706`, `tools/nn2cpp.cc:124-160, 488-606`, `nn_program_generated.cpp:350-391`): Identical `gather_pathgen_inputs`, `writeCraftCommonInputs`, `resolveEngageArena`, `heightAboveDeck`, `specificEnergy`, `boundaryClosureRate`, `inwardBodyDirection`, `scoreGradientWorld`, and 044 craft history ring compiled into both sim and Xiao, pinned by `static_assert`s on all 9 scale constants and 64-bit FNV-1a layout signature `0xa505f1be760da67d`.
6. **End-to-End Roll & Pitch Polarity + ACRO Rate Parity**: Both sim (`hb1_streamer.xml`) and real (`inav-hb1.cfg`) run pure ACRO rate control at **360 °/s roll** (`+1` → RWD `+p`, `σ = 61.15 °/s`) and **240 °/s pitch** (`+1` → nose UP `+q`, `σ = 40.77 °/s`) with matching P/I/D/FF/I-lock/D-LPF gains and no double-inversion.
7. **LaRCSim Aero Derivative Signs & 044 Roll Plant Scaling** (`hb1_streamer.xml:49-127`, `fdm_larcsim.cpp:128-134, 839-986`, `craft_variation.h:103-109`): All stability/control derivatives have standard signs; `Cl_da` scaling with `craftClP / nominal_Cl_p` preserves sign (`neg/neg > 0`) and steady-state roll rate.
8. **037 Servo v2 Slew Scaling & 043 Substep Latency Delivery** (`fdm_larcsim.cpp:249-254, 341-344`, `inputdev_autoc.cpp:409-414, 1679-1692`): `kCommandToSurface = 0.5` accurately converts `[-1,1]` slew units/s to `[-0.5,0.5]` surface units/s; 10 ms command latency stages and applies identically on the 5 ms sub-step.
9. **M2 Camera Projection, Equidistant Bearings & Identity-Stable Beacon Ordering** (`src/eval/camera_projection.cc:50-233`, `include/autoc/eval/derived_features.h:93-155`, `src/eval/tracker_tick_rule.cc:16-162`, `crrcsim_tracker_helper.cpp:164-180`, `tools/renderer.cc:4133-4140`): World→body→camera FRD transforms, equidistant spherical bearings (`+x` right, `+y` down), great-circle span, planar tilt, mount-keyed port/starboard slots, and HUD mapping are mutually consistent.
10. **MSP v2 Wire Framing & Alignment** (`xiao/include/state.h:42`, `xiao/src/msplink.cpp:1056-1068`): Packed 64-byte `MSP2_INAV_LOCAL_STATE` matches INAV byte-for-byte, `alignas(4)` prevents Cortex-M4 `VLDR` faults on `q[]`, and short replies from stale INAV builds fail loud.
