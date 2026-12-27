# Article 2 FC — config notes, orientation proofs & bench bring-up

Companion to [`xiao/inav-hb1-art2.cfg`](inav-hb1-art2.cfg) (HGLRC Specter F722 Lite, target `HGLRCF722LITE`, harness [`cad/article2-harness/harness-spec.md`](../cad/article2-harness/harness-spec.md)).

**Updated 2026-12-17** to match Article 1's flight-proven `2026-12-16` baseline (`xiao/inav-hb1.cfg`, INAV `autoc` fork `e681e6297`: `fw_ff_pitch = 50`, `rc_expo = 65`, `msp_override_channels = 175`, `GPS_ONLY`, `AIR_4G`, `GPS+Galileo+BeiDou` 3-GNSS on M10Q, calmed LOITER, `MSP2_INAV_LOCAL_STATE v3` wind latch, `045` F-01/L8 safety) while keeping Article 2's hardware specifics (`ICM42605`/ICM42688P, `DPS310`, internal ELRS `CRSF`, `vbat_scale = 1110`, swapped UART1/UART4, `TIM8`/`TIM1` outputs).

**Completed electronics harness photo (2026-12-17):** [`cad/article2-harness/photos/art2-electronics-20261217.jpg`](../cad/article2-harness/photos/art2-electronics-20261217.jpg) — full powered 3S bench test passed (`INAV e681e629` + Xiao `047` Flight Log v9: `0` overruns/drops, `10.0 ms` med pipeline, `0.24%` / `≤ 0.14°` motor-on compass EMI, `vbat 10.24 V` vs `10.27 V` meter, `13` indoor sats on `GPS+Galileo+BeiDou`, INAV flash erased to `0 B`).

---

## 1. Firmware to flash first (`~/inav` branch `autoc` @ `e681e6297`)

Article 2 was last flashed on `c412bfd7` (2026-10-11, pre-`045` F-01/L8 and pre-`046` wind latch). Flash the current `autoc` build before applying the config delta:

- **Built image:** `~/inav/build/inav_8.0.0_HGLRCF722LITE.hex` (rebuilt cleanly 2026-12-17 from `e681e6297`, `FLASH1 96.05%`, `RAM 52.08%`).
- ⚠️ **Disconnect the GPS module before flashing** (per `AGENTS.md`).
- **Xiao firmware:** Current `047-sim-plant-m2-flight` compiles cleanly (`pio run -e xiaoblesense_arduinocore_mbed -d xiao`, Flight Log v9, wind latch, `045` safety). Note that the current `xiao/src/generated/nn_program_generated.cpp` on `047` is a Layout v7 **bench-only smoke policy** until `autoc-047-m1-v2` finishes; for actual flight before `047-m1-v2` completes, either flash Xiao from `046-m2-tracking` (`046-m1-v2 g800`, `be9506893b7775cc`) or wait for `047-m1-v2 g800`.

---

## 2. CRITICAL — Output / Timer Mapping (`TIM8 = M1,M2` vs `TIM1 = M3,M4`)

From `~/inav/src/main/target/HGLRCF722LITE/target.c` and [`cad/article2-harness/harness-spec.md`](../cad/article2-harness/harness-spec.md) §5:

| Pad | MCU pin | Timer | Hardware timer rule |
|---|---|---|---|
| `M1` | `PC8` | **`TIM8` CH3** | `M1` and `M2` **share `TIM8`** (must be same mode/rate) |
| `M2` | `PC9` | **`TIM8` CH4** | |
| `M3` | `PA8` | **`TIM1` CH1** | `M3` and `M4` **share `TIM1`** (must be same mode/rate) |
| `M4` | `PA9` | **`TIM1` CH2** | |

Because outputs sharing a timer cannot mix `400 Hz STANDARD` ESC motor PWM and `50 Hz` analog servo PWM, **`M1=throttle, M2=left, M3=right` is NOT possible in hardware.** Use one of the two valid timer splits:

- **Option A — CAD harness default (mounted on Article 2, in `xiao/inav-hb1-art2.cfg`):**
  - `M1` = **Right elevon** (`servo 1`, `smix` Roll `-100`, Pitch `+100`), `M2` = **Left elevon** (`servo 2`, `smix` Roll `-100`, Pitch `-100`) → `timer_output_mode 7 SERVOS` (`50 Hz`) *(matches Article 1's `smix` convention; fixed swapped Left/Right label 2026-12-24)*
  - `M3` = ESC throttle (`M1` motor slot, `mmix 0`) → `timer_output_mode 0 MOTORS` (`400 Hz STANDARD`)
  - `M4` = unused
- **Option B — If ESC signal is physically soldered to `M1`:**
  - `M1` = ESC throttle → `timer_output_mode 7 MOTORS` (`400 Hz STANDARD`), `M2` = unused
  - `M3` = Left elevon (`S1`), `M4` = Right elevon (`S2`) → `timer_output_mode 0 SERVOS` (`50 Hz`)
  - CLI swap:
    ```
    timer_output_mode 7 MOTORS
    timer_output_mode 0 SERVOS
    save
    ```

Power/ground topology confirmed matching CAD harness §2–§2a: pack `VBAT` → ESC + FC `BAT_B` (FC 5V BEC feeds FC, internal ELRS, Xiao, GPS); ESC 5V SBEC + `BEC_GND` feeds servos only (never tie the two 5V rails or land `BEC_GND` on the FC).

---

## 3. Orientation Proofs (INAV `maths.c` + `boardalignment.c` + `compass.c`, FLU body frame)

Verified directly against INAV's `rotationMatrixFromAngles` (`maths.c:235`) + `rotationMatrixRotateVector` (`vector.h:58`, `b = Mᵀ v`) in FLU (`+X = Forward`, `+Y = Left`, `+Z = Up`). The wing upper panel slopes downward toward the tail by `~7°`, so the outward skin normal (`UP`) leans `7°` aft = `(-0.122, 0, +0.993)`.

### 3a. FC Board (`HGLRCF722LITE`) — Mounted 2026-12-24 (rotated 90° CCW for cleaner cable fit)
- **Mounted orientation (active in `inav-hb1-art2.cfg`):** TOP face UP against underside of top wing skin, **USB pointing RIGHT**, **white arrow pointing FORWARD (`+X_body`)**, empirically verified on the leveling table via nose-UP tilt (`Δacc_raw = +224 X`), ANGLE hand-tilt stabilization, and 6-point airframe acc cal (`accZero = (-3, -5, -15)`, `accGain = (4086, 4097, 4099)`, `|a| = 1.0000 g`, `roll = +0.2°`, `pitch = -0.7°`):
  ```
  set align_board_roll  = -23
  set align_board_pitch = 51
  set align_board_yaw   = 0
  ```
- *(Earlier pre-mount assumption before the 90° rotation had USB aft / arrow right: `align_board_roll = -70, align_board_pitch = 0, align_board_yaw = 900`.)*

### 3b. External Compass (`Matek M10Q-5883`, QMC5883L) — arrow forward, ~7° aft back-tilt
Both Matek `M8Q-5883` (Article 1) and `M10Q-5883` (Article 2) mount QMC5883L upside-down on the bottom of the GPS PCB (`CW270_DEG_FLIP` when flat, which equals `roll = 1800, pitch = 0, yaw = 900` in INAV's `b = Mᵀ v` convention). With the `~7°` aft back-tilt (`+Z` pointing slightly back), the exact external-compass alignment (`useExternal = true`, independent of `align_board_*`) is identical to Article 1's flight-proven setting:
```
set align_mag_roll  = 1730
set align_mag_pitch = 0
set align_mag_yaw   = 900
```
*(Fixes the earlier `0 / 0 / 3600` entry in `inav-hb1-art2.cfg`, which was identity `CW0` rather than `CW270_FLIP`.)*

---

## 4. Ready-to-Apply CLI Delta (Article 2 → Article 1 `2026-12-16` parity)

Paste into INAV Configurator CLI (or apply the `set` pairs with `specs/045-m2-tracking/inav_cli_apply.py` after flashing `inav_8.0.0_HGLRCF722LITE.hex`):

```
# --- orientation (MCO-verified; swap align_board_roll to 1730 if FC arrow faces DOWN) ---
set align_board_roll = -70
set align_board_pitch = 0
set align_board_yaw = 900
set align_mag_roll = 1730
set align_mag_pitch = 0
set align_mag_yaw = 900

# --- override, nav, GNSS & LOITER parity with Article 1 (flight-20261216) ---
set msp_override_channels = 175
set inav_default_alt_sensor = GPS_ONLY
set inav_max_eph_epv = 3000.000
set inav_w_acc_bias = 0.000
set gps_dyn_model = AIR_4G
set gps_ublox_use_galileo = ON
set gps_ublox_use_beidou = ON
set gps_ublox_use_glonass = OFF
set nav_fw_bank_angle = 60
set fw_loiter_direction = LEFT
set tz_offset = -480
set tz_automatic_dst = USA

# --- blackbox parity (~60 Hz, 40+ min on 16 MB) ---
set blackbox_rate_denom = 32
blackbox NAV_ACC
blackbox -NAV_PID
blackbox -RC_DATA
blackbox GYRO_RAW
blackbox PEAKS_P

# --- control_profile 1: pitch-PIO fix + ACRO expo + calmed LOITER ---
control_profile 1
set fw_ff_pitch = 50
set rc_expo = 65
set fw_p_level = 14
set nav_fw_pos_z_p = 18
set nav_fw_pos_z_d = 0
set nav_fw_pos_z_ff = 0
set nav_fw_alt_control_response = 20

save
```

---

## 5. Pre-Flight Props-Off Bench Gate Checklist (Article 2)

1. **Flash INAV** `inav_8.0.0_HGLRCF722LITE.hex` (GPS disconnected!), reconnect GPS, apply §4 CLI delta (verify `timer_output_mode` Option A vs Option B matches soldered pads!).
2. **Orientation check (MCO):** In INAV Setup 3D model, verify right-side-up, nose-UP pitches model UP, right-wing-DOWN rolls model RIGHT, nose-RIGHT yaws CW. Run **6-point accelerometer cal** (or verify `|f| = 1.000 ± 0.005 g` across faces) + **Board Level Cal** on flat wing bottom.
3. **Gyro zero capture:** Boot stationary on flat wing bottom with `init_gyro_cal = ON`, record `gyro_zero_x/y/z` + `ins_gravity_cmss`, then set `init_gyro_cal = OFF` + `save` (matching Article 1).
4. **Compass check (MCO):** Verify N/E/S/W headings + `±30°` roll/pitch tilt holds heading steady (`align_mag = 1730/0/900`), then run 30 s outdoor 3D tumble mag cal away from metal.
5. **Props-off mixer & servo direction check (`smix`):**
   - `MANUAL`: pull pitch UP → both elevons UP; roll RIGHT → right elevon UP, left elevon DOWN.
   - `ACRO` / `ANGLE`: tilt nose DOWN → both elevons deflect UP (nose-up correction); tilt right wing DOWN → right elevon DOWN, left elevon UP (wings-level correction). Flip `smix` signs / `servo` reverse if needed.
   - Verify ESC throttle spins motor smoothly in correct direction (swap any two phase wires if reversed).
6. **Xiao & failsafe gate:** Confirm `MSP2_INAV_LOCAL_STATE v3` wind latch (`LOITER → AUTOC`), `RC9` override escape (overrides RC6 + RC8), TX-off failsafe lockout, `0` overruns / `0` MSP drops, clean Flight Log v9 decode, then erase FC blackbox + `ERASE:ALL` Xiao before flight.

---

## 6. Airframe Mass / CG & Bring-Up Log

- **Mass & CG (2026-12-25):** Full flying assembly AUW = **`516 g`** vs **Article 1 = `512 g`** measured with the exact same battery and prop (`+4 g` / `+0.8%`; CRRCSim `hb1_streamer.xml` = `510 g`, `hb1.xml` = `505 g`), CG matched to Article 1 with the same `1 oz` (`~28.3 g`) tail ballast despite slightly revised 3D-printed parts.
- **Bench bring-up status (2026-12-24 / 2026-12-25):**
  - FC mounted rotated 90° CCW (USB right, arrow forward): `align_board = -23 / 51 / 0`, 6-pt acc cal `accZero=(-3,-5,-15)` / `accGain=(4086,4097,4099)` → resting `|a| = 1.0000 g`; pinned `init_gyro_cal = OFF` with `gyro_zero=(13,-6,-2)` and `ins_gravity_cmss=981.147` (matching Article 1 T036).
  - Servo `smix` (`M1` right, `M2` left), ANGLE hand-tilt stabilization, motor direction (matching Article 1), and `xiaoblesense_m2_sim` (`047-m2-perfect g800`) prop-off `autoc=Y` run all verified.
  - **2026-12-25 Clean QSPI + Blackbox Gate PASS:** Uninterrupted BLE `ERASE:ALL` cleared earlier marginal QSPI reads (`flight_001.bin` 70,520 B bit-exact across 2 USB dumps, `CRC32 2D274949 OK`); clean Flight Log v9 M2 decode (`307` ticks `PATH COMPLETE`, `0` overruns/drops/gaps, `dwtEvalCycles=47,178`, `eval=1.3 ms`, `total=21.6 ms`). INAV blackbox (`27.2 s`, `60 Hz`, `520 µs` avg looptime): full-throttle (`1996 µs`, prop off) compass EMI **`0.88%` / `-0.61°`**, filtered `gyroADC` std **`0.21 / 0.59 / 0.04 °/s`**, `vbat = 11.52 → 11.22 V` (`0.30 V` sag), INAV blackbox erased to `0 B`.
  - **2026-12-26 Failsafe & Prop-On 3-Min Endurance Gate PASS:**
    - *TX-loss failsafe (ELRS `No Pulses` → INAV `DROP`):* verified both `MANUAL → TX off` and `autoc=Y → TX off` (`125` ticks, `0` overruns/drops, `dwtEvalCycles=48,746`); both dropped `rxSignalReceived=0` immediately and disarmed / cut `motor=1000` at `+1.09 s` (`failsafe_delay=10`), with Xiao logging `DISENGAGE_REASON=3 (disarmed)`.
    - *Prop-on static endurance (`03:06.0`, `49 s` @ 100% + `75 s` @ 50–85%, `515 µs` avg looptime):* VBAT `12.52 V` start → `11.35 V` cruise med → `10.52 V` min (`3.51 V/cell` @ `t=183.9 s` full static load) → `11.10 V` end idle recovery. Prop-on compass EMI at 100% static amps **`~3.1%` / `~2.5°`** (West steady hold); vibration `gyroRaw p95 = [41, 54, 14] °/s` mid / `[75, 222, 49] °/s` full (matching Article 1 Flight 6), filtered `gyroADC std = [4.2, 6.6, 3.9] °/s`, dynamic notch `62 / 148 / 375 Hz`. ACRO stabilization MCO sign proof (`9.8 s` North segment, `91 °/s` roll / `116 °/s` pitch): `corr(gyro, axisP) = -1.000 / -1.000`, `corr(gyro, srv) = +0.971 / +0.883`. INAV blackbox erased to `0 B`.
  - **Remaining TODO before maiden & Flight 2:**
    1. **Outdoor dry-weather calibration:** 30 s 3D compass cal away from steel/rebar (plus N/E/S/W heading & `align_mag` rotation trim if needed), accel `|a| = 1.000 g` + leveling alignment re-check, gyro zero/scale check.
    2. **Field pre-flight:** ELRS range check, BLE `ERASE:ALL` Xiao (confirm INAV `0 B`).
    3. **Flight 1 (shakedown):** ACRO launch → MANUAL trim check → feedback loop stability check (ACRO & LOITER, rough compare vs Article 1) → land & make any last-minute mechanical elevon/trim adjustments.
    4. **Flight 2:** First `autoc=Y` attempt in **M2** virtual-target pursuit mode (`047-m2-perfect g800`).
