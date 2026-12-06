# 045 Bench Results — 2026-12-05, Article 1 Indoor Calibration & Safety Closeout (`I1–I6`)

**Article 1**: `MATEKF722MINI` (INAV 8.0 `autoc` `64c4ee39`, `rc_expo = 65`, `manual_rc_expo = 0`, `blackbox_rate_denom = 32` + `MAG` + `NAV_ACC` + `debug_mode = VIBE`) + Xiao BLE Sense (flight log v7, `firmware_id=ef3b54084ce1c7df`, `weight_id=c5eb8151782b9ed5`).
**Ports**: `/dev/ttyACM0` (Xiao), `/dev/ttyACM1` (FC). Raw captures in [`bench-20261205/`](bench-20261205/).

---

## I1 — `T035b` Cold-Boot MPU6000 Z-Offset Check & Fresh Accel Calibration `[USB]`

- **Cold-boot level baseline (`i1_level_before.csv`, 245 samples):**
  - `|f| = 0.99271 ± 0.00169 g` (`-7.3 mg`; `a = [+0.0027, +0.0026, +0.9927] g`), `gyro_max = 0.0 °/s`.
  - Multi-day Z-offset trajectory under the `11-18` cal (`acczero = 56/26/-126`): `1.0004 g` (`11-18`) → `0.945–0.953 g` (`12-01`) → `0.9805 g` (`12-02`) → `0.9927 g` (`12-05`).
- **11-pose capture (`i1_poses_before.csv`, `--static-gyro 10 --static-acc 0.04 --min-pose 1.5`):**
  - Pure `-8.3 mg` Z offset (`+Z = 0.9926 g`, `-Z = 1.0093 g`; `±X/±Y` all `1.0001–1.0021 g`).
  - `acc_cal_fit.py` zero-only fit (gains unchanged `4100/4071/4052`): RMS **`0.7 mg`**, worst **`1.4 mg`** (down from `9.5 mg`):
    - `acczero_x = 61` (was `56`), `acczero_y = 24` (was `26`), `acczero_z = -143` (was `-126`)
    - `align_board_roll = 1738` (was `1740`), `align_board_pitch = 17` (was `20`), `align_board_yaw = 900` (unchanged)
- **Applied & verified post-reboot (`art1_apply_i1_i3_log.txt`, `i1_level_after.csv`):**
  - Read-back **PASS** (`inav_cli_apply.py`, also applied `inav_max_eph_epv = 3000` per N1 `T029`).
  - Post-reboot level: **`|f| = 1.00008 ± 0.00114 g`** (`+0.08 mg`), `pitch = -0.10°`, `gyro = 0.0 °/s`, `I2C = 50 (Δ0)`.
  - **Multi-day stop-gate note:** Re-verify level `|f|` on the outdoor/next-day session (`±5 mg` criterion) to confirm stability before flight.

---

## I2 — `T037` Gyro Scale Factor (All 3 Axes) `[USB]`

- **Roll (X) & Pitch (Y)** (`gyro_scale_gravity.py` on `i1_poses_before.csv`, 24.7 Hz MSP):
  - Roll (X): **`+2.07% ± 1.62%`** (3 moves)
  - Pitch (Y): **`-1.03% ± 1.48%`** (3 moves)
- **Yaw (Z)** (`cal_verify.py gyro-scale --axis z --turns 5 --windows 16:45,47:76` on `i2_yaw_turns.csv`, 5 turns CW + 5 turns CCW, start `345°` → end `344°`):
  - CW leg: `-1765.8°` (`-1.90%`) · CCW leg: `+1778.5°` (`-1.20%`)
  - **Bias-free CW/CCW pair:** **`-1.55%`**
- **Verdict:** All 3 axes within MPU6000 ±3% datasheet spec (noted per R6b `> 0.5%`; INAV has no gyro scale knob; comfortably inside sim's ±5% `CraftGyroScaleSigma`).

---

## I3 — `T038` (Audit F-02) External QMC5883 Compass Alignment & Bench Tilt Check `[USB]`

- **Physical measurement (operator):** Matek M8Q-5883 sits on aft top wing panel with **7° back-tilt**, arrow on top pointing forward.
- **Exact INAV `compass.c` / `maths.c` matrix proof (`b = Mᵀ v` in FLU):** `align_mag_roll = 1730`, `align_mag_pitch = 0`, `align_mag_yaw = 900` maps `s_x → (0, -1, 0)`, `s_y → (-0.9925, 0, -0.1219)`, `s_z → (+0.1219, 0, -0.9925)` (within `0.8°` of the FC's `1738/17/900` on the same panel) and sets `mag.dev.magAlign.useExternal = true` (**F-02 closed**).
- **Applied & read back PASS (`art1_apply_i1_i3_log.txt`).**
- **360° Azimuth polarity (`i2_yaw_turns.csv`, 2,797 samples across 10 full turns):** `mag atan2(my, mx)` matches INAV `attitude[2]` across `0°–360°` with **`+0.3°` median diff**. With 15-sat GPS 3D fix (`i5_orient_check.csv`), auto-declination (`+12.8° E`) locked True North to `2–3°`.
- **±30° roll/pitch tilt sign check (`i3_tilt_check.csv`):**
  - `|m| = 981.6–996.0` (`< 1.5%` variation across all 6 holds), `dip = 52.1°–56.1°` (lifted off steel bench).
  - Pure roll holds (`+33.6°`, `-30.4°`): INAV heading held `98.0°` and `99.9°` vs `99.0°` level (`±1°`), pure tilt-compensated `magADC` held `80.8°–89.5°` vs `84.8°` level (`±4.3°`, proving Z & tilt signs correct).
  - Outdoor tumble calibration & 8-bearing check (`T044`) remains for the outdoor laptop session.

---

## I4 — `T039` Xiao Orientation Record `[USB]`

- Loosely mounted on the underside of the top wing foam (same aft top panel as FC, ~6–7° back-tilt), USB-C port pointing forward angled ~7–10° toward the right wing (see existing bay photo [`photos/art1-underside-bay-20261111.jpg`](photos/art1-underside-bay-20261111.jpg); exact rotation solves via 6 static faces in `T077` if optional US6 shadow IMU is adopted).

---

## I5 — `T041` (Servo-Sweep Half) Compass EMI & `I2C` Check `[SERVO, props OFF]`

- Craft nose slightly down (`INAV pitch +1.5°`, `roll +0.3°`, `|f| = 1.0005 g`, `15–16 sats`, `hdg = 2–3°`), battery connected, TX ON, prop OFF (`i5_servo_sweep.csv`):
  - Still baseline (`0–10 s`): `|m| = 866.1 ± 17.7`, `att_hdg = 1–3°`.
  - Elevon sweep (`20–25 s`, `|g|_max = 5 °/s`): `|m| = 870.3 ± 15.7` (**`+0.48%`**), `att_hdg = 3–4°` (`≤ 1°`), **`I2C = 50 (Δ0)`**.
  - **PASS** — zero servo-current magnetic coupling above noise floor. (Loaded 15–25 A prop-current half remains for outdoor `O6`.)

---

## I6 — `T122` + `T110` Powered Safety & `rc_expo = 65` Bench Gate `[SERVO, props OFF]`

Captures: `i6_all.TXT` (5 decoded INAV blackbox logs `01–05`, `59 Hz`, `0` unreadable loop iterations), `i6_xiao_console.log`, `flight_003.bin`/`.csv`, `flight_004.bin`/`.csv`, `flight_006.bin`/`.csv`.

- **I6a (`T122` `rc_expo = 65` ACRO vs `manual_rc_expo = 0` MANUAL — Log `01` + Log `02`/Flight `#3` cross-check):**
  - **Both modes reach full endpoints:** `rcCommand = [-500, +500]`, `axisRate = ±360 °/s` roll / `±240 °/s` pitch, `servo[0..1] = [1000, 2000]`.
  - **MANUAL vs ACRO mid-stick distribution (Log `01`):** Active roll `|rcCommand[0]|` p25/p50 drops `171/350` (linear MANUAL) → `98/252` (`rc_expo = 65` ACRO).
  - **Mars Climate Orbiter hardware cross-check (Xiao v7 `flight_003.csv` pre-expo `rc_roll/rc_pitch` vs INAV `i6_all.02.csv` post-expo `rcCommand[0..1]` matched on shared `inav_timestamp_us + 25 ms`):**
    - `ROLL u = -0.834 → pred65 -0.669, meas -0.646 (-232 °/s)`; `u = -0.736 → pred65 -0.517, meas -0.482 (-173 °/s)`; `u = -0.486 → pred65 -0.245, meas -0.286 (-102 °/s)`.
    - `PITCH u = -0.954 → pred65 -0.898, meas -0.898 (-215 °/s)`; `u = -0.920 → pred65 -0.828, meas -0.836 (-200 °/s)`; overall pitch MAE vs `rc_expo = 65` = **`0.0156`** (vs `0.0285` linear).
  - **PASS** — confirms `rc_expo = 65` active in ACRO/autoc AND `manual_rc_expo = 0` linear in MANUAL.
- **I6b (`T110` F-01 TX-off failsafe — Log `02` + Flight `#3` + `i6_xiao_console.log`):**
  - Engaged autoc (`164` ticks, `0` overruns, `0` drops, `avg=50.0 ms`, `v7 status_flags = 0x1f9 / 0x3f9`).
  - TX turned OFF → INAV DROP disarm (`t=14.07 s`), Xiao immediately observed **`armed=N`, `fs=N→Y`, `rxOK=Y→N`, `fsPh=0→6`**, called `stopAutoc()`, and cleanly archived v7 `flight_003.bin` (`164/164` ticks, `0` drops, `SpanSummary` intact). **PASS.**
- **I6c (`T110` Mid-span disarm — Log `03` + Flight `#4`):**
  - Armed + RC9 ON (`81` ticks, `0` overruns, `0` drops) → ARM flipped OFF while RC9 stayed ON → Xiao called `stopAutoc()` and wrote clean `SpanSummary` **before** archiving/closing `flight_004.bin`. **PASS.**
- **I6d (`T110` L2 armed-reboot no-re-engage latch + C1 priming window — Log `05` + `i6d_l2_reset.log` + `i6d_l2_post_boot.log`):**
  - **C1 priming window:** `OVR ON 1285.173 s → ACRO handoff 1285.985 s` = **`811 ms`** (expected ~700 ms INAV recovery window + 20 Hz quantization). **PASS.**
  - **L2 latch:** Auto-sent `RESET` to Xiao ~3 s into active autoc (`[POST 0.0s] RESETTING`). INAV override timed out to pilot `MANUAL` at `1290.464 s`, and for the entire remaining **`21.8 s`** (`1290.464–1312.248 s`) while FC stayed **armed** with **RC9 high (`OVR=True`)** and pilot moving sticks, **autoc NEVER re-engaged** (`span=0 ticks=0` on Xiao at 32.7 s post-boot uptime). **PASS.**
  - *(Note: `flight_007.bin` opened during armed reboot reproduced the pre-existing backlog header-corrupt issue logged in `bench-results-20261118.md`; normal flights `#3/#4/#6` decoded cleanly.)*
- **Remaining optional bench checks:** `MAMBAF722_2022A` bench FC mirror check, **L6** `STALL` hook (requires `-DBENCH_STALL_HOOK` build), **L8 (`T096`)** 3.3 V USB-TTL `'R'`/`'#'` on FC UART4 RX disarmed (USB VCP `#` CLI already verified working alongside L8).
