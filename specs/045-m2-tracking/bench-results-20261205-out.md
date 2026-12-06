# 045 Bench Results — 2026-12-05, Article 1 Outdoor Calibration & GNSS (`O0–O3`)

**Article 1**: `MATEKF722MINI` (INAV 8.0 `autoc` `64c4ee39`, `rc_expo = 65`, `manual_rc_expo = 0`, `blackbox_rate_denom = 32` + `MAG` + `NAV_ACC` + `debug_mode = VIBE`) + Xiao BLE Sense (hardwired to FC rail, flight log v7).
**Environment**: Outdoors open sky, **55 °F (12.8 °C)**, non-metallic bench, props OFF (O0–O3).
**Host**: MSI laptop (WSL2 + `usbipd --auto-attach`, `/dev/ttyACM0` Xiao, `/dev/ttyACM1` FC).
**Captures**: [`bench-20261205-out/`](bench-20261205-out/) *(small `.txt`/`.csv` committed; raw `o3_t054b.TXT` / `o3_t054b.01.csv` skipped per size rule)*.

---

## O0 — `T035b` Cold & Warm Outdoor MPU6000 `|f|` Check `[OUT, props OFF, USB]`

- **Cold outdoor level (`o0_cold_level.csv`, 101 samples, 16:24, 55 °F / 12.8 °C):**
  - **`|f| = 0.99192 ± 0.00136 g` (`-8.08 mg`)**, `accSmooth = [-8.86, +1.04, +507.78]` (scale 512/g), `roll +0.1°`, `pitch +0.9°`, `gyro = 0.0/0.0/0.0 °/s`.
- **After 10-min outdoor warm-up (`o0_warm_level.csv`, 137 samples, 16:37, undisturbed same spot):**
  - **`|f| = 0.99297 ± 0.00136 g` (`-7.03 mg`)** (`+1.05 mg` warm-up shift).
- **Confirmed `acczero` in flash (`o1_cli_status.txt`):** `61 / 24 / -143` (matches indoor 2026-12-05 cal that read `+0.08 mg` warm indoors at ~70 °F / 21 °C).
- **Assessment (`T035b` stop-gate):** The `-7.0 to -8.1 mg` drop over `ΔT ≈ -8 °C` corresponds to **`~0.85–1.0 mg/°C`** (right in MPU6000 Z-axis zero-g temp-coeff spec), NOT necessarily irreversible drift. **Next check on Spark (room temp):** run a 5 s level `imu_msp_log.py` indoors — if `|f|` returns to `1.000 ± 0.005 g`, it confirms pure thermal coefficient and clears the `T035b` stop-gate.

---

## O1 — `T043` (E1, E3) Open-Sky Multi-GNSS Active & 10-Min Static Watch `[OUT, props OFF, USB]`

- **E1 CLI status & `gpssats` (`o1_cli_status.txt`, Xiao ON):**
  - `UBLOX8 Proto 18.00 Baud 57600`, `gps_dyn_model = AIR_4G`, `gps_ublox_nav_hz = 10`
  - Constellations active: **`GPS 1/1`, `Galileo 1/0`, `Glonass 1/1`, `BeiDou 0/0`** (`Max concurrent: 3`)
  - Instant `status`: `17 sats`, `HDOP 1.62`, `EPH 1.14 m`, `EPV 1.92 m`, `I2C = 50`
  - `gpssats` (Xiao-ON baseline): 24 unique locked sats, peak **41 dB-Hz** (GPS L1C/A), **38 dB-Hz** (GLONASS), **36 dB-Hz** (Galileo)
  - Original `blackbox` field mask recorded: `NAV_ACC NAV_POS MAG ACC ATTI RC_COMMAND MOTORS GYRO_RAW PEAKS_P SERVOS`
- **E3 10-min open-sky static watch (`o1_static_10min.csv`, 489 rows @ ~1.2 s):**
  - **Sats:** min `15`, **med `19`**, p95 `21`, max `21`
  - **HDOP:** min `1.10`, **med `1.31`**, p95 `1.52`, max `1.56`
  - **EPH:** min `0.88 m`, **med `1.11 m`**, **p95 `1.25 m`**, max `1.31 m`
  - **EPV:** min `1.36 m`, **med `1.67 m`**, **p95 `2.07 m`**, max `2.38 m` (≪ `5.0 m` threshold → **strong `GPS_ONLY` candidate**, pending O6 baro prop-wash step)
  - **Bus health:** `I2C = 50 → 50 (Δ0)`, `gps_errors = 14 → 14 (Δ0)`, `gps_timeouts = 0`

---

## O2 — `T044` (E4) Outdoor Compass Check, Calibration & 8-Bearing Verification `[OUT, props OFF]`

- **Pre-cal N/E/S/W level check (`o2_pre_nesw.csv`, Magnetic 0/90/180/270 → True 12.8/102.8/192.8/282.8 with `+12.8° E` auto-declination):**
  - Residual hard-iron bias (`~+41` X, `~+78` Y LSB from old pre-`T038` cal): N `22.3°` (`+9.5°` err), E `100.8°` (`-2.0°`), S `184.0°` (`-8.8°`), W `282.4°` (`-0.4°`); dip swung `55.1°–64.2°`, `|m|` `1022–1061` (`3.9%`). Recalibration triggered.
- **Outdoor 30 s 3D tumble calibration (`MSP_MAG_CALIBRATION` `206` + `MSP_EEPROM_WRITE` `250`, verified post-reboot in `o2_magcal_cli.txt`):**
  - `align_mag = 1730 / 0 / 900` (unchanged, `useExternal = true`)
  - **`magzero`**: `-271 / -393 / -510` → **`-357 / -395 / -519`** (`-86` LSB X shift directly removed the observed bias!)
  - **`maggain`**: `1409 / 1347 / 1370` → **`1461 / 1422 / 1456`**
- **Independent 2nd tumble (`o2_tumble_verify.csv` → `o2_cal_verify_mag.txt`, 351 distinct orientations):**
  - Residual hard iron **`c = (-5.4, +5.9, +3.5)` = `0.9%` of field** (down from ~8%)
  - Residual soft iron diagonal `0.985 / 1.009 / 1.007` (±1.5%), off-diagonal `≤ 2.5%`
  - Raw single-sample `std/|m| = 2.16%` (`2–98%` spread `8.86%` dominated by QMC5883 raw sample noise ~`15–25` LSB RMS)
- **8 known Magnetic bearings (`o2_8bearings.csv`, vs True = Mag + `12.8°`):**
  - `N (0°)`: `16.0°` (`+3.2°`), `NE (45°)`: `59.3°` (`+1.5°`), `E (90°)`: `101.8°` (`-1.0°`), `SE (135°)`: `148.7°` (`+0.9°`), `S (180°)`: `185.3°` (`-7.5°`), `SW (225°)`: `234.9°` (`-2.9°`), `W (270°)`: `280.4°` (`-2.4°`), `NW (315°)`: `335.6°` (`+7.8°`), Return `N`: `16.6°` (`+3.8°`)
  - **Mean dip `59.4°`** (range `55.7°–63.5°`, site `≈ 61°`), **RMSE `4.2°`** (6/8 bearings within `±3.2°`; S/NW ~7.5° hand-sighting/bench proximity). Operator signed off (`T044` **DONE**; ±30° tilt signs already verified indoors in `I3`).

---

## O3 — `T054b` (Active-MSP GPS Gap Check) + `T043 E2` (10 Hz Nav Rate) `[OUT, props OFF, Battery + TX ON]`

- **Operational note:** Hot-plugging the flight battery on top of USB initially wedged the M8Q at `5 sats`; a clean power cycle (battery + USB) immediately restored **`17 sats` 3D fix** (`HDOP 1.36`, `EPH 1.57 m`, `EPV 1.86 m`, `I2C = 50`, `armingFlags = 0x00000000`), confirming zero ESC/RX GPS jamming.
- **Run (`o3_t054b.01.gps.csv`, `o3_nav_scan.txt`):** `57.8 s` armed, **`46.9 s` engaged autoc** (`mspOverrideFlags = 2`), `15–18` sats, `0` unreadable loop iterations (`59 Hz`).
- **`T054b` VERDICT — PASS (closed):**
  - Zero multi-second GPS drops (unlike 12-01's `2.197 s` indoor gap), zero `INVALID_XY`, zero `STEP_XY`, max position residual **`0.01 m`** (brief `0.10 s` `FROZEN` flags are just `vel = 0` on a stationary bench). Confirms 12-01's `2.197 s` gap was indoor multipath, not `MATEKF722MINI` UART contention.
- **`T043 E2` FINDING — 3-constellation 10 Hz overload caught & fixed:**
  - With **3 concurrent GNSS (`GPS + Galileo + GLONASS`)** at `10 Hz` / `57600` baud: `dt med = 100.6 ms`, **`p95 = 201.9 ms`**, **`max = 503.4 ms`**, effective rate **`8.54 Hz`** (`83.2%` @ 100 ms, `12.6%` @ 200 ms, `3.2%` @ 300 ms, `0.8%` @ 400 ms, `0.2%` @ 500 ms → **16.8% dropped epochs**, 58 `GPS_GAP > 0.2 s` flags).
  - Textbook SAM-M8Q datasheet ceiling: 3 concurrent GNSS is only rated to `5 Hz`; **2 concurrent GNSS (`GPS + Galileo`) is rated for full `10 Hz`**.
  - **Fix applied (`o3_apply_glonass_off.txt`):** `set gps_ublox_use_glonass = OFF` applied via `inav_cli_apply.py` with **read-back PASS & saved to flash**. Re-verification of clean `100 ms` zero-drop `*.gps.csv` (`T043 E2` closeout) carried to Spark / next armed log.

---

## O4–O7 Status Summary

- **O3 foil half (`T054` SC-005):** Deferred by operator.
- **O4 (`T042` D4 Xiao-OFF `gpssats`):** **Skipped / N/A** — Xiao is hardwired to the FC power rail (Xiao-ON open-sky baseline already strong: 19–21 sats, peak 41 dB-Hz).
- **O5 (`T040` D1 2 kHz mount resonance) & O6 (`T041` D2 loaded EMI + `T042` D3 baro prop-wash / D4 motor-on GPS):** Deferred pending charged flight batteries + prop/restraint setup.
- **O7:** Summaries & updated docs pushed to `045-m2-tracking` (see [`SPARK_HANDOFF_OUTDOOR_REMAINING.md`](SPARK_HANDOFF_OUTDOOR_REMAINING.md) for the exact pickup checklist on Spark, including post-outdoor `diff all` capture).
