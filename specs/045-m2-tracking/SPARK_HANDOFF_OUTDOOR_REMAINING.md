# Handoff Back to Spark — Article 1 Status After 2026-12-05 Outdoor Session (`045`)

**Date:** `2026-12-05` · **Branch:** `045-m2-tracking` · **Full outdoor log:** [`bench-results-20261205-out.md`](bench-results-20261205-out.md)

---

## 1. What Was Completed Outdoors & Is Saved on Article 1 FC Flash

| Item | Result | Saved on FC Flash? |
|---|---|---|
| **O0 (`T035b` cold/warm outdoor `\|f\|`)** | At **55 °F (12.8 °C)**: cold **`0.99192 g` (`-8.08 mg`)**, after 10-min warm-up **`0.99297 g` (`-7.03 mg`)** vs `+0.08 mg` warm indoors (`~0.85–1.0 mg/°C` over `ΔT ≈ -8 °C`). | `acczero = 61 / 24 / -143` unchanged |
| **O1 (`T043` E1 + E3)** | `GPS+Galileo+GLONASS` + `AIR_4G` verified; **10-min open-sky static:** med **19 sats** (`15–21`), HDOP **1.31**, EPH med/p95 **`1.11 / 1.25 m`**, **EPV med/p95 `1.67 / 2.07 m`** (≪ `5 m` → strong **`GPS_ONLY`** candidate pending O6 baro step), `I2C = 50 (Δ0)`. Xiao-ON `gpssats` peak **41 dB-Hz**. | Existing |
| **O2 (`T044` E4)** | Outdoor 3D tumble compass cal run & verified: **`magzero = -357 / -395 / -519`**, **`maggain = 1461 / 1422 / 1456`** (`o2_magcal_cli.txt`). 2nd tumble hard-iron residual **`0.9%`**, soft-iron `≤ 1.5%`; 8-bearing **RMSE `4.2°`**, mean dip **`59.4°`**. **DONE.** | ✅ Saved (`MSP_EEPROM_WRITE`, verified post-reboot) |
| **O3 (`T054b` + `T043 E2`)** | `46.9 s` engaged autoc outdoors (`15–18` sats): **zero multi-second GPS gaps** (`T054b` **DONE**, max pos residual `0.01 m`). **Caught SAM-M8Q 3-GNSS 10 Hz overload** (`16.8%` dropped 100 ms epochs, `p95 = 202 ms`, `max = 503 ms`, eff `8.54 Hz`) → applied **`gps_ublox_use_glonass = OFF`** (`o3_apply_glonass_off.txt`) for rated 2-GNSS (`GPS + Galileo`) 10 Hz. | ✅ Saved (`inav_cli_apply.py` read-back PASS) |
| **O4 (`T042` D4 Xiao-OFF)** | **Skipped / N/A** — Xiao is hardwired to FC rail (Xiao-ON open-sky already 19–21 sats, peak 41 dB-Hz). | — |

*(Note: `blackbox_rate_denom` is still **`32`** with full `MAG` + `NAV_ACC` + `debug_mode = VIBE` — never changed to `1` since O5 was deferred.)*

---

## 2. What Is Left — Ordered Pickup Checklist for Spark

### A. Quick Indoor Checks on Spark (USB / Props OFF — ~5 min)
1. **Capture post-outdoor `diff all` (`O7`):**
   ```bash
   python3 specs/045-m2-tracking/inav_cli_capture.py "$FC_PORT" specs/045-m2-tracking/bench-20261205-out/o7_post_outdoor_diff.txt
   ```
   Confirms `magzero = -357/-395/-519`, `maggain = 1461/1422/1456`, `gps_ublox_use_glonass = OFF`, `align_mag = 1730/0/900`, `rc_expo = 65`, `blackbox_rate_denom = 32`.
2. **Close `T035b` stop-gate (room-temp `|f|` rebound check, 10 s):**
   ```bash
   python3 specs/045-m2-tracking/imu_msp_log.py --port "$FC_PORT" -o specs/045-m2-tracking/bench-20261205-out/t035b_indoor_recheck.csv --seconds 6
   ```
   - If room-temp `|f|` rebounds back into **`1.000 ± 0.005 g`**, the `-7 to -8 mg` reading at `55 °F` outdoors was pure MPU6000 Z temp-coeff (`~0.9 mg/°C`), **clearing `T035b`**!
   - If it stays drifted at room temp across days, evaluate the FC swap stop-gate.
3. **Close `T043 E2` (`100 ms` / `10 Hz` zero-drop GPS verification with `gps_ublox_use_glonass = OFF`):**
   - With 3D fix (indoors if it locks cleanly, or at the start of the prop-on session), arm props-OFF for **~25–30 s**, dump blackbox from `used` offset (`1642931 B` right now), decode, and verify `*.gps.csv` holds `~100 ms` with zero `200–500 ms` epoch drops.

### B. Next Outdoor / Charged-Battery Session (Props ON Restrained + Optional Foil Block)
4. **`O5` — `T040` (D1 Mount Resonance Survey, `[PROP ON, RESTRAINED]` ⚠️):**
   - Needs charged flight battery, prop mounted, craft securely restrained.
   - Temporarily set `blackbox_rate_denom = 1` (2 kHz) + `GYRO_RAW ACC MOTORS` only → ~20 s smooth idle→full sweep + 3 steady holds (~30/60/90%) → dump & run `mount_survey.py` (feeds `T046`).
   - **⛔ IMMEDIATELY restore `blackbox_rate_denom = 32` + full field mask (`NAV_ACC NAV_POS MAG ACC ATTI RC_COMMAND MOTORS GYRO_RAW PEAKS_P SERVOS`) + `debug_mode = VIBE` and verify!**
5. **`O6` — `T041` (D2 Loaded EMI) + `T042` (D3 Baro Prop-Wash + D4 Motor-On GPS) (`[PROP ON, RESTRAINED]` ⚠️):**
   - Restored `denom = 32` + `msp_bench_read.py --watch 90`: 15 s idle → ~50% (10 s) → ~80–100% / 15–25 A (10 s) → 15 s idle.
   - Records loaded compass heading drift, flat `I2C = 50 (Δ0)`, baro prop-wash altitude step (finalizes **`inav_default_alt_sensor`**: `GPS_ONLY` vs `GPS`), and motor-on GPS sats/EPH. **Remove prop when done.**
6. **`O3` foil half — `T054` (SC-005 Satellite-Block Test, `[OUT, props OFF, TX ON]`):** *(Deferred today)*
   - Armed + RC9 ON (autoc engaged), cover GPS antenna ~15–20 s with foil/metal cup → 25 s uncover → disarm → confirm `nav_span_scan.py --blackbox --eph-cap-cm 3000` flags `LOW_SATS`, EPH growth, freeze, and reacquire step while autoc stays engaged.

### C. Pre-Flight Software & Config Closeout (On Spark)
7. **`inav_default_alt_sensor` decision (`T043`):** Apply `GPS_ONLY` (if O6 baro prop-wash confirms; O1 EPV p95 was **`2.07 m`**, well under `5 m`).
8. **`T045` / `T046` / `T049`:** Complete FR-007 review & FR-007b mount review in `config-changeset-art1.md`, capture final flight `diff all`, and write back into `xiao/inav-hb1.cfg`.
9. **Optional `T110` remaining items:** Bench FC (`MAMBAF722_2022A`) mirror check, L6 (`BENCH_STALL_HOOK`), L8 UART4 stray-byte injection.
10. **`T112` / `T112b` / `T112c`:** Check the `045-t3` 800-gen M1 bake on GB10, generate `nn_program_generated.cpp` (`nn2cpp`), flash Xiao, install fresh wing bands, and fly the 045 M1 acceptance flight!
