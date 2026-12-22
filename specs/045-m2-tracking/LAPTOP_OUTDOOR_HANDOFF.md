# Laptop Agent Handoff — Article 1 Outdoor Calibration & Prop Bench (`045`)

**Prompt for the laptop session:** *"Read `specs/045-m2-tracking/LAPTOP_OUTDOOR_HANDOFF.md` and `specs/045-m2-tracking/art1-outdoor-runbook.md`, then guide me interactively through the outdoor session (`O1–O7`)."*

---

## 1. Mission & Current State (`2026-12-05`)

You are taking over on the **MSI field laptop** to complete Article 1's **outdoor open-sky & restrained prop-on** calibration items (**Steps `O1`–`O7`** in [`art1-outdoor-runbook.md`](art1-outdoor-runbook.md)).

### Already DONE indoors on the main host — DO NOT REPEAT
All indoor items (`I1–I6`) passed on `2026-12-05` ([`bench-results-20261205.md`](bench-results-20261205.md)):
- **FC (`MATEKF722MINI`, INAV 8.0 `autoc` `64c4ee39`):**
  - `acczero = 61 / 24 / -143`, `accgain = 4100 / 4071 / 4052` (post-reboot level **`|f| = 1.00008 g`**)
  - `align_board = 1738 / 17 / 900`
  - `align_mag = 1730 / 0 / 900` (**exact 7° back-tilt**, `useExternal = true`, **F-02 closed**, 360° azimuth & ±30° tilt sign verified)
  - `inav_max_eph_epv = 3000`, `rc_expo = 65`, `manual_rc_expo = 0`, `blackbox_rate_denom = 32` + `MAG` + `NAV_ACC` + `debug_mode = VIBE`
  - `gyro_zero = -31 / 31 / 8`, `ins_gravity_cmss = 980.621`, `init_gyro_cal = OFF`, `inav_w_acc_bias = 0`
  - Gyro scale measured: Roll `+2.07%`, Pitch `-1.03%`, Yaw `-1.55%` (`T037` done)
  - Servo-sweep EMI motor OFF: `Δ|m| = +0.48%`, heading `≤ 1°`, `I2C = 50 (Δ0)` (`T041` servo half done)
- **Xiao BLE Sense (log v7, `firmware_id=ef3b54084ce1c7df`, `weight_id=c5eb8151782b9ed5`):**
  - `rc_expo = 65` ACRO vs linear MANUAL (`T122`), F-01 TX-off failsafe (`rxOK Y→N, fs Y, fsPh 0→6`), mid-span disarm (`SpanSummary` before log close), C1 priming (`811 ms`), and **L2 armed-reboot no-re-engage latch (`21.8 s` armed + RC9 high w/ zero re-engage)** ALL verified live.

---

## 2. Exact Outdoor Queue (`O1` → `O7`)

Follow the exact commands and pass criteria in [`art1-outdoor-runbook.md`](art1-outdoor-runbook.md) § 3:

1. **Pre-check (`O0`, 10 s, props OFF, level):** Run a 5 s static level `imu_msp_log.py` read to record cold outdoor **`|f|`** for the **`T035b` multi-day MPU6000 Z-offset stop-gate** (`|f| = 1.000 ± 0.005 g`).
2. **`O1` — `T043` (E1–E3, `[OUT, props OFF]`):** Verify `GPS+Galileo+GLONASS` active + `AIR_4G`, capture open-sky `gpssats` (Xiao-ON baseline for `O4`), run 10-min open-sky `msp_bench_read.py --watch 600` → decides `inav_default_alt_sensor` (`GPS_ONLY` only if EPV `≤ ~5 m`). (`10 Hz` `*.gps.csv` check rides on `O3`.)
3. **`O2` — `T044` (E4, `[OUT, props OFF]`, away from metal/vehicles):** Check level dip (`≈ 61°`) & `|m|` at N/E/S/W; run outdoor tumble compass cal if needed; verify 2nd tumble (`cal_verify.py mag`, `< 5%`) + **8 known bearings** (`cal_verify.py heading`, `< 5°`) + ±30° roll/pitch tilts.
4. **`O3` — `T054` (E5) + `T054b` (`[OUT, props OFF, TX ON]`):** Armed in bench mode, RC9 ON (autoc engaged): **70 s unobstructed open sky** (`T054b` verifies zero `> 0.5 s` GPS gaps at `mspOv 3→2` AND `T043 E2` `~100 ms` 10 Hz nav rate) → **~15–20 s foil/metal cup cover** (`T054`) → 25 s uncover → disarm. Pull blackbox (`fc_blackbox_dump.py --start <offset>`), decode, run `nav_span_scan.py --blackbox --eph-cap-cm 3000`.
5. **`O4` — `T042` (D4 Xiao-off, `[OUT, props OFF, disarmed]`):** Unplug/power-off Xiao, capture `gpssats`, compare C/N0 vs `O1`'s Xiao-ON capture; reconnect Xiao.
6. **`O5` — `T040` (D1 mount survey, `[PROP ON, RESTRAINED]` ⚠️):** Temporarily set `blackbox_rate_denom = 1` + `GYRO_RAW ACC` (`2 kHz`), run ~20 s idle→full sweep + 3 steady throttle holds (~30/60/90%), pull blackbox, run `mount_survey.py`. **⛔ IMMEDIATELY restore `blackbox_rate_denom = 32` + `MAG NAV_ACC` + `debug_mode = VIBE` and verify via `inav_cli_capture.py` before `O6`!**
7. **`O6` — `T041` (D2 loaded) + `T042` (D3 baro / D4 motor-on, `[PROP ON, RESTRAINED]` ⚠️):** One 60 s restrained prop-on sweep (`denom = 32`, `MAG` + `NAV_ACC`) with `msp_bench_read.py --watch 90`: 15 s idle → 50% (10 s) → 80–100% / 15–25 A (10 s) → idle 15 s. Check heading drift under current, flat `I2C = 50 (Δ0)`, baro prop-wash step, and GPS sats/EPH delta. **Remove prop when done.**
8. **`O7` — Capture & push back:** Capture final `diff all` (`inav_cli_capture.py`), fill Section 4 of `art1-outdoor-runbook.md`, write `specs/045-m2-tracking/bench-results-YYYYMMDD-out.md`, update `tasks.md` (`T035b`, `T040–T044`, `T054`, `T054b`, `T110` F-02) & `config-changeset-art1.md` (rows 13, 18), commit markdowns + small `.txt`/`.csv` summaries (skip raw `.TXT`/multi-MB CSVs), and `git push` back to `045-m2-tracking`.

---

## 3. Critical Gotchas & Safety Rules

- **Port detection:** `/dev/ttyACM*` swaps between boots — always identify FC (`STM32`/`INAV`) vs Xiao (`XIAO`) with `udevadm info -q property -n /dev/ttyACM* | grep ID_MODEL`.
- **Single port owner:** Close INAV Configurator before running any Python MSP/CLI script.
- **CLI reboots FC:** `inav_cli_capture.py` (`exit`) and `inav_cli_apply.py` (`save`) reboot the FC — wait ~10 s before the next command.
- **Operator approval before FC writes:** Only write settings via `inav_cli_apply.py` (with read-back) after operator approval. (Do NOT update `xiao/inav-hb1.cfg` yet — that's `T049` after returning to the main host.)
- **Known script quirks:**
  - `imu_msp_log.py` divides integer-degree `attitude[2]` by `10` in its live stdout print (so `34.8` printed = **`348°`**; the CSV stores true integer degrees).
  - `numpy >= 2.0`: use `np.ptp(arr)`, not `arr.ptp()`.
  - Sending commands to Xiao USB console: send a leading `\n` first (`\nLIST\n`) to flush any stale buffer bytes.
  - `blackbox_decode`: check `command -v blackbox_decode` or `~/blackbox-tools/obj/blackbox_decode`.
- **Main host training:** The GB10 host is finishing the 800-gen `autoc-045-t3-m1` bake tonight — do not touch training `.ini`s or C++ code from the laptop; keep commits strictly to `specs/045-m2-tracking/` bench records and task/changeset updates.
