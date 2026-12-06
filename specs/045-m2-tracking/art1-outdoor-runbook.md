# Article 1 Calibration & Bench Closeout — Inside vs Outside Runbook (`045`)

**Article 1**: `MATEKF722MINI` (INAV 8.0 `autoc` `64c4ee39`, `rc_expo = 65`, `manual_rc_expo = 0`, `blackbox_rate_denom = 32` + `MAG` + `NAV_ACC` + `debug_mode = VIBE`) + Xiao BLE Sense (flight log v7).
**Already done & NOT repeated here**: A1–A9, B1–B2, B6/H2 (DROP stays, `failsafe_delay=10`), B10/T091 (L5 MSP audit), C1–C2, T036 (gyro zero `−31/31/8` + `ins_gravity_cmss 980.621`, confirmed 12-02 max `1.63 LSB ≪ 10 LSB`), T051 (`blackbox_rate_denom=32` + `MAG`/`NAV_ACC` 0 drops), T041 no-prop throttle EMI, T042 indoor static 10-min baro drift (`−1.12 m`) + indoor Xiao-ON `gpssats` (`24` locked, `37–39 dB-Hz`), T110 F-08/F-09/polarity/L4/v7 powered no-prop bench, T122 `rc_expo=65` CLI write & readback.

---

## 1. Master Split — Inside (This Host) vs Outside (Laptop)

### A. INSIDE — Done on the main bench host (USB / SERVO, **props OFF**) — ✅ **COMPLETE `2026-12-05`** ([bench-results-20261205.md](bench-results-20261205.md))

| Order | Task | Status | 2026-12-05 Result |
|---|---|---|---|
| **I1** | **T035b** | ✅ Applied *(next-day check open)* | Cold `0.9927 g` (`-7.3 mg`), 11-pose fit (`acczero 61/24/-143`, `align_board 1738/17/900`, `inav_max_eph_epv 3000`) read-back PASS → post-reboot level **`1.00008 ± 0.00114 g`** (`+0.08 mg`). Re-check `\|f\|` on outdoor/next-day session for stop-gate. |
| **I2** | **T037** | ✅ Done | Roll `+2.07% ± 1.6%`, Pitch `-1.03% ± 1.5%`, Yaw **`-1.55%`** (5 CW + 5 CCW pair; within MPU6000 ±3% spec). |
| **I3** | **T038 (F-02)** ⛔ | ✅ Done | Measured **7° back-tilt**, arrow on top pointing forward → `align_mag = 1730 / 0 / 900` (`useExternal = true`, F-02 closed), read-back PASS. 360° azimuth med diff `+0.3°`; ±30° roll/pitch tilt `\|m\|` `< 1.5%`, INAV roll-hold heading `±1°`, pure TC mag `±4.3°`. Ready for outdoor `T044`! |
| **I4** | **T039** | ✅ Done | Xiao loosely mounted underside of top wing foam (~6–7° back-tilt), USB-C forward angled ~7–10° toward right wing. |
| **I5** | **T041 (servo)** | ✅ Done | Elevon full-throw sweep (motor OFF): `Δ\|m\| = +0.48%`, heading `≤ 1°`, `I2C = 50 (Δ0)`. |
| **I6** | **T122 + T110** | ✅ Done *(bench FC / L6 / L8 UART4 optional)* | **I6a `rc_expo=65` vs linear `MANUAL`** verified bit-close against INAV blackbox (`PITCH u=-0.954 → pred/meas -0.898`, full `±360/±240 °/s`); **I6b F-01 TX-off failsafe** (`rxOK Y→N, fs Y, fsPh 0→6`, clean v7 archive `164/164`); **I6c mid-span disarm** (`stopAutoc` + `SpanSummary` before log close, `81/81`); **I6d L2 armed-reboot latch** (`21.8 s` armed + RC9 high w/ ZERO re-engage) + **C1 priming** (`811 ms`). |

*(Post-outdoor closeout on either host: apply `inav_max_eph_epv = 3000` + `inav_default_alt_sensor` decision from `T043` via `inav_cli_apply.py`, run `T049` `diff all` capture & writeback into `xiao/inav-hb1.cfg`, fill `T045`/`T046` review tables in `config-changeset-art1.md`.)*

---

### B. OUTSIDE — Transfer to MSI laptop (Open sky + restrained `[PROP]` runs)

| Order | Task | Setup | What it settles | Pass / Decision Gate |
|---|---|---|---|---|
| **O1** | **T043 (E1–E3)** | `[OUT]` props OFF | Outdoor multi-GNSS active (`GPS + Galileo + GLONASS`, `AIR_4G`), `10 Hz` blackbox `*.gps.csv` interval (`~100 ms`), 10-min open-sky static (sats, HDOP, EPH, EPV) | `~100 ms` nav rate (if `200 ms`, drop GLONASS). Decides `inav_default_alt_sensor`: **`GPS_ONLY` only if EPV ≤ ~5 m**. |
| **O2** | **T044 (E4)** | `[OUT]` props OFF, away from metal | Check level dip (`≈ 61°`) & `\|m\|` at N/E/S/W; run outdoor tumble compass cal if needed; verify 2nd tumble + 8 known bearings + ±30° roll/pitch tilts | `cal_verify.py mag` (`\|m\|` var `< 5%`, dip `≈ 61°`), `cal_verify.py heading` (`< 5°` at all 8 bearings). *(Auto-declination `+12.8° E` already verified exact on 12-02.)* |
| **O3** | **T054 (E5) + T054b** | `[OUT]` props OFF, TX on | **T054 (SC-005):** Armed in bench mode, autoc engaged, cover GPS antenna ~15 s with foil/metal cup, uncover. **T054b:** Include 60–90 s unobstructed engaged autoc before/after cover to test whether the `2.197 s` indoor GPS gap on `12-01` was indoor multipath vs `MATEKF722MINI` UART contention | `nav_span_scan.py --blackbox` flags `LOW_SATS`, EPH growth, freeze, and reacquire step; engagement unchanged. Zero `> 0.5 s` unobstructed GPS gaps at `mspOv 3→2`. |
| **O4** | **T042 (D4 xiao-off)** | `[OUT]` props OFF, disarmed | `gpssats` C/N0 comparison: **Xiao powered ON vs Xiao unplugged/OFF** under identical open sky | Record top/median C/N0 dB-Hz delta (check for Xiao BLE/QSPI RF coupling). |
| **O5** | **T040 (D1)** | `[PROP]` restrained ⚠️ | Mount resonance survey at **`blackbox_rate_denom = 1` (2 kHz)**, `GYRO_RAW + ACC` only: ~20 s idle→full throttle sweep + 3 steady points (~30/60/90%) | `mount_survey.py` separates fixed mount modes vs motor RPM harmonics. **Immediately restore `blackbox_rate_denom = 32` + `MAG NAV_ACC` after dump!** |
| **O6** | **T041 (D2 loaded) + T042 (D3/D4 motor-on)** | `[PROP]` restrained ⚠️ | One restrained prop-on sweep (`denom = 32`, `MAG` + `NAV_ACC` + `VIBE`): (1) **T041** compass heading drift under real 15–25 A prop current + `I2C` error watch; (2) **T042 D3** baro altitude prop-wash step; (3) **T042 D4** sats/HDOP/EPH motor OFF vs 50%/80% | `I2C` errors stay flat (`50`), heading drift under load recorded (`< 5°` ideal; else file mast/lead mitigation), baro step recorded for `T043` alt-sensor decision, GPS C/N0/EPH delta recorded. |
| **O7** | **Capture & Transfer** | `[USB]` disarmed | Dump final `diff all`, `status`, raw blackbox `.TXT` files, and CSVs into `specs/045-m2-tracking/bench-YYYYMMDD-out/`, commit & push back | All raw data + filled results table synced back to main host for `T049` & `config-changeset-art1.md`. |

---

## 2. Laptop Setup & Transfer Checklist (Before Going Outside)

### What to bring outside
- Article 1 (wings levelable on a non-metallic box/stand; **props OFF** for O1–O4, prop + spinner + wrench + heavy tie-down/restraint ready for O5–O6)
- Flight battery (charged, 3S/4S LiPo) + TX (RC9 override switch tested)
- Laptop (MSI) + USB cable to FC (`MATEKF722MINI`) + USB cable to Xiao (optional)
- Phone compass / known outdoor landmarks for 8 bearings (N/NE/E/SE/S/SW/W/NW), away from cars, rebar, power lines, and metal tables
- Aluminum foil hood or metal cup for **O3 (`T054`)** GPS antenna block

### One-time laptop prep (pull repo + verify tools)
```bash
cd ~/autoc
git pull
python3 -c "import serial, numpy; print('deps OK')"
# Find blackbox_decode (adjust path if different on laptop):
BB_DECODE=$(command -v blackbox_decode || echo "$HOME/blackbox-tools/obj/blackbox_decode")
ls -l "$BB_DECODE"
```

### Session environment setup (run at start of outdoor session)
```bash
DATE=$(date +%Y%m%d)
OUT="specs/045-m2-tracking/bench-${DATE}-out"
mkdir -p "$OUT"

# Identify FC port (STM32) vs Xiao — /dev/ttyACM* numbers swap between boots!
for p in /dev/ttyACM*; do
  echo "$p -> $(udevadm info -q property -n "$p" | grep -E 'ID_MODEL=|ID_VENDOR=')"
done

# Set FC_PORT to whichever /dev/ttyACM* reports STM32 / INAV:
FC_PORT=/dev/ttyACM0   # <-- VERIFY ABOVE!
```

> ⚠️ **Standing safety & port rules:**
> 1. **Close INAV Configurator** before running any Python MSP/CLI script (only one process can hold `$FC_PORT`).
> 2. Leaving INAV CLI with `exit` or `save` **reboots the FC** — wait ~10 s before the next CLI/MSP command.
> 3. Keep **props OFF** for **O1–O4**. Only mount the prop for **O5–O6**, with Article 1 **firmly restrained** and everyone clear of the prop arc.
> 4. If using INAV Configurator for the O2 compass tumble cal, close it immediately afterward before running `imu_msp_log.py` or `inav_cli_capture.py`.

---

## 3. Step-by-Step Outdoor Procedures (Execute on Laptop)

### Step O1 — `T043` (E1–E3): Multi-GNSS Active, 10 Hz Nav Rate & 10-Min Open-Sky Static `[OUT, props OFF]`

Place Article 1 outdoors on a non-metallic support with unobstructed sky view. Power FC via USB (or flight battery if USB does not power the SAM-M8Q rail — confirm GPS LED blinking). Wait for 3D fix (~1–2 min).

1. **E1 — Verify constellations & `AIR_4G` active:**
   ```bash
   python3 specs/045-m2-tracking/inav_cli_capture.py "$FC_PORT" "$OUT/o1_cli_status.txt" \
     version status "get gps_ublox" "get gps_dyn_model" "get inav_default_alt_sensor" "get inav_max_eph_epv" gpssats
   ```
   Wait 10 s for FC reboot, then inspect `$OUT/o1_cli_status.txt`:
   - Confirm `GPS 1/1`, `Galileo 1/x active`, `GLONASS 1/x active`, `BeiDou 0/0`, `gps_dyn_model = AIR_4G`.
   - Record the open-sky `gpssats` count and top C/N0 (this is also your **Xiao-ON baseline** for **O4**!).

2. **E3 — 10-minute open-sky static watch (sats, HDOP, EPH, EPV, I2C):**
   ```bash
   python3 specs/045-m2-tracking/msp_bench_read.py --port "$FC_PORT" \
     --watch 600 --interval 1.0 --csv "$OUT/o1_static_10min.csv" --label "multi_gnss_open_sky"
   ```
   *(Optional GPS-only comparison if time permits: briefly test `gps_ublox_use_galileo=OFF` / `gps_ublox_use_glonass=OFF` for 2–3 min, then restore ON — not required if multi-GNSS EPV is cleanly `≤ 5 m`.)*
   - Quick EPH/EPV summary:
     ```bash
     python3 -c "
     import csv, numpy as np
     rows = list(csv.DictReader(open('$OUT/o1_static_10min.csv')))
     for col in ['sats','hdop','eph','epv','i2c_err']:
         vals = [float(r[col]) for r in rows if r.get(col) not in (None,'')]
         if vals: print(f'{col:8s}: min={min(vals):.2f} med={np.median(vals):.2f} p95={np.percentile(vals,95):.2f} max={max(vals):.2f}')
     "
     ```
   - **Decision for `inav_default_alt_sensor`**: `EPV p95 ≤ 5.0 m` → candidate for `GPS_ONLY` (also check baro step in **O6**).

3. **E2 — 10 Hz nav rate check (combined into O3 blackbox or quick 30 s arm):**
   - You can verify `*.gps.csv` `~100 ms` frame interval directly from the **O3** blackbox log below (saves a flash erase/dump cycle). **If `Δt_gps ≈ 200 ms` (5 Hz fallback)**, turn `gps_ublox_use_glonass = OFF` via `inav_cli_apply.py` and re-verify!

---

### Step O2 — `T044` (E4): Outdoor Compass Verification, Calibration & 8-Bearing Check `[OUT, props OFF]`

> ⛔ **Prerequisite:** Indoor **`T038` (F-02)** must already be applied (`align_mag_roll/pitch/yaw` non-zero, matching measured GPS-panel tilt). Stand well clear of cars, fences, concrete rebar, and metal tables.

1. **Check current dip & `|m|` at N / E / S / W (level):**
   ```bash
   python3 specs/045-m2-tracking/imu_msp_log.py --port "$FC_PORT" -o "$OUT/o2_pre_nesw.csv" --seconds 60 --print-every 1.0
   ```
   Hold Article 1 **level** for ~10 s each pointing **True/Mag North → East → South → West** (note whether you used magnetic or true bearings!). Ctrl-C when done.
   ```bash
   python3 specs/045-m2-tracking/cal_verify.py heading "$OUT/o2_pre_nesw.csv" --acc-1g 512 --bearings 0,90,180,270
   ```
   - Check printed `|m|` variation (`< 5%`), dip angle (expect `≈ 61°` at site), and heading error (`< 5°`).
   - Also check the sign of auto-declination (`+12.8° E` verified indoors on 12-02: true heading ≈ mag heading + `12.8°`).

2. **If dip or `|m|` fails (`> 5%` variation or dip off `~61°`), run outdoor compass calibration:**
   - Open INAV Configurator (or CLI `calibrate_mag` / Configurator Sensors → Calibrate Magnetometer).
   - Tumble Article 1 smoothly through **all 3D orientations** over 30 s away from metal (INAV only samples every `~8°` rotation).
   - Save & reboot; **close INAV Configurator**.
   - Record new `magzero_*` / `maggain_*`:
     ```bash
     python3 specs/045-m2-tracking/inav_cli_capture.py "$FC_PORT" "$OUT/o2_magcal_cli.txt" \
       "get align_mag" "get magzero" "get maggain" "get mag_declination"
     ```
     Wait 10 s for reboot.

3. **Independent verification (R6b) — 2nd tumble + 8 known bearings + ±30° roll/pitch tilts:**
   - **2nd tumble (mag ellipsoid check):**
     ```bash
     python3 specs/045-m2-tracking/imu_msp_log.py --port "$FC_PORT" -o "$OUT/o2_tumble_verify.csv" --seconds 45 --print-every 1.0
     ```
     Tumble slowly through all axes for ~35 s, then Ctrl-C.
     ```bash
     python3 specs/045-m2-tracking/cal_verify.py mag "$OUT/o2_tumble_verify.csv" --acc-1g 512 | tee "$OUT/o2_cal_verify_mag.txt"
     ```
     **PASS**: `|m|` variation `< 5%`, dip `≈ 61°`, low hard/soft-iron residual.
   - **8 known bearings (N, NE, E, SE, S, SW, W, NW — level, ~8 s still each):**
     ```bash
     python3 specs/045-m2-tracking/imu_msp_log.py --port "$FC_PORT" -o "$OUT/o2_8bearings.csv" --seconds 100 --print-every 1.0
     ```
     Hold level and still ~8 s at each bearing in order `0, 45, 90, 135, 180, 225, 270, 315` (add a clear brief move between holds; Ctrl-C when done).
     ```bash
     python3 specs/045-m2-tracking/cal_verify.py heading "$OUT/o2_8bearings.csv" --acc-1g 512 \
       --bearings 0,45,90,135,180,225,270,315 | tee "$OUT/o2_cal_verify_heading.txt"
     ```
     **PASS**: `< 5°` heading error at every bearing.
   - **±30° roll/pitch tilt check (`COORDINATE_CONVENTIONS.md` §10 #5):**
     Point nose North (`0°`), log 30 s with `imu_msp_log.py -o "$OUT/o2_tilt_check.csv"`, hold level → roll right 30° → roll left 30° → pitch up 30° → pitch down 30°; confirm heading holds within `±5°` across tilts (no wild yaw swing from wrong `align_mag_*` axis).

---

### Step O3 — `T054` (E5) + `T054b`: Satellite-Block Test & Active-MSP GPS Gap Check `[OUT, props OFF, TX ON]`

**Purpose**: Combine **T054** (SC-005 satellite-block fault detection) and **T054b** (verify whether the `2.197 s` indoor GPS gap at `mspOv 3→2` on `12-01` happens under open sky) in one clean props-off armed run!

1. **Verify props OFF / motor disconnected**, flight battery connected, TX ON, 3D fix with `≥ 8` sats, blackbox at `denom = 32` (`MAG` + `NAV_ACC` + `VIBE`).
2. Check current blackbox used bytes so we only download this new log:
   ```bash
   python3 specs/045-m2-tracking/fc_blackbox_dump.py --port "$FC_PORT" --summary
   # Note "used = <START_O3>"
   ```
3. **Execute the run (no laptop polling during arm, let Xiao drive 20 Hz MSP cleanly):**
   - **0:00** — Arm Article 1 in bench mode (props OFF).
   - **0:05** — Flip **RC9 ON** to engage autoc (confirm servos respond & Xiao engaged).
   - **0:05 – 1:15 (70 s unobstructed)** — Leave GPS antenna completely unobstructed while autoc stays engaged (`T054b` open-sky baseline across `mspOv 3→2`!).
   - **1:15 – 1:35 (~15–20 s blocked)** — Place aluminum foil hood / metal cup completely over the GPS antenna (`T054`). Watch servos/Xiao: engagement MUST stay active with no spurious disengage.
   - **1:35 – 2:00 (25 s recovery)** — Remove foil/cup, allow satellites to reacquire.
   - **2:00** — Flip **RC9 OFF**, then disarm.
4. **Pull blackbox, decode, and run `nav_span_scan.py` + `T043 E2` / `T054b` GPS interval check:**
   ```bash
   python3 specs/045-m2-tracking/fc_blackbox_dump.py --port "$FC_PORT" --start <START_O3> -o "$OUT/o3_satblock.TXT"
   "$BB_DECODE" "$OUT/o3_satblock.TXT"
   # Check GPS interval (E2 ~100 ms) AND unobstructed gaps (T054b):
   python3 -c "
   import csv, glob, numpy as np
   gps = sorted(glob.glob('$OUT/o3_satblock*.gps.csv'))[-1]
   rows = list(csv.DictReader(open(gps)))
   t = np.array([int(r['time (us)'])/1e6 for r in rows])
   dt = np.diff(t)
   print(gps, 'n=', len(t), 'dt med=', np.median(dt)*1e3, 'ms, p95=', np.percentile(dt,95)*1e3, 'ms, max=', dt.max()*1e3, 'ms')
   for i in np.where(dt > 0.25)[0]:
       print(f'  GAP at t={t[i]-t[0]:.2f}s -> {t[i+1]-t[0]:.2f}s: {dt[i]:.3f}s (sats {rows[i].get(\"GPS_numSat\")}->{rows[i+1].get(\"GPS_numSat\")})')
   "
   # Run offline fault detector (SC-005):
   BB_CSV=$(ls -1 "$OUT"/o3_satblock*.01.csv | head -n1)
   python3 specs/045-m2-tracking/nav_span_scan.py --blackbox --bb "$BB_CSV" --eph-cap-cm 3000 | tee "$OUT/o3_nav_scan.txt"
   ```
   - **PASS (`T043 E2`)**: `dt med ≈ 100 ms` (`10 Hz`).
   - **PASS (`T054`)**: `nav_span_scan.py` flags `LOW_SATS`, EPH growth, freeze, and step on reacquire during the foil window; engagement unchanged.
   - **PASS (`T054b`)**: Zero `> 0.5 s` GPS gaps during the 70 s unobstructed engaged segment (confirms `12-01`'s `2.197 s` gap was indoor multipath).
   - *(Also grab the Xiao flight log over BLE v2 or USB `xiao_serial_dump.py` if convenient so we have the matching v7 timestamps.)*

---

### Step O4 — `T042` (D4, Xiao-OFF half): GPS C/N0 With Xiao Unpowered `[OUT, props OFF, disarmed]`

Compare against **O1**'s `gpssats` capture (Xiao ON) in the exact same outdoor spot:
1. Unplug Xiao power/UART (or hold Xiao unpowered) while FC + GPS remain powered and disarmed outdoors.
2. Wait 30 s, then capture `gpssats`:
   ```bash
   python3 specs/045-m2-tracking/inav_cli_capture.py "$FC_PORT" "$OUT/o4_gpssats_xiao_off.txt" status gpssats
   ```
3. Reconnect Xiao, wait 10 s for FC reboot, confirm Xiao relinks cleanly. Compare top/median C/N0 dB-Hz between `$OUT/o1_cli_status.txt` (Xiao ON) and `$OUT/o4_gpssats_xiao_off.txt` (Xiao OFF).

---

### Step O5 — `T040` (D1): Mount Resonance Survey (`denom = 1`, 2 kHz) `[PROP ON, RESTRAINED]` ⚠️

> ⚠️ **SAFETY**: Mount prop, **restrain Article 1 securely** (sandbag/stand/helper holding tail boom well clear of prop arc), clear all people/cables from prop wash.
> ⚠️ **RESTORE RULE**: This step temporarily switches blackbox to `denom = 1` + `GYRO_RAW` to hit 2 kHz. **You MUST restore `denom = 32` + `MAG NAV_ACC` immediately in step 5 below!**

1. **Erase blackbox flash** (or verify ≥ 8 MiB free — 2 kHz fills fast!) and temporarily configure `denom = 1` + `GYRO_RAW`:
   - In CLI (manual or Configurator Blackbox tab — note `inav_cli_apply.py` only does `set` keys, not `blackbox` field toggle):
     - Temporarily set: `blackbox -NAV_POS -NAV_PID -MAG -NAV_ACC -ATTITUDE GYRO_RAW ACC`, `set blackbox_rate_denom = 1`, `save`.
     - *(Tip: capture `blackbox` output first from `o1_cli_status.txt` or `diff all` so you restore the exact original field mask!)*
   - Note current used bytes (`fc_blackbox_dump.py --summary`).
2. **Restrained prop-on run (~35 s total, MANUAL mode, RC9 OFF):**
   - Arm at idle.
   - Smoothly sweep throttle **idle → full over ~20 s**.
   - Hold **3 steady throttle points** (~5 s each at ~30%, ~60%, ~90%).
   - Throttle to 0, disarm.
3. **Pull blackbox & analyze:**
   ```bash
   python3 specs/045-m2-tracking/fc_blackbox_dump.py --port "$FC_PORT" --start <START_O5> -o "$OUT/o5_mount_denom1.TXT"
   "$BB_DECODE" "$OUT/o5_mount_denom1.TXT"
   BB_MOUNT=$(ls -1 "$OUT"/o5_mount_denom1*.01.csv | head -n1)
   python3 specs/045-m2-tracking/mount_survey.py --input "FC:$BB_MOUNT" | tee "$OUT/o5_mount_survey.txt"
   ```
   - Inspect `$OUT/o5_mount_survey.txt`: confirm sampling rate `≈ 2 kHz` (no aliasing warning) and zero sensor saturation; record any fixed mount resonance frequencies/axes for `T046`.
4. **IMMEDIATELY restore flight blackbox settings** (`blackbox_rate_denom = 32`, `MAG` + `NAV_ACC` ON, `GYRO_RAW` OFF, `debug_mode = VIBE` kept), `save`, wait 10 s, and verify with `inav_cli_capture.py`:
   ```bash
   python3 specs/045-m2-tracking/inav_cli_capture.py "$FC_PORT" "$OUT/o5_bb_restored.txt" blackbox "get blackbox_rate_denom" "get debug_mode"
   ```

---

### Step O6 — `T041` (D2 Loaded) + `T042` (D3 Baro Prop-Wash + D4 Motor-On GPS) `[PROP ON, RESTRAINED]` ⚠️

Run with restored flight blackbox (`denom = 32`, `MAG` + `NAV_ACC` + `VIBE`), Article 1 still **firmly restrained** outdoors with 3D GPS fix.

1. Note blackbox start offset (`fc_blackbox_dump.py --summary` → `<START_O6>`).
2. **Start live MSP watch in a terminal** (monitors `I2C` errors, sats, HDOP, EPH, EPV across motor OFF → 50% → 80% → OFF):
   ```bash
   python3 specs/045-m2-tracking/msp_bench_read.py --port "$FC_PORT" \
     --watch 90 --interval 0.5 --csv "$OUT/o6_prop_emi_watch.csv" --label "prop_load"
   ```
3. **Execute restrained prop-on run (~60 s, MANUAL mode, RC9 OFF):**
   - **0:00 – 0:15** — Disarmed/idle baseline (15 s still, motor OFF).
   - **0:15 – 0:30** — Arm, ramp throttle smoothly to **~50%** and hold 10 s.
   - **0:30 – 0:45** — Ramp to **~80–100%** (15–25 A load) and hold 10 s.
   - **0:45 – 0:60** — Cut throttle to idle, disarm, sit still 15 s (lets baro & mag settle back to baseline).
4. **Pull blackbox & check D2 (heading vs current), D3 (baro step), D4 (GPS EPH/sats) & A10 (`I2C`):**
   ```bash
   python3 specs/045-m2-tracking/fc_blackbox_dump.py --port "$FC_PORT" --start <START_O6> -o "$OUT/o6_prop_emi.TXT"
   "$BB_DECODE" "$OUT/o6_prop_emi.TXT"
   ```
   - Inspect `o6_prop_emi_watch.csv`: confirm `i2c_err` stayed completely flat (`50`, 0 runtime errors) and note sats/HDOP/EPH motor OFF vs 50%/80%.
   - Inspect `o6_prop_emi*.01.csv`: check `magADC[0..2]` / `heading` shift and `BaroAlt` step between idle and 80–100% throttle.
   - **Remove prop** once O5 + O6 are complete.

---

### Step O7 — Final Capture & Git Transfer Back to Main Host `[USB, disarmed]`

1. Capture clean post-session `diff all` & `status` (confirms `blackbox_rate_denom = 32`, restored `MAG`/`NAV_ACC`, new `magzero_*`/`maggain_*`, `rc_expo = 65`):
   ```bash
   python3 specs/045-m2-tracking/inav_cli_capture.py "$FC_PORT" "$OUT/o7_post_outdoor_diff.txt"
   ```
2. Fill in the **Section 4 Results Table** below (keep raw `.TXT` blackboxes out of git if huge, or commit the small `.csv` / `.txt` summaries — check file sizes with `du -sh "$OUT"/*` first!).
3. Commit and push from the laptop so the main host can finalize **`T049`** (`inav_max_eph_epv = 3000`, `inav_default_alt_sensor` decision, `xiao/inav-hb1.cfg` writeback) and **`T045`/`T046`** in `config-changeset-art1.md`:
   ```bash
   du -sh "$OUT"/*
   # Stage small .txt / .csv summaries + this filled runbook (leave multi-MB raw .TXT/.csv untracked if > 2 MB)
   git status
   ```

---

## 4. Outdoor Session Results Log (Fill In on Laptop)

- **Date / Location / Temp**: `2026-12-05` / `outdoors (non-metallic bench, open sky)` / `55 °F (12.8 °C)`
- **Pre-condition check**: Indoor `T035b` applied `2026-12-05` (`|f| = 1.0001 g` warm indoors — cold outdoor `|f| = 0.99192 g` (`-8.08 mg`), after 10-min warm-up `0.99297 g` (`-7.03 mg`) → ~`0.9 mg/°C` over `ΔT ≈ -8 °C`; re-check at room temp on Spark), Indoor `T038` `align_mag_*` applied (`1730 / 0 / 900`), `inav_max_eph_epv = 3000`, `rc_expo = 65`, `blackbox_rate_denom = 32`

| Step | Task | Key Measurements | Pass / Decision |
|---|---|---|---|
| **O1** | T043 (E1–E3) | Active GNSS: `GPS+Galileo+GLONASS (AIR_4G)`; `dt_gps` med: `100.6 ms` (p95 `201.9 ms`, max `503.4 ms`, eff `8.54 Hz` — 16.8% dropped epochs on 3-GNSS); 10-min sats `19 (15–21)`, HDOP `1.31 (p95 1.52)`, EPH med/p95 `1.11/1.25 m`, EPV med/p95 `1.67/2.07 m`, `I2C=50 (Δ0)` | `10 Hz` 3-GNSS overloaded → **`gps_ublox_use_glonass = OFF` applied** (re-verify `100 ms` on Spark); `inav_default_alt_sensor` → **`GPS_ONLY` candidate** (pending O6 baro step) |
| **O2** | T044 (E4) | Pre dip `55.1–64.2°` / `\|m\|` var `3.9%` / err `+9.5°/-8.8°`; Recal ran (`Y`, `MSP_MAG_CALIBRATION` + EEPROM save); Post `magzero` `-357/-395/-519`, `maggain` `1461/1422/1456`; 2nd tumble hard-iron `0.9%`, soft-iron `≤1.5%`, raw `std/\|m\|` `2.16%`; 8-bearing RMSE `4.2°` (6/8 `≤3.2°`, worst `7.8°`), mean dip `59.4°`; ±30° tilt verified indoors in `I3` | **PASS** (operator signed off) |
| **O3** | T054 + T054b | Unobstructed `46.9 s` engaged autoc (`15–18` sats): zero multi-second GPS gaps (max `503.4 ms` from 3-GNSS overload above, max pos residual `0.01 m`); Foil block (`T054`): **DEFERRED** | **`T054b` PASS** · `T054` DEFERRED |
| **O4** | T042 (Xiao-off) | `gpssats` Xiao ON (`n=24 unique locked, max 41 dB-Hz` GPS / `38` GLONASS / `36` Galileo); Xiao OFF: **N/A (hardwired to FC rail)** | **SKIPPED (hardwired)** |
| **O5** | T040 (D1) | **DEFERRED** (needs charged flight batteries + prop/restraint); `blackbox_rate_denom=32` never changed | **DEFERRED** |
| **O6** | T041 + T042 (D2/D3/D4) | **DEFERRED** (needs charged flight batteries + prop/restraint) | **DEFERRED** |
| **O7** | Transfer | `o7_post_outdoor_diff.txt` deferred to Spark indoor pickup (`Y` on Spark); `bench-results-20261205-out.md` + `SPARK_HANDOFF_OUTDOOR_REMAINING.md` committed & pushed (`Y`) | **DONE (handoff to Spark)** |
