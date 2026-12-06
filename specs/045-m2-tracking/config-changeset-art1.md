# 045 — Configuration change set, article 1 (MATEKF722MINI, INAV 8.0 `38ff0d29`)

Format: [data-model.md](data-model.md) § Configuration change set (FR-007, 007a, 007b, 008, 008a, 009, 027). One change set for
the re-fly. Base = the configuration of record, [`xiao/inav-hb1.cfg`](../../xiao/inav-hb1.cfg) @ `91abd4d` (the 11-08 flight).

⚠️ **Status (2026-11-12)**: the ✅ rows are **on the FC** (applied with [`inav_cli_apply.py`](inav_cli_apply.py): set → get read-back
→ save → reboot → read-back). The repo's config of record is **deliberately not updated** until T049 (operator: not before the
research settles). ⏳ rows are pending, each with the task that settles it. **Failsafe settings are not in this change set**: they
change only through the safety ladder (tasks Phase 10, L7). The companion-UART setting (R-7) is ladder step L8.

Classes: **A** inside the ACRO rate loop (dynamics) · **B-acc** what the policy observes, accuracy only · **B-delay** what the
policy observes, delay / filtering · **C** navigation estimate / GPS · **D** fallback · **E** logging · **HW** hardware.
FR-017: no A or B-delay change on the re-fly unless the simulator models it first. "Trained-on effect" says whether the change
moves flight away from what g800 was trained on. The simulator feeds perfect state, so an accuracy-only change moves flight
*toward* training.

## Rows

| # | setting | config of record → re-fly | class | evidence | applies | read-back | trained-on effect |
|---|---|---|---|---|---|---|---|
| 1 ✅ | `gps_ublox_use_galileo` | OFF → **ON** | C | R5; 5–7 sats in 11-08, every drop in a pull | sent to the receiver at boot (`gps_auto_config ON`) | `get` ON; `status` after reboot: **Galileo 1/0 active** (11-11) | none (nav frame quality) |
| 2 ✅ | `gps_ublox_use_glonass` | OFF → **OFF** *(was ON 11-11; reverted OFF 12-05)* | C | `T043 E2` outdoor blackbox (`o3_t054b.01.gps.csv`, `bench-results-20261205-out.md`): 3 concurrent GNSS (GPS+Galileo+GLONASS) at 10 Hz / 57600 baud overloaded SAM-M8Q (16.8% dropped epochs, `p95 = 202 ms`, `max = 503 ms`, eff `8.54 Hz`); SAM-M8Q rates 2 concurrent GNSS (GPS+Galileo) for true 10 Hz | boot | `get` OFF; read-back PASS ([log](bench-20261205-out/o3_apply_glonass_off.txt)); ⏳ confirm `100 ms` zero-drop `*.gps.csv` on Spark | none |
| 3 ✅ | `gps_ublox_use_beidou` | OFF → OFF *(guarded)* | C | a 4th GNSS exceeds the M8's 3; the NAK reverts all three silently (R5) | boot | `get` OFF; `status` BeiDou 0/0 | none |
| 4 ✅ | `gps_dyn_model` | AIR_2G → **AIR_4G** | C | R3: > 2 g for 54–83 % of each span; AIR_4G is u-blox's highest. N1 (drift-report.md): GPS-implied \|f\| / IMU \|f\| falls from ~1.0 at 1.5–2 g to 0.74 at 4 g and 0.55–0.63 above 5 g on all three logs — the receiver's AIR_2G model filtering the manoeuvre | boot | `get` AIR_4G | none |
| 5 ✅ | `init_gyro_cal` | ON → **OFF** | calibration (B-acc) | FR-007a / R5: the boot calibration inherits whatever attitude the aircraft sat at (gravity 909 / 943 / 979 on successive boots); also needed for an in-flight re-arm after an FC reboot (R17) | boot | `get` OFF | none: removes a boot-dependent bias. ⚠️ the gyro zero no longer tracks temperature: re-record per session (quickstart § 0) |
| 6 ✅ | `inav_w_acc_bias` | 0.010 → **0.000** | C | R5: the accel-bias learner is fed by faulted GPS / baro residuals rotated through a wrong attitude, unclamped to 0.25 g | live | `get` 0.000 | none |
| 7 ✅ | `ins_gravity_cmss` | 943.520 → **980.621** *(11-18; 979.700 on 11-11)* | calibration (C) | 11-18, after the accel calibration (row 17): two still, level boots with `init_gyro_cal = ON` measured 980.62 / 980.55; the MSP 12-pose mean \|f\| gives 980.7. 943.52 (11-08) was a boot measurement taken off level or moving on an offset calibration (research R5) | live | `get` 980.621 | none (the estimator's 1 g reference) |
| 8 ✅ | `gyro_zero_x/y/z` | −35 / 34 / 13 → **−31 / 31 / 8** *(11-18; −35 / 32 / 9 on 11-11)* | calibration (B-acc) | still, level boot with `init_gyro_cal = ON` (11-18), repeated on a second boot with the same result; moved +4 / −1 / −1 LSB since 11-11 (< 10 LSB: no per-session re-record needed yet) | boot (used live with cal off) | `get` −31 / 31 / 8 | none |
| 9 ✅ | `align_board_roll` | 1700 → **1738** *(12-05; was 1740 on 11-18, 1736 on 11-12)* | B-acc | 12-05: re-solved with fresh accel zero (`acc_cal_fit.py`, `align_board_yaw` 900 kept, [`bench-results-20261205.md`](bench-results-20261205.md)). The FC is soft-mounted: re-check every session | boot | `get` 1738 | removes the attitude bias the policy sees (B-acc) |
| 10 ✅ | `align_board_pitch` | 0 → **17** *(12-05; was 20 on 11-18, 7 on 11-12)* | B-acc | as row 9 | boot | `get` 17 | as row 9 |
| 11 ✅ | `align_mag_roll / pitch / yaw` | 0 / 0 / 0 (⇒ CW0 + board alignment) → **1730 / 0 / 900** *(12-05)* | B-acc (heading) | R19 / FR-008a / Audit F-02: explicit external-compass path (`useExternal = true`) from measured **7° back-tilt** of GPS puck (arrow on top pointing forward), verified numerically via `compass.c`/`maths.c` + 360° azimuth (`+0.3°` med diff) + ±30° roll/pitch tilts ([`bench-results-20261205.md`](bench-results-20261205.md)) | boot | `get` 1730 / 0 / 900; read-back PASS ([log](bench-20261205/art1_apply_i1_i3_log.txt)) | none (heading accuracy) |
| 12 ✅ | `inav_max_eph_epv` | 1000 → **3000** cm *(12-05)* | C | R5: the cap turns a coast into a freeze + reset; **pinned 3000 cm by N1** (drift-report.md § Pinned values, T029); applied 2026-12-05 | live | `get` 3000.000; read-back PASS ([log](bench-20261205/art1_apply_i1_i3_log.txt)) | none. ⚠️ trades INAV's validity for continuity; the offline flags record EPH regardless |
| 13 ⏳ | `inav_default_alt_sensor` | GPS → **GPS_ONLY**, only if multi-GNSS EPV ≤ ~5 m | C | R5: removes the baro fade (the 26 m Z reset); baro uncompensated for dynamic pressure. Outdoor 10-min static (`o1_static_10min.csv`, 12-05): **EPV med `1.67 m`, p95 `2.07 m`, max `2.38 m`** (≪ `5 m`, strong `GPS_ONLY` candidate; pending O6 baro prop-wash step) | live | — | none |
| 14 ⏳ | blackbox groups | `-MAG -NAV_ACC` → **`MAG NAV_ACC`** | E | FR-014 / R9 (B1): heading and compass analysis; earth-frame acceleration for N1 without reconstruction (T051) | save | — | none |
| 15 ⏳ | `blackbox_rate_denom` | 8 → **8, 16 or 32** | E | the flash write bandwidth with rows 14 on: the fastest with no dropped frames; 1:32 acceptable (operator 2026-11-12) (T051) | save | — | none. At 1:32 gyro-only propagation is coarse (R4 sampling term) |
| 16 ⏳ | `debug_mode` | VIBE → VIBE *(kept deliberately)* | E | the blackbox's only source of accWeight (R9) (T051) | — | — | none |
| 17 ✅ | accelerometer calibration (`acczero_*`, `accgain_*`) | 52 / 25 / −68, 4106 / 4071 / 4050 → **61 / 24 / −143, 4100 / 4071 / 4052** *(12-05; was 56 / 26 / −126 on 11-18)* | calibration (B-acc) | 12-05 (`T035b`): cold boot read `0.9927 g` (`-7.3 mg`, following `0.945–0.953 g` on `12-01` and `0.9805 g` on `12-02`); 11 poses showed pure `-8.3 mg` Z offset; zero-only fit (`acc_cal_fit.py`, RMS `0.7 mg`, worst `1.4 mg`) brought post-reboot level to **`1.00008 ± 0.00114 g`** ([`bench-results-20261205.md`](bench-results-20261205.md)). Outdoor `55 °F` (`12.8 °C`, `bench-results-20261205-out.md`): cold `0.99192 g` (`-8.08 mg`), warm `0.99297 g` (`-7.03 mg`) → ~`0.9 mg/°C` Z temp-coeff | save | `get` PASS ([log](bench-20261205/art1_apply_i1_i3_log.txt)) | none (accuracy). ⏳ re-check level \|f\| at room temp on Spark to confirm rebound to `~1.000 g` (`T035b` stop-gate) |
| 18 ✅ | compass calibration (`magzero_*`, `maggain_*`) | −271 / −393 / −510, 1409 / 1347 / 1370 → **−357 / −395 / −519, 1461 / 1422 / 1456** *(12-05, outdoors)* | calibration (B-acc) | 12-05 (`T044`, after `T038` `align_mag = 1730/0/900`): outdoor pre-check had `+9.5°/-8.8°` bias; 30 s outdoor 3D tumble (`MSP_MAG_CALIBRATION` + `MSP_EEPROM_WRITE`) dropped hard-iron residual to **`0.9%`**, soft-iron `≤ 1.5%`, 8-bearing **RMSE `4.2°`**, mean dip **`59.4°`** ([`bench-results-20261205-out.md`](bench-results-20261205-out.md)) | save | post-reboot `get` PASS ([log](bench-20261205-out/o2_magcal_cli.txt)) | none (heading accuracy) |
| 19 ✋ | `gps_min_sats` | **6, kept** | C | N1: on 11-08 span 1 the receiver kept a 3D fix with 5 sats for 4.5 s and INAV discarded it (GPS_FIX needs ≥ `gps_min_sats`), which started the 2.3 s freeze and the 106 m reset. With multi-GNSS the indoor count is now 13–20, so this may be moot. **Operator 2026-11-12: keep 6 for the re-fly**, which tests whether multi-GNSS removes the 5↔6 edge; revisit if it still dips to 5. The AHRS trust, inertia compensation and CoG heading use a hard-coded 6 regardless (R5) | live | — | none |
| 20 ✅ | `rc_expo` (`control_profile 1`) | 0 → **65** *(2026-12-03)* | A *(modeled first in CRRCSim per FR-017 / `T117`)* | Phase 0d (`t2-m1-postmortem.md` / `plan.md` § Revision 2026-12-03): expands NN ACRO mid-stick resolution (`y(x) = x(0.35 + 0.65 x²)`, `y(±1) = ±1`) while leaving pilot MANUAL 100% linear (`manual_rc_expo = 0`, `manual_rc_yaw_expo = 0` untouched). Applied via `inav_cli_apply.py` (`T122`); `xiao/inav-hb1.cfg` writeback deferred to `T049` | save (`control_profile 1`) | post-reboot `get`: `rc_expo = 65`, `manual_rc_expo = 0`, `manual_rc_yaw_expo = 0`, `roll/pitch/yaw_rate = 36/24/4`; `diff all` vs 2026-12-02 = 1-line delta (`-set rc_expo = 0` / `+set rc_expo = 65`) | matched to fresh `045-t3` training (`hb1_streamer.xml` `rcExpo="65"`) |

Not in this change set (and why): `failsafe_*`, `motorstop_on_low`, `failsafe_procedure` → safety ladder L7. Any rate-loop gain or
filter (`gyro_main_lpf_hz`, `fw_*` rates, notch) → class A / B-delay, held at the config of record (FR-017). `msp_override_channels`
(47) unchanged: the companion's ACRO-through-RC6 is intended; the escape is RC9 off (spec clarify 2026-11-11).

## Article 1 receiver record (FR-008, US4 AS2)

| item | value | source |
|---|---|---|
| module | Matek **M8Q-5883** = u-blox **SAM-M8Q**, with a QMC5883 compass | research R5 (web, 2026-11-11) |
| firmware | `status`: **HW Version UBLOX8, Proto 18.00** ⇒ ROM SPG 3.01 (Galileo-capable); ROM-only, no flash: settings live in battery-backed RAM, and INAV re-sends them every boot (`gps_auto_config ON`). No firmware update possible or needed | bench A5, 11-11 |
| GNSS capabilities | Galileo supported (was 0/0: off), GLONASS default on (config of record had it off ⇒ article 1 flew **GPS-only**), BeiDou 0/0, **max concurrent 3** | bench A5 |
| after rows 1–3 | `status`: GPS 1/1, Galileo 1/0, GLONASS 1/1 active, BeiDou 0/0; **13 sats** indoors (9–10 GPS-only), HDOP 1.37, EPH 1.76 m, EPV 2.65 m | bench, 11-11 |
| nav rate | 2026-12-05 outdoor blackbox (`o3_t054b.01.gps.csv`): 3 GNSS (`GPS+Galileo+GLONASS`) at `10 Hz` / `57600` baud dropped **16.8%** of epochs (`dt med 100.6 ms`, `p95 201.9 ms`, `max 503.4 ms`, eff `8.54 Hz`) ⇒ **`gps_ublox_use_glonass = OFF`** applied (2 GNSS `GPS+Galileo` rated for 10 Hz). ⏳ confirm clean `100 ms` in next `*.gps.csv` (`T043 E2`) | bench E2 (`bench-results-20261205-out.md`) |
| live read 2026-11-12 | `msp_bench_read.py --watch` (indoors, USB, motor off): fix 3D, **16–18 sats**, HDOP 1.20–1.53, EPH 2.0–2.3 m, EPV 2.3–2.8 m, GPS errors 1, timeouts 0; I2C errors 50 (constant: the boot-probe count); cycle ~510 µs, CPU 15 % | this file's T032 check |
| per-satellite C/N0 | not available over MSP on INAV 8.0 (`MSP_GPSSVINFO` is a stub). D4 uses the CLI `gpssats` (disarmed; `exit` reboots) or `gpspassthrough` + u-center; the MSP proxy (sats, HDOP, EPH) covers motor-on comparisons | `fc_msp.c` MSP_GPSSVINFO, `cli.c` `gpssats` |

## Calibration rows (template; one row per calibration, FR-007b / data-model)

| date | quantity | method | level reference | conditions | result | independent check (`cal_verify.py`) | read-back |
|---|---|---|---|---|---|---|---|
| 2026-11-12 | board alignment | gravity-solved, yaw fixed at 90° | flat wing bottom levelled spanwise + chordwise, nose at magnetic north | indoors, bench | `align_board_roll/pitch` 1736 / 7; attitude +0.06 / −0.21° | ⏳ in-flight `nav_accel_fit.py` on the re-fly | PASS (log) |
| *(T035)* | accelerometer 6-point | INAV Configurator | flat wing bottom | bench | `acczero_*`, `accgain_*` | `accel`: ≥ 12 poses, \|f\| 1.000 ± 0.005 g, cross-axis < 1 % | |
| *(T036)* | gyro zero + 1 g reference | `init_gyro_cal ON` for one still boot, values recorded, then OFF | flat wing bottom | bench, note temperature | `gyro_zero_*`, `ins_gravity_cmss` | `gyro-static` (⚠️ integer °/s blackbox: needs dither, see the tool) | |
| *(T037)* | gyro scale factor | 10 turns per axis on a jig, CW then CCW | jig | bench, blackbox denom 1–2 | per-axis scale error | `gyro-scale --turns 10` (CW/CCW pair, bias-free) | n/a (INAV has no gyro scale setting) |
| *(T038)* | compass alignment | measured GPS-panel back-tilt + arrow direction | flat wing bottom | bench | `align_mag_*` | `heading` at 8 bearings (T044) | |
| 2026-12-05 | compass calibration (`T044`) | outdoor 30 s 3D tumble (`MSP_MAG_CALIBRATION` + `MSP_EEPROM_WRITE`), away from metal | flat non-metallic bench | outdoors, 55 °F, post-`T038` (`align_mag = 1730/0/900`) | `magzero = -357 / -395 / -519`, `maggain = 1461 / 1422 / 1456` | `mag`: hard-iron `0.9%`, soft-iron `≤ 1.5%`, mean dip `59.4°`; 8-bearing RMSE `4.2°` (6/8 `≤ 3.2°`); ±30° tilt verified in `I3` | PASS ([log](bench-20261205-out/o2_magcal_cli.txt)) |
