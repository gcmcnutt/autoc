# 045 bench results — 2026-11-18, article 1 (configuration vs the 11-08 flight, B10, safety section 1 close-out)

Desk + USB session; FC on `/dev/ttyACM0`, xiao on `/dev/ttyACM1`. Captures in [`bench-20261118/`](bench-20261118/).

## Is the article still the one that flew on 11-08? (operator: "very careful on each and every change")

| layer | 11-08 flight | now | verdict |
|---|---|---|---|
| INAV firmware | `INAV/MATEKF722MINI 8.0.0 (38ff0d29)` | the same (`version` in the capture; all 9 blackbox logs since) | **unchanged** |
| INAV configuration | config of record [`xiao/inav-hb1.cfg`](../../xiao/inav-hb1.cfg) (`dump all`, 2246 lines) | live `dump all` ([capture](bench-20261118/art1_cli_dumpall_20261118.txt), read-only, 2246 lines) | **13 settings differ, exactly change-set rows 1–11** (table below); nothing else: switches, mixer, rates, filters, failsafe, blackbox, serial all identical |
| NN program | log header: `firmware_id cdf4efb6bb6e120b`, `weight_id a5ed3521ea1e70b7`, 53 inputs / 3 outputs, layout `a505f1be760da67d`, log v6, 50 ms tick | the same, from the 11-13 bench log flight #11 | **unchanged** (T034 A8) |
| xiao firmware | `78e7d6e` (candidate; MANIFEST § Starting point) | 045 dev build | **changed, ground-side only** (list below) |

**FC settings that differ** (`diff` of the two sorted dumps):

| setting | 11-08 → now | change-set row | class |
|---|---|---|---|
| `gps_ublox_use_galileo` / `_glonass` | OFF / OFF → ON / ON | 1, 2 | C (nav) |
| `gps_dyn_model` | AIR_2G → AIR_4G | 4 | C |
| `init_gyro_cal` | ON → OFF | 5 | calibration |
| `inav_w_acc_bias` | 0.010 → 0.000 | 6 | C |
| `ins_gravity_cmss` | 943.520 → 979.700 | 7 | calibration |
| `gyro_zero_y` / `_z` | 34 / 13 → 32 / 9 (`_x` −35 both) | 8 | calibration |
| `align_board_roll` / `_pitch` | 1700 / 0 → 1736 / 7 | 9, 10 | B-acc (attitude the policy sees) |
| `align_mag_roll` / `_pitch` / `_yaw` | 0 / 0 / 0 → 1736 / 7 / 900 | 11 | B-acc (heading) |

No class A (rate loop) or B-delay change. The one change the policy will feel is the board alignment (attitude now reads level
when level; it was off by 3.7° pitch, 1.35° roll), which moves flight toward what g800 trained on (perfect state).

**xiao firmware changes since `78e7d6e`** (`git diff --stat`: 8 files, +448 / −118; all under `xiao/src`, `xiao/include`):
- BLE download v2 (`bluetooth.cpp`, `ble_dl2.h`) and the page; BLE device name and connection interval. BLE is off whenever armed.
- Flash **read** path without the spurious busy poll, download seek, `QPROF` (`flash_logger.cpp`); the write / metadata path is
  untouched.
- USB console `LIST` / `DUMP` / `RESET` / `QPROF` (USB only).
- The 20 Hz loop: one added condition, `slow = downloading && !armed` ⇒ poll INAV at 2 Hz. Never true when armed.
- A corrected comment in `msplink.cpp` (no code).
The flight path (NN, engage / stop logic, MSP traffic, override channels) is byte-for-byte the flown code.

## B10 — the xiao's MSP traffic (R-3 caps)

Per 20 Hz tick the xiao sends **one `MSP2_AUTOC_STATE` request** (blocking, waits for its reply) and, **only while engaged**, one
**`MSP_SET_RAW_RC`** (fire-and-forget; INAV's empty ACK is skipped by the next request's reader). No other MSP command exists in
the code (`msplink.cpp:640`, `:1102`). Measured rate, from the six decodable 11-13 bench logs (flights #3, #6, #8–#11):

| measure | result |
|---|---|
| engaged tick rate | **20.01–20.14 Hz** (1073 ticks, 53.2 s); interval median 51 ms, p99 71 ms, min 22 ms, max 81 ms; 0 skipped ticks |
| state fetch success | **1073 / 1073** |
| traffic, engaged | ~20 requests/s + ~20 RAW_RC/s = **~40 frames/s**; burst (22 ms catch-up interval) ≤ ~45/s |
| traffic, not engaged | 20 requests/s; during a ground BLE download 2/s |

Against R-3: RAW_RC ≤ 50 Hz ✔; total ≤ 50/s ✔; one request outstanding ✔ (plus at most one un-acked RAW_RC); no setting / config
/ reboot commands ✔; no non-MSP bytes ✔ (the console is USB, not the MSP UART). **"Stop all traffic when INAV reports disarmed in
the air"**: RAW_RC stops on any disarm ✔, but the 20 Hz state poll continues (it is how a re-arm is noticed). Read-only; noted for
the R-3 discussion, no change proposed.

## New finding — a xiao that reboots while the FC is armed writes an unreadable log

Dumping all eleven 11-13 bench logs over USB: flights **#5 and #7 fail to decode** (`v6 header slot-name table does not hash to its
layout signature — header corrupt`), and they are **exactly the two logs opened by a xiao that rebooted into an armed FC** (Test B,
path 0 and path 6). The logs cut short by the reset (#4, #6) decode fine. The header is correct for the first 164 / 212 bytes, then
garbled for ~2–3 kB. Mechanism not established *(inf.: on reboot the logger resumes from the last persisted write address, which
lags the bytes actually written, so the new file lands on flash the cut-short flight had already programmed; but the corrupted
bytes are not a pure AND of old and new data, so this is not proven)*. The 045 build left the write / metadata path untouched, so
it most likely predates 045. Effect in flight: only after an in-air xiao reboot (itself rare), and the blackbox covers that flight.
The decoder fails loud. Filed in [BACKLOG](../BACKLOG.md) § 045 deferrals.

## Safety section 1 (T056) — operator decisions 2026-11-18

| item | decision | reason (operator) |
|---|---|---|
| B3 RTH while engaged | **skipped** | cannot be tested on the bench (home is the arm point; the aircraft can't be moved away) |
| B8 FC reboot while flying | **noted, not tested** | a pathology; in flight it is probably a crash |
| H4 INAV power loss while armed | **noted, not tested** | as B8, given the flight envelope |
| B9 emergency-arming sequence | **noted, not tested** | as B8 |
| B7 `failsafe_delay` | **kept at 10** for now | stage 1 is 1.19 s at the xiao's last throttle (B6); the pathology is covered by the pilot |
| LAND vs DROP (R-1) | **DROP stays** | with DROP the surfaces still work and the motor is off: "CFIT is better than powered CFIT" |
| B10 xiao MSP rate | **done** (above) | — |
| H6 GPS brownout | skipped (11-13) | — |
| H5 MSP flood | held | no verified hard power cycle |

## T035 — accelerometer calibration and board alignment (group 2, step 1–3)

USB only, article on the bench. Tools: [`imu_msp_log.py`](imu_msp_log.py) (calibrated accel / attitude over MSP, no arming),
[`cal_verify.py`](cal_verify.py), [`acc_cal_fit.py`](acc_cal_fit.py) (new: fits `acczero` / `accgain` and the board roll / pitch
through INAV's frame chain), [`inav_cli_apply.py`](inav_cli_apply.py).

**Before** ([poses](bench-20261118/accel_poses_before.csv), 17 hand-held still poses = 6 faces + diagonals): level |f| **0.972 g**
(0.999 on 11-11, 0.986 on 11-12, same stored calibration ⇒ the offset drifts); worst |1 − |f|| **28.3 mg** (FAIL); ellipsoid fit
offsets (+4, −2, **−28**) mg, scale ≤ 0.15 %, cross-axis < 0.11 %, residual 0.2 mg ⇒ a single z-offset error.

**INAV Configurator 6-point calibration: failed.** Its positions are in the IMU frame, not the craft frame; on this mount (IMU
`CW180_DEG_FLIP`, board roll ~174°, **yaw 90°**) following the pictures gave the wrong axes. It had **reset the calibration to the
defaults** (zero 0, gain 4096); the 11-08 values were restored and read back ([log](bench-20261118/art1_restore_acc_cal_log.txt)).

**Fit through the frame chain.** INAV applies zero / gain in the sensor frame (`sensors/acceleration.c accUpdate`), then the IMU
alignment, then the board rotation (`boardalignment.c`, `b = Mᵀ a`). Each pose's body-frame mean was mapped back to raw counts and
the zero / gain re-fitted so |f| = 1 g everywhere; the board roll / pitch were solved so the level reference reads f ∥ +z.
⚠️ **Operator-visible mistake, corrected**: the first fit was run with a hand-typed board **yaw of 0** (article 1 has
`align_board_yaw = 900`). x / y were swapped in the fit, and three board values went to the FC in turn (1749 / 3, 1765 / 16,
1768 / −13), each reading worse than predicted. The readings themselves showed the swap (board pitch moved attitude roll); with
yaw 900 the source-exact model reproduces all four level readings to 0.6 mg, and showed the aircraft had not moved. The tool now
takes the settings from a CLI capture (`--from-dump`) instead of typed values.

**Applied** (read back, saved; [log](bench-20261118/art1_apply_acc_board_yaw900_log.txt)):

| setting | 11-08 / 11-12 | 11-18 |
|---|---|---|
| `acczero_x / y / z` | 52 / 25 / −68 | **56 / 26 / −126** |
| `accgain_x / y / z` | 4106 / 4071 / 4050 | **4100 / 4071 / 4052** |
| `align_board_roll / pitch / yaw` | 1736 / 7 / 900 | **1740 / 20 / 900** |

**After** ([poses](bench-20261118/accel_poses_after.csv), [verify](bench-20261118/cal_verify_accel_after.txt)): level |f| **1.0004 g**,
attitude **−0.01 / −0.02°**; 12 poses all PASS, worst **1.2 mg**; ellipsoid offsets (+0.2, +0.4, −0.2) mg, scale ≤ 0.03 %,
cross-axis < 0.11 %, residual 0.2 mg; a re-fit proposes no further change ([fit](bench-20261118/acc_cal_fit_after.txt)).

**Board alignment vs 11-12**: 1740 / 20 against 1736 / 7 (0.4° roll, 1.3° pitch). The FC is soft-mounted, so a degree between
sessions is plausible; board alignment should be re-checked on the level reference each session before a flight.

⏳ **Drift**: the z offset moved ~27 mg between 11-11 and 11-18. Re-read level |f| from a cold boot next session. If it moves more
than ~5 mg, fixed `ins_gravity_cmss` with the acc-bias learner off (change-set rows 6 and 7) needs rethinking before the re-fly.

## T036 — gyro zero and gravity (group 2, step 4)

Aircraft level (same reference as T035) and untouched. `init_gyro_cal = ON` → save → reboot ⇒ INAV's still-boot calibration;
read back; then `init_gyro_cal = OFF` with the recorded values pinned ([on](bench-20261118/art1_t036_gyrocal_on_log.txt),
[boot read](bench-20261118/art1_t036_after_bootcal.txt), [pin](bench-20261118/art1_t036_pin_log.txt),
[final read-back](bench-20261118/art1_t036_readback.txt)).

| | 11-11 | 11-18 boot 1 | 11-18 boot 2 | saved |
|---|---|---|---|---|
| `gyro_zero_x / y / z` | −35 / 32 / 9 | −31 / 31 / 8 | −31 / 31 / 8 | **−31 / 31 / 8** |
| `ins_gravity_cmss` | 979.700 (MSP, old calibration) | 980.621 | 980.552 | **980.621** |
| `init_gyro_cal` | OFF | ON | ON | **OFF** |

The two boots agree exactly on the gyro zeros and within 0.07 mg on gravity, and gravity matches the MSP 12-pose mean |f| with the
new calibration (980.7). The gyro zeros moved +4 / −1 / −1 LSB since 11-11, under the 10 LSB per-session threshold.
Tool fixes on the way: `inav_cli_apply.py` read-back now matches INAV's float echo (`name =  980.621`); `inav_cli_capture.py`'s
empty-capture guard no longer trips on short `get` replies.
