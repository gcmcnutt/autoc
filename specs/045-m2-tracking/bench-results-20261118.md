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
