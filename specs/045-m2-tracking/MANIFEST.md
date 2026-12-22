# 045 — MANIFEST

Record of keys, tags, hashes, builds and gate verdicts for 045. Tasks append to it ([tasks.md](tasks.md)).

## § Starting point (T002)

Branch head at the start of implementation: **`e808cd5`** (2026-11-12, the tasks checkpoint; the last code commit is `78e7d6e`).

| check | result |
|---|---|
| incremental `cmake --build build -j8` + `cd build && ctest` | **55 / 55 passed** (2026-11-12) |
| xiao `pio run -e xiaoblesense_arduinocore_mbed -d xiao` | **SUCCESS**, RAM 53.6 % (127 332 B), flash 45.8 % (371 372 B) |
| clean `bash scripts/rebuild-perf.sh` (Constitution IV / IX) | **OK** at `93a8295` (2026-11-12, operator-approved): binaries present, ctest **55 / 55** on the performance build |
| INAV fork `~/inav` `autoc` @ `1fc3b257c`: `make MATEKF722MINI`, `make HGLRCF722LITE` | **OK** (2026-11-12): `inav_8.0.0_MATEKF722MINI.hex`, `inav_8.0.0_HGLRCF722LITE.hex` |

**The xiao build flown on 11-08** (the base for T062's diff gate). No hash was recorded at the time. The candidate is **`78e7d6e`**
(2026-11-07, "nn2cpp: unrolled is the default"), the last commit touching `xiao/` before the flight; nothing under `xiao/src` or
`xiao/include` has changed since. The generated program in the tree is g800:
`generatedNNWeightId = a5ed3521ea1e70b7`, `generatedNNFirmwareId = cdf4efb6bb6e120b`, source
`autoc-m1/autoc-9223370244339188361-2026-10-20T16:59:47.446Z/gen9200.dmp.zst`, topology `53->32->16r->3`. ⏳ Confirm against the
boot banner (T034).

## § Preservation (T003, T004)

**Flight baseline of record (T004)**, verified 2026-11-12:
- `specs/044-m1-craft-history/artifacts-t1/nn_weights-t1-g800.dat`: SHA-256 prefix **`a5ed3521ea1e70b7`** = the xiao's
  `generatedNNWeightId` (nn2cpp's weight_id is the first 8 bytes of the weight file's SHA-256).
- `autoc-m1` / `autoc-9223370244339188361-2026-10-20T16:59:47.446Z/`: `gen9999` (gen 1) and `gen9200` (gen 800, the last gen) both
  carry **`retain=keep`**.

**xiao flight logs decoded for N1 (T003)**. The CSVs are regenerable from the tracked `.bin`, so they are **not committed**
(`.gitignore`, per the operator's 2026-10-04 rule for decoded flight artifacts). Which decoder reads which version:

| log | format | decoder | ticks / spans |
|---|---|---|---|
| `flight-results/flight-20261108/flight_log_2026-11-09T00-14-08_flight_001.bin` | v6 | `src/analytics/flightlog_decode.py` (today; tag `044-final`) | 1635 / 4 |
| `flight-results/flight-20261018/flight_log_2026-10-18T19-56-02_flight_001.bin` | v5 | tag `043-final` | 1367 / 4 |
| `flight-results/flight-20261018/flight_log_2026-10-18T20-20-32_flight_002.bin` | v5 | tag `043-final` | 1693 / 3 |

Regenerate:

```bash
B=flight-results/flight-20261108/flight_log_2026-11-09T00-14-08_flight_001.bin
python3 src/analytics/flightlog_decode.py "$B" -o "${B%.bin}.csv"
git show 043-final:src/analytics/flightlog_decode.py > /tmp/flightlog_decode_043.py
for B in flight-results/flight-20261018/flight_log_*.bin; do python3 -I /tmp/flightlog_decode_043.py "$B" -o "${B%.bin}.csv"; done
```

## § N1 drift report (US3, T024–T029, 2026-11-12)

[`drift-report.md`](drift-report.md) + [`n1/`](n1/). Headlines: the GPS specific-force reference is invalid above ~2 g on all three
logs (AIR_2G), so attitude drift is not resolvable below ~10° and neither INAV nor gyro-only is shown better under load; the
span-local IMU propagator drifts 45–636 m by span end, so any companion frame needs GNSS aiding; the 11-08 freeze began when 5 sats
fell below `gps_min_sats` 6; < 1° is not reachable by any un-aided source, working target "smooth and ≲ 3°". Pinned: FROZEN ≥ 2
ticks, STEP_XY 5 m, STEP_Z 5 m, `inav_max_eph_epv` 3000 cm. Reproduce (10-18 log `.02` needs decoding first; decodes are not
tracked):

```bash
~/blackbox-tools/obj/blackbox_decode --index 2 flight-results/flight-20261018/blackbox_log_2026-10-18_125223.TXT
python3 specs/045-m2-tracking/span_attitude.py
python3 specs/045-m2-tracking/nav_dead_reckon.py --span
python3 specs/045-m2-tracking/nav_span_scan.py --blackbox
```

## § Change sets

*(T033 / T049: article 1; T050: article 2.)*

**2026-12-05, T049 COMPLETE**: Full Article 1 045 change set applied, verified post-reboot ([`t049_final_capture.txt`](bench-20261205-out/t049_final_capture.txt)), and synced 1-for-1 into [`xiao/inav-hb1.cfg`](../../xiao/inav-hb1.cfg) (`INAV/MATEKF722MINI 8.0.0 64c4ee39`, `rc_expo = 65` / `manual_rc_expo = 0`, `align_mag = 1730/0/900`, `magzero = -357/-395/-519`, `maggain = 1461/1422/1456`, `acczero = 61/24/-143`, `align_board = 1738/17/900`, `gyro_zero = -31/31/8`, `ins_gravity_cmss = 980.621`, `gps_dyn_model = AIR_4G`, `gps_ublox_use_galileo = ON`, `gps_ublox_use_glonass = OFF`, `inav_max_eph_epv = 3000`, `inav_default_alt_sensor = GPS_ONLY`, `blackbox_rate_denom = 32` + `MAG` + `NAV_ACC` + `debug_mode = VIBE`).

**2026-11-18 check, article 1 vs the 11-08 flight**: a read-only `dump all` ([capture](bench-20261118/art1_cli_dumpall_20261118.txt)) differs from `xiao/inav-hb1.cfg` in exactly the 13 settings of change-set rows 1–11; INAV firmware `38ff0d29` and the NN (`firmware_id cdf4efb6bb6e120b`, `weight_id a5ed3521ea1e70b7`) unchanged; the xiao firmware differs in ground-side code only ([results](bench-results-20261118.md)).

**2026-11-18, T035**: accel calibration 52 / 25 / −68, 4106 / 4071 / 4050 → 56 / 26 / −126, 4100 / 4071 / 4052 and board alignment 1736 / 7 → 1740 / 20 (yaw 900) applied and read back; after-check worst 1.2 mg, level −0.01 / −0.02° ([results](bench-results-20261118.md)). Not yet in `xiao/inav-hb1.cfg` (T049).

## § Builds

| date | task | what | result |
|---|---|---|---|
| 2026-11-12 | T005–T008 | US1 read-through cache (`src/util/s3_run_selector.cc`, 9 new tests in `tests/s3_run_selector_tests.cc`) | incremental build + ctest **55 / 55**; `s3_run_selector_tests` 17 / 17 |

**T008 hand checks** (real `dmp-dump … --meta-only` on 044-t1 `gen9200.dmp.zst`, 52.9 MB):
unset ⇒ `dmp cache: disabled (AUTOC_DMP_CACHE unset)` on stderr; miss ⇒ 3.3 s, entry filled (52 898 609 B, compressed as in S3);
hit ⇒ 0.49 s; a truncated entry ⇒ `rc=1`, `dmp cache: corrupt entry <path> (zstd decompress failed …)`, no re-fetch; an
uncreatable dir ⇒ `rc=1`, `dmp cache: AUTOC_DMP_CACHE=<path> cannot be created: Not a directory`.

| date | task | what | result |
|---|---|---|---|
| 2026-11-12 | T010–T012 | US1 write-through (`s3PutDmpBlob` → `dmpCacheStore` after a successful put) + `scripts/dmp_cache_sweep.sh` | incremental build + ctest **55 / 55**; `s3_run_selector_tests` 20 / 20; sweep dry-run/apply checked on fake entries (pinned run kept, gone-from-S3 run + stale tmp removed) |
| 2026-11-12 | T014–T016 | US2 step 1: firmware instrumentation (`MTU:`, `STAT:`, short-notify count, loop / NEXT gaps, GAP device name), page instrumentation + **Copy log**, USB-serial `LIST` / `DUMP:<file>` + `xiao_serial_dump.py` | xiao `pio run` SUCCESS, RAM 53.7 % (127 588 B), flash 45.9 % (372 620 B); page JS `node --check` OK. ⏳ not flashed (operator, T017) |

**US1 mini run A (T009, read-through)**: `logs/autoc-045-t0-cache-smoke-a.log`, run `autoc-9223370242347031545-2026-11-12T18:22:24.262Z`
(10 gens, ~20 s/gen, dmps ~13.8 MB). `AUTOC_DMP_CACHE=~/autoc-dmp-cache`. Report pass 1: 32 s, filled 10 entries (138.1 MB).
Pass 2 with `--no-cache` (every dmp re-read): 19 s, the cache byte-identical before and after ⇒ every read a local hit, zero
GETs by construction. ⏳ External confirmation from the S3 access logs: `s3_egress_check.py --profile <admin> --run <run-id>
--day 2026-11-12` (the training box's `autoc-generator` user cannot read `autoc-s3-access-logs`).

**US1 mini run B (T013, write-through = SC-001's local half)**: `logs/autoc-045-t0-cache-smoke-b.log`, run
`autoc-9223370242346471150-2026-11-12T18:31:44.657Z`, trained with `AUTOC_DMP_CACHE` set. Training wrote all 10 entries through.
Report pass 1 (25 s) and pass 2 with `--no-cache` (19 s) left the cache byte-identical ⇒ **zero fetches of the run's own dmps**.
⏳ **Held open (operator 2026-11-12):** the access-log confirmation for T009 / T013 and the month-end egress (T113) wait until
the operator is at a host with the admin profile; the training box cannot read `autoc-s3-access-logs`. Sweep on the real cache: `--days 30` keeps both
runs (fresh `retain=expire`); `--days 0` (dry run) would remove both (20 files, 0.28 GB).

## § US2 BLE measurements (T014–T017)

| date | build | what | result |
|---|---|---|---|
| 2026-11-12 | instrumented, old flash read | wired USB dump `flight_001.bin` | 106.9 s (2.8 kB/s); **flash read 101.6 s**, USB write 3.0 s; byte-identical to the 11-08 log |
| 2026-11-12 | + no post-read status poll | console `QPROF` | raw read 137 µs; driver busy-check reports BUSY ~60 ms after a fresh read; raw RDSR = 0x00; `readChunk` **0.16 ms** (was 79.8 ms) |
| 2026-11-12 | same | wired USB dump | **5.98 s (50.3 kB/s)**, flash read 206 ms, USB write 3.2 s; byte-identical |
| 2026-11-12 | same | BLE, Linux central (Chromium 157 / BlueZ, `ble_cdp_probe.py`), ~1 m | 307 968 B in **125.7 s (2.39 kB/s)**, CRC OK, MTU 247, 0 short / 0 dup / 0 errors, RTT median 97.5 ms; STAT read 226 ms + notify 160 ms total |

| 2026-11-12 | v2, window 16 | BLE, Linux central | raw 7.0 kB/s but 501 gaps / 59 rewinds, effective 2.7 kB/s, **disconnected at 33.8 s** (buffer kept for resume) |
| 2026-11-12 | v2, window 2 / 4 / 8 | BLE, Linux central | **19.3 s (15.6 kB/s), 0 gaps** / 17.7 s (17.0 kB/s), 6 recovered gaps / heavy loss + disconnect ⇒ page default 2, firmware cap 8 |
| 2026-11-12 | v2, window 2 | interrupt at 8 s + reconnect + resume | dropped at 134 400 B, resumed from 134 400, done; CRC **645ac948 = the wired dump** (byte-identical) |
| 2026-11-12 | v2 final build (cap 8) | BLE, Linux central | 19.4 s (15.5 kB/s), 0 gaps, CRC OK. xiao `pio run` RAM 53.8 %, flash 46.1 %; ctest **56 / 56** after a clean `rebuild-perf.sh` (+ `ble_dl2_tests` 8 / 8) |

Captures: [`bench-20261112/`](bench-20261112/) (probe JSON with the page's own log, and the xiao console).
| 2026-11-13 | v2 + reload-persistent resume | **Edge 157 / Windows** (the field laptop) | full: **20.9 s (14.4 kB/s)**, 0 gaps, CRC OK; resume after Disconnect / range loss / xiao reset / **arm mid-download** all OK; arm shuts BLE down before the flight file opens ([bench-results-20261113.md](bench-results-20261113.md)) |

## § Gates

- **2026-12-05 — `T112` Gate 1 (`045-t3-m1` g800) & Brittleness Sensitivity (`0.8× / 1.0× / 1.2×`): ✅ PASS** ([`t3-m1-eval.md`](t3-m1-eval.md)):
  - S3: `s3://autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/` (`gen9999`, `gen9346`, `gen9200` pinned **`retain=keep`**); weights [`artifacts-t3/nn_weights-t3-g800.dat`](artifacts-t3/nn_weights-t3-g800.dat); **`weight_id = f9e3217988972c2e`**, **`firmware_id = 1df4f73961057bd5`**.
  - **Gate 1 (`r = 1.000`, 294 scenarios):** `0/294` crashes, `-97,994.757580` bit-exact `tier0-repro` (`Δ = 0.000000`), `pitch 2–3 Hz = 15.70 °/s`, `roll 3–5 Hz = 11.40 °/s`, `load 1.5–5 Hz = 0.391 g`, `flips = 0.98/1.53 /s`, `ac = +0.971/+0.958`, `aP_pitch trk = 0.609`, `aP_roll = 0.831`, `pt_cap trk = 4.86%` (`≥0.95 = 0.42%`), `dist_to_goal = 6.62 m` (`med 3.84 m`), `rotRatio = 3.88×`.
  - **Generalization & Brittleness (`eval-results/2026-12-06T03:16:56Z/`):** 10/10 tiers PASS — `tier2-random 144/144 (100%)`, `tier3-stress 143/144 (99.3%)`, `sens-080 294/294 (374.8)`, `sens-100 294/294 (333.3)`, `sens-120 292/294 (99.3%, 268.2)`.
  - **Gate 2 (`T112e` zero-bake ablation):** `SPECIFIC_ENERGY` `+2.0%` better when zeroed (immediate `046` cut); `SCORE_GRAD` `-12.5%` (prune w/ fresh retrain in `046`); `craft_hist_8` `-38.6%` (keep unless 200-gen retrain A/B clears under `25±6 ms` latency).
  - **Xiao flashed (`T112b`):** `pio run -t upload` SUCCESS (`RAM 53.9% / 127,948 B`, `Flash 46.9% / 380,084 B`), post-flash `mspOK=Y nav=XZ drops=0` verified.
- **2026-12-05 — `T110` Hardware Bench Gate: ✅ PASS** ([`bench-results-20261205.md`](bench-results-20261205.md), [`bench-results-20261205-out.md`](bench-results-20261205-out.md)).
- **2026-12-06 — `T112c`/`T112d` Article 1 Acceptance Flight 1 & `outcome.md`: ✅ PLATFORM & BASELINE READY FOR 046** ([`outcome.md`](outcome.md)):
  - Raw logs: `flight-results/flight-20261206/blackbox_log_2026-12-06.TXT` + `flight_log_2026-12-06T19-24-44_flight_001.bin` (`4` spans, `2,119` ticks, `0` failsafes/drops/overruns/nav-jumps; USB = BLE v2 byte-identical; `dwtEvalCycles = 40,931`).
  - Platform verified: `GPS_ONLY` halved vertical error (`7.58 → 3.77 m`), `AIR_4G` fixed load clamping (`0.92–0.95×` up to `5 g`), 2-GNSS `9.94 Hz`, external compass `+0.66°` bias / `0` motor EMI, v7 airborne transport delay **`26.6 ms` (deconvolved `σ ≈ 0.6–2.0 ms`, `n = 2,175`)**.
  - Gates: `roll35 = 34.18 °/s` (**SC-001 PASS**, `−66%`), `dist = 9.50 m` / `8.05 m` to goal (**SC-003 PASS**, `13.1%` streak), `pitch35 = 46.56 °/s` raw PASS / `42.81` mean-rem (`−13.9%`); `pitch23 = 79.01 °/s` (**SC-002 low MISS**) & `az_osc_m = 2.21 g` (**SC-005 MISS**) traced to stiff fresh-band `3.22 Hz` plant + untuned `fw_ff_pitch = 70` (`1.8–2.4×` pilot ACRO overshoot). Sim A/B (`294` scenarios) confirms `fw_ff_pitch = 50` restores `0/294` crashes on the `12-06` plant and cuts `p23 −32%` / `p35 −54%` at `−2.6%` fitness. US6 shadow IMU deferred (`T069`).

## § Safety ladder

*(one row per step: change, after record, flight, note.)*
