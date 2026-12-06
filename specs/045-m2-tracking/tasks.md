---
description: "Task list for 045 — M1 platform cleanup, sim-real parity, safety, calibration & fresh M1 baseline (M2 moved to 046)"
---

# Tasks: 045 — M1 Platform Cleanup, Sim-Real Parity, Safety & Fresh M1 Baseline

**Input**: `specs/045-m2-tracking/`: spec.md (governs; rescoped **2026-11-30**, Phase 0d locked **2026-12-03**), `coordinate-audit.md`, `t2-m1-postmortem.md`, plan.md (§ Revision 2026-11-30 & § Revision 2026-12-03), research.md
(R1–R19), data-model.md, contracts/, quickstart.md, bench-checklist.md, bench-results-20261111.md, bench-results-20261113.md, bench-results-20261118.md.
**Tests**: required (Constitution I & **2026-11-30 Mars Climate Orbiter rule**). Every coordinate, sign, unit, or polarity tweak MUST have an automated unit/sim cross-check test proving BOTH sign and physical magnitude, and every hardware-facing tweak MUST pass an explicit bench verification check before flight (`T105`, `T110`, `docs/COORDINATE_CONVENTIONS.md` §10, `bench-checklist.md` § H).
**Organization**: by user story. ⛔ **Phase order follows spec § Execution order** (0a → 0b/Article 1 cal → 0c parity/safety/config sweep → bench verification & fresh M1 800-gen bake → staged acceptance flights), not the P1/P2/P3 labels.
**Rescoped 2026-11-30 (post-audit, spec § Clarifications 2026-11-30):**
- Completed Phase 0 history (US1 cache, US2 BLE v2 + USB dump, US3 drift report, US4 accel/board cal, US5 offline blackbox flags, US7-A safety before-record & pilot brief) is preserved intact below.
- Remaining Article 1 hardware calibrations (gyro scale T037, **F-02 external QMC5883 compass alignment** T038, outdoor GNSS/mag cal T043–T044, mount/EMI T039–T042, blackbox rate/sat-block T051/T054, `inav-hb1.cfg` writeback T049) stay strictly **BEFORE flight**.
- Phases 11–13 are rescoped to the **2026-11-30 M1 parity/config/doc sweep (US8)**, **INAV/Xiao safety hardening + flight log v7 (US9)**, and **fresh parity-verified M1 800-gen baseline bake + acceptance flight (US10)**.
- ➡️ **All M2 tracking phases (former US8–US11: camera model, `TrackerSignalMode=PERFECT`, sim-only M2 bake, realistic signal) moved cleanly to [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md).**

## Format: `[ID] [P?] [Story] Description`

- **[P]**: can run in parallel (different files, no dependency on an incomplete task)
- **[Story]**: US1 dmp cache · US2 BLE download · US3 drift report · US4 INAV config + role · US5 fault visibility (blackbox) ·
  US6 shadow frame · US7 safety prep + re-fly + safety ladder · US8 M1 parity/config/doc sweep · US9 INAV/Xiao safety + log v7 · US10 fresh M1 baseline bake + flight
- **(operator)**: needs the operator: the article, a flash, an FC write, a flight, `rebuild-perf.sh` or the regression gate.
  Everything else can be done at the desk.

### Standing rules (every task)

- ⛔ No rebuild of a tree while a run launched from that tree is training (workers re-exec `build/bin/autoc`).
- The operator drives `scripts/rebuild-perf.sh`, the regression gate, `git push`, every FC write, every flash and every flight.
  Commits on `045-m2-tracking` are fine. Interactive iteration uses incremental `cmake --build build`.
- FC writes go only through `specs/045-m2-tracking/inav_cli_apply.py` (whitelisted set → get read-back → save), with the operator's
  approval per change set. Close INAV Configurator before any scripted MSP or CLI. The `/dev/ttyACM*` numbers swap between sessions
  (identify by `udevadm` `ID_MODEL`). CLI `exit` / `save` reboots the FC.
- Disconnect the GPS before flashing an INAV controller. The motor is disconnected (or props off) for every [SERVO] item. Props go
  on only for checklist § D, with the article restrained.
- ⚠️ Article 1's FC already carries a change set that is **not** in `xiao/inav-hb1.cfg` (bench-results-20261111.md § Change set and
  § 2026-11-12). Do not write it into the repo cfg before T049.
- ⛔ **Little steps on anything that flies.** The happy path is proven in flight, and a structural change invalidates that. One
  structural change per flight. Fault-path behaviour and INAV failsafe settings change only through the safety ladder (Phase 10).
- Already done on the 2026-11-11/12 bench, not repeated here: checklist A1–A6, A9, C1, C2, the bench half of E1/E2, and the remote
  BLE baseline (F1). See bench-results-20261111.md.
- New backlog items go to `specs/BACKLOG.md` (Constitution X), not to new memory files.

---

## Phase 1: Setup

- [X] T001 Create `specs/045-m2-tracking/MANIFEST.md` with § Starting point, § Preservation, § Change sets, § Builds, § Gates and
  § Safety ladder. Later tasks append keys, tags, hashes, build results and verdicts to it
- [X] T002 (operator) Starting-point build gate on the branch head, recorded in `specs/045-m2-tracking/MANIFEST.md` § Starting
  point: clean `bash scripts/rebuild-perf.sh`; `cd build && ctest` (R15 saw 55/55 at fb4d3ba; record the actual count);
  `~/.platformio/penv/bin/pio run -e xiaoblesense_arduinocore_mbed -d xiao` (baseline RAM 53.6 % / flash 45.8 %). Also record the
  git hash of the xiao build flown on 11-08, which T062 diffs against. No hash was recorded at the time. The candidate is `78e7d6e`
  (2026-11-07), the last `xiao/` commit before the flight; nothing under `xiao/src` or `xiao/include` has changed since. Confirm
  it against the build line in the boot banner (T034)
- [X] T003 [P] Decode the existing xiao logs for N1. `flight-results/flight-20261108/flight_log_2026-11-09T00-14-08_flight_001.bin`
  (header: v6) goes through today's `src/analytics/flightlog_decode.py -o` into a `.csv` beside it. Both
  `flight-results/flight-20261018/flight_log_*.bin` (v5) go through the decoder from tag `043-final` (`git show
  043-final:src/analytics/flightlog_decode.py`, run from the scratchpad). The CSVs are regenerable, so they are **not** committed
  (`.gitignore`, per the 2026-10-04 rule for decoded flight artifacts). Record in MANIFEST § Preservation which tag reads which
  version (`044-final` → v6, `043-final` → v5) and the regeneration commands
- [X] T004 [P] Confirm the flight baseline of record. `specs/044-m1-craft-history/artifacts-t1/nn_weights-t1-g800.dat` must be
  genome `a5ed3521ea1e70b7`. In `autoc-m1`, `autoc-9223370244339188361-2026-10-20T16:59:47.446Z/gen9200.dmp.zst` (gen 800: dmp
  names encode 10000 − gen), gen 1 and the last gen must carry `retain=keep` (`aws s3api get-object-tagging`). Record in MANIFEST
  § Preservation

*(No Foundational phase: the companion-side wire/log change it held is deferred, and nothing else is shared across the stories.)*

---

## Phase 2: User Story 1: training-box reports stop paying egress (P1, phase 0a) 🎯 first, standalone

**Goal**: every dmp read and write on the training box goes through one local cache (contracts/dmp-cache.md, research R1). It
lands in two small steps, each checked with a mini run.
**Independent test**: one full report cycle on a run trained with the cache in place. The S3 access logs show zero GET.OBJECT by
the training box of keys it wrote itself.

### Step 1: read-through (fill on miss)

- [X] T005 [US1] Test first, in the already-registered `tests/s3_run_selector_tests.cc` (no CMake edit, so US1 merges alone).
  Test a read API with an injectable fetch, e.g. `autoc::dmpCacheFetch(const DmpCacheConfig&, bucket, key,
  std::function<std::string()> fetchRaw)`, on a temp dir:
  - hit ⇒ `fetchRaw` is not called;
  - miss ⇒ fetched once and the cache filled with tmp + rename, so the second call hits;
  - the path is `<dir>/<bucket>/<key>`;
  - no `.tmp.<pid>` is left behind, and a stray partial tmp file is never read;
  - a fill into an unwritable dir ⇒ throws with the path in `what()`;
  - a corrupt entry (bad zstd) ⇒ throws with the path, with no re-fetch;
  - disabled ⇒ always fetches, writes nothing
- [X] T006 [US1] Implement it in `include/autoc/util/s3_run_selector.h` + `src/util/s3_run_selector.cc`:
  - read `AUTOC_DMP_CACHE` once (function-local static) and log it once per process (`dmp cache: disabled (AUTOC_DMP_CACHE
    unset)` or `dmp cache: <dir>`);
  - `s3GetDmpBlob` (~line 126) checks the cache before the GET, and caches the compressed body before inflating.

  T005 passes
- [X] T007 [P] [US1] Document `AUTOC_DMP_CACHE` in `docs/toolchains.md` § training box: its purpose, the dir, the one-time full
  re-read after `dmp-dump` is rebuilt (the DSIG cache key in `generate_pngs.sh` changes), and the sweep (T012). `scripts/train.sh`
  and `scripts/generate_pngs.sh` print the effective value at start. The operator sets it in the training box's login environment
  (it is an env var because the Python reports spawn the tools, research R1)
- [X] T008 [US1] Incremental build + ctest. Then check the failure modes by hand (AS2 / AS3): a truncated cached entry ⇒ `dmp-dump`
  stops naming the path; an unwritable dir ⇒ the fill stops naming the path; unset ⇒ the one-line notice and today's behaviour
- [ ] T009 [US1] (operator) Mini run A, read-through. Create `specs/045-m2-tracking/cache-smoke.ini` (a copy of
  `specs/044-m1-craft-history/smoke.ini` with `NumberOfGenerations = 10`). Run `scripts/train.sh
  specs/045-m2-tracking/cache-smoke.ini logs/autoc-045-t0-cache-smoke-a.log` (the pre-run build gate per Constitution IX), then
  `scripts/generate_pngs.sh m1 logs/autoc-045-t0-cache-smoke-a.log` twice with the cache set. When the access logs land
  (`s3://autoc-s3-access-logs/m1/`), count GET.OBJECT per key with a new `specs/045-m2-tracking/s3_egress_check.py`. Expect ≤ 1
  per key (the first report fills; the second reads locally). Record in MANIFEST

### Step 2: write-through

- [X] T010 [US1] Test first, in `tests/s3_run_selector_tests.cc`: `autoc::dmpCacheStore(const DmpCacheConfig&, bucket, key, const
  std::string& compressed)` writes tmp + rename to `<dir>/<bucket>/<key>`, a following fetch hits without calling `fetchRaw`, an
  unwritable dir throws with the path, and disabled writes nothing
- [X] T011 [US1] `s3PutDmpBlob` (~line 142) writes the compressed bytes through `dmpCacheStore` after a successful put. A
  cache-write failure throws with the path: the run must not silently lose its cache. T010 passes
- [X] T012 [P] [US1] `scripts/dmp_cache_sweep.sh -d <dir> [--apply]`, dry-run by default. For each run prefix under
  `<dir>/<bucket>/`, read the retain tag of one object (`aws s3api get-object-tagging`). Delete the local entries of
  `retain=expire` runs older than 30 days. Never touch `retain=keep`. Print what it removes or would remove
- [ ] T013 [US1] (operator) Mini run B, write-through = SC-001: the same mini run as T009 (`logs/autoc-045-t0-cache-smoke-b.log`),
  then reports twice. Expect zero GET.OBJECT from the training box on that run's keys (`s3_egress_check.py`). Record in MANIFEST.
  The month-end egress figure is T113

**Checkpoint**: US1 merged and in use (no CMake edit, no format change). *(2026-12-01, `ba9052e`: `/tmp/autoc-dmp-cache` default + fail-fast `--allow-s3-fetch` / `AUTOC_ALLOW_S3_FETCH=1` landed, `31/31` `s3_run_selector_tests`, verified 0 S3 GETs across 11/11 live cache-only PNGs; T009/T013 remain open for admin S3 access-log confirmation.)*

---

## Phase 3: User Story 2: field log download is fast and survives a drop (P1, phase 0a) 🎯 front task

**Goal**: a ~300 kB log in < 60 s with the phone ~3 m from the aircraft, and an interrupted download that resumes byte-identical
(contracts/ble-download-v2.md, research R2).
**Independent test**: on the bench, download a full-size log, interrupt it mid-transfer, resume, and compare with a wired read.
**Flight safety**: every change here is on ground-only paths. BLE stops at arm, as today. The download-time MSP skip (T021) is gated
on *disarmed and downloading*.

### Step 1: measure first (FR-005: the cause is recorded before it is fixed)

- [X] T014 [US2] Firmware instrumentation in `xiao/src/bluetooth.cpp`, protocol unchanged:
  - status `MTU:<att_mtu>` at connect (`ATT.mtu(handle)`);
  - compare `writeValue`'s returned length with the bytes read (~line 232) and count short writes;
  - track the maximum `loop()` duration and the maximum gap between `NEXT`s;
  - status `STAT:<offset>:<short_writes>:<max_loop_ms>:<max_next_gap_ms>` every 16 chunks, and appended to `DOWNLOAD_DONE`;
  - `BLE.setDeviceName("XIAO-GP")`, so BlueZ stops caching the name "Arduino"
- [X] T015 [US2] Page instrumentation in `xiao/web/flight_logger.html`:
  - an in-memory log with a **Copy log** button;
  - READY t0; per chunk the send time, receive time, `byteLength` against the expected chunk, and offset;
  - errors with name and offset; the disconnect offset and elapsed time;
  - a summary (bytes, s, kB/s, CRC result);
  - the device filter also matches the service UUID `F1706000-…`
- [X] T016 [US2] A wired path, which the xiao lacks today. It is the byte reference for the comparison, and a field fallback with a
  laptop. Add a USB-serial `DUMP:<file>` console command (raw bytes framed with size + CRC32; refused while armed) and
  `specs/045-m2-tracking/xiao_serial_dump.py` to capture it
- [X] T017 [US2] (operator) The measurement of record (quickstart § 8 steps 1–2, checklist F1). Build gate first: `pio run -e
  xiaoblesense_arduinocore_mbed -d xiao` SUCCESS (record RAM and flash in MANIFEST). Then flash T014–T016. The field phone
  downloads a full ~300 kB log at ~3 m (the SC-002 distance), plus one pass at a longer range for the record. Paste the **Copy log** output into
  `specs/045-m2-tracking/ble-measure-YYYYMMDD.md`, plus a `ble_cdp_probe.py` run from the training host. Record the measured cause
  (MTU, round trip, duplicate delivery, MSP-poll stalls) in research.md R2 "Measured" (US2 AS3). ⛔ T018–T022 wait for this record
  — *2026-11-12: the Linux-central record is in R2 (the cause: a spurious driver BUSY after every flash read, then stop-and-wait);
  the field-phone run is still owed*

### Step 2: protocol v2 (tests first)

- [X] T018 [US2] Test first. Write a pure window state machine `xiao/include/ble_dl2.h`: next offset, acked offset, window, resend
  from the ack on a gap, 5 s inactivity ⇒ idle, short notify ⇒ `ERR:SHORT_NOTIFY`. Test it in the new `tests/ble_dl2_tests.cc`
  against a simulated channel that drops, duplicates and reorders notifications. A reference receiver in the test implements the
  contract's page rules: offset-tagged chunks, duplicates ignored, ACK = highest contiguous byte. Assert byte-identical reassembly
  and resume from any cut point. Also test the pure gate predicate `dl2ShouldSkipMspPoll(downloading, armed)` that T021 uses: true
  only when downloading and disarmed; false the moment `armed` goes true. Register the test in `CMakeLists.txt` (⇒ clean `rebuild-perf.sh` before the next
  determinism-affecting run, operator)
- [X] T019 [US2] Firmware v2 in `xiao/src/bluetooth.cpp`, using `ble_dl2.h`:
  - `DL2:<file>:<offset>:<window>` → `READY2:<size>:<chunk>:<mtu>` (chunk = MTU − 3 − 4);
  - notifications `[u32 offset][payload]`, back to back, up to `window` unacknowledged;
  - `ACK:<offset>`, `ABORT`, `DONE2:<size>:<crc32>`, `ERR:<reason>:<offset>`;
  - request MTU 247 after connect. Check that `ATT.exchangeMtu` works from the peripheral role in ArduinoBLE 2.1.0
    (`ATT.cpp:168`); if it does not, size chunks from the MTU the central negotiated (`ATT.mtu`);
  - request a short connection interval and 2M PHY where available.

  T018 passes
- [X] T020 [US2] Clear the download wedge: the 5 s inactivity timeout clears `transferInProgress` and returns
  `xiao/src/flash_logger.cpp` from `FLASH_DOWNLOADING` (~lines 547–556) to idle, so a new `DL2` is accepted without a reconnect
- [X] T021 [US2] `xiao/src/controller.cpp` `controllerUpdate()`: skip MSP polling only when `dl2ShouldSkipMspPoll()` (from
  `ble_dl2.h`, tested in T018) says so, i.e. while a download runs **and** INAV reports disarmed. Arming still stops BLE, as
  today. Verified on the bench in T023
- [X] T022 [US2] Page v2 client in `xiao/web/flight_logger.html`: `DL2` with resume; ACK every N chunks and on a gap; duplicates
  ignored by offset; the received buffer kept across reconnects, keyed by file name + size; CRC32 checked at `DONE2`. The T015
  instrumentation stays
- [X] T023 [US2] (operator) SC-002 acceptance (quickstart § 8 step 3). Build gate first: `cmake --build build && (cd build &&
  ctest)` incl. `ble_dl2_tests`, and `pio run` SUCCESS. Then:
  - with the field phone ~3 m from the aircraft, ~300 kB downloads in < 60 s;
  - walk out of range mid-transfer, reconnect and resume, then `cmp` the result with the T016 wired dump;
  - stop acking mid-transfer for > 5 s without disconnecting: a new `DL2` is accepted without a reconnect (T020);
  - the xiao console shows MSP polling paused during the download and resumed after it (T021);
  - arm mid-download (TX on, motor disconnected): BLE stops and MSP polling resumes at once.

  Record in `ble-measure-YYYYMMDD.md` and MANIFEST

**Checkpoint**: US2 done. The re-fly's download path works.

---

## Phase 4: User Story 3: how wrong the navigation and attitude frame is (P1, phase 0b)

**Goal**: the N1 drift report and the attitude-stability budget (FR-006, FR-006a, SC-003), offline on the committed logs.
**Independent test**: the report reproduces from the committed tools and the 11-08 / 10-18 logs.

- [X] T024 [P] [US3] `specs/045-m2-tracking/span_attitude.py`: add the GPS-derived specific-force reference per window (the
  `nav_accel_fit.py` method: GPS-differentiated acceleration plus gravity in the earth frame, against the body specific force
  rotated by each attitude source). Report the attitude error of INAV and of gyro-only-from-engage at 5 / 10 / 17 s / end per span.
  State the reference's own uncertainty (10 Hz GPS differentiation noise, fitted lag). Take the flights and spans as CLI options,
  with today's two flights as the defaults. Write `specs/045-m2-tracking/n1/attitude_drift.csv`
- [X] T025 [P] [US3] `specs/045-m2-tracking/nav_dead_reckon.py`: add a `--span` mode. It propagates velocity and position from
  engage, span-local, with the body specific force rotated by INAV attitude and by gyro-only attitude, at the 240 Hz blackbox
  rate, against GPS, reported at 5 / 10 / 17 s / end. Write `specs/045-m2-tracking/n1/nav_drift.csv`
- [X] T026 [P] [US3] INAV fault inventory per span. Run `specs/045-m2-tracking/nav_span_scan.py` on the T003 CSVs, and add a
  **blackbox mode** to it that scans navPos / navVel / navEPH / navEPV / numSat: freezes, resets and steps, with times and
  magnitudes. Emit the per-tick residual distributions |Δpos − v̄·Δt| (horizontal and vertical) that set the STEP / FROZEN
  thresholds. Write `specs/045-m2-tracking/n1/faults.csv`. US5's T053 builds the flag output on this mode
- [X] T027 [P] [US3] Datasheet error terms into research.md R4 for MPU6000 (article 1 FC), ICM42688P (article 2 FC) and
  LSM6DS3TR-C (xiao): gyro scale tolerance and nonlinearity, cross-axis, bias instability and temperature drift, g-sensitivity,
  noise density, range and ODR. Fill the budget table per source and per term
- [X] T028 [US3] Write `specs/045-m2-tracking/drift-report.md`, the N1 report of record (data-model § Drift report):
  - per flight × span × source: the R3 columns, attitude drift, velocity and position drift, and INAV's faults;
  - the AS2 answer: the better source in sustained high-load manoeuvres, by how much, with the reference's uncertainty;
  - the attitude-stability budget for each candidate (INAV AHRS, xiao gyro + GNSS-velocity-aided filter, an on-chip-fusion part),
    whether < 1° over a span is reachable, and its error sources (FR-006a);
  - the R4 decision 4 revisit: keep < 1°, or "smooth and < 3°" with 1° kept as the design aim;
  - the reproduction commands (SC-003)
- [X] T029 [US3] Pin values from N1 into `drift-report.md` § Pinned values and `data-model.md`: the FROZEN / STEP thresholds
  (consumed by T053) and the `inav_max_eph_epv` value (research R5: 2000–3000 cm, set from the measured coast durations;
  consumed by T033)

**Checkpoint**: US3 reported. It sizes US6's decision and sets the offline flag thresholds.

---

## Phase 5: User Story 4: INAV configured for all-attitude flight, its role during autoc defined (P1, phase 0b)

**Goal**: one reviewed, recorded, read-back configuration change set per article (FR-007, 007a, 007b, 008, 008a, 009, 010, 027),
and INAV's role written down. This is the core of the re-fly: improved alignment, calibration and INAV sampling and tuning.
**Independent test**: on the bench, the recorded configuration loads and its read-back confirms each setting. The change set is
reviewable against the configuration of record.

### Tooling

- [X] T030 [P] [US4] `specs/045-m2-tracking/cal_verify.py` (research R6b), on a `blackbox_decode` CSV:
  - static-pose segmentation;
  - accel ellipsoid fit (offset, scale, cross-axis) and |f| per pose;
  - the gyro's static residual mean per axis;
  - turn-count gyro scale (∫gyro vs N·360°);
  - mag ellipsoid fit (hard and soft iron), |m| variation and dip;
  - heading at known bearings.

  It prints each R6b pass criterion with PASS / FAIL
- [X] T031 [P] [US4] `specs/045-m2-tracking/mount_survey.py` (research R7): per-axis spectra from a denom-1 blackbox (GYRO_RAW +
  ACC). It separates peaks that track motor RPM / throttle from fixed mount modes and writes a per-board table
- [X] T032 [P] [US4] `specs/045-m2-tracking/msp_bench_read.py`: add per-satellite C/N0 (`MSP_GPSSVINFO`) for checklist D4, and a
  `--watch` mode that logs the I2C error count from MSP status (A10)
- [X] T033 [US4] Create `specs/045-m2-tracking/config-changeset-art1.md` (data-model § Configuration change set). First, the rows
  already on the FC from bench-results-20261111.md (GNSS, AIR_4G, `init_gyro_cal`, `inav_w_acc_bias`, `ins_gravity_cmss`,
  `gyro_zero_*`, `align_board_*`, `align_mag_*`), each with class, evidence, read-back and trained-on effect, plus article 1's
  receiver record (SAM-M8Q, ROM 3.01, max 3 concurrent GNSS: FR-008, AS2). Then the pending rows: `inav_max_eph_epv` (T029),
  `inav_default_alt_sensor` (T043), the blackbox groups and rate (T051). Then the calibration rows, with date, article, level
  reference and conditions. Failsafe settings are **not** in this change set: they move only through the safety ladder (T095)

### Bench and outdoor, article 1 (operator; the scripts run at the desk and results are recorded)

- [X] T034 [US4] (operator) [USB] Checklist A7 + A8. *(A7 2026-11-13: no pulses on loss; A8 2026-11-18: `firmware_id cdf4efb6bb6e120b`, `weight_id a5ed3521ea1e70b7`, log v6, 50 ms tick — read from the flight-log header, identical to the 11-08 flight; poll rate 20.0–20.1 Hz (B10). [results](bench-results-20261118.md))* Record the SBUS receiver's own failsafe mode: it must be "no pulses" or a
  flagged failsafe, never "hold" (R17). Record the xiao boot banner (build, genome `a5ed3521ea1e70b7`, log format version, MSP poll
  rate) by listening only, without racing the 8 s boot window. Results in `bench-results-YYYYMMDD.md`
- [X] T035 [US4] (operator) [USB] C3 *(2026-11-18: INAV's 6-point failed (IMU-frame positions) ⇒ fitted from 17 poses through the frame chain (`acc_cal_fit.py`); after: 12 poses worst 1.2 mg, offsets < 0.4 mg; board re-solved 1740 / 20; `ins_gravity_cmss` re-record goes with T036; [results](bench-results-20261118.md). ⚠️ **2026-12-01 pre-flight drift alert:** stationary level bench reads on `64c4ee39` show persistent **−46 to −53 mg Z offset** — USB `0.945–0.949 g` and battery `0.953 g` in `eval-results/bench-20261201/` — tracked in T035b)*: a 6-point accel calibration on the level reference, then ≥ 12 static poses (blackbox ACC,
  10 s each) through `cal_verify.py`. Pass: |f| = 1.000 ± 0.005 g; cross-axis < 1 % (else record it). Then re-record
  `ins_gravity_cmss` level and still (bench-results 11-12 read |a| 0.986 g). Rows in `config-changeset-art1.md`
- [ ] T035b [US4] (operator) [USB] **Fresh 6-axis accel calibration & multi-day MPU6000 Z-offset drift stability check (Article 1):** run a fresh 6-axis accel calibration on Article 1 and track multi-day static Z-offset stability against the persistent **−46 to −53 mg** MPU6000 Z-axis offset drift observed on clean mass-erased flash `64c4ee39` (seen on both USB `0.945–0.949 g` and battery `0.953 g` in `eval-results/bench-20261201/`). **Stop-gate:** swap the FC (`MATEKF722MINI`) if the Z-offset keeps walking across days after recalibration. Record results in `config-changeset-art1.md` *(2026-12-05 [`bench-results-20261205.md`](bench-results-20261205.md): cold-boot `|f|=0.9927 g` [`-7.3 mg` vs `0.9805 g` 12-02 & `0.949 g` 12-01]; 11-pose zero-only fit `acczero 61/24/-143` + `align_board 1738/17/900` + `inav_max_eph_epv 3000` applied & read-back PASS → post-reboot level **`1.00008 ± 0.00114 g`**; 2026-12-05 outdoor `55 °F` [`bench-results-20261205-out.md`](bench-results-20261205-out.md): cold `0.99192 g` [`-8.08 mg`], 10-min warm `0.99297 g` [`-7.03 mg`] → ~`0.9 mg/°C` Z temp-coeff; re-check at room temp on Spark to confirm rebound to `~1.000 g` & clear stop-gate)*
- [X] T036 [US4] (operator) [USB] C4 + FR-007a. *(2026-11-18: two still, level boots: gyro zero −31 / 31 / 8 both times, gravity 980.62 / 980.55; pinned −31 / 31 / 8, 980.621, `init_gyro_cal` OFF; 943.52 explained in R5; [results](bench-results-20261118.md). 2026-12-02 repeat session check PASS: 10-min static residual `gx=+0.73, gy=-0.01, gz=+1.63 LSB`, max `1.63 LSB ≪ 10 LSB`, `bench-20261202/sec1_static_10min.csv`)* Record the gyro zero and gravity level and still, with `init_gyro_cal = ON` for one
  boot. Then set them with `inav_cli_apply.py`, with `init_gyro_cal = OFF` and `inav_w_acc_bias = 0` (both already on the FC), and
  read them back. Write the explanation of the stored 943.52 cm/s² into research.md R5 and `config-changeset-art1.md`: a boot
  calibration taken off level (909 / 943 / 979 on successive boots, bench-results 11-11). Repeat the read next session; a move of
  more than ~10 LSB ⇒ re-record every session
- [X] T037 [US4] (operator) [USB] C5: the gyro scale factor, from 10 turns per axis on a jig with the blackbox at denom 1–2,
  through `cal_verify.py`. Record it per axis in `config-changeset-art1.md` and in the R4 budget. Above 0.5 % ⇒ noted (INAV cannot
  correct it) *(2026-12-05 DONE [`bench-results-20261205.md`](bench-results-20261205.md): Roll `+2.07% ± 1.6%`, Pitch `-1.03% ± 1.5%` via `gyro_scale_gravity.py`; Yaw **`-1.55%`** bias-free 5 CW + 5 CCW pair via `cal_verify.py gyro-scale`; all within MPU6000 ±3% spec, noted per R6b)*
- [X] T038 [US4] (operator) [USB] **⛔ PRE-FLIGHT GATE [Audit F-02]** C6 + FR-008a. On the level reference, measure the back-tilt of the FC panel and of the GPS panel,
  and confirm the module's arrow points forward. Set **non-zero** `align_mag_roll/pitch/yaw` from the measured GPS tilt (CW270FLIP + tilt,
  research R19; per `coordinate-audit.md` F-02, leaving all three `0` leaves `useExternal = false` and double-applies board alignment `1700/0/900` to the external QMC5883!) with `inav_cli_apply.py` and read it back. Verify bench heading across N/E/S/W and ±30° roll/pitch tilts (`COORDINATE_CONVENTIONS.md` §10 #5). Row in `config-changeset-art1.md`. **Must precede T044**: calibrating a
  mis-aligned compass bakes the error in *(2026-12-05 DONE [`bench-results-20261205.md`](bench-results-20261205.md): measured **7° back-tilt**, arrow on top pointing forward; set `align_mag_roll/pitch/yaw = 1730 / 0 / 900` [`useExternal = true`, verified via `compass.c`/`maths.c`], read-back PASS; 360° azimuth med diff `+0.3°` across 10 turns; ±30° roll/pitch tilt `|m| < 1.5%`, INAV roll-hold heading `±1°`, pure TC mag `±4.3°`; ready for outdoor `T044`)*
- [X] T039 [US4] (operator) [USB] C7: photograph the xiao board in the airframe and record its axes relative to the aircraft in
  `bench-results-YYYYMMDD.md` (feeds US6) *(2026-12-05 DONE [`bench-results-20261205.md`](bench-results-20261205.md): loosely mounted underside of top wing foam [~6–7° back-tilt], USB-C forward angled ~7–10° toward right wing; bay photo `photos/art1-underside-bay-20261111.jpg`)*
- [ ] T040 [US4] (operator) [PROP] D1 mount survey (quickstart § 5): denom 1, GYRO_RAW + ACC, a throttle sweep, then three steady
  points; analyse with `mount_survey.py`; results in `bench-results-YYYYMMDD.md`
- [ ] T041 [US4] (operator) [PROP] D2: heading drift across the throttle range, and with the servos sweeping and the motor off (MAG
  logged); the I2C error count under motor load (`msp_bench_read.py --watch`, A10). Results in `bench-results-YYYYMMDD.md` *(2026-12-01 no-prop throttle sweep PASS `|Δmag|=0.70%`; 2026-12-05 servo-sweep motor-OFF PASS `Δ|m|=+0.48%`, heading `≤1°`, `I2C=50 (Δ0)` [`bench-results-20261205.md`](bench-results-20261205.md); loaded **15–25 A prop-current EMI test** & under-load I2C watch moved to outdoor `O6`)*
- [ ] T042 [US4] (operator) [PROP] D3 + D4: the baro's prop-wash step and a 10 min static baro drift; per-satellite C/N0 via the CLI `gpssats` command (disarmed; leaving the CLI with `exit` reboots the FC) or u-center through `gpspassthrough`. INAV 8.0's `MSP_GPSSVINFO` is a stub that reports no satellites (found 2026-11-12); `msp_bench_read.py --svinfo` falls back to sats / HDOP / EPH, with the
  xiao powered vs unpowered and the motor off vs running. Results in `bench-results-YYYYMMDD.md` *(2026-12-02 indoor static half DONE, `bench-20261202/sec1_static_10min.csv` + `cli_status_gpssats.txt`: 10-min baro drift `-1.12 m` smooth, no HVAC pressure step [max 10 s jump `-7.6 cm`]; `I2C=50` flat [0 runtime errors]; 2026-12-05 outdoor Xiao-ON `gpssats`: 24 unique locked, peak `41 dB-Hz` GPS / `38` GLONASS / `36` Galileo, Xiao-OFF N/A [hardwired to FC rail]; prop-wash step & motor-on GPS still owed in `O6`)*
- [ ] T043 [US4] (operator) [OUT] E1 + E2 + E3, outdoors *(2026-12-05 partial [`bench-results-20261205-out.md`](bench-results-20261205-out.md): **E1 DONE** [`GPS+Galileo+GLONASS`, `AIR_4G` active]; **E3 DONE** [10-min open-sky static: med `19` sats (`15–21`), HDOP `1.31`, EPH med/p95 `1.11/1.25 m`, **EPV med/p95 `1.67/2.07 m`** ≪ `5 m` → strong `GPS_ONLY` candidate pending O6 baro step, `I2C=50 (Δ0)`]; **E2 caught 3-GNSS overload** [`16.8%` dropped 100 ms epochs, `p95=202 ms`, `max=503 ms`, eff `8.54 Hz`] → **`gps_ublox_use_glonass = OFF`** applied & read-back PASS; only `100 ms` zero-drop re-verify + `inav_default_alt_sensor` apply remain)*:
  - after save + reboot, `status` shows GPS + Galileo + GLONASS active;
  - the GPS frame interval in a short blackbox `*.gps.csv` is ≈ 100 ms (200 ms ⇒ drop GLONASS);
  - a 10 min static: sats, HDOP, EPH, EPV, GPS-only vs multi-GNSS.

  That decides `inav_default_alt_sensor` (`GPS_ONLY` only if EPV ≤ ~5 m). Row in `config-changeset-art1.md`
- [X] T044 [US4] (operator) [OUT] E4 + quickstart § 4b (after T038) *(2026-12-05 DONE [`bench-results-20261205-out.md`](bench-results-20261205-out.md): pre-cal N/E/S/W had `+9.5°/-8.8°` bias → ran 30 s outdoor 3D tumble via `MSP_MAG_CALIBRATION` + `MSP_EEPROM_WRITE` → **`magzero = -357/-395/-519`**, **`maggain = 1461/1422/1456`** verified post-reboot; 2nd tumble hard-iron residual **`0.9%`**, soft-iron `≤ 1.5%`; 8-bearing **RMSE `4.2°`** [6/8 `≤ 3.2°`], mean dip **`59.4°`**; ±30° tilt sign verified indoors in `I3`; operator signed off)*:
  - dip and |m| at N / E / S / W, level; expect dip ≈ 61° and equal |m|;
  - the outdoor compass calibration if they are not;
  - a second logged tumble through `cal_verify.py` (residual hard and soft iron);
  - heading at 8 known bearings < 5°.
  - N1 found an INAV heading offset of −8.6 to −18.8° in pre-engage cruise; its size is close to the site's 12.9° declination,
    so check the declination sign / auto-declination before blaming the compass (drift-report.md).

  Rows in `config-changeset-art1.md`

### Review and record

- [ ] T045 [US4] The FR-007 review table in `config-changeset-art1.md`. Class every changed setting as A / B-accuracy / B-delay /
  C / D / E / hardware, with evidence and its effect on what the policy was trained on. For example, the board-alignment change is
  B-accuracy: it removes the 3.7° nose-up bias in the quaternion inputs. Confirm there is no class A or B-delay change (FR-017)
  and no class D (failsafe) change. The board-alignment change (row 9) also rotates the rate loop's gyro axes by 3.6°
  (~6 % roll↔yaw coupling removed). **Operator 2026-11-12: an accuracy fix**: the sim already assumes aligned axes. Sensor-alignment
  variations in the sim (board + compass) are filed in `specs/BACKLOG.md` § 045 deferrals. `gps_min_sats` stays 6 (row 19). State the calibration policy (FR-007a)
- [ ] T046 [US4] The FR-007b mount review per board (FC, xiao, GPS / compass), from T040 plus the level-boot gravity: resonance
  frequency and axis, and the alignment result, in `config-changeset-art1.md`. A mount change is hardware hygiene, recorded as
  A/B-able on the next flight. It is not a re-fly hold unless it saturates a sensor
- [X] T047 [US4] FR-010 / AS4. Confirm research.md R8 holds the per-dependency table: rate loop, state to the companion and
  fallback × "depends on INAV's nav estimate?" × the gates applied during autoc, plus the reduced-role design (built after G2). Add
  the table to R8 if any column is missing. File "build the reduced-role INAV" in `specs/BACKLOG.md`
- [X] T048 [US4] Correct the wrong comment at `xiao/src/msplink.cpp:1093-1095` (comment only; no code change). MANUAL is on RC6,
  which the override holds; `aux 4` is NAV RTH on RC8; the pilot escape is RC9 override off (research R8; the B-8 decision). `pio run` SUCCESS
- [ ] T049 [US4] (operator) The final article 1 change set. Apply any remaining rows with `inav_cli_apply.py`, `save`, reboot, and
  read every row back (FR-009). Capture `diff all` into `specs/045-m2-tracking/bench-YYYYMMDD/`. Then, with the operator's
  approval, write it into `xiao/inav-hb1.cfg` (FR-027) and record the commit in MANIFEST § Change sets (SC-004)

### Article 2 (only if it will fly in the window; FR-019)

- [ ] T050 [P] [US4] (operator) Article 2 (`xiao/inav-hb1-art2.cfg`: HGLRCF722LITE, M10Q-5883). Apply and read back its
  outstanding fixes (`align_mag_yaw = 3600`, `vbat_scale = 1110`) and the GNSS, AIR_4G and calibration-policy rows. Check that its integrated ELRS
  receiver gives **no pulses** on signal loss (operator 2026-11-13; article 1's receiver is set that way): `fc_watch.py`, TX off ⇒
  `rc_link_lost` + `FAILSAFE` within ~1 s. Run quickstart
  §§ 1–4 and 4b and record its receiver identity (A5). Record all of it in a new `specs/045-m2-tracking/config-changeset-art2.md`
  and update `xiao/inav-hb1-art2.cfg`

**Checkpoint**: the US4 change set is on article 1 and in the repo; INAV's role is recorded.

---

## Phase 6: User Story 5: estimator faults visible in every flight, from the blackbox (P1, phase 0b)

**Goal**: the B1 blackbox fields and an offline flag tool (FR-013, FR-014; FR-011 deferred, spec § Clarifications 2026-11-12). No
firmware change.
**Independent test**: outdoors, with autoc engaged on the bench, block the GPS antenna. The offline tool flags the interval in the
blackbox, and the policy keeps flying exactly as before.

- [X] T051 [US5] (operator) B1 and the blackbox rate (FR-014; class E), applied with `inav_cli_apply.py` and read back *(2026-12-01 Article 1 bench: `blackbox MAG`, `blackbox NAV_ACC`, and `set blackbox_rate_denom = 32` applied, saved, and verified post-reboot; `debug_mode = VIBE` retained; `SPIFLASH` 32 MiB with 24.47 MiB / 76.5% free; Xiao re-linked `mspOK=Y nav=XZ`. Powered no-prop bench run `eval-results/bench-20261201/` confirmed `blackbox_rate_denom = 32` [`59.65 Hz`] + `MAG` + `NAV_ACC` with **zero dropped loop iterations** [`2049/2049` exact `dloop == 32`, `accClipCount = 0`]; record rate in `config-changeset-art1.md` with T049)*:
  - enable the `MAG` and `NAV_ACC` field groups;
  - keep `debug_mode = VIBE`: it is the blackbox's only source of accWeight (research R9);
  - set `blackbox_rate_denom` from the write bandwidth. Bench-log with the motor running at 8, 16 and 32 and take the fastest with
    no dropped frames in the decode header. **1:32 (62.5 Hz) is acceptable** (operator 2026-11-12).

  Record the chosen rate and its cost in `config-changeset-art1.md`. At 62.5 Hz, gyro-only propagation is coarse (R4 sampling
  term; 240 Hz already shows a ~3° floor), so the re-fly's attitude check leans on the GPS specific-force reference. Mount content
  is a bench-only measurement (T040 at denom 1)
- [X] T052 [US5] Test first: write `specs/045-m2-tracking/test_nav_flags.py` (plain asserts, `python3` to run) against a committed
  blackbox excerpt of 11-08 span 1 (`specs/045-m2-tracking/fixtures/bb_1108_span1.csv`, cut from
  `flight-results/flight-20261108/blackbox_log_2026-11-08_160651.01.csv`). It must flag the 2.3 s freeze and the 105 m reset, and
  a clean excerpt (span 2) must flag nothing
- [X] T053 [US5] Extend the T026 blackbox mode of `specs/045-m2-tracking/nav_span_scan.py` into flags per engaged span:
  - INVALID: EPH / EPV at or above `inav_max_eph_epv`;
  - FROZEN; STEP_XY / STEP_Z, with the T029 thresholds;
  - LOW_SATS (< 6); GPS frame gaps from the `*.gps.csv`;
  - failsafe phase from the slow frames.

  It prints the `flight_gates.py --drop FILE.csv#SPAN` arguments for flagged spans (FR-013), so the 044 tools are not edited. T052
  passes
- [ ] T054 [US5] (operator) [OUT] SC-005, the satellite-block test (quickstart § 7, checklist E5): 3D fix and ≥ 8 sats, armed in
  bench mode, autoc engaged, motor disconnected, blackbox at the T051 settings. Cover the antenna for ~15 s. Then the tool flags
  LOW_SATS, the EPH growth, the freeze and the step on reacquire, and engagement is unchanged. Record in `bench-results-YYYYMMDD.md`
- [X] T054b [US5] (operator) [OUT] **Outdoor GPS gap investigation under active 20 Hz MSP override (`MATEKF722MINI`):** *(2026-12-05 DONE [`bench-results-20261205-out.md`](bench-results-20261205-out.md): `46.9 s` engaged autoc outdoors [`o3_t054b.01.gps.csv`, `15–18` sats] had ZERO multi-second GPS drops, zero `INVALID_XY`, zero `STEP_XY`, max pos residual `0.01 m` — confirming 12-01's `2.197 s` gap was indoor multipath, not UART contention; also exposed 3-GNSS 10 Hz epoch drops up to `503 ms` fixed via `gps_ublox_use_glonass = OFF`)* investigate the `2.197 s` GPS gap observed on the indoor powered bench (`eval-results/bench-20261201/`, `535.203–537.399 s` right at `mspOv 3→2` override engage despite 17 sats, which pulled bench AHRS pitch `-2.5°` via `imuCalculateGPSacceleration`). Reproduce outdoors with open sky + active 20 Hz MSP override (`blackbox` + `*.gps.csv`) to separate indoor multipath from UART/serial contention on `MATEKF722MINI`. Record verdict in `bench-results-YYYYMMDD.md`
- [X] T055 [P] [US5] `specs/BACKLOG.md`: per-tick companion fault flags deferred (state message v2, flight log v7 tick fields, an
  on-board derivation). The contracts are the design of record. A revived v2 also needs `failsafe_phase`, receiver-signal flags and
  box bits 32–63 (R16 B-5; bench A3: MSP RC OVERRIDE is bit 40)

**Checkpoint**: US5 bench-verified from the blackbox (a G1 item).

---

## Phase 7: User Story 7, part A: safety preparation, with no behaviour change (before the re-fly; FR-015b)

**Goal**: know exactly how today's system behaves in each fault, brief the pilot on it, and lay out the ladder of changes and the
failsafe debate's inputs. Nothing here changes firmware or a saved setting.
**Independent test**: the "before" record, the timelines and the pilot brief exist and agree with each other.

- [X] T056 [US7] (operator) *(closed 2026-11-18 with operator decisions: B3 RTH skipped (not testable on the bench); B8, H4, B9 noted as pathologies, not tested; `failsafe_delay` kept at 10; **DROP stays** (LAND not tested); H6 skipped; H5 held. Measured: [11-13](bench-results-20261113.md), [11-18](bench-results-20261118.md))* The **before** record: run bench-checklist B1–B10 and H1–H4, H6 and H7 on today's firmware and
  configuration, ×3 each (H8), motor disconnected. The candidate failsafe settings are measured **in RAM only, never saved**:
  `failsafe_delay` at 10 / 5 / 3 (B7), and LAND vs DROP (B6 / H1), with the pilot actions and time needed to regain control. This is
  also the bench test of **today's** in-flight re-arm paths (B6 after DROP, B9 emergency arming): each one timed, with its pilot
  action count. H5 (MSP
  flood) stays on hold until a verified hard power cycle exists. Results in `bench-results-YYYYMMDD.md`
- [X] T057 [P] [US7] Trace ANGLE's recovery path from inverted and from vertical in the fork (`~/inav/src/main/flight/pid.c` level
  path, `fw_p_level`) and record it in research.md R17. Any change to surface behaviour after a fault needs this trace first
  (FR-015b (2))
- [ ] T058 [US7] The FR-015b timelines, in `specs/045-m2-tracking/fault-timelines.md`. For each of RX glitch / loss, TX reboot, FC
  reboot / hang, xiao wedge / reboot, GPS brownout and MSP flood:
  - the timeline to stabilised, pilot-controllable flight under **today's** configuration, measured in T056, against the R17 time
    budget (~2.9 s at 100 m);
  - what each candidate change would do to it;
  - throttle to 0 first, in each case;
  - the in-flight re-arm path and its pilot action count, including the transmitter-side option (R-6) and the limits of emergency
    arming (B9).

  This is the input to the failsafe-configuration debate. *Drafted 2026-11-12 from R16–R18 and the source; the measured cells wait for T056.*
- [X] T059 [US7] The pilot brief for **today's** firmware, `specs/045-m2-tracking/pilot-brief.md` (B-7):
  - escape = RC9 override off. With the TX link up, INAV stops merging the xiao's channels within about one RX frame, whatever
    the xiao is doing (verified in source, research R8);
  - RC6 MANUAL does nothing while engaged;
  - RC8 RTH / POSHOLD works only with a valid estimate;
  - after any stop, INAV holds the last command, **including throttle**, for ~1.4 s;
  - after an xiao glitch or reboot, autoc can re-engage by itself ~9 s later if RC9 is still high, so **flip RC9 off after any xiao
    glitch**. That is the whole mitigation for the re-fly: the xiao is left alone (operator 2026-11-12);
  - the DROP re-arm sequence
- [X] T060 [US7] The safety ladder plan, `specs/045-m2-tracking/safety-ladder.md`. It holds the ordered steps (proposed order in
  Phase 10), the rule (one structural change per step: bench before and after, a happy-path g800 flight on that step alone, a short
  note, then the next step), and where the failsafe-configuration debate stands. The operator approves or reorders the steps. A
  pairing of two fault-path-only steps on one flight is the operator's call, recorded with its reason

**Checkpoint**: the safety picture is documented and the pilot is briefed. No safety behaviour has changed (a G1 item).

---

## Phase 8: User Story 7, part B: G1, the re-fly and G2 (P1, phase 1)

**Goal**: fly 044-t1 g800 on the Phase 0 configuration: hardened all-attitude flight (alignment, calibration, INAV sampling and
tuning, more satellites), a better blackbox and the improved field download. Get a log whose nav frame stays continuous through
all-attitude flight with dead-reckoning errors present, or whose faults are flagged and measured (SC-006, SC-007).
**Independent test**: the flight's own logs, analysed with the 11-08 tools plus the offline flags.

- [ ] T061 [US7] The G1 readiness record, `specs/045-m2-tracking/g1-readiness.md`: each spec G1 bullet with its evidence link.
  - US3 report + budget (T028);
  - US4 change set recorded, read back and on the aircraft, including the calibration policy and compass alignment (T049);
  - the reduced-role design written (T047);
  - accel calibration, board alignment and outdoor compass per article (T035–T044, T050);
  - US5 verified from the blackbox (T054), with the blackbox rate chosen (T051);
  - US2 verified on the bench (T023, SC-002): **required**; the re-fly waits for it;
  - no shadow IMU on the re-fly (US6 comes after it);
  - the safety before record, timelines and pilot brief (T056–T060);
  - FR-017: no class A, B-delay or D change (T045);
  - **no structural safety change on the re-fly**.

  (operator) signs it off. Record in MANIFEST § Gates
- [ ] T062 [US7] The pre-flight build (the project's preflight checklist: training → build → flash → configure → verify).
  - `git diff <the 11-08 flight build, T002>..HEAD -- xiao/` shows only US2's ground-only download paths, T016's dump and T048's
    comment. Anything else holds the flight;
  - `xiao/src/generated/nn_program_generated.cpp` is g800 from `specs/044-m1-craft-history/artifacts-t1/nn_weights-t1-g800.dat`
    (regenerate with `nn2cpp`, unrolled by default, only if it differs);
  - `pio run` SUCCESS; (operator) flash; the boot banner shows genome `a5ed3521ea1e70b7`;
  - the INAV firmware is the build flown on 11-08 (no fork change); `diff all` = `xiao/inav-hb1.cfg`
- [ ] T063 [US7] (operator) The session checklist (quickstart § 0, bench-checklist.md § G): erase the xiao log; re-record the gyro
  zero (`init_gyro_cal = OFF`); `diff all` against the repo; read the pilot brief. Tick § G
- [ ] T064 [US7] (operator) Fly the re-fly card (quickstart § 10): article 1, g800, streamer as on 11-08; ≥ 4 engaged spans; ≥ 60
  s of box or circle at altitude in ANGLE or MANUAL (≥ 4 course sectors); optional MANUAL doublets. Note wind and conditions in
  `flight-results/flight-YYYYMMDD/notes.md`. Article 2 flies in the same window if ready (it is the first dropped if the weather
  turns)
- [ ] T065 [US7] Retrieve the BLE v2 download (time it: SC-002 field evidence), the blackbox and the notes into
  `flight-results/flight-YYYYMMDD/`. Decode and commit
- [ ] T066 [US7] The analysis, `specs/045-m2-tracking/flight-analysis-YYYYMMDD.md`:
  - SC-006: the added blackbox fields over 100 % of engaged time, and the offline flags for every span (`nav_span_scan.py`
    blackbox mode);
  - SC-007: spans with a freeze or a reset > 10 m vs 11-08's 1 of 4; otherwise each fault flagged, measured and fed into the US6
    decision;
  - faulted spans listed and excluded (`flight_gates.py --drop …`, from T053's output);
  - tracking and control vs 11-08 as flown (FR-018, AS2);
  - the class-C effect on EPH, EPV, sats and dropouts vs 11-08;
  - the heading check (`nav_heading_check.py`) and alignment fit (`nav_accel_fit.py`), including the R6b in-flight checks;
  - the attitude check against the GPS specific-force reference at the chosen blackbox rate, with the rate's limit stated (T051);
  - the change set it flew (FR-027)
- [ ] T067 [P] [US7] If article 2 flew: `specs/045-m2-tracking/flight-analysis-YYYYMMDD-art2.md`, reported separately with its own
  configuration of record (FR-019, AS3)
- [ ] T068 [US7] The G2 verdict, in the analysis doc and MANIFEST § Gates. Update the active-feature block in `AGENTS.md` and the
  memory pointer `project_045_state.md`. **End of the first implementation pass.** Next: the post-G2 `/speckit.plan` revision
  (phases 2–4), then `/speckit.tasks` again. The safety ladder (Phase 10) starts at its own pace

**Checkpoint G2**: US6, the safety ladder and the M2 phases start after T068.

---

## Phase 9: User Story 6: a span-local inertial frame on the xiao, in shadow (P2, after the re-fly: adopt, narrow or defer)

**Goal**: the decision, with numbers (FR-015), taken after the re-fly. If adopted, the shadow frame runs and logs on its own
flight, and never feeds the policy.
**Independent test**: replayed against a recorded flight's sensor stream, the frame's drift over 17 s is inside US3's budget, with
no discontinuity.

- [ ] T069 [US6] The decision (FR-015, AS1), **after G2** (operator 2026-11-12: the shadow IMU comes after the re-fly): adopt, narrow
  (e.g. INAV attitude + xiao position) or defer. Cite `drift-report.md` (T028), the budget, and the re-fly's analysis (T066), which
  shows how far more satellites and the INAV configuration got without it. If adopted, it flies as its own step, the only
  structural change on its flight. Its order against the safety ladder is the operator's call, recorded in `safety-ladder.md`.
  Record in research.md R4 / R10 § Decision and in MANIFEST § Gates. If deferred, decide whether the IMU driver (T075) still flies
  with raw logging, to collect xiao-IMU data; that needs its own log record, planned at the time. ⛔ T070–T079 run only for adopt
  or narrow
- [ ] T070 [US6] Test first. Write the new `tests/shadow_filter_tests.cc` against a portable `xiao/include/shadow_filter.h` (no
  Arduino):
  - static input ⇒ attitude holds within the bias term;
  - a constant-rate rotation at 416 Hz integrates to the analytic angle (coning);
  - a GPS-velocity update with a large innovation is gated ⇒ COASTING, with no state jump;
  - a handover from an INAV state 3–35 ms old is propagated through the gyro ring buffer to "now";
  - over a full replayed span, no step exceeds a continuity bound (no reset inside a span).

  Register it, and `tools/shadow_replay.cc` (T072), in `CMakeLists.txt` (⇒ clean `rebuild-perf.sh`, operator)
- [ ] T071 [US6] Implement `xiao/include/shadow_filter.h` (data-model § Span-local inertial frame):
  - an error-state filter: attitude quaternion (body → span-local NED), velocity, position, gyro bias; optional accel bias;
  - propagation at IMU rate;
  - 10 Hz GPS-velocity updates from the existing 64 B state message (position and velocity; no v2 needed);
  - innovation gating with a coast, and smooth corrections;
  - states HANDOVER / PROPAGATING / COASTING / FAULTED.

  T070 passes
- [ ] T072 [US6] Replay first (plan N4). `tools/shadow_replay.cc` runs the same filter on a `blackbox_decode` CSV + `*.gps.csv`,
  per span. `specs/045-m2-tracking/imu_shadow_replay.py` drives it over the 11-08 and 10-18 spans and adds § Shadow replay to
  `drift-report.md`: attitude drift against the GPS specific-force reference, and the discontinuity count (must be 0). ⚠️ The
  blackbox runs at 240 Hz, below the filter's design rate; state that limit in the report
- [ ] T073 [US6] Test first, the log change. In `tests/flightlog_roundtrip_tests.cc`: `kFormatVersion == 7`, where v7 = v6 plus a
  `ShadowStateRecord` (type `0x07`, 31 B) and nothing else; it round-trips; `recordSize(0x07) == 31`; a v6 header is refused. In
  `CMakeLists.txt`, rename the decoder fixture `flightlog_v6.bin` → `flightlog_v7.bin` and the fixture names (~lines 407–419)
- [ ] T074 [US6] Log v7 on every consumer, in one change (Constitution III / V):
  - `xiao/include/flight_log_format.h`: version 7, `kShadowState = 0x07` + the packed record, the budget assert for (148 + 31) B
    per tick;
  - `xiao/src/flight_log.cpp`;
  - `src/analytics/flightlog_decode.py`: accepts v7 only, a v5 / v6 file fails naming `043-final` / `044-final`, shadow rows go
    to a separate CSV through `--shadow-out`;
  - `xiao/web/flight_logger.html` (after US2's T022);
  - `tools/renderer.cc`;
  - `specs/044-m1-craft-history/bench_join.py`, `specs/044-m1-craft-history/flight_gates.py` and
    `specs/045-m2-tracking/nav_span_scan.py`.

  T073 passes
- [ ] T075 [US6] The xiao IMU driver, `xiao/src/imu_local.cpp` + `xiao/include/imu_local.h`:
  - LSM6DS3TR-C on Wire1: SCL P0.27, SDA P0.07, power-enable P1.08 driven high, INT1 P0.11;
  - a 416 Hz FIFO (208 Hz fallback) with a watermark, drained in small batches on every `loop()` pass and inside the MSP wait
    loop;
  - a FIFO overrun or an I2C error ⇒ FAULTED (logged, never feeds the NN)
- [ ] T076 [US6] Engage handover and logging. In `xiao/src/msplink.cpp`, initialise the filter once per span from INAV's state at
  engage. In `xiao/src/flight_log.cpp`, write one `ShadowStateRecord` after each TickRecord while engaged. Nothing in the NN path
  reads it
- [ ] T077 [US6] (operator) xiao IMU calibration (FR-007a, quickstart § 9): 6 static faces (mount rotation, accel offset and
  scale), 10 turns per axis (gyro scale), 60 s static (bias), and the temperature sensitivity. Commit it as
  `xiao/include/imu_local_cal.h`
- [ ] T078 [US6] (operator) Bench gate F3: 60 s static and 10 slow turns per axis on the shadow frame. Over a 5 min engaged bench
  run: **0 tick overruns**, and the tick p95 against the 21.6 ms baseline. Record pio RAM and flash in MANIFEST. Then fly it on
  its own flight. Analyse the shadow frame against INAV and the GPS specific-force reference (SC-003a), in
  `specs/045-m2-tracking/flight-analysis-YYYYMMDD.md` for that flight
- [ ] T079 [US6] AS4 / N5. Record in `specs/BACKLOG.md` that sim parity for the companion estimator (N5) gates any training run
  whose policy flies on it. Phase 4 runs on perfect navigation state (spec clarify), so N5 is not built in this pass

**Checkpoint**: US6 flown in shadow on its own flight, or deferred with numbers.

---

## Phase 10: User Story 7, part C: the safety ladder (after the re-fly; FR-015a, FR-015b; one change per step)

**Rule** (spec § Clarifications 2026-11-12): each step is one structural change. Write its tests first, implement it, run the build
gate, then repeat that step's B / H items from T056 ×3 as the after record. Then fly a happy-path g800 flight with that step alone,
and record a note in `safety-ladder.md` and MANIFEST § Safety ladder: the happy path is unchanged and the fault behaviour is as
designed. Only then the next step. The order below is the proposal. `safety-ladder.md` (T060) holds the operator's order.
Fault-path-only steps come first; steps that change every disengage, the MSP path or INAV come later.

**Shared files**: `xiao/src/msplink.cpp` (T048, T076, T081, T084, T087, T089, T093) and the new `tests/xiao_safety_tests.cc`
(T080, T083, T086, T093) are edited one step at a time.

### L1: mode bits by permanent id (B-3; also gives B-5 through the real FAILSAFE bit, with no state-message change)

- [ ] T080 [US7] *(superseded by F-01 deterministic semantic `status_flags` in T106/T107, 2026-11-30; no `MSP_BOXIDS`/`box_map.h` needed)* Test first. Write a pure `xiao/include/box_map.h` that maps permanent ids (ARM, FAILSAFE, NAV RTH, NAV POSHOLD, NAV
  ALTHOLD; ids from `~/inav/src/main/fc/fc_msp_box.c`) to bit positions from an `MSP_BOXIDS` reply. Test it in the new
  `tests/xiao_safety_tests.cc` with the article 1 reply captured on the bench (ARM = bit 0, FAILSAFE = bit 29, ALTHOLD = bit 19)
  as `tests/fixtures/boxids_art1.bin`. A reply without ARM or FAILSAFE ⇒ the map is invalid. Register `xiao_safety_tests` in
  `CMakeLists.txt` (⇒ clean `rebuild-perf.sh`, operator)
- [ ] T081 [US7] *(superseded by F-01 in T106/T107, 2026-11-30)* Implement it in `xiao/src/msplink.cpp` (+ `xiao/src/MSP.cpp`). Request `MSP_BOXIDS` at boot. If the map is
  invalid, refuse engagement and say so on the console. Replace the fixed `MSP_MODE_ARM` / `MSP_MODE_FAILSAFE` bits
  (`xiao/include/MSP.h:77,96`) with the mapped bits, so the failsafe stop watches the real FAILSAFE bit, not NAV ALTHOLD
- [ ] T082 [US7] (operator) After record (B3, H1: the xiao now stops on a real failsafe and not on ALTHOLD), then the L1 flight,
  then the note

### L2: no resume after an in-flight xiao reboot (B-2a)

- [X] T083 [US7] *(2026-11-30, `ba9052e`: `safety::EngageLatch` in `xiao/include/safety_guards.h`, `testL2EngageLatch` in `xiao/test/test_safety_and_log_v7.cc`, 8/8 Xiao safety tests PASS)* Test first, in `tests/xiao_safety_tests.cc`. Write a pure state machine `xiao/include/engage_latch.h`. If the
  first valid state after boot reports armed, this is an in-flight reboot: engagement is blocked until a disarm → arm cycle is
  seen, whatever RC9 does. A cold boot while disarmed is normal
- [X] T084 [US7] *(2026-11-30, `ba9052e`: integrated in `xiao/src/msplink.cpp` + `fault_guard.cpp` with `RESETREAS` & log v7 `kEventRebootBlocked=12`, 2/2 pio envs PASS)* Implement it in `xiao/src/msplink.cpp` (~lines 761–781) and `xiao/src/main.cpp`. Report the reboot with RESETREAS
  and the fault breadcrumb on the console, and in the log through the existing event record if `flightlog_decode.py` accepts a new
  event code without a layout change (otherwise it is a format change for its own step, Constitution V)
- [ ] T085 [US7] (operator) After record (H3: an xiao reset with RC9 high does not re-engage), then the L2 flight, then the note.
  Update `pilot-brief.md`

### L3: bounded run on bad output (B-4, first half)

- [X] T086 [US7] *(2026-11-30, `ba9052e`: `nnInputsValid`/`nnOutputsValid`/`MspStalenessGuard` in `xiao/include/safety_guards.h`, `testL3ValidationAndStaleness` under `-fno-finite-math-only`, 8/8 Xiao safety tests PASS)* Test first, in `tests/xiao_safety_tests.cc`: an NN-output validity check (NaN or out of range ⇒ invalid)
- [X] T087 [US7] *(2026-11-30, `ba9052e`: `flight_path.empty()` timeout fix + `kReasonNnOutputInvalid=9` / `kReasonMspStale=10` in `xiao/src/msplink.cpp` & all v7 decoders, 56/56 ctest & 2/2 pio envs PASS)* In `xiao/src/msplink.cpp`: fix the `flight_path.empty()` early return (~line 409) that skips the 60 s run
  timeout, and stop on invalid output with a new reason `kReasonNnOutputInvalid` (decoders updated in the same change)
- [ ] T088 [US7] (operator) After record, then the L3 flight, then the note

### L4: neutral, motor-off frames on every stop (B-1); this changes every disengage

- [ ] T089 [US7] *(code + unit test done 2026-11-30 in `ba9052e`/T107 via `StopFrameSender` 4-tick 200 ms burst & `stopAutoc` before disarm log close; `pilot-brief.md` update before flight still open)* In `stopAutoc` (`xiao/src/msplink.cpp` ~line 181), on every stop send zero-rate (roll = pitch = yaw = 1500),
  **minimum-throttle** (1000) `MSP_SET_RAW_RC` frames for ≥ 3 ticks (150 ms) so at least one lands, then go quiet. INAV then holds
  that neutral command, with the motor off through `motorstop_on_low`, until its override times out and hands the pilot's
  channels back. RC9 low needs none. Surface behaviour after the hold stays as decided in FR-015b (2) and T057. Update
  `pilot-brief.md` **before** the flight: the pilot will feel this on every span end
- [ ] T090 [US7] (operator) After record (B4, H7: the hold is zero-rate and motor-off), then the L4 flight with the pilot briefed,
  then the note

### L5: the companion's MSP traffic (R-3), in small steps

- [X] T091 [US7] *(2026-12-02 code + B10 audit DONE: ONLY `MSP2_AUTOC_STATE` [read-only 20 Hz, 2 Hz during BLE download] and `MSP_SET_RAW_RC` [20 Hz ONLY while engaged or 4-tick L4 stop burst] exist; max 40 frames/s ≤ 50 Hz cap, ≤ 1 in-flight, all overridden channels [mask 47] populated, zero config/reboot/non-MSP bytes. Disarmed read-only `MSP2_AUTOC_STATE` continues @ 20 Hz to detect arming/RC/failsafe — safe with L8 active. Fold into `research.md` R17 with T115)* Measure first, without changing code. Audit every MSP send path in `xiao/src/msplink.cpp`, `xiao/src/MSP.cpp` and
  `xiao/src/controller.cpp`: commands, rates, the outstanding requests, whether any settings / config / reboot command or non-MSP
  byte can ever be sent. Measure it on the bench (B10: request rate, outstanding requests, bytes on the FC UART). Record it against
  the R-3 caps in research.md R17. If today's traffic is already within the caps with no path to exceed them, record that and close
  L5 here
- [ ] T092 [US7] *(N/A per T091 unless operator wants disarmed read-only `MSP2_AUTOC_STATE` poll gated; safe with L8 active)* Only if T091 finds a path over a cap: a guard on **that one path**, test first in `tests/xiao_safety_tests.cc`,
  then its after record, flight and note. Never a blanket rewrite of the MSP path; each further path is its own step

### L6: control-loop watchdog (B-4, second half)

- [X] T093 [US7] *(2026-11-30, `ba9052e`: `ControlLoopStallWatchdog` in `xiao/include/safety_guards.h`, `mbed::Ticker` + `faultGuardTriggerStallReset()` in `msplink.cpp`/`fault_guard.cpp`, `#ifdef BENCH_STALL_HOOK` `STALL` command in `bluetooth.cpp`, 8/8 Xiao safety tests & 2/2 pio envs PASS)* Test first, in `tests/xiao_safety_tests.cc`: a pure stall detector (no completed 20 Hz tick for 1 s while engaged
  ⇒ trip). Then implement it in `xiao/src/msplink.cpp` / `xiao/src/main.cpp`: an mbed `Ticker` runs the check, and a trip writes a
  breadcrumb through `xiao/include/fault_guard.h` and calls `NVIC_SystemReset()`. L2's latch then blocks a re-engage. The 30 s
  board watchdog stays. Add a bench-only stall hook behind a build flag
- [ ] T094 [US7] (operator) After record (a forced stall resets the xiao and it does not re-engage), then the L6 flight, then the
  note

### L7: INAV failsafe configuration, once the debate settles (one setting per step)

- [ ] T095 [US7] (operator) For each decided setting (e.g. `failsafe_delay` 10 → 5; DROP vs LAND), one per step: bench it in RAM
  against T056 / T058 (H1, H2), save it with `inav_cli_apply.py` and read it back, add it to `config-changeset-art1.md` and
  `xiao/inav-hb1.cfg`, update `pilot-brief.md`, then fly that step and write the note. DROP stays until a tested alternative is
  adopted (FR-015b). Any change to a re-arm path (LAND's return on stick motion, the transmitter-side re-arm R-6, a shorter
  `failsafe_delay`) is bench-tested in the same step before it flies, timed and with its pilot action count against T058 (FR-015b's
  "designed and bench-tested" re-arm path)

### L8, L9: INAV fork changes, each its own step

- [ ] T096 [US7] *(code + 3/3 ARM builds done 2026-11-30 in `inav` `64c4ee392`/T106; 2026-12-01/02: Article 1 `MATEKF722MINI` flashed to `64c4ee39` with GPS disconnected, full 2,344-line `dump all` verified byte-identical to pre-flash backup except 4 intentional blackbox/version lines, USB VCP `#` CLI verified working alongside L8; 2026-12-02: confirmed `xiao/src/bluetooth.cpp` has no `Serial1` raw-byte hook — zero-firmware-change L8 UART4 test is a brief 3.3 V USB-TTL `'R'`/`'#'` injection on FC UART4 RX while disarmed; UART4 test & flight still open)* L8 (R-7) in `~/inav` branch `autoc`: simplified 1-file `src/main/msp/msp_serial.c` — unconditionally skip
  non-MSP bytes (`reboot_character`, CLI `#`) on hardware UARTs (`SERIAL_PORT_USART1..SERIAL_PORT_USART8`), even while disarmed.
  Zero `PG_SERIAL_CONFIG` / CLI / EEPROM changes; `SERIAL_PORT_USB_VCP` and softserial retain normal CLI/bootloader behaviour
  (aligns with INAV 9 removing `reboot_character`). Build `MATEKF722MINI`, `HGLRCF722LITE`, `MAMBAF722_2022A`. (operator) Flash
  (GPS disconnected), re-apply the change set and read it back, run the bench check (disarmed: a stray `R` on the companion UART
  does nothing; USB CLI still works), then fly and write the note
- [~] T097 [US7] *(REVERTED / DEFERRED 2026-11-30)* L9 (R-4) INAV STM32F7 IWDG watchdog: reverted due to concrete false-reboot
  hazards (`flash_erase`, `serialPassthrough`, `esc4way`, `dump all`, `HAL_IWDG_Init` boot-loop, mid-air disarm + airborne gyro
  recal; upstream INAV 8/9/10 intentionally omits IWDG; watchdog lives on Xiao L6 only). See `specs/BACKLOG.md`
- [~] T098 [US7] *(DEFERRED with T097, 2026-11-30)* L9 after record & flight — skipped while INAV IWDG is deferred
- [ ] T099 [US7] Close the ladder: `fault-timelines.md` gets the after column for every step flown, `pilot-brief.md` matches the
  firmware and configuration of record, and MANIFEST § Safety ladder lists each step with its flight

---

## Phase 11: User Story 8: M1 Sim-to-Real Parity, Config Hygiene, Entry Dither & Doc Sweep *(rescoped 2026-11-30, phase 0c)*

> ➡️ *Former Phase 11–13 M2 tasks (camera model, `TrackerSignalMode=PERFECT`, FR-022 input audit, sim-only M2 bake, realistic signal) moved cleanly to [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md) on 2026-11-30.*

**Goal**: Close all M1 sim-real parity, config hygiene, entry dither, renderer/protocol, and documentation findings from [`coordinate-audit.md`](coordinate-audit.md), with an automated sign + magnitude unit/sim cross-check test for every coordinate/sign/unit/polarity tweak (Mars Climate Orbiter rule).

- [X] T100 [P] [US8] *(2026-11-30, `crrcsim` `6bdd748` + `autoc` `ba9052e`, 56/56 ctest; #9 rate-lock sourced from `Cntrl_InavFwRate`)* **CRRCSim & ACRO controller parity** (`crrcsim/`, `include/autoc/control/inav_fw_rate.h`, `include/autoc/autoc.h`, `include/autoc/eval/scenario_meta_apply.h`):
  - **F-10**: Move 25 Hz PT1 gyro filter upstream of P/I/D in `inav_fw_rate.h` / `cntrl_inavfwrate.cpp` so setpoint steps are unfiltered and D/I match INAV's 25 Hz PT1 lag; fix stale `maxRate` default (`120 → 240`) and `hb1_streamer.xml` comments;
  - **F-09**: Model elevon `smix ±100` saturation (`left = clamp(elev+ail, -0.5, 0.5)`, `right = clamp(elev-ail, -0.5, 0.5)`) in `cntrl_inavfwrate.cpp`;
  - **F-08**: Match INAV's `min_check=1100` / `motorstop_on_low=ON` / `throttle_idle=5%` throttle curve (`thr < -0.80 → 0.0`, else `0.05 + 0.95*(thr+0.80)/1.80`) in `inputdev_autoc.cpp`, and fix `craftThrustTau` in `fdm_larcsim.cpp` to apply a 1st-order thrust/throttle lag;
  - **F-03**: Wire all 12 dead `Global::craftImuMisalign*`, `craftGyroScale*`, `craftAccelScale*`, `craftAccelBias*` globals into `rawImuSample()` AND the ACRO gyro feed;
  - **F-05**: Fix inverted `entryNorthOffset` (`posX += Global::entryNorthOffset`) and `entryAltOffset` (`Altitude -= Global::entryAltOffset`) in `crrc_main.cpp`, removing the compensating minus sign in `inputdev_autoc.cpp`;
  - **F-06**: Remove duplicate `* M_TO_FT` on arena thermal wind drift in `arena_thermal.cpp` (`wind_vel_ftps`);
  - **F-07**: Replace stale hardcoded `ENTRY_SAFE_ALT_MIN/MAX (+3/-80)` with arena-derived safe altitude clamps;
  - **F-11**: Remove hardcoded `CD_stall = 0.05` overwrite in `fdm_larcsim.cpp::initAirplaneState()`;
  - **F-13c**: Fix 5 ms `a_world`/`q` substep ordering (`autoc_sensor_substep` after `ls_accel()`);
  - **F-16 / F-17**: Fix `DebugSample` units (`SLUGS_TO_KG`, `FEET_TO_METERS`, `LBF_TO_N`), `capturePhysicsTrace` input arguments (`elevator`, `aileron`), `PidInternals` `360/240` rates, and scenario-reset `inputs->elevator`
- [X] T101 [P] [US8] *(2026-11-30, `ba9052e`, `contract_config_tests` & `ini_pair_consistency_tests` PASS; entry dither verified live Gen 40→41)* **Config hygiene, `.ini` sync, entry position dither & `inih` hardening** (`autoc*.ini`, `include/autoc/util/config.h`, `src/util/config.cc`, `CMakeLists.txt`, `tests/ini_pair_consistency_tests.cc`, `tests/contract_config_tests.cc`):
  - **F-04**: Sync all 043/044 craft-variation (`CraftCmQSigma = 0.5`, `CraftClPSigma`, IMU sigmas), wind-envelope, and lexicase keys across all 8 `autoc*.ini` files; update `ini_pair_consistency_tests.cc`;
  - **Entry position dither** (`BACKLOG.md` § 043 close / patrol-intercept): enable `EntryPositionRadiusSigma = 10.0` (2.5σ = 25 m) and `EntryPositionAltSigma = 5.0` (2.5σ = ±12.5 m) in `autoc.ini`, `autoc-eval.ini`, `autoc-eval-visual.ini`, and tracker INIs (keep `0.0` in `autoc-basic-m1*.ini`);
  - **F-07**: Fail-loud in `config.cc` if `cfg.accelScaleG != kAccelScale_g`; fix `config.h` default `beaconLeft/RightMountY` to `-0.386 / +0.386`;
  - **`inih` hardening** (`BACKLOG.md` § config format): audit every `#` across all `.ini` files, keep `LexicaseEpsilonMode = mad` across all `autoc*.ini` (activating MAD now that inline `#` comments strip cleanly), enable `INI_INLINE_COMMENT_PREFIXES ";#"`, fail-loud on unknown `.ini` keys, report parse error line numbers, raise `INI_MAX_LINE` (≥ 2048)
- [X] T102 [P] [US8] *(2026-11-30, `ba9052e`, 56/56 ctest)* **Renderer, protocol diagnostics & dead-code cleanup** (`tools/renderer.cc`, `include/autoc/rpc/protocol.h`, `CMakeLists.txt`, dead files):
  - **F-14**: Negate pitch stick on Xiao log playback (`-(rc_sent[1] - 1500.0f) / 500.0f`), add missing `× kTargetDistScale_m (26)` and `× kClosingRateScale_mps (16)` unscaling in text Xiao loader, populate speed from `AIRSPEED * kCruiseSpeed_mps`, remove stale `M9b` TODO stderr spam, and add **flight log v7** decoding alongside v6;
  - **F-15**: Replace Eigen `eulerAngles(2,1,0)` in `EvalResults::dump()` (`protocol.h`) with direct Tait-Bryan `[roll, pitch, yaw]` extraction;
  - Delete unused `include/autoc/math_utils.h`, dead `eval_logger.{h,cc}`, unused `generateVariationsFromGPrand`, and fix wrong-direction helper in `tests/msplink_quat_convention_tests.cc` + stale comments
- [X] T103 [P] [US8] **Docs, specs & backlog update**:
  - Rewrite `docs/COORDINATE_CONVENTIONS.md` fixing all 9 audit findings + F-12 (`AIRSPEED` = 3D groundspeed) + exact Ground Verification Protocol signs (§10);
  - Rescope `specs/045-m2-tracking/{README.md,spec.md,plan.md,tasks.md}`, seed `specs/046-m2-tracking/README.md`, and update `specs/BACKLOG.md` & `AGENTS.md` (including `σ = 40.77 °/s` pitch at `240 °/s`)
- [X] T105 [US8] *(2026-11-30, `ba9052e`/`6bdd748`, clean `rebuild-perf.sh`, 56/56 ctest PASS)* **⛔ Mars Climate Orbiter Automated Sign & Magnitude Verification Gate** (`build/`, `ctest --output-on-failure`):
  Verify clean build of `autoc`, `crrcsim`, and `tools/renderer` and confirm automated unit/sim cross-check tests PASS asserting **BOTH sign and physical magnitude** for every tweak:
  - [X] F-03: IMU misalign / gyro scale / accel scale & bias shift both NN inputs and ACRO gyro feed with exact sign & magnitude (`SimParity_045.ImuImperfectionsMisalignScaleBiasAndAcro_F03`);
  - [X] F-05: `entryNorthOffset` (+N) and `entryAltOffset` (+Down NED) shift tick-0 `AircraftState::position` with exact NED sign & magnitude (`SimParity_045.EntryPositionNedOffsetsEndToEnd_F05`);
  - [X] F-06: thermal wind drift uses `ft/s` directly (no double `M_TO_FT`, `SimParity_045.ThermalDriftFtpsNoDoubleConversion_F06`);
  - [X] F-07: arena-derived `ENTRY_SAFE_ALT` clamps, `AccelScaleG` fail-loud, `beaconMountY ±0.386` (`SimParity_045.EntrySafeAltitudeClampsDerivedFromArena_F07`, `ContractConfig.*_F07`);
  - [X] F-08: throttle `< -0.80` → `0.0`, `-0.80` → `0.05`, `0.0` → `0.4722`, `+1.0` → `1.0`, plus 1st-order `craftThrustTau` lag (`SimParity_045.ThrottleCurveAndFirstOrderThrustLag_F08`);
  - [X] F-09: elevon `smix ±100` saturation clipping when `|elev| + |ail| > 0.5` (`InavFwRate.ElevonMixSaturationMatchesSmix100_F09`);
  - [X] F-10: 25 Hz PT1 gyro filter runs upstream of P/I/D with unfiltered setpoint step (`InavFwRate.*_F10`);
  - [X] F-11: `CD_stall` from XML survives `initAirplaneState()` reset (`SimParity_045.CdStallSurvivesResetAndSubstepOrder_F11_F13c`);
  - [X] F-13c: `a_world` / `q` substep consistency after `ls_accel()` (`SimParity_045.CdStallSurvivesResetAndSubstepOrder_F11_F13c`);
  - [X] F-14: Xiao renderer pitch sign negation, 26×/16× text unscaling, and v6/v7 binary decoding (`XiaoPlaybackDecode.*`, `flightlog_roundtrip_tests`);
  - [X] F-15: direct Tait-Bryan `[roll, pitch, yaw]` across negative yaw without branch flip (`EvalResultsDumpRPY.TaitBryanOrderAndNegativeYawNoBranchFlip`);
  - [X] `inih`: all 8 `autoc*.ini` files parse clean under unknown-key fail-loud & `;#` inline comments (`ContractConfig.*_045`)

## Phase 12: User Story 9: INAV & Xiao Safety Hardening + Flight Log v7 *(rescoped 2026-11-30, phase 0c / bench-gated)*

**Goal**: Eliminate the critical F-01 failsafe truncation bug, implement coded INAV/Xiao safety ladder items and flight log v7 (`timestamp_us` + `status_flags`), compile-verify all embedded targets, and gate every hardware-facing tweak on an explicit bench verification check before flight.

- [X] T106 [P] [US9] *(2026-11-30, `inav` `64c4ee392`, 3/3 ARM targets PASS)* **INAV fork (`~/inav` branch `autoc` — 3 tiny files only; compile-check only, NEVER flash without bench sign-off)**:
  - **F-01**: Replace truncated 32-bit `packBoxModeFlags` in `MSP2_INAV_LOCAL_STATE` (`fc_msp.c`) with deterministic semantic `uint32_t` status flags (`ARMED`, `FAILSAFE_ACTIVE`, `ANGLE_MODE`, `MSPRCOVERRIDE_ACTIVE`, `RX_LINK_OK`, `NAV_POS_VALID`; bit 24 reserved = 0 while L9 IWDG is deferred);
  - **L8**: Simplified 1-file `msp_serial.c` unconditionally skips non-MSP bytes (`reboot_character`, CLI `#`) on hardware UARTs (`SERIAL_PORT_USART1..SERIAL_PORT_USART8`), zero `PG_SERIAL_CONFIG`/CLI change, USB VCP & softserial unaffected;
  - **L9 (REVERTED / DEFERRED 2026-11-30)**: STM32F7 IWDG reverted due to false-reboot hazards (`flash_erase`, `serialPassthrough`, `esc4way`, `dump all`, `HAL_IWDG_Init` boot-loop, mid-air disarm + airborne gyro recal; upstream INAV 8/9/10 omits IWDG; watchdog lives on Xiao L6 only);
  - **C1**: `mspOverrideInit` recovery window (`rxDataRecoveryPeriod` in `msp_override.c`) audited & deliberately preserved per `c412bfd76` / T057 (load-bearing ~700 ms handoff window primes NN 0.8 s history, matching `EngageDelayMsec = 750`; documented in code comment);
  - Compile-check `MAMBAF722_2022A`, `MATEKF722MINI`, and `HGLRCF722LITE`
- [X] T107 [P] [US9] *(2026-11-30, `ba9052e`, 2/2 pio envs & 8/8 Xiao safety tests PASS)* **Xiao firmware (`xiao/`, `include/autoc/util/inav_quat_convention.h`)**:
  - **F-01**: Decode deterministic semantic `status_flags` in `MSP.h`, `state.h`, `msplink.cpp` with loud payload-size guard;
  - **L2 / L3 / L4 / L6**: No armed-reboot re-engage latch (L2), non-finite NN input/output & stale-MSP guard (L3), neutral zero-rate / motor-off stop frames + `stopAutoc` before file close on disarm (L4, `BACKLOG.md` B6), 1 s control-loop watchdog (L6);
  - **F-13b**: Update `aircraft_state.setOrientation(...)` alongside `setPosition(...)` before `resetHistory()`;
  - **F-17 & robustness**: Add `-fno-finite-math-only` in `xiao/platformio.ini`; fix BLE `while (1);` boot hang (`bluetooth.cpp:186`); sync `embedded_pathgen_selector.h` 0.05 rad loop step; fix swapped `(roll, pitch)` comment in `flight_log_format.h` and false reflection comment in `inav_quat_convention.h`;
  - **F-09 bench parity**: Update `xiao/inav-bench.cfg` `smix` weights `±50 → ±100` to match `inav-hb1.cfg` (do NOT touch `inav-hb1.cfg` hardware cal values!)
- [X] T108 [US9] *(2026-11-30, `ba9052e`, `flightlog_roundtrip_tests`, `flightlog_decode_py` & 8/8 Xiao tests PASS)* **Flight log v7 (`inav_timestamp_us` + semantic `status_flags`)**:
  Bump `xiao/include/flight_log_format.h` v6 → v7 (`kFormatVersion = 7`, `kMinSupportedVersion = 6`, `TickRecord` = 156 B appending `uint32_t inav_timestamp_us` + `uint32_t status_flags` after `step_score`, plus `TickRecordV6` = 148 B and `kEventRebootBlocked = 12`, `kReasonNnOutputInvalid = 9`, `kReasonMspStale = 10`); update `xiao/src/flight_log.cpp`, `xiao/src/msplink.cpp`, `xiao/web/flight_logger.html` (v6 + v7), `tools/renderer.cc` (T102), `src/analytics/flightlog_decode.py`, and `tests/flightlog_roundtrip_tests.cc`
- [X] T109 [US9] *(2026-11-30, `ba9052e`/`64c4ee392`: pio 2/2 PASS RAM 53.9% 127,948 B / Flash 46.4% 376,252 B; INAV 3/3 PASS incl. `MATEKF722MINI` FLASH1 96.33% / RAM 52.25%; 8/8 Xiao host safety tests PASS)* **Embedded compile gate**: `pio run -e xiaoblesense_arduinocore_mbed -d xiao` SUCCESS (record RAM/flash in MANIFEST) and INAV ARM target builds SUCCESS; host unit tests verify semantic flag decode, L2/L3/L4/L6 latches, and v7 log decode
- [ ] T110 [US9] (operator) **⛔ Mars Climate Orbiter Hardware Bench Verification Gate (BEFORE any flight on new firmware)**:
  Verify every hardware-facing tweak on bench FC (`MAMBAF722_2022A`) first, then flight article (`MATEKF722MINI`, GPS disconnected before flashing, motor disconnected / props off except restrained prop check), recording results in `bench-results-YYYYMMDD.md` and `bench-checklist.md` § H:
  - [X] **2026-12-01 Article 1 unpowered USB/GPS bring-up (`64c4ee39` + Xiao Sense Gen-89 NN):** `MATEKF722MINI` flashed to `64c4ee39` (GPS disconnected) and `diff all` restored byte-identical; staged 64B→68B payload mismatch check PASS; live 68B v2 handshake (`mspOK=Y`, `drops=0`, `lver=2`, zero `SHORT REPLY`); F-01 static `sflags=0x000001e2` (`fs=Y rxOK=N`, no RX); live GPS+MAG (`GYRO/ACC/MAG/BARO/GPS=OK`, `I2C=50`, 3D fix 13–17 sats, EPH 2.4–2.6 m, EPV 3.4–3.8 m) → Xiao `nav=XZ` transport & stationary level FRD sign parity (`accel_z=-0.95 g`, `quat=[0.999,-0.005,-0.001,0.041]`); USB VCP `#` CLI verified working alongside L8.
  - [X] **2026-12-01 Article 1 powered no-prop bench (`eval-results/bench-20261201/`):**
    - **F-08 / F-09 Throttle & elevon mix:** Verified throttle `min_check=1100` → `1050` idle step & `motorstop_on_low` cut (F-08), and `smix ±100` rail clipping (`953/960` frames, F-09);
    - **Powered polarity & elevon table-bump cross-check (`docs/COORDINATE_CONVENTIONS.md` §10):** `Roll r=+0.9969`, `Pitch r=-0.9995`, `Gyro q slope=-1.001`, `359.3/239.5 °/s` ACRO scaling, and 7 table-bump episodes matching FRD signs;
    - **F-13b / L4 / v7 log decode:** `resetHistory()` fresh tick-0 quat (F-13b), L4 `1500/1500/1000` stop burst (`+39 ms`), and clean flight log v7 decode (`341/341` ticks, `0` drops, `SpanSummary` clean).
  - [ ] **Bench FC (`MAMBAF722_2022A`) check:** Verify new firmware and parity/safety checks on bench `MAMBAF722_2022A` (alongside flight article `MATEKF722MINI`);
  - [X] **2026-12-05 F-01 Failsafe TX-off transition & mid-span disarm (`bench-results-20261205.md`):** Armed bench run (`i6_all.02.csv`, `flight_003.bin`), TX OFF → `rxOK=Y→N`, `fs=N→Y`, `fsPh=0→6` + immediate `stopAutoc()` + clean v7 archive (`164/164` ticks, `0` drops, `status_flags=0x1f9/0x3f9`); mid-span disarm (`flight_004.bin`) ran `stopAutoc()` + clean `SpanSummary` before log close (`81/81` ticks);
  - [X] **2026-12-05 F-02 External compass alignment & outdoor cal (`T038` + `T044` DONE [`bench-results-20261205-out.md`](bench-results-20261205-out.md)):** `align_mag = 1730/0/900` (`useExternal = true`), 360° azimuth (`+0.3°` med) & ±30° tilt checks PASS indoors; outdoor 3D tumble cal saved `magzero = -357/-395/-519`, `maggain = 1461/1422/1456`, 2nd tumble hard-iron `0.9%`, 8-bearing RMSE `4.2°`, mean dip `59.4°`;
  - [ ] **L2 / L3 / L6 / L8 / C1 remaining bench checks:** **L2 PASS 2026-12-05** (`i6_all.05.csv`: armed Xiao `RESET` → `21.8 s` armed + RC9 high w/ ZERO re-engage, pilot kept full MANUAL), **C1 PASS 2026-12-05** (`811 ms` priming window); **L3** unit-tested (`8/8`), **L6** (`BENCH_STALL_HOOK` optional) & **L8** UART4 stray-byte injection (USB VCP `#` CLI already verified) remain optional *(L9 INAV IWDG reverted/deferred)*;
  - [X] **2026-12-05 Phase 0d `rc_expo = 65` & linear MANUAL check (`T122`, `bench-results-20261205.md`):** Verified `rc_expo = 65` in ACRO/autoc against INAV blackbox `rcCommand` on shared `inav_timestamp_us` (`PITCH u=-0.954 → pred/meas -0.898`, `ROLL u=-0.486 → pred -0.245 / meas -0.286`, full `±360/±240 °/s`) AND `manual_rc_expo = 0` linear MANUAL (`i6_all.01.csv`)

---

## Phase 12b (Phase 0d): Objective & Control-Interface Cleanup *(pre-`045-t3`, operator-locked 2026-12-03)*

**Goal**: Eliminate the `045-t2-m1` open-loop `smix` rail-slamming regime ([`t2-m1-postmortem.md`](t2-m1-postmortem.md)) before committing ~2.5 days of compute to the 800-gen `045-t3` bake, using the 5 operator-locked design knobs in `plan.md` § Revision 2026-12-03 §4 (`rc_expo = 65`, Unified M1+M2 Surface 2 `S2B` `a_goal = -3.0 m / S_b = 5.0 / S_a = 2.0 / C = 45° / a_apex = 0.5 / d_core = 0 / θ_core = 0°` [configurable to `S2A` via `.ini`], `FitStreakDecayRatio = 4.0`, composite `control_effort` Option A + throttle chatter `Δu_th²` at `τ_s = 2.0`, E1a crash-padded `energy_score` + `NNWeightDecay = 0.003` + `0.5%` lexicographic elitism band). Zero INAV C code change, zero flight log v7 break; clean `.dmp` v6 → v7 provenance bump (`EvalResults::kSchemaVersion = 7`) + removal of silent default parameters on `FitnessComputer` (11 explicit args) and `EnvelopeState::advance` (4 explicit args) per Constitution III, V, VII.

- [X] T117 [P] [US8] *(2026-12-03 DONE: `applyInavRcExpo` + `rcExpo="65"` in `hb1_streamer.xml` + `inav_fw_rate_tests` MCO tests PASS; live worker banner confirmed `rcExpo roll=65 pitch=65`)* **Action interface — INAV native `rc_expo = 65` + Mars Climate Orbiter test** (`include/autoc/control/inav_fw_rate.h`, `crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.cpp`, `crrcsim/models/hb1_streamer.xml`, `tests/inav_fw_rate_tests.cc`):
  - Implement pure `applyInavRcExpo(command, rcExpo)` matching `~/inav/src/main/fc/rc_curves.c:56-60` (`rcLookup`) bit-for-bit (`y(x) = x((1 - e) + e x²)`) and wire `InavFwRateGains::rcExpo` in `Cntrl_InavFwRate::readAxis` (zero INAV/Xiao firmware change; pilot `MANUAL_MODE` uses `manual_rc_expo = 0` untouched);
  - Require explicit `rcExpo="65"` attribute on `<roll>` and `<pitch>` in `crrcsim/models/hb1_streamer.xml` (Constitution VII — no silent fallback);
  - Add Mars Climate Orbiter unit tests in `tests/inav_fw_rate_tests.cc` verifying exact agreement with INAV `rcLookup` across `x ∈ [-1, +1]` and `expo ∈ {0, 50, 65, 70}`, odd symmetry `y(-x) = -y(x)`, full-throw invariance `y(±1) = ±1`, and `aP(y(0.5)) ≈ 0.320` at `rc_expo = 65`
- [X] T118 [P] [US8] *(2026-12-03 DONE — upgraded to Unified M1+M2 Surface 2 `S2B` `a_goal=-3.0m / S_b=5.0 / S_a=2.0 / C=45° / a_apex=0.5m / d_core=0 / θ_core=0°` [configurable to `S2A` via `.ini`] + leaky streak `FitStreakDecayRatio=4.0`, replacing `FitCoreAhead` with `FitGoalAlong` across `FitnessComputer`, `EnvelopeState`, `ConeConstants`, `nn2cpp`, `WorkerInit`, `inputdev_autoc`, `xiao/src/msplink.cpp`, and all 8 `autoc*.ini` [`TrailDistance=0.0` in tracker `.ini`s with `effectiveTrail_m` spawn]; MCO `S2B`+`S2A` finite-diff & `ctest` 56/56 PASS; Xiao `pio run` 2/2 PASS)* **Primary objective — Unified M1+M2 Surface 2 (`S2B`) + offset apex + asymmetric leaky streak** (`include/autoc/eval/fitness_computer.h`, `src/eval/fitness_computer.cc`, `include/autoc/eval/envelope_state.h`, `include/autoc/eval/cone_constants.h`, `tools/nn2cpp.cc`, `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp`, `include/autoc/rpc/protocol.h`, `include/autoc/util/config.{h,cc}`, `xiao/src/msplink.cpp` lines 531–569, `tests/fitness_computer_tests.cc`, `tests/envelope_accel_inputs_tests.cc`):
  - Implement Unified Surface 2 (`S2B` smooth dome default peaked at `a_goal = -3.0 m` behind target/rabbit, configurable to `S2A` flat ball via `.ini`) with locked defaults **`a_goal = -3.0 m`** (`FitGoalAlong`), **`S_behind = 5.0 m`**, **`S_ahead = 2.0 m`**, **`C = 45°`**, **`a_apex = 0.5 m`**, **`d_core = 0.0 m`**, **`θ_core = 0.0°`** and closed-form bounded `scoreGradientWorld(offset, tangent)` (`max ‖∇s‖ < 0.40 /m`);
  - Replace hard 1-tick streak reset with continuous asymmetric leaky decay locked at **`FitStreakDecayRatio = 4.0`** (`+1/tick` inside, `-4/tick` outside; `1.25 s` drains 5 s streak) consistently across `FitnessComputer::applyStreak` and `EnvelopeState::advance` (wall-clock ms cadence-invariant);
  - Sync `ConeConstants`, `nn2cpp.cc`, `WorkerInit`, all 8 `autoc*.ini` (`TrailDistance = 0.0` in tracker `.ini`s with `effectiveTrail_m` spawn), and the 1 call site in `xiao/src/msplink.cpp:531-569` so sim and Xiao `SCORE_GRAD_*` match bit-for-bit with zero flight log v7 break;
  - Add Mars Climate Orbiter tests verifying exact `S2B` + `S2A` values, crash-hull clearance (`s(-1, 0) < 0.50`), 022 gravity fix (`s(-3, 5) < 0.50`, `s(-6, 5) < 0.50`), 14+ point 3D finite-difference gradient match (`< 1e-4`), `max ‖∇s‖ < 0.40 /m`, leaky single-graze (`-4/100`) vs sustained-exit (`1.25 s → 0`) & cadence invariance; verify Xiao compiles clean (`pio run -d xiao`)
- [X] T119 [US10] *(2026-12-03 DONE: composite `control_effort` incl. `Δu_th²` at `τ_s=2.0`, E1a crash-padded `energy_score`, `0.5%` lexicographic elitism, `NNWeightDecay=0.003`, retired `EnableExcessRotationAxis`/`ExcessRotationAxisMode`/dead `stability_score` selection shims, synced all 8 `autoc*.ini` [179 keys]; `fitness_decomposition_tests` 28/28, `selection_tests` 18/18, `nn_population_tests` 16/16, `contract_config_tests` 21/21, `ini_pair_consistency_tests` 7/7 PASS)* **Composite `control_effort` tie-break + crash-safe `energy_score` (E1a) + lexicographic elitism + `NNWeightDecay` + `.ini` sync & tests** (`include/autoc/rpc/protocol.h`, `include/autoc/eval/fitness_decomposition.{h,cc}`, `include/autoc/eval/selection.{h,cc}`, `include/autoc/nn/population.{h,cc}`, `src/autoc.cc`, `include/autoc/util/config.{h,cc}`, all 8 `autoc*.ini`, `tests/fitness_decomposition_tests.cc`, `tests/selection_tests.cc`, `tests/ini_pair_consistency_tests.cc`):
  - Implement crash-safe `ScenarioScore::control_effort` (RPC-only) using locked Option A + throttle chatter formula: `e_t = (y_pt² + y_rl²) + 4.0·(Δy_pt² + Δy_rl² + Δu_th²)` (`τ_s = 2.0`), padding crashed uncompleted ticks at worst-case per-tick effort (`50.0/tick`, cadence-scaled), and wire it into the conditional lexicase tie-break (keeping `excess_rotation`/`rotRatio` logged in `#NNGen`); record all 10 Phase 0d provenance fields in `RecordedRunConfig` (`EvalResults::kSchemaVersion = 7`, v6 fail-loud);
  - Implement **E1a** crash-safe standalone `energy_score`: pad uncompleted ticks `(steps_total - steps_completed)` on crashed scenarios at full throttle `1.0^{2.5} · kCadenceTickScale`;
  - Replace raw `sum(score)` elitism (`nn_evolve_generation` / `bestIdx`) with **lexicographic elitism** (`0.5%` band of `|best_raw_score|`, preferring zero-crash then minimum aggregate `control_effort`; log raw-best vs lexicographic elite delta when they differ);
  - Add **`NNWeightDecay = 0.003`** inside `nn_gaussian_mutation` (never on elite clones) and log elite `w_rms` in `#NNGen`;
  - Retire dead `ExcessRotationAxisMode::Independent` / `stability_score` shims cleanly (Constitution III) and sync all 8 `autoc*.ini` files;
  - Add automated exploit & all-attitude unit tests proving: Nyquist pitch/roll/throttle dithering loses tie-break, early crasher cannot win `energy_score` Case #1, lexicographic elitism chooses calm flyer within `0.5%` band over violent outlier, inverted level flight has `0` pitch/roll rate effort, smooth Split-S/loop beats non-tracking passive flyer, `NNWeightDecay` bounds weight RMS, and all 8 `autoc*.ini` files pass `ini_pair_consistency_tests`
- [X] T120 [US10] *(2026-12-03 VERIFIED: clean `rebuild-perf.sh` 47.95 s exit 0; `ctest` 56/56 PASS [15.04 s, 0 fail/skip]; Xiao `pio run` 2/2 PASS [`xiaoblesense_arduinocore_mbed` RAM 53.9% / Flash 46.8%, `xiaoble_arduinocore_mbed` RAM 53.9% / Flash 46.7%]; Xiao host `test_safety_and_log_v7` 8/8 PASS; live 2-gen train-vs-eval parity under `/tmp/phase0d-parity/` w/ local mock S3 [0 prod S3 writes, `xvfb-2.service` active]: all 5 workers `rcExpo roll=65 pitch=65` 0 errors, `NN_ELITE_SAME` gen 1–2 & `NN_EVAL_SAME`, exact double `Δ = 0.000000` on `score`/`control_effort`/`energy_score` across 24 scenarios, `#NNGen` `ctrlEffort=`/`w_rms=` parsed cleanly by `plot_evolution_progress.py`; cached `045-t2` `gen9634.dmp.zst` v6 read OK via `dmp-dump --meta-only`)* **Phase 0d build, test & parity gate**: Clean `bash scripts/rebuild-perf.sh` + full `cd build && ctest --output-on-failure` + Xiao `pio run -e xiaoblesense_arduinocore_mbed -d xiao` + Xiao host safety tests (`test_safety_and_log_v7`) + 2-gen train-vs-eval (`EvalResultsLite` vs full `EvalResults`) bitwise parity check (`Δ = 0.000000`)
- [ ] T121 [US10] (operator) **Pre-bake 150–200 gen G1c diagnostic smoke** (`scripts/train.sh`): Run 150–200 gen smoke on the Phase 0d objective & `rc_expo = 65` interface and evaluate against **SC-008a** (`pt_cap < 5%`, `rl_flips < 7/s`, `ac_rl > +0.3`, `smixClip < 10%`, median `aP_pitch > 0.30`, `dist_mean ≤ 7–8 m`, `0/294` crashes, clean tracking on `p2 Fig8` / `p4 SplitS` / `p3 randomA` / `p5 randB`). Record smoke plots/verdict in `MANIFEST.md` § Gates (**G1c** gates `T112`)
- [ ] T122 [US10] (operator) **Article 1 `rc_expo = 65` writeback, `T110` bench verify & `045-t3` launch**: Apply `set rc_expo = 65` (`manual_rc_expo = 0` verified untouched) on `control_profile 1` to Article 1 via `inav_cli_apply.py` with post-reboot read-back (`FR-009`), update `xiao/inav-hb1.cfg` and `xiao/inav-bench.cfg`, and verify both the ACRO expo curve and 100% linear pilot MANUAL stick response on the bench in `T110`; once `T121` (G1c) passes, launch the 800-gen `045-t3` baseline bake (`T112`) *(2026-12-03 partial: `set rc_expo = 65` applied on `control_profile 1` to Article 1 via `inav_cli_apply.py` and verified after reboot — `rc_expo = 65`, `manual_rc_expo = 0`, `manual_rc_yaw_expo = 0`, `roll/pitch/yaw_rate = 36/24/4`, 1-line `diff all` delta vs `2026-12-02`, Xiao USB clean reconnect `mspOK=Y drops=0 nav=XZ`; `xiao/inav-hb1.cfg` writeback deferred to `T049`, servo-powered ACRO vs MANUAL bench check in `T110` and `045-t3` launch still owed)*

---

## Phase 13: User Story 10: Fresh Parity-Verified M1 800-Gen Baseline Bake & Acceptance Flight *(rescoped 2026-11-30, phase 1–1b)*

**Goal**: Produce a fresh, parity-verified M1 800-generation baseline on the fixed simulator + entry dither, pin it as the 046 M2 source, and validate it in the air on Article 1 after remaining hardware calibrations (T037–T044, T049, T051, T054) and bench gate (T110).

- [X] T111 [US10] *(2026-12-01, `ba9052e`+`d523f35`/`6bdd748`: clean `rebuild-perf.sh` PASS, 56/56 ctest PASS, 16- & 294-scenario train-vs-eval bitwise parity `Δ=0.000000`, `/tmp/autoc-dmp-cache` default + fail-fast `--allow-s3-fetch` verified 0 S3 GETs, `xvfb-2.service` + linger active)* (operator) Clean `bash scripts/rebuild-perf.sh` (per Constitution IV, `CMakeLists.txt` touched) + `cd build && ctest --output-on-failure` + regression gate (FR-025, Constitution IX). Verify US1 dmp cache (`AUTOC_DMP_CACHE`) is active
- [X] T111b [US10] *(2026-12-02, verified in [`perf-and-latency-upgrade.md`](perf-and-latency-upgrade.md))* **Latency/IMU parity & ~2× CRRCSim/`autoc` speedup upgrade + parallel build**: After Article 1 bench settled real `115200`-baud transport latency at `24.3 ± 6.1 ms` (`230400`/`460800` failed CRC) and Gen-171 eval showed `-8.3%` score / `+20%` pitch & `+31%` roll `3–5 Hz` RMS at `25 ms`, aborted `045-t1` cleanly at Gen 173/800 and landed:
  - **Sim-real parity (zero `.dmp` v6 schema break, `WorkerInit` + `ClassSubSeeds::simNoise`):** `ComputeLatencyMsec = 25`, `ComputeLatencyJitterSigmaMsec = 6.0` (5 ms substep rounded, `[5, 45] ms` clamped), `CraftGyroBiasSigmaDps = 0.6` (shared NN + ACRO), `CraftCompassYawSigmaDeg = 4.0` (world-Z left-multiply on `qObs` only) across all 8 `autoc*.ini` files;
  - **~2.1× training speedup (`#1`–`#8`) + parallel `rebuild-perf.sh` (`-j$(nproc)`):** `EvalResultsLite` in-worker scoring, headless `SDL_PollEvent` skip, collapsed Dryden `calculate_gust`, AArch64 NEON `nn_forward_recurrent` + branchless `fast_tanh` (with Cortex-M4 portable fallback), cached IMU 3×3/PT1/lag alphas, gated `verboseString`/visual updates, lazy EOM01 Euler + FDM/scenery transcendentals, elite trace guards;
  - **Verified gates & unloaded GB10 benchmarks:** Parallel `rebuild-perf.sh` **`47.12 s`** vs `303 s` serial (**`6.43×`**); `ctest` **56/56 PASS**; Xiao `pio run` **2/2 PASS** + host safety **8/8 PASS**; Bench A (`pop=500`, `EvalThreads=20`) `evalSec` **`5.78–5.80 s`** vs `12.14 s` (**`2.09–2.10×`**, `21,851–22,005 sims/s`, `9.10–9.15 µs/tick`, parent RSS **`653–664 MiB`** vs `12.8 GB`); Bench B P-core Gen-171 (full RPC) **`1.523–1.545 s`** vs `2.519 s` (**`1.63–1.65×`**), E-core **`2.479 s`** vs `4.181 s` (**`1.69×`**); projected 800-gen bake **`~586 s/gen` (~5.4 d) → `~279–280 s/gen` (~2.58 d)**; 2-gen train-vs-eval (`EvalResultsLite` vs full `EvalResults`), replay determinism (0/294 diffs), and serial-vs-parallel build parity all **`Δ = 0.000000`**; visual-mode `Global::gui` guard verified
- [ ] T112 [US10] (operator) **Fresh M1 800-gen baseline bake (`045-t3`) & equal-env Pareto-elite selection gate:** `scripts/train.sh autoc.ini logs/autoc-045-t3-m1-parity.log` on the parity-fixed + latency/IMU/perf-upgraded + Phase 0d sim (F-03, F-05–F-11, F-13c + entry position dither + `25 ± 6 ms` latency jitter + `0.6 °/s` gyro bias + `4.0°` compass yaw + `rc_expo = 65` + Unified `Surface 2` `S2B` / leaky streak + composite `control_effort` tie-break / E1a / `NNWeightDecay = 0.003`).
  - **Live v7 run provenance (`autoc-045-t3-m1`, running):** `PID 3965352`, S3 `default:autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/`, seed `1796343055`; calm-basin milestone @ **Gen 323** (`-94,713`, `eff 41.5k`, `pt_cap 1.7%`, `smixClip 10.0%`, `pitch 2–3 Hz 16.5 °/s`, `roll 3–5 Hz 16.6 °/s`) & **Gen 334–342** breaking **`-100.5k`** (`-100,540.4`, `pct 45.9%`, `eff 55.8k`, `th_cap 15.7%`, `w_rms 0.3745`, **`0/294` crashes** since Gen 107).
  - **Equal-env `EvalVariationScale = 1.0` Pareto-elite selection gate (`plan.md` § Closeout Gate 1):** Do NOT blindly select `g800` if it sits on a late transient ~5-gen hot spike (as at `g304–g309`); evaluate `g800` plus the calmest late-gen Pareto troughs (`ctrlEffort` minima within ~1–2% of peak score) at `EvalVariationScale = 1.0` (`autoc-eval.ini`) + cold-start random acquisition probe (`BACKLOG.md` § patrol-intercept). Required pass criteria: `0/294` crashes, `pt_cap < 5–10%` (`< 5%` trk), `smixClip < 10–15%`, trk med `aP_pitch > 0.30` & `aP_roll > 0.65`, `rl_flips < 5/s`, `ac_rl > +0.70`, **`pitch 2–3 Hz ≤ 18–20 °/s`** (preserving `~2.5×` transfer headroom for Article 1's `SC-002 ≤ 51 °/s` flight gate), `roll 3–5 Hz ≤ 25 °/s`, `load 1.5–5 Hz ≤ 0.58 g`, `dist_to_goal ≤ 7–8 m`, clean all-attitude `p2/p4/p3/p5`. Pin the elite run `retain=keep` in `autoc-m1` (sample-verify gen 1, elite gen, final gen) and record S3 prefix + genome hash in MANIFEST *(initial `045-t1` aborted cleanly at Gen 173/800 to land `T111b`; `autoc-045-t2-m1` [S3 `default:autoc-m1/autoc-9223370240618711114-2026-12-02T18:27:44.693Z/`, seed `1796236064`] stopped cleanly via `SIGTERM` at **Gen 367/800** on 2026-12-03 [`23h 00m 16s`, `best = -70,493.16`, `0/294` crashes] after diagnosing open-loop bang-bang / `F-09` elevon `smix` Nyquist-dithering [`pt_cap = 85–88.5%`, `rl_flips = 10.1–10.5/s`, `aP_pitch < 0.05` on `95.6%` of ticks] — see [`t2-m1-postmortem.md`](t2-m1-postmortem.md))*
- [ ] T112b [US10] (operator) **Pre-flight hardware calibration & staged flight gate:** Confirm ALL remaining Article 1 hardware calibrations are complete and committed (`T035b` fresh 6-axis accel cal & Z-offset stability check, `T037` gyro scale, `T038` **F-02 external compass alignment**, `T039`–`T042` mount/EMI/baro, `T043`–`T044` outdoor GNSS/mag cal, `T049` `inav-hb1.cfg` writeback, `T054`/`T054b` outdoor sat-block & GPS-gap check; `T051` DONE) AND bench gate `T110` is signed off. Stage any structural INAV/Xiao firmware flights per `safety-ladder.md` / operator approval, then generate `nn_program_generated.cpp` from the fresh 045 M1 elite (`nn2cpp`, unrolled default) and flash Xiao (`pio run`, verify boot banner genome hash + v7 log)
- [ ] T112c [US10] (operator) **Fresh 045 M1 acceptance flight (Article 1; Article 2 optional):** Install **fresh wing bands on Article 1** (removing the `044` 11-08 airframe-damping confound), confirm `rc_expo = 65` / `manual_rc_expo = 0` (`T122`/`T110`), execute session checklist (erase xiao log, gyro zero, `diff all`, read pilot brief), and fly ≥ 4 engaged spans + box/circle + optional MANUAL doublets. Retrieve BLE v2 / USB flight log v7 and blackbox into `flight-results/flight-YYYYMMDD/`
- [ ] T112d [US10] **Analysis & 045 Outcome (`specs/045-m2-tracking/outcome.md`):** Run `nav_span_scan.py` (blackbox + v7 `status_flags`), `flight_gates.py`, `nav_heading_check.py`, `nav_accel_fit.py`, and `bench_join.py` using flight log v7's per-tick `timestamp_us` to resolve the real command transport delay. Evaluate against flight acceptance targets vs `044` 11-08 baseline (**`roll 3–5 Hz ≤ 41 °/s`**, **`pitch 2–3 Hz ≤ 51 °/s`** [`SC-002`], `pitch 3–5 Hz` reduced, **tracking `≤ 9.1 m` med**, `0` safety/log v7 faults). Record the pinned 045 M1 S3 prefix, genome hash, `T112e` ablation table, and flight verdict in `outcome.md` as the clean handoff to **[`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md)**
- [ ] T112e [P] [US10] **Zero-bake `--zero-input` ablation on pinned `045-t3` flight candidate (`plan.md` § Closeout Gate 2):** Run zero-bake `--zero-input` evals on the selected `045-t3` elite ablating `SCORE_GRAD_X/Y/Z`, `044` craft history (`p/q/r/az` @ −50/−100 ms), `ACCEL_X/Y/Z` (confirming G-load safety on `ACCEL_Z`), `SPECIFIC_ENERGY`, and `−800/−400 ms` target lags (checking `p3`/`p5`), and record the exact deltas in `specs/045-m2-tracking/outcome.md` as the empirical sign-off gating `046` Layout v5 input pruning

---

## Phase 14: Polish and cross-cutting

- [ ] T113 (operator) SC-001 at month end: `USW2-DataTransfer-Out-Bytes` < 100 GB. Record in MANIFEST
- [ ] T114 [P] `specs/BACKLOG.md` (Constitution X):
  - **Controller Input Pruning → Layout v5** (bundled into `046`, gated by `T112e`; filed 2026-12-04);
  - **Post-`045` 200-gen `MANUAL` vs `ACRO + rc_expo=65` sim A/B** under full `045` gusts/CG/trim/`25±6 ms` latency (filed 2026-12-04);
  - the fork estimator fixes (reset smoothing on reacquire; the inertia-compensation fallback bug at `imu.c:687,694`);
  - R-5, the in-flight restart path;
  - B-2b (skip the 8 s boot delay without USB) and B-2c (a short watchdog from the first arm), not selected;
  - H5 MSP flood, once a hard power cycle exists;
  - the DROP → RTH-with-climb revisit (B-6);
  - GPS mast / EMI mitigations, if D2 / D4 show coupling;
  - soft-iron calibration
- [ ] T115 [P] Fold corrections back into the docs:
  - research.md: R2 (measured cause), R4 (datasheet numbers, the G1 decision), R5 (the 943.52 explanation, the pinned EPH cap),
    R17 (the L5 measurement, the ANGLE trace);
  - quickstart.md, wherever a procedure changed in practice;
  - bench-checklist.md, items ticked with links
- [ ] T116 Validate `specs/045-m2-tracking/quickstart.md`: every procedure run in this pass links its result (bench-results,
  change set or analysis doc)

---

## Dependencies and execution order

### Phase dependencies

```
Setup (T001–T004) [DONE]
 ├─▶ US1 dmp cache (T005–T013)            [code + /tmp default + fail-fast DONE; T009/T013 admin S3 log check OPEN]
 ├─▶ US2 BLE v2 + USB dump (T014–T023)    [DONE]
 ├─▶ US3 drift report (T024–T029)         [DONE]
 ├─▶ US4 config + Article 1 cal (T030–T050) [board/gyro0 DONE; T035b accel drift, T037–T044, T049 BEFORE flight — esp. T038 F-02 compass!]
 ├─▶ US5 blackbox side (T051–T055)        [tools + T051 DONE; T054/T054b BEFORE flight]
 ├─▶ US7-A safety prep (T056–T060)        [DONE except T058 final measured cells]
 └─▶ Phase 0c M1 Parity & Safety Sweep (2026-11-30):
       ├─▶ US8 M1 parity, .ini sync, dither, renderer, docs (T100–T103) [DONE] ─▶ T105 (Mars Climate Orbiter ctest gate) [DONE]
       └─▶ US9 INAV/Xiao safety (F-01, L2/L3/L4/L6/L8, C1; L9 deferred) + log v7 (T106–T108) [DONE] ─▶ T109 (compile gate) [DONE] ─▶ T110 (Bench verification gate) [OPEN]
G1 (T061: hardware cal + blackbox + safety docs) [OPEN] & G1b (T105 + T109 green) [DONE]
 └─▶ Phase 0d Objective & Control-Interface Cleanup (2026-12-03, locked):
       ├─▶ T117 [P] (rc_expo=65 + MCO test) [DONE] & T118 [P] (flat-top tube + leaky streak + Xiao compile) [DONE]
       └─▶ T119 (control_effort w/ Δu_th² + E1a + 0.5% lex elitism + NNWeightDecay=0.003 + .ini sync) [DONE]
             └─▶ T120 (clean rebuild-perf + ctest + pio + 2-gen bitwise parity) [DONE]
                   └─▶ T121 (operator: 150–200 gen G1c diagnostic smoke vs SC-008a) [OPEN]
                         ├─▶ T122 (operator: Article 1 rc_expo=65 writeback + T110 ACRO/MANUAL bench verify) [OPEN]
                         └─▶ US10 Fresh M1 800-gen bake: T111 [DONE] ─▶ T111b [DONE] ─▶ T112 (045-t3) [OPEN] ─▶ pin retain=keep in autoc-m1
                               └─▶ Staged flights (US7-B/C per operator) + Fresh 045 M1 acceptance flight & ablation (T112b–T112e) [OPEN] ─▶ outcome.md
                                     ├─▶ US6 shadow IMU (T069–T079)         (optional, decided with flight data)
                                     └─▶ 046-m2-tracking/README.md          (camera, PERFECT sim, M2 bake on 045 M1 baseline, realistic signal)
```

### Within the stories

- Tests before implementation in every code group (T005 → T006; T010 → T011; T018 → T019; T052 → T053; T070 → T071; T073 → T074;
  T080 → T081; T083 → T084; T086 → T087; T093).
- `xiao/src/msplink.cpp`: T048, T076, T081, T084, T087, T089, T093, one at a time in ID order.
- `xiao/web/flight_logger.html`: T015 → T022 → T074 (only if US6 is adopted).
- `research.md` (T027 R4, T036 R5, T057 R17, T069 R4 / R10, T091 R17, T115) and `specs/BACKLOG.md` (T047, T055, T079, T114): each
  task edits its own section, but merge them one at a time. Their [P] markers mean parallel *work*, not parallel *commits*.
- CMake edits: T018, T070 + T073 (US6), T080. Each one ⇒ the operator's clean `rebuild-perf.sh` before the next
  determinism-affecting run. One clean rebuild covers every edit made before it.
- Calibration order on article 1: T038 (compass alignment) before T044 (compass calibration); T035 (accel) before T036 (gravity
  reference).
- **What flies when.** The re-fly carries only the US4 configuration, US5's blackbox settings and US2's ground-only firmware; the
  xiao is otherwise left alone. After it, US6 (if adopted) and each ladder step each get their own flight.

### Bench sessions (operator), grouped by setup class

| session | setup | tasks |
|---|---|---|
| 1 | [USB], level reference | T034, T035, T035b, T036, T037, T038, T039 |
| 2 | [SERVO], motor disconnected | T056 (before record, failsafe candidates in RAM) |
| 3 | [PROP], restrained | T040, T041, T042, T051 (done no-prop) |
| 4 | [OUT] | T043, T044, T054, T054b |
| 5 | flying field | T063–T065 (the re-fly) |
| US6 flight, if adopted | [USB] + a flight | T077, T078 |
| per ladder step | [SERVO] + a flight | T082, T085, T088, T090, T092, T094, T095, T096, T098 |

## Parallel opportunities

```text
# Desk work that can run together once Setup is done:
T005–T008  US1 read-through           (src/util/s3_run_selector.cc, tests/s3_run_selector_tests.cc)
T014–T016  US2 instrumentation + dump (xiao/src/bluetooth.cpp, xiao/web/flight_logger.html, xiao_serial_dump.py)
T024–T027  US3 analysis scripts       (span_attitude.py, nav_dead_reckon.py, nav_span_scan.py, research.md R4)
T030–T032  US4 tooling                (cal_verify.py, mount_survey.py, msp_bench_read.py)
T057       ANGLE trace                (research.md R17)

# After T026 and T029: T052–T053 (US5 flags) while the operator runs bench session 1
# After G2: the safety ladder (operator + flights) alongside US8 → US9 → US10 (desk + training box)
```

## Implementation strategy

### First: the dmp cache, out of the way

1. Setup (T001–T004).
2. **US1** read-through (T005–T009), then write-through (T010–T013). Each is a small change, checked with a 10-gen mini run, and
   merged on its own.

### Then the platform clean-up, to the re-fly

3. **US2** (T014–T023): measure, then fix. The wired dump comes with it.
4. Phase 0b in parallel: desk work (US3, US5's tool, the safety documents) alongside the operator's bench sessions (US4
   calibration and configuration, T056's before record).
5. G1 (T061), then the re-fly: g800 on hardened all-attitude flight (improved alignment, calibration, INAV sampling and tuning,
   more satellites), a better blackbox and the improved field download, with **no structural safety change and no shadow IMU**
   (T062–T067). Then G2 (T068). **Stop and re-plan** phases 2–4 with the flight data in hand.

### After G1b & Article 1 calibration

6. Complete Phase 12b (Phase 0d) objective & control-interface cleanup (`T117`–`T120`), pass the 150–200 gen G1c diagnostic smoke (`T121`, SC-008a), apply/bench-verify `rc_expo = 65` (`T122`/`T110`), and bake the fresh parity-verified **M1 800-gen `045-t3` baseline** (`autoc.ini`, `T112`), pinning `retain=keep` in `autoc-m1`.
7. Complete remaining Article 1 hardware calibrations (`T037` gyro scale, `T038` **F-02 external compass alignment**, `T039`–`T044`, `T049`, `T051`, `T054`) and pass the **Mars Climate Orbiter bench verification gate (`T110`)** on bench FC then flight article BEFORE flight.
8. Stage firmware/safety flights per `safety-ladder.md` / operator order and fly the fresh 045 M1 acceptance flight (T112b–T112d), handing the pinned M1 baseline off to [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md). Shadow IMU (US6, T069–T079) remains an optional post-flight decision.

## Notes

- [P] = different files, no dependency on an incomplete task. Operator bench tasks on one article are never [P] with each other.
- Commit after each task or logical group. The operator pushes.
- Every FC setting counts as applied only after a read-back following a reboot (FR-009).
- One structural change per flight. A step that fails its after record or its flight is reverted before the next one starts.
