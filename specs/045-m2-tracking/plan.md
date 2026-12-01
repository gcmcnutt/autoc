# Implementation Plan: 045 — M1 Platform Cleanup, Sim-Real Parity, Safety & Fresh M1 Baseline

**Branch**: `045-m2-tracking` | **Date**: 2026-11-11 *(rescoped 2026-11-30)* | **Spec**: [spec.md](spec.md)
**Input**: [spec.md](spec.md) (governs), [`coordinate-audit.md`](coordinate-audit.md), [README.md](README.md), [research.md](research.md), [`../046-m2-tracking/README.md`](../046-m2-tracking/README.md)

## Summary

Phase 0 delivered the write-through dmp cache (US1), fast resumable BLE v2 + USB dump (US2), N1 drift report (US3), initial Article 1 accel/board calibration & INAV role study (US4), blackbox offline fault flags (US5), and the safety before-record & pilot brief (US7-A).

**Rescoped 2026-11-30:** Following [`coordinate-audit.md`](coordinate-audit.md), 045 now finishes the M1 foundation cleanly — landing all M1 sim-real parity fixes, `.ini` sync + entry dither + `inih` hardening, INAV/Xiao safety hardening (F-01 semantic flags, L2/L3/L4/L6/L8/C1 — L9 INAV IWDG reverted/deferred, flight log v7 `timestamp_us`), `docs/COORDINATE_CONVENTIONS.md` rewrite, remaining Article 1 hardware calibrations (including F-02 external compass alignment), and a **fresh parity-verified M1 800-gen baseline + flight**. All M2 phases (former US8–US11) moved to [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md).

Research changed the picture in five places:
- Un-aided gyro attitude cannot meet < 1° per span: the policy loops ~1000°+ net in pitch every span, so scale factor dominates.
  The companion frame must be **GNSS-velocity-aided**, and its corrections must be smooth (R4).
- The 11-08 freeze and reset are INAV code behaviour: a 1.5 s pull to a frozen GPS fix, an EPH cap, then a hard reset on
  reacquire. `inav_allow_dead_reckoning` played no part. No setting removes the reset (R5).
- The BLE download almost certainly runs at a **23-byte MTU** and silently truncates every chunk, in a strict stop-and-wait
  protocol with no recovery (R2). *(Measured & fixed in US2 via QSPI spurious-BUSY bypass + BLE v2 windowed streaming.)*
- The MANUAL switch is on an **overridden channel**. The pilot escape is the RC9 override switch, not MANUAL (R8).
- The committed logs cannot show mount resonances; they are aliased at 240 Hz (R7).

### Revision 2026-11-30 (post-audit rescope; spec § Clarifications 2026-11-30 governs)

- **M2 split to 046:** Former Phases 2–4 (US8–US11: camera model, `TrackerSignalMode=PERFECT`, sim-only M2 bake, realistic signal) move cleanly to [`../046-m2-tracking/README.md`](../046-m2-tracking/README.md).
- **Phase 0c M1 Parity, Config, Safety & Doc Sweep** (4 parallel implementation surfaces, integrated & verified by `ctest`, `pio run`, and INAV ARM builds):
  1. **CRRCSim & ACRO parity:** F-10 (25 Hz PT1 gyro filter upstream of P/I/D in `inav_fw_rate.h` / `cntrl_inavfwrate.cpp`), F-09 (elevon `smix ±100` saturation), F-08 (INAV-matched throttle deadzone/idle-step/slope + 1st-order `craftThrustTau` lag), F-03 (wire all 12 IMU imperfection globals into `rawImuSample()` and ACRO gyro feed), F-05 (`entryNorthOffset` / `entryAltOffset` NED signs), F-06 (remove duplicate thermal `* M_TO_FT`), F-07 (arena-derived `ENTRY_SAFE_ALT` clamps), F-11 (`CD_stall` preserved across reset), F-13c (substep order after `ls_accel()`), F-16/F-17 (`DebugSample`, `PhysicsTraceEntry`, `PidInternals`, scenario-reset `elevator`).
  2. **Core config, entry dither, renderer & cleanup:** F-04 (sync all 8 `autoc*.ini` files + `ini_pair_consistency_tests.cc`), enable modest entry position dither (`EntryPositionRadiusSigma`, `EntryPositionAltSigma`), F-07 (`AccelScaleG` fail-loud + `beaconMountY ±0.386`), `inih` hardening (`;#` comments without poisoning string values, unknown-key fail-loud, parse error line numbers, `INI_MAX_LINE`), F-14 (`tools/renderer.cc` Xiao pitch sign negation, text 26×/16× unscaling, `AIRSPEED` speed, v7 decode), F-15 (direct Tait-Bryan `[roll, pitch, yaw]` in `protocol.h`), dead-code removal (`math_utils.h`, `eval_logger.{h,cc}`, unused `generateVariationsFromGPrand`).
  3. **INAV & Xiao safety + Flight Log v7:** F-01 (`MSP2_INAV_LOCAL_STATE` deterministic semantic `uint32_t` status flags replacing truncated `packBoxModeFlags`, bit 24 reserved = 0), INAV L8 (simplified 1-file `msp_serial.c`: unconditionally skip non-MSP bytes on `USART1..USART8`, zero `PG_SERIAL_CONFIG`/CLI change, USB VCP unaffected), **L9 (INAV IWDG watchdog) reverted/deferred** (false-reboot hazards on `flash_erase`/`serialPassthrough`/`esc4way`/`dump all`/`HAL_IWDG_Init` boot-loop & mid-air disarm + airborne gyro recal; upstream INAV 8/9/10 omits IWDG; watchdog lives on Xiao L6 only), C1 (`mspOverrideInit` recovery window audited & deliberately preserved per `c412bfd76` / T057); Xiao L2/L3/L4/L6, F-13b (fresh quat before `resetHistory()`), F-17 (`-fno-finite-math-only`), BLE boot-hang removal, `embedded_pathgen_selector.h` 0.05 rad sync, flight log v7 (`timestamp_us` + `status_flags`, decoded by `flight_logger.html` + `tools/renderer.cc` + `flightlog_decode.py`), `inav-bench.cfg` `smix ±100` parity.
  4. **Docs & Specs:** Rewrite `docs/COORDINATE_CONVENTIONS.md` (all 9 audit findings + F-12 + exact Ground Verification Protocol), rescope `specs/045-m2-tracking/*`, seed `specs/046-m2-tracking/README.md`, update `specs/BACKLOG.md` and `AGENTS.md`.
- **Mars Climate Orbiter rule:** Every coordinate/sign/unit/polarity tweak has an automated unit/sim cross-check test proving BOTH sign and physical magnitude, and every hardware-facing tweak has an explicit bench verification check before flight.
- **Remaining hardware calibration & fresh M1 baseline:** Complete Article 1 calibration (gyro scale T037, **F-02 external compass alignment** T038, outdoor GNSS/mag cal T043–T044, mount/EMI T039–T042, blackbox B1 T051/T054, `inav-hb1.cfg` writeback T049) BEFORE flight; run clean `rebuild-perf.sh` + regression gate + **fresh M1 800-gen bake** (`retain=keep` in `autoc-m1`); bench-verify and fly staged safety + fresh M1 baseline on Article 1.

### Revision 2026-11-12 (operator tasks review; spec § Clarifications 2026-11-12 governs)

- **N3 companion side deferred.** State message v2, flight log v7 fields and per-tick fault flags are not built before the re-fly.
  The blackbox already carries the signals; US5 is met by B1 + an offline flag tool (`nav_span_scan.py` blackbox mode). The two
  contracts stay as the design of record. A log change now comes only with the shadow record, if US6 is adopted.
- **Safety staged.** Before the re-fly: the bench "before" record, the fault timelines, the ANGLE trace and the pilot brief (no
  behaviour change). The B-1 … B-5, B-2a, R-3, R-4 and R-7 changes become a **ladder after the re-fly, one change per step**, each
  bench-proven and flown on a happy-path flight. R-3 starts with a measurement. There is no INAV fork change before the re-fly, so
  the re-fly's INAV build surface is configuration only.
- **F1 split.** Read-through first, write-through second, each checked with a mini run.
- **US6 after the re-fly** (N4): decided with US3's numbers plus the re-fly data, and flown as its own step. The re-fly tests
  hardened all-attitude flight, better blackbox and the improved field download.
- **Blackbox rate**: write bandwidth may force 1:32 with MAG + NAV_ACC on. Gyro-only propagation at 62.5 Hz is coarse (R4 sampling
  term), so the re-fly's drift analysis leans on the GPS specific-force reference. Mount survey stays bench-only (R7).
- **Pilot escape confirmed in source**: RC9 off ⇒ INAV stops merging MSP channels within about one RX frame, whatever the xiao does
  (R8 note).

## Technical Context

**Language/Version**: C++17 (autoc, crrcsim, tools), C (INAV 8.0 fork, branch `autoc`), C++ / Arduino-mbed (xiao, PlatformIO),
JavaScript (Web Bluetooth page `xiao/web/flight_logger.html`), Python 3.11 (analysis, `specs/045-m2-tracking/*.py`)
**Primary Dependencies**: Eigen, cereal, inih, GoogleTest, AWS SDK C++ (S3), CRRCSim LaRCSim FDM; ArduinoBLE 2.1.0 over mbed Cordio;
INAV MSP v2; numpy (analysis)
**Storage**: S3 per-mode buckets (archive of record) + **new local dmp cache** (`AUTOC_DMP_CACHE`); xiao QSPI flash log (**v6 → v7**);
INAV blackbox (SPI flash)
**Testing**: GoogleTest / ctest (autoc: cache, log v7 round-trip, perfect-signal switch, input-layout gate); PlatformIO build gate
(xiao); bench procedures for hardware ([quickstart.md](quickstart.md)); flight analysis scripts as acceptance
**Target Platform**: Linux training box (DGX Spark), xiao nRF52840 BLE Sense, MATEKF722MINI (article 1) and HGLRCF722LITE (article 2)
flight controllers, Android/desktop Chrome (Web Bluetooth)
**Project Type**: multi-surface embedded + simulation + training pipeline
**Performance Goals**: SC-001 zero self-written dmp GETs per report cycle; SC-002 ~300 kB log in < 60 s; shadow frame (after G2) at 416 Hz
(208 Hz fallback) within ~3 % xiao CPU, without disturbing the 20 Hz tick (p95 21.6 ms, 0 overruns today)
**Constraints**: g800 must fly unchanged on the re-fly (no class A / B delay changes, FR-017); xiao log budget nearly full
(~47 KB slack in v6); no INAV fork change before G2 (configuration only); training is detached via `scripts/train.sh`
(Constitution IX); the operator drives `rebuild-perf.sh` and the regression gate
**Scale/Scope**: 4 build surfaces (autoc/crrcsim, xiao, web page, INAV fork); 2 articles; 1 flight before G2; 1 M2 smoke and 1 M2
training run after G2

## Constitution Check

*GATE: checked before research, re-checked after design (below). No violations.*

| principle | applies to | status |
|---|---|---|
| I Testing-first | dmp cache (unit + integration with a temp dir), log v7 round-trip fixture, state-message decode test, perfect-signal switch test, the input-domain script on a fixture | PASS: tests named in the design |
| II Build stability | autoc `rebuild.sh`, xiao `pio run -e xiaoblesense_arduinocore_mbed`, INAV target builds for MATEKF722MINI + HGLRCF722LITE | PASS: gates per surface |
| III No compatibility shims | log v7 (shadow record, after G2, if US6 is adopted) is a clean cut: every consumer updated, old readers refuse new data (R9 consumer list). State-message v2 deferred | PASS |
| IV Unified build | new test registrations and the v7 fixture touch `CMakeLists.txt` ⇒ clean `rebuild-perf.sh`, operator-driven | PASS (flagged in tasks) |
| V Versioned persistence | xiao log v6 → v7 only with the US6 shadow record; dmp schema **unchanged** (the post-G2 signal mode goes to the log + as-run ini, not the dmp: R13 / data-model) | PASS |
| VI Type-domain | new sim code (perfect-signal switch) uses gp_scalar; raw-ok annotations at byte-format boundaries | PASS |
| VII No silent fallback | `AUTOC_DMP_CACHE` unset ⇒ defaults to created `/tmp/autoc-dmp-cache` (logged once); explicitly disabled via `""`/`0`/`off`/`false`/`none` ⇒ logged once, no cache; unwritable / corrupt ⇒ fail loud. The perfect-signal mode is an explicit ini key with no default and is logged at startup | PASS |
| VIII Artifact lifecycle | 044-t1 already `retain=keep` 800/800; cache eviction follows retain classes; the M2 run is tagged per policy | PASS |
| IX Detached training | the M2 smoke and run launch via `scripts/train.sh`; the pre-run build gate applies | PASS |
| X Single backlog | new items (fork estimator fixes, reduced-role build, MANUAL channel move) go to `specs/BACKLOG.md` if not done here | PASS |

## Project Structure

### Documentation (this feature)

```text
specs/045-m2-tracking/
├── spec.md            # governs
├── README.md          # derivation of record + plan research scope
├── plan.md            # this file
├── research.md        # R1–R15
├── data-model.md      # change set, fault flags, shadow record, log v7 budget, drift report, camera record, signal mode
├── quickstart.md      # bench + outdoor procedures, re-fly card, M2 smoke
├── contracts/
│   ├── msp-autoc-state-v2.md    # INAV → xiao state message (+ estimator fields)
│   ├── flight-log-v7.md         # xiao log v7 (fault flags, shadow record)
│   ├── ble-download-v2.md       # windowed, resumable download protocol
│   └── dmp-cache.md             # cache layout, env var, failure behaviour
├── checklists/requirements.md
├── nav_*.py           # N1 tools (existing)
└── (new) span_attitude.py, input_domain.py, imu_shadow_replay.py   # analysis scripts for this feature
```

### Source Code (repository root)

```text
src/util/s3_run_selector.cc          # F1: cache in s3GetDmpBlob / s3PutDmpBlob
tests/dmp_cache_tests.cc             # F1 (new)
xiao/src/bluetooth.cpp               # F2: instrumentation, MTU, windowed streaming, resume, inactivity timeout
xiao/web/flight_logger.html          # F2: instrumentation + copy log, windowed/resume client; v7 decoder
xiao/src/msplink.cpp                 # N3 flags, N4 engage handover, MANUAL comment fix, box-bit check
xiao/include/MSP.h                   # msp_autoc_state_t v2
xiao/src/imu_local.{cpp,h}           # N4 (new): LSM6DS3 FIFO driver + error-state filter (shadow)
xiao/include/flight_log_format.h     # v7: tick flags + estimator fields, ShadowStateRecord
xiao/src/flight_log.cpp
src/analytics/flightlog_decode.py    # v7
tools/renderer.cc                    # v7 reader
tests/flightlog_roundtrip_tests.cc   # v7 fixture
~/inav (branch autoc): src/main/fc/fc_msp.c   # N3: append estimator fields to MSP2_INAV_LOCAL_STATE
xiao/inav-hb1.cfg, xiao/inav-hb1-art2.cfg    # configuration change sets of record (N2)
# Phase 0c M1 parity, config, safety & doc sweep (2026-11-30):
crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.cpp     # F-09 elevon smix ±100, F-10 upstream 25 Hz gyro PT1
include/autoc/control/inav_fw_rate.h                            # F-10 upstream 25 Hz gyro PT1, default maxRate 240
crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.{cpp,h}  # F-03 12 IMU globals, F-05 entry signs, F-08 throttle curve, F-16/F-17
crrcsim/src/crrc_main.cpp                                       # F-05 entryNorthOffset/entryAltOffset NED signs
crrcsim/src/mod_windfield/arena_thermal.cpp                     # F-06 remove duplicate M_TO_FT
crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.cpp                 # F-08 craftThrustTau lag, F-11 CD_stall, F-13c substep order, F-16 trace
include/autoc/autoc.h, include/autoc/eval/scenario_meta_apply.h # F-07 arena-derived ENTRY_SAFE_ALT clamps
autoc*.ini (all 8 files), include/autoc/util/config.h, src/util/config.cc  # F-04 sync, entry dither, F-07 validation, inih hardening
include/autoc/rpc/protocol.h, tools/renderer.cc                 # F-15 Tait-Bryan RPY, F-14 Xiao pitch sign + 26x/16x unscale + v7 decode
~/inav (branch autoc): fc_msp.c, msp_serial.c, msp_override.c  # 3 tiny files only: F-01 semantic flags (bit 24 reserved), L8 1-file UART non-MSP skip (no PG/CLI), C1 preserved comment (L9 IWDG reverted/deferred)
xiao/: msplink.cpp, MSP.h, state.h, flight_log_format.h, flight_log.cpp, bluetooth.cpp, platformio.ini, embedded_pathgen_selector.h, flight_logger.html, inav-bench.cfg  # F-01, L2/L3/L4/L6, F-13b, F-17, boot-hang, v7 log, smix ±100
docs/COORDINATE_CONVENTIONS.md, AGENTS.md, specs/BACKLOG.md, specs/045-m2-tracking/*, specs/046-m2-tracking/README.md
# M2 phases (former phases 2–4: camera model, TrackerSignalMode=PERFECT, M2 bake) moved to specs/046-m2-tracking/README.md
```

**Structure Decision**: existing multi-surface layout. One new firmware module (`imu_local`) and one new test file. Everything
else edits in place.

## Design by phase

### 0a — front tasks

- **F1 dmp cache** — [contracts/dmp-cache.md](contracts/dmp-cache.md), research R1. Write-through after a successful S3 put;
  read-through with fill on miss; compressed bytes; tmp + rename; key includes the bucket; env var read once; eviction sweep script
  by retain class.
- **F2 BLE** — [contracts/ble-download-v2.md](contracts/ble-download-v2.md), research R2. **Step 1 is instrumentation only**, then
  one operator bench download with the field phone. Then MTU 247 + fail loud on short notify, windowed streaming with offset acks,
  resume by offset, inactivity timeout, connection-interval / PHY requests, MSP traffic paused while downloading on the ground.

### 0b — pre-tasks to G1

- **N1** (US3): the full drift report = the `nav_*` tools + `span_attitude.py` (gyro-only vs INAV) + a GPS-specific-force attitude
  check (the `nav_accel_fit.py` method per window) as the truth reference. Datasheet error terms for MPU6000 / ICM42688P /
  LSM6DS3TR-C fill the R4 budget table.
- **N2 + FR-007a/b + FR-008/8a** (US4): the class-C / calibration change set from research R5 (table), applied as **one recorded
  change set per article**, each setting read back after reboot. Bench and outdoor steps in quickstart.
- **N6** (FR-010): the reduced-role design written into research R8 (done); the pre-re-fly items are the MANUAL / escape
  correction, the box-bit check and the pilot brief.
- **N3 + B1** (US5): *(revised 2026-11-12)* blackbox MAG + NAV_ACC on, `debug_mode VIBE` kept for accWeight, the rate set by the
  write bandwidth (possibly 1:32); faults flagged offline by `nav_span_scan.py` blackbox mode. The companion side
  ([contracts/msp-autoc-state-v2.md](contracts/msp-autoc-state-v2.md), the tick fields of
  [contracts/flight-log-v7.md](contracts/flight-log-v7.md)) is deferred. Bench-verified with the satellite-block test (outdoor).
- **N4** (US6, shadow; *after G2, its own flight*, 2026-11-12): `imu_local` at 416 Hz FIFO; an error-state filter (attitude, velocity, position, gyro bias; GPS velocity
  update at 10 Hz from the existing state message; no resets inside a span; GPS innovation gating with a coast). Engage handover propagates
  INAV's state forward with a gyro ring buffer. Logged at 20 Hz in the ShadowStateRecord. **Replay-first**: the same filter code is
  built for desktop and run against recorded data (`imu_shadow_replay.py` drives it on the blackbox IMU) before it flies. Board
  orientation from a static + rotation calibration on the bench. **Adopt / narrow / defer is decided after the re-fly** with N1's numbers and the re-fly data.
  If deferred, the driver and logging may still fly to collect raw xiao-IMU data.
- **N5**: specified, not built before G2 (phase 4 runs on perfect navigation state, per clarify).

### 1 — fresh M1 800-gen baseline bake & staged acceptance flights (rescoped 2026-11-30)

- Complete remaining Article 1 hardware calibrations BEFORE flight (T037 gyro scale, T038 **F-02 external compass alignment**, T039–T042 mount/EMI/baro, T043–T044 outdoor GNSS/mag cal, T051/T054 blackbox B1 & sat-block, T049 `inav-hb1.cfg` writeback).
- Run operator clean `scripts/rebuild-perf.sh` + regression gate after Phase 0c lands, then launch a fresh **M1 800-gen bake** (`autoc.ini`, parity-fixed sim + entry position dither) via `scripts/train.sh` and pin `retain=keep` in `autoc-m1`.
- Bench-verify every hardware-facing US9 change (F-01 TX-off failsafe, F-02 compass, F-08/F-09 throttle/elevon polarity, L2/L3/L4/L6/L8/C1, flight log v7 `timestamp_us` decode) before flashing/flying in staged operator-approved steps, culminating in the fresh 045 M1 baseline flight and `outcome.md`.

### M2 Tracking Phases *(moved 2026-11-30 → [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md))*

Camera consolidation & field geometry (former US8), `TrackerSignalMode = PERFECT` + FR-022 input-domain audit (former US9), simulation-only M2 bake on the fresh 045 M1 baseline (former US10), realistic signal (former US11), F-13a `SPAN_RATE` clipping, 041 predictor E1–E2 / topology decision, `tracker_dmp_inspect` warts, and airframe occlusion / `SignalAmbientKnee` field trials all live in [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md).

## Risks

| risk | effect | mitigation |
|---|---|---|
| Article 1's receiver can't do multi-GNSS | class C's main fix lost | firmware check / swap a receiver from stock (FR-008) |
| `init_gyro_cal = OFF` with a stale zero | gyro bias on the re-fly | re-record zero each session (quickstart) |
| Raising `inav_max_eph_epv` hides faults from INAV's own validity | RTH trusts a worse estimate | N3 logs EPH regardless; RTH is not the escape (R8); value pinned from N1 |
| Log v7 overflows the flash budget (only if US6 lands) | lost ticks | data-model budget: fewer ticks per session + erase per session |
| Shadow IMU drain starves the 20 Hz tick (after G2) | control-loop overrun | FIFO + small batches; measured overrun gate on the bench before flight |
| GPS_ONLY with poor EPV | worse Z | only if bench multi-GNSS EPV ≤ ~5 m; else stay on GPS |

## Complexity Tracking

No constitution violations to justify.

## Post-design Constitution re-check

Re-checked after data-model and contracts: log v7 and state v2 are clean cuts with all consumers listed (III, V); the cache's
failure modes are loud (VII); new CMake registrations are flagged for clean `rebuild-perf.sh` (IV). **PASS.**
