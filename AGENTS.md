# autoc Development Guidelines

Auto-generated from all feature plans. Last updated: 2026-11-30

## Toolchains & Build Environment

Host topology + how each toolchain is built/driven (WSL2 ↔ Windows interop, Lattice Diamond for the 031
FPGA, avr-gcc/UPDI for the emitter, PlatformIO for xiao, training box, S3) lives in a fetch-on-demand doc —
read it when a toolchain / host / build-path question comes up (it is intentionally NOT `@`-imported, so it
stays out of every prefix): [`docs/toolchains.md`](docs/toolchains.md)

**Beacon bench (`031`/`042`/`048`)**: load the **`beacon-bench`** skill (`.agents/skills/beacon-bench/SKILL.md`) BEFORE touching the Siglent SPD1168X PSU, ATtiny416 mEDBG emitter (`38400` UART + `pymcuprog` UPDI trickle-latch reset), or `beaconpi5` camera host. The living bench state (instruments, traps, open items — kept IN-REPO for cross-machine portability, per operator 2026-07-18) is [`specs/031-beacon-camera/bench-journal.md`](specs/031-beacon-camera/bench-journal.md). Policy: `firmware/beacon-decoder-stepfpga/host/regression.py` after any emitter-firmware or decoder-gateware change.

## Active Technologies
- C++17 (renderer, shared code), Python 3.11 (analysis scripts) + Eigen (math), VTK (renderer), cereal (data.dat parsing), blackbox-tools (INAV decode) (018-flight-analysis)
- File-based — flight logs, blackbox CSVs, eval-results/ directories, S3 for training artifacts (018-flight-analysis)
- C++17 (autoc, crrcsim), C (INAV autoc branch), C++ (xiao/PlatformIO), Python 3.11 (analysis scripts) + Eigen (math), cereal (serialization), CRRCSim LaRCSim FDM, INAV MSP protocol (019-improved-crrcsim)
- File-based — hb1_streamer.xml (model), data.dat (training output), blackbox CSV (flight data) (019-improved-crrcsim)
- C++17 (autoc, crrcsim), C (INAV autoc branch), C++ (xiao/PlatformIO), Python 3.11 (analysis) + Eigen (math), cereal (serialization), CRRCSim LaRCSim FDM, INAV MSP protocol, LSM6DS3 IMU (021-xiao-ahrs-crosscheck)
- File-based — blackbox CSV, xiao flash logs, S3 for training artifacts (021-xiao-ahrs-crosscheck)
- C++17 + Eigen (vec3/dot), inih (config parsing), cereal (serialization), GoogleTest (022-tracking-cone-fitness)
- File-based (autoc.ini, data.dat, data.stc) (022-tracking-cone-fitness)
- C++17 (autoc, crrcsim, xiao), Python 3.11 (analysis scripts, data.dat parsers) + Eigen (vec3/dot), cereal (serialization), inih (config), GoogleTest, CRRCSim LaRCSim FDM, INAV MSP protocol, PlatformIO (xiao target) (023-ood-and-engage-fixes)
- File-based — `autoc.ini`, `data.dat`, `data.stc`, xiao flash logs, S3 for training artifacts (023-ood-and-engage-fixes)
- C++17 (autoc, crrcsim), Python 3.11 (analysis) + Eigen (math), cereal (serialization), GoogleTest (023-ood-and-engage-fixes)
- File-based — data.dat, data.stc, NN01 weights (023-ood-and-engage-fixes)
- C++17 (autoc, crrcsim, xiao), Python 3.11 (analysis scripts) + Eigen (vec3/quat math), cereal, inih, GoogleTest, (024-sim-real-fidelity)
- File-based — `data.dat` (sim), blackbox CSV (flight), xiao flash logs (024-sim-real-fidelity)
- C++17 (autoc, crrcsim, xiao), Python 3.11 (analysis & plotting) + Eigen (vec3/dot, mat-vec), cereal (NN serialization), inih (autoc.ini), (028-deeper-rnn)
- File-based — `data.dat` (training), evolution log lines (per-gen telemetry), (028-deeper-rnn)
- C++17 (autoc, crrcsim, xiao), Python 3.11 (analysis scripts, conversion tools) + Eigen (vec3 / quat / matrix-vector math, projection geometry), cereal (NN serialization, EvalResults schema, new tracker-mode dump format), inih (autoc.ini parsing), GoogleTest (unit/contract tests), CRRCSim LaRCSim FDM (sim physics) (029-tracker-mode)
- file-based — `data.dat` (training output, schema extends per FR-015), evolution log lines (per-gen telemetry), `data.stc`, S3 `.dmp` (cereal-serialized `EvalResults` — schema bump for tracker-mode dumps), playback library files (crrcsim binary playback format for v1, per spec assumption pending R1 research finding) (029-tracker-mode)
- C++17 (autoc, crrcsim, xiao), Python 3.11 (analysis) + Eigen (vec3/quat math), cereal (NN serialization), inih (autoc.ini), GoogleTest, CRRCSim LaRCSim FDM (029-no-future-arch)
- file-based (`data.dat`, `data.stc`, S3 `.dmp`) — no schema changes for US1/US2 (029-no-future-arch)
- C++17 (autoc, crrcsim), Python 3.11 (analysis/inspection scripts) + Eigen (vec3/quat math), cereal (NN serialization, EvalData wire-protocol), inih (autoc-tracker.ini parsing), GoogleTest (unit + contract tests), CRRCSim LaRCSim FDM (crrcsim bake path) (032-tracker-nn-enhancements)
- file-based — `data.dat` (per-tick training trace, must record all 54 inputs + 3 outputs), `data.stc` (genome stats), S3 `.dmp` (cereal-serialized `EvalResults` — schema grows but version field is NOT bumped per M2 policy) (032-tracker-nn-enhancements)
- C++17 (autoc, crrcsim), Python 3.11 (analysis scripts) + Eigen (vec3/quat math), cereal (NN serialization, EvalResults wire-protocol + dmp), inih (ini parsing), GoogleTest (unit + contract tests), CRRCSim LaRCSim FDM (033-m1-smooth-plus-variations)
- file-based — `data.dat` (per-tick training trace), `data.stc` (per-gen aggregate), S3 `.dmp` (cereal-serialized `EvalResults` — schema grows with new `scenarioSeed[K]` field; NO cereal version bump per project practice) (033-m1-smooth-plus-variations)
- C++17 (autoc, crrcsim), Python 3.11 (analysis scripts) + Eigen (vec3/quat), cereal (NN + EvalResults + dmp serialization), inih (ini parsing), GoogleTest (unit/contract), CRRCSim LaRCSim FDM (034-energy-objective-cleanup)
- file-based — `data.dat` (per-tick trace), `data.stc` (per-gen aggregate), S3 `.dmp` (cereal `EvalResults`); greenfield schema change (no cereal version bump per project practice; readers fail-loud per Constitution V) (034-energy-objective-cleanup)
- C++17 (autoc, crrcsim), Python 3.11 (analysis/plot scripts) + Eigen (vec3/quat), cereal (NN + EvalResults + dmp serialization), inih (035-energy-lexicase-objective)
- S3 per-mode buckets `autoc-m1` / `autoc-m2` / `autoc-eval` (run-id naming uniform (035-energy-lexicase-objective)
- C++17 (autoc, crrcsim), C++ (xiao / PlatformIO arduino-mbed), Python 3.11 (analysis) + Eigen (vec3/quat), cereal (NN + EvalResults + dmp), inih (ini), GoogleTest, (037-20hz-control-loop)
- C++17 (autoc, crrcsim), C++ (xiao / PlatformIO arduino-mbed), Python 3.11 (analytics) + Eigen (vec3/quat math), cereal (NN01 + EvalResults + dmp serialization), inih (038-accurate-m2)
- file-based — `data.dat` (per-tick trace), `data.stc` (per-gen aggregate), S3 per-mode buckets (038-accurate-m2)
- C++17 (autoc tools/desktop reader), C++ (xiao, PlatformIO arduino-mbed, + nn2cpp codegen (`tools/nn2cpp.cc`), xiao QSPI flash logger + BLE stack, (039-xiao-20hz-flight)
- xiao QSPI flash (2 MB log region, pre-erased ring, ground `ERASE:ALL`); new versioned (039-xiao-20hz-flight)
- C++17 (autoc + crrcsim); Python 3.11 (analysis/plots only) + Eigen (vec3/quat), cereal (dmp + EvalData wire), inih (ini), GoogleTest, CRRCSim (040-camera-redo)
- file-based — `data.dat` (per-tick trace), `data.stc` (per-gen), S3 `autoc-m2` / `autoc-eval` (040-camera-redo)
- C++17 (autoc, crrcsim, tools), Python 3.11 (analytics only) + Eigen (vec3/quat), cereal (NN + `EvalResults` + dmp serialization), inih (ini), (041-m2-depth)
- file-based — `data.dat` (per-tick trace), `data.stc` (per-gen), per-mode S3 buckets (041-m2-depth)
- C++17 (autoc, crrcsim), C (INAV fork), C++ (xiao / PlatformIO arduino-mbed), Python 3.11 (analysis) + Eigen (vec3/quat), cereal (NN + `EvalResults` + dmp), inih (ini), GoogleTest, CRRCSim LaRCSim FDM, INAV MSP (043-acro-dual-loop)
- file-based — `data.dat` (per-tick trace), `data.stc` (per-gen), S3 `autoc-m1`; xiao QSPI flash log (043-acro-dual-loop)
- C++17 (autoc, crrcsim, xiao firmware), Python 3.11 (analytics) + Eigen, cereal, inih, GoogleTest, CRRCSim LaRCSim FDM, INAV MSP (unchanged), PlatformIO (xiao) (044-m1-craft-history)
- files — dmp (S3 `autoc-m1` / `autoc-eval`), data.dat, xiao flight log, blackbox CSV (044-m1-craft-history)
- C++17 (autoc, crrcsim, tools), C (INAV 8.0 fork, branch `autoc`), C++ / Arduino-mbed (xiao, PlatformIO), + Eigen, cereal, inih, GoogleTest, AWS SDK C++ (S3), CRRCSim LaRCSim FDM; ArduinoBLE 2.1.0 over mbed Cordio; (045-m2-tracking)
- S3 per-mode buckets (archive of record) + **new local dmp cache** (`AUTOC_DMP_CACHE`); xiao QSPI flash log (**v6 → v7**); (045-m2-tracking)

- C++17 + Eigen, cereal (serialization), inih (config), GoogleTest (015-nn-training-improvements)

## Project Structure

```text
src/
tests/
```

## Commands

# Add commands for C++17

## Code Style

C++17: Follow standard conventions

## Active feature — `048-fixed-camera-tracking` (`047` & `042` CLOSED)

- **048-fixed-camera-tracking (ACTIVE):** Fixed upward-tilted ground tripod camera (`beaconpi5`, OV9281 + 1.26 mm + 850 nm, `320×200 @ ~288 fps` via PiSP downscale) acquiring & tracking real flight craft carrying dual Code A + Code B 300 mA wingtip beacons out to 100 m, plus real-flight-track simulation/injection filter lab & M2 L1–L4 calibration (`specs/048-fixed-camera-tracking/{spec,research,plan}.md`). Wave 2 (**`049`**) = moving camera on quad (IMU/AHRS ego-motion derotation + sunlit terrain/grass clutter). Parallel airframe/sim follow-ons from `047` (Article 2 maiden/centering, `REALISTIC` L1–L4 M2 training, `CrashHullProbability = 1.0`, v10 log metadata, flight-recorded virtual targets, GB10 GPU sim) are tracked in [`specs/BACKLOG.md`](specs/BACKLOG.md).
- **047 is CLOSED** (2026-12-22, [`specs/047-sim-plant-m2-flight/outcome.md`](specs/047-sim-plant-m2-flight/outcome.md)): **All 6 success criteria (`SC-001`–`SC-006`) MET**, including the **first real-air autonomous M2 pursuit flight** (`flight-20261222`, Article 1 running `xiaoblesense_m2_sim` + **`047-m2-perfect g800`** `3564e05c53a87d71` pinned `retain=keep`: `3/3` spans / `1,127` ticks, `0` overruns/drops/failsafes/hull contacts, `83.4–93.7%` both-beacon vis, `10.1–16.7 m` med range, `p23 = 11.2–15.9 °/s` on turning 3D targets, `0.76 ms` DWT forward / `1.4 ms` total onboard synthetic-camera + NN eval, `LOITER→AUTOC` wind latch `3.5–6.4 kt @ 300–334°` vs `320@5G9`, self-contained Flight Log v9 `renderer -x` replay). Also landed multi-flight `hb1_streamer.xml` cruise calibration (`12.2 / 15.5 / 20.3 m/s`, `CraftDragSigma = 0.15`), LaRCSim `Cn_r2` quadratic post-stall yaw damping, Layout v7 (`kCruiseSpeed_mps = 15.5`), unified `pathgen_core.h` (`14.0 m/s` M1 rabbit), Flight 5 M1 (`047-m1-v2 g800` `8ffcab9cf9ec46b0` pinned `retain=keep`: `3/3` `PATH COMPLETE`, `r35 = 14.8 °/s` [−52%], `5.6×` fewer idle chops), unified `nn2cpp --mode m1|m2`, and updated bench rig (`MAMBAF722_2022A e681e629`).
- **042 is CLOSED** (2026-12-21, [`specs/042-camera-receiver/outcome.md`](specs/042-camera-receiver/outcome.md)): Stage 1 camera receiver complete & refreshed onto `047` + Pi 5 (`6.18.65`, patched `ov9282.ko`, `libcamera 0.8.0` C++20, `tailscale 1.106.6`, 70/70 dev CTest + 10/10 Pi CTest, `pend4` 4,277 on-beacon / `0` false / 100% ≥8 °/s decode / 100% relock, Field Session 1 outdoor ladder 25–71 ft, bench low-volt UVLO + UPDI verified).
- **046 is CLOSED** (2026-12-16, [`specs/046-m2-tracking/outcome.md`](specs/046-m2-tracking/outcome.md)): Article 1 pitch-PIO solved across ACRO, LOITER, and AUTOC (`flight-20261216`, `046-m1-v2 g800` `be9506893b7775cc` pinned `retain=keep`), Layout v6 (`49` M1 / `70` M2 / `3` outputs, `1.26 mm` circular `73.5°` optic, `log(span)`), 4 generic M2 selection/mutation levers (`1fda02e5`), `046-t6b-m2-perfect g419` pinned, PNG suite simplified to 6 M1 / 8 M2 views.
- **045 is CLOSED** (2026-12-06, [`specs/045-m2-tracking/outcome.md`](specs/045-m2-tracking/outcome.md)): platform cleanup (dmp cache, BLE v2/USB dump, `GPS_ONLY` + `AIR_4G` + 2-GNSS + external mag `+0.66°` bias, flight log v7→v8, F-01/L2/L3/L4/L6/L8 safety). US6 shadow IMU deferred.
- ⛔ **Pilot escape during autoc** is the **RC9 override switch**, not MANUAL or LOITER/RTH (`msp_override_channels = 175` overrides both RC6 MANUAL/ACRO/ANGLE and RC8 POSHOLD/RTH during autoc so engaging from LOITER drops cleanly into ACRO; flipping RC9 override off returns control immediately to the pilot's RC6/RC8 switches; research R8 + 046 Phase 5B).
- ⛔ **Mars Climate Orbiter rule (2026-11-30):** Every coordinate, sign, unit, or polarity tweak MUST have an automated unit/sim cross-check test (proving BOTH sign and physical magnitude), and every hardware-facing tweak MUST pass an explicit bench verification check before flight.

### Background (2026-11-08)

**044 is CLOSED** (2026-11-08, [`outcome.md`](specs/044-m1-craft-history/outcome.md), **partly met**): the honest roll plant cut 3–5 Hz
roll 60 % in the air and tracking improved, but pitch moved into 2–3 Hz (+35 %) and SC-002 missed. Succeeded by **045-t3 g800** (`f9e3217988972c2e`, flown 2026-12-06) with 53/74-input layout v4 (`craft_hist_8` kept per `T112e`), flight log v7 (`inav_timestamp_us` + semantic `status_flags`), NN01 v2, unrolled `nn2cpp` default (`-p` for analytics).

## 043 background (the notes below remain true of the architecture; 044 added the roll plant and craft history)

**Start here**: [`specs/043-acro-dual-loop/spec.md`](specs/043-acro-dual-loop/spec.md) — read its
**§ What ACRO is** first; the whole feature is downstream of that definition. Then
[`plan.md`](specs/043-acro-dual-loop/plan.md) and [`research.md`](specs/043-acro-dual-loop/research.md).

**What it is**: the NN commands **rotation rates** into INAV's 2 kHz ACRO loop instead of surface
deflections at 20 Hz. Fixes the 2–5 Hz pitch/roll oscillation measured on the 041-t7 flight, which the
phase budget (81.6 ms = 147° at 5 Hz, 67% of it the 20 Hz ZOH + actuator) says no cheaper lever reaches.

Four things a fresh context must know before touching anything:

- ⛔ **ACRO is RATE control — implicitly NOT ANGLE.** `pidLevel`'s self-levelling term runs only under
  ANGLE/HORIZON/ANGLEHOLD; ACRO never reads `attitude.raw[]`. Zero command means *stop rotating*, there is
  **no self-levelling and no recovery beyond the envelope**, and upset recovery stays the policy's job.
  Building "zero command holds attitude" as a goal produces ANGLE and trains the policy on a safety net the
  aircraft lacks (FR-019a).
- ⭐ **INAV's fw loop is NOT a PID.** A stable planform does not need one the way an unstable quad does, so
  the loop is **feed-forward dominant** (`kFF` 1.61 roll / 2.26 pitch vs `kP` 0.484) with P and D
  **attenuated by a Gaussian in the setpoint** (σ 61.15 °/s roll at 360 °/s, **40.77 °/s pitch** at `pitch_rate = 24` / 240 °/s; matched in `hb1_streamer.xml` and `xiao/inav-hb1.cfg`). Loop gain is *highest at
  zero commanded rate*. See research.md R1 and `specs/045-m2-tracking/coordinate-audit.md` §5.1.
- ⛔ **Plan Phase 1 (FR-057) must precede any `ScenarioMetadata` change.** The new IMU craft axes break the
  wire format and orphan the `retain=keep` 041-t7 baseline — extract from it first or it is lost
  permanently. Same failure mode as 041's T011a.
- **`spec.md` governs**; `README.md` is the derivation-of-record, superseded where it conflicts.
  ⛔ Execution order comes from **spec.md § Execution order**, *not* from the P1/P2/P3 story priorities —
  one bake carries everything, so every story is upstream of the bake.

Three build surfaces: autoc/crrcsim, xiao, and **INAV** (bench `MAMBAF722_2022A` first, then flight
`MATEKF722MINI`; disconnect the GPS before flashing). ⚠️ New files in `crrcsim/src/mod_cntrl/` plus the
`mod_inputdev` → `autoc_common` link both touch CMakeLists ⇒ **clean `scripts/rebuild-perf.sh`** per
Constitution IV, operator-driven.

**041 is CLOSED** (2026-08-23, wrap = [`specs/041-m2-depth/outcome.md`](specs/041-m2-depth/outcome.md)) —
best M1 in project history, flown. Its t7 run is 043's baseline of record.

## Recent Changes
- 045-m2-tracking (rescoped 2026-11-30 → M1 cleanup/parity/safety/fresh M1 baseline; M2 split → `046-m2-tracking`): Added C++17 (autoc, crrcsim, tools), C (INAV 8.0 fork, branch `autoc` — 3 tiny files only: F-01 semantic status flags in `fc_msp.c` with bit 24 reserved, L8 simplified 1-file `msp_serial.c` skipping non-MSP on `USART1..8` without PG/CLI changes, C1 `mspOverrideInit` comment-only note preserving ~700 ms recovery window per `c412bfd76` / T057; L9 INAV IWDG reverted/deferred due to false-reboot hazards, watchdog on Xiao L6 only), C++ / Arduino-mbed (xiao, PlatformIO: F-01, L2/L3/L4/L6, log v7 `inav_timestamp_us` + `status_flags`), CRRCSim ACRO/throttle/elevon/IMU/entry/thermal parity fixes, `inih` hardening, `docs/COORDINATE_CONVENTIONS.md` rewrite, local dmp cache (`AUTOC_DMP_CACHE`), ArduinoBLE 2.1.0 v2 downloader;
- 044-m1-craft-history (CLOSED 2026-11-08): Added C++17 (autoc, crrcsim, xiao firmware), Python 3.11 (analytics) + Eigen, cereal, inih, GoogleTest, CRRCSim LaRCSim FDM, INAV MSP (unchanged), PlatformIO (xiao)
- 043-acro-dual-loop: Added C++17 (autoc, crrcsim), C (INAV fork), C++ (xiao / PlatformIO arduino-mbed), Python 3.11 (analysis) + Eigen (vec3/quat), cereal (NN + `EvalResults` + dmp), inih (ini), GoogleTest, CRRCSim LaRCSim FDM, INAV MSP


<!-- MANUAL ADDITIONS START -->
<!-- MANUAL ADDITIONS END -->
