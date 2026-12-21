# firmware/beacon-receiver — Camera Beacon Receiver (`beacon_trackd` / `beacon_record`)

Real-time optical beacon receiver and raw recorder targeting **Raspberry Pi 5 + InnoMaker OV9281**
(global-shutter mono, 1.26 mm fisheye + 850 nm bandpass, NVMe `/data` storage). Built in feature **042**
(Stage 1 closed 2026-12-21; see [`specs/042-camera-receiver/outcome.md`](../../specs/042-camera-receiver/outcome.md)).

> **Bench operations & hardware safety:** load the **`beacon-bench`** skill
> (`.agents/skills/beacon-bench/SKILL.md`) before touching the Siglent PSU, ATtiny416 emitter, or `beaconpi5`.
> OS / patched `ov9282.ko` install log lives in [`pi/INSTALL.md`](pi/INSTALL.md).

## Architecture

- **`src/core/` (C11, zero dependencies):** fixed-point integer correlator (`int64` accumulators), NEON
  front-end (`reduce2`/`reduce4`/`hipass`), alpha-beta multi-scale tracker bank, guard+precision pairing,
  receiver-global emitter period estimator (T083, ~120.75 Hz), velocity-hypothesis trail search (`trail.c`),
  evidence-bounded HOLD, same-code mirror rule (`MULTIPATH_SUSPECT`), virtualised acquisition scheduler
  (bit-exact replay parity), fail-loud config & versioned container/record contracts.
- **`src/io/` & `src/app/` (C++20 for `libcamera 0.8+`):** direct Request-based `libcamera` capture
  (`src_libcamera.cc`, ISP `YUV420` plane-0 zero-copy DMA), continuous/burst `O_DIRECT` `.bcnr` recorder
  (`beacon_record`), 20 Hz tracker daemon (`beacon_trackd`, binary/JSON/TCP/serial sinks + deadline telemetry).
- **`tools/`:** `ascii_scope.py` (10 Hz SSH scope), `live_view.py`, `bcnr_info`, `bcnr_play.py`,
  `beacon_bench`, `oracle.py`, `pendulum_truth.py`, `pendulum_analyze.py`, `track_overlay.py`,
  `trail_decode.py`, `trail_search_proto.py`, `event_probe.py`, `range_station.py`, `sky_station.py`.
- **`tests/`:** 10 CTest targets (`unit`, `equivalence` scalar-vs-NEON bit-exact, `golden` record vectors
  & replay parity).
- *(Legacy 031 prototypes `pi/beacon_track.py` and `pi/beacon_display.py` retired per Constitution III / T067.)*

## Measured Stage 1 Baseline (`beaconpi5`, 2026-12-20)

- **Platform:** Pi 5 Model B Rev 1.1, Debian 13 (Trixie) arm64, kernel `6.18.65+rpt-rpi-2712` + patched
  `ov9282.ko` (`pi/ov9282-patched.c`), `libcamera 0.8.0+rpt20261104-1`, `libpisp v1.8.0`.
- **Sensor modes (patched `ov9282.ko`, R8):** `320x200` / `640x200` @ 588.93 fps, `640x400` @ 309.79 fps,
  `1280x720`, `1280x800`. Standard operating point (`beacon-event.ini`): `640x400` requesting 300 fps →
  **287.7 fps delivered** (`dt = 3475–3477 µs`, 0 sensor seq gaps), pinned `45–53 µs` exposure / gain `1.0`.
- **Single-rate emitter contract:** 120 Hz nominal Gold-31 (pod RC sits at ~120.75 Hz, tracked globally by
  T083). Always pin manual exposure & gain for measurements.
- **Pi 5 kernel bench (`RelWithDebInfo`):** `reduce4 NEON` **0.30 ms** (27.3 G op/s), `reduce2 NEON`
  **0.47 ms** (17.5 G op/s), `mac_i16 scalar` **1.07 ms** (7.6 G MAC/s), `hipass M2 NEON` **2.04 ms**.
- **Real-time deadline margin:** **0.000% misses** (<0.1% bar at ≥5 ms), **38.3 ms median margin** out of
  50 ms 20 Hz tick.
- **Indoor moving-target regression (`/data/pend4.bcnr`, 69,093 frames / 4,800 ticks):** **4,277 on-beacon
  measured fixes, 0 false (`0.0%`)**, **100% decode across every instantaneous rate bin (`0–1` through
  `≥8 °/s`)**, pole-occlusion relock **47/47 (100%)** inside 400 ms (`p50 27 ms`, `max 50 ms`).
- **Outdoor Field Session 1 (`field1-range-ladder.md`):** sunlit-ground inverse-square ladder 25–71 ft
  (50 ft threshold @ 50 mA → ~120 ft @ 300 mA sunlit ground, 100+ m vs black 0.0 ADU sky).

## Build Paths

### 1. Dev box (`promaxgb10-4331`, aarch64 — replay, tools & tests)
```bash
cmake -S . -B build -DBEACON_RECEIVER=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build --target beacon_core beacon_tools beacon_tests beacon_trackd -j
ctest --test-dir build -R beacon --output-on-failure
```
*(Use `RelWithDebInfo` for `beacon_bench`; an unoptimised `Debug` build under-reports by ~5×.)*

### 2. Pi 5 native (`beaconpi5` — live `libcamera` capture + tracker)
```bash
# 1) Sync tree cleanly from dev box (dry-run first, then --go):
PI=pi@10.42.0.153 ./firmware/beacon-receiver/pi/sync-to-pi.sh
PI=pi@10.42.0.153 ./firmware/beacon-receiver/pi/sync-to-pi.sh --go

# 2) Clean configure & build on Pi (BUILD_AUTOC=OFF skips VTK/Eigen/AWSSDK):
ssh pi@10.42.0.153 'rm -rf ~/autoc-beacon/build && \
  cmake -S ~/autoc-beacon -B ~/autoc-beacon/build \
    -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBEACON_RECEIVER=ON -DBUILD_AUTOC=OFF && \
  cmake --build ~/autoc-beacon/build -j4 && \
  ctest --test-dir ~/autoc-beacon/build --output-on-failure'
```

### 3. Live bench run (10 Hz ASCII scope over direct Ethernet)
```bash
ssh pi@10.42.0.153 'cd ~/autoc-beacon/firmware/beacon-receiver && \
  ../../build/firmware/beacon-receiver/beacon_trackd --config beacon-event.ini \
  --source live --emit json:- --duration 60' \
  | python3 firmware/beacon-receiver/tools/ascii_scope.py --source json:- --hz 10
```
*(Or use `PI=pi@10.42.0.153 ./firmware/beacon-receiver/pi/live.sh --pipe`.)*

### 4. WSL2 (`x86_64` → `aarch64`) cross path
```bash
cmake -S . -B build-cross -DBEACON_RECEIVER=ON -DBUILD_AUTOC=OFF \
      -DCMAKE_TOOLCHAIN_FILE=firmware/beacon-receiver/cmake/aarch64-linux-gnu.cmake
cmake --build build-cross --target beacon_core beacon_tests -j
```
`core/`, `tools/` and `tests/` cross-compile with no sysroot; `io/`+`app/` require `-DCMAKE_SYSROOT=$HOME/pi-sysroot`.

### Contracts & Golden Vectors
`tests/golden/record_vectors/` holds canonical encoded records verified by `beacon_golden_test_record_vectors`.
Any second implementation (e.g., xiao or desktop analytics) verifies against those bytes with its own codec —
zero shared headers, zero `#ifdef`. Regenerate (`beacon_gen_record_vectors`) **only** on a `format_version` bump.
