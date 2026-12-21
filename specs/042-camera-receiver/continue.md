# 042 — continue here (dust-off baseline, refreshed 2026-12-20)

> **STATUS: DUSTED OFF & READY FOR TABLETOP BEACON EXPERIMENTS (2026-12-20).**
> Branch `042-camera-receiver` has been fast-forward merged with `origin/047-sim-plant-m2-flight`
> (`a504f6f`, `crrcsim` at `606436b2`), cleanly rebuilt, and `beaconpi5` has been fully upgraded,
> synced, rebuilt, and sensor-verified.

## 1. Host & Build Baseline (2026-12-20)

| Host / Surface | Verified State |
|---|---|
| **Dev box (`promaxgb10-4331`, aarch64)** | Branch `042-camera-receiver` synced with `047-sim-plant-m2-flight` + C++20 `libcamera 0.8` fix (`firmware/beacon-receiver/CMakeLists.txt`, `src/io/src_libcamera.cc`). Clean rebuild (`cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug -DBEACON_RECEIVER=ON`): **70/70 CTest pass** (60 autoc/crrcsim/plant + 10 beacon-receiver). |
| **`beaconpi5` (Pi 5 Model B Rev 1.1)** | Direct Ethernet `10.42.0.153` (~0.21 ms RTT) & Tailscale `100.97.242.96` (`tailscale 1.106.6`, direct 1 ms ping over Ethernet). |
| **Pi OS / Kernel / Camera** | Debian 13 (Trixie) arm64, kernel `6.18.65+rpt-rpi-2712`, `libcamera 0.8.0+rpt20261104-1`, `libpisp v1.8.0`, `rpicam-apps 1.15.0-1`, `raspi-firmware 1:1.20260915-1`, `~/cv` Python venv (`numpy 2.5.5`, `opencv-contrib-python-headless 5.1.0.95`). Note: Pi EEPROM update (`2025-11-27 → 2026-12-02`) is available via `sudo rpi-eeprom-update -a` when desired. |
| **Patched `ov9282.ko`** | Rebuilt cleanly against `linux-headers-6.18.65+rpt-rpi-2712` from `~/ov9282-build` (matches `firmware/beacon-receiver/pi/ov9282-patched.c`), installed alongside `ov9282.ko.xz.stock`. All 5 R8 modes exposed (`320x200` / `640x200` 588.93 fps, `640x400` 309.79 fps, `1280x720` 171.79 fps, `1280x800` 143.66 fps). |
| **Pi `beacon-receiver` build** | Synced via `PI=pi@10.42.0.153 ./firmware/beacon-receiver/pi/sync-to-pi.sh --go` and clean-rebuilt (`RelWithDebInfo`, `-DBEACON_RECEIVER=ON -DBUILD_AUTOC=OFF`): **10/10 CTest pass**. Kernel bench: `reduce4 NEON` **0.30 ms** (27.3 G op/s), `reduce2 NEON` **0.47 ms** (17.5 G op/s), `mac_i16 scalar` **1.07 ms** (7.6 G MAC/s), `hipass M2 NEON` **2.04 ms**. |
| **Pi storage & health** | NVMe `/data` intact (703 GB free, all Aug 2026 clips preserved), `temp=41.1'C`, `throttled=0x0`, NTP synchronized. |

### Network note caught during dust-off
`/etc/NetworkManager/dnsmasq-shared.d/wifi-assistant.conf` on `promaxgb10-4331` contains
`address=/#/10.92.7.127`, which hijacks IPv4 DNS for clients on the shared Ethernet link (`10.42.0.1`).
Workaround applied cleanly on `beaconpi5`: `Wired connection 1` now sets `ipv4.dns "1.1.1.1 8.8.8.8"`
with `ipv4.ignore-auto-dns yes`, restoring NTP, `apt`, and Tailscale permanently on wired connections.

## 2. Sensor Sanity & Historical Regression Results (2026-12-20)

- **Live capture (`beacon-event.ini`, 640×400, 45 µs / gain 1.0, 3 s):** 864 frames, **0 sensor seq gaps**, `dt min/mean/max = 3475/3476/3477 µs` (**287.65 fps**).
- **Live capture (`beacon-fiducial.ini`, 640×400, 1499 µs / gain 2.0, 2 s):** 577 frames, **0 sensor seq gaps**, **287.67 fps**; live ambient IR pixels verified (`min/mean/max = 0/0.05/227 ADU`, `std = 2.47`).
- **Patched high-fps mode (`beacon-640x200.ini`, 640×200, 53 µs, 1 s):** 290 frames, **0 sensor seq gaps**, **288.04 fps**.
- **Live `beacon_trackd` + continuous record (3 s):** 60 records / 865 frames, **0 dropped (0.00%)**, `O_DIRECT 1`, **0/60 deadline misses (0.000%)**, deadline margin `min/p1/median = 30.8/30.8/38.3 ms` (vs ≥5 ms spec §11.1 bar).
- **Replay parity:** replay-vs-replay **bit-identical**; live-vs-replay differs only in wall-clock `deadline_us`.
- **Dust-off regression on `/data/pend4.bcnr` (69,093 frames, 4,800 ticks):**
  - **4,277 on-beacon measured fixes, 0 false (`0.0%`)**
  - **100% decode across every instantaneous rate bin** (`0–1` through `≥8 °/s`: `359/359` at `≥8 °/s`)
  - **Pole-occlusion reacquisition:** `47/47 (100%)` inside 400 ms bar (`p50 27 ms`, `p90 46 ms`, `max 50 ms`, `0` never recovered)
  - Overall: `89%` present, `89%` measured fix.

## 3. Where 042 Left Off (Aug 30, 2026) — Ready for Tabletop Experiments

Since the old Aug 22 handoff, **Stage 1's indoor tracking milestones landed and field session 1 ran**:
1. **Int64 correlator + `q_fix = 0.75`** (`6eeebe17`, `96bb3926`) — eliminated the `q=1.00` saturation artifact and indoor false locks.
2. **Global emitter period estimator — T083** (`12b2a92f`) — measures the pod's true ~120.75 Hz chip rate dynamically.
3. **Velocity-hypothesis trail search (`src/core/trail.c`)** (`be4f1b93`, `b22ad674`) — closed the indoor coherence limit (`18% → 100%` at `≥8 °/s`, up to ~35–40 °/s).
4. **Field comms & Field session 1** (`bd91b09b`, `8ab32566`, `results/field1-range-ladder.md`) — 51 s cold-boot hotspot+Tailscale verified; outdoor range ladder measured 25–71 ft (clean inverse-square, 50 ft threshold at 50 mA → ~120 ft @ 300 mA), and identified the remaining outdoor gaps:
   - **Cold acquisition & outdoor clutter promotion bar** (`T080`/`T081`/`T085` follow-up)
   - **Ego-motion registration** (`T071`) & **>35 °/s event-camera transit path** (`T050` remainder)
   - **Two-code simultaneous tracking & deliberate mirror multipath test** (`T054`/`T057`/`T055`)
   - **Lens calibration (`T075`)** & **940 nm / 300 mA emitter scaling**

## 4. Quick Launch Commands (Tabletop Beacon Experiments)

```bash
# Live tracker + 10 Hz ASCII scope over direct Ethernet (from promaxgb10-4331):
ssh pi@10.42.0.153 'cd ~/autoc-beacon/firmware/beacon-receiver && \
  ../../build/firmware/beacon-receiver/beacon_trackd --config beacon-event.ini \
  --source live --emit json:- --duration 60' \
  | python3 firmware/beacon-receiver/tools/ascii_scope.py --source json:- --hz 10

# Record continuous clip while watching live:
ssh pi@10.42.0.153 'cd ~/autoc-beacon/firmware/beacon-receiver && \
  ../../build/firmware/beacon-receiver/beacon_trackd --config beacon-event.ini \
  --source live --emit json:- --record /data/tabletop1.bcnr --record-mode continuous --duration 60' \
  | python3 firmware/beacon-receiver/tools/ascii_scope.py --source json:- --hz 10

# Sync code changes from dev box to Pi & rebuild:
PI=pi@10.42.0.153 ./firmware/beacon-receiver/pi/sync-to-pi.sh --go
ssh pi@10.42.0.153 'cmake --build ~/autoc-beacon/build -j4 && ctest --test-dir ~/autoc-beacon/build --output-on-failure'
```
