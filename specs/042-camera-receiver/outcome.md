# 042 Camera Receiver — Stage 1 Outcome Report

**Status:** **CLOSED — Stage 1 Complete (2026-12-21)**
**Branch:** `042-camera-receiver` (synced with `origin/047-sim-plant-m2-flight` at `a504f6f`)
**Successor features:** **`048`** (Fixed-Camera Ground-to-Air Tracking out to 100 m + Real-Flight-Track Sim Lab) → **`049`** (Moving Quad Camera, Ego-Motion Derotation & Sunlit Ground Clutter)

---

## Executive Summary

Feature `042` delivered a production-structured, zero-dependency C11/NEON optical beacon receiver and
high-speed `libcamera` raw recorder on **Raspberry Pi 5 + OV9281** (1.26 mm fisheye + 850 nm bandpass,
NVMe `/data`), retired the 031 Python prototype (`beacon_track.py` / `beacon_display.py`), closed the
indoor velocity coherence limit (`18% → 100%` decode across `0–40 °/s` with `0` false fixes), verified
outdoor range scaling in Field Session 1, and established the full closed-loop bench hardware toolchain
(Siglent SPD1168X PSU + ATtiny416 mEDBG UART/UPDI + `beaconpi5` camera) codified in the new
`.agents/skills/beacon-bench/SKILL.md` skill.

---

## 1. What Shipped & Verified

| Surface | Deliverable | Verified Result (2026-12-20..21) |
|---|---|---|
| **Core engine (`src/core/`)** | Zero-dep C11 fixed-point correlator (`int64` accumulators), NEON `reduce2`/`reduce4`/`hipass`, multi-scale alpha-beta bank, guard+precision pairing, evidence-bounded HOLD, same-code mirror rule (`MULTIPATH_SUSPECT`), virtualised scheduler, T083 global emitter period estimator (~120.75 Hz), `trail.c` velocity-hypothesis search, `q_fix = 0.75` gate | **70/70 CTest pass** on `promaxgb10-4331` (60 autoc/crrcsim/plant + 10 beacon-receiver); **10/10 CTest pass** on `beaconpi5`; bit-exact scalar-vs-NEON equivalence & replay parity |
| **Capture & Daemon (`src/io/`, `src/app/`)** | Direct Request-based `libcamera 0.8+` (C++20 `std::span`), `O_DIRECT` continuous/burst `.bcnr` recorder (`beacon_record`), 20 Hz daemon (`beacon_trackd`, binary/JSON/TCP/serial sinks + deadline telemetry), 10 Hz `ascii_scope.py`, `live_view.py` | `640x400` @ **287.65 fps** (`dt = 3475–3477 µs`), `640x200` @ **288.04 fps**, **0 sensor seq gaps**, **0/60 deadline misses** (`38.3 ms` median margin / 50 ms tick) |
| **Pi 5 Platform (`beaconpi5`)** | Debian 13 Trixie arm64, kernel `6.18.65+rpt-rpi-2712` + rebuilt patched `ov9282.ko` (5 R8 modes to 588.93 fps), `libcamera 0.8.0`, `libpisp v1.8.0`, `rpicam-apps 1.15.0`, `tailscale 1.106.6`, `~/cv` (`numpy 2.5.5`, `opencv 5.1.0`), `Wired connection 1` DNS fix | `temp = 41.1 °C`, `throttled = 0x0`, 703 GB NVMe free, `reduce4 NEON` **0.30 ms** (27.3 G op/s), `reduce2 NEON` **0.47 ms**, `mac_i16` **1.07 ms** |
| **Indoor Moving-Target Regression** | `/data/pend4.bcnr` (69,093 frames, 4,800 ticks, pole occlusions) + `/data/pend5.bcnr` (3 regimes to 115 °/s) | **`pend4`: 4,277 on-beacon fixes, 0 false (`0.0%`)**, **100% decode across every rate bin (`0–1` through `≥8 °/s`: 359/359)**, pole-occlusion relock **47/47 (100%)** inside 400 ms (`p50 27 ms`, `max 50 ms`) |
| **Outdoor Field Session 1** | Remote field ops (`GregPhone` hotspot + Tailscale 51 s cold boot) + outdoor sunlit range ladder 25–71 ft ([field1-range-ladder.md](results/field1-range-ladder.md)) | Clean inverse-square scaling: **50 ft (`15 m`) threshold @ `50 mA`** vs sunlit ground (`~120 ft @ 300 mA`, `100+ m` vs `0.0 ADU` sky); exposure lever proven dead vs sunlit ground |
| **Bench Hardware & Low-Volt Verification** | Closed-loop Siglent SPD1168X PSU + ATtiny416 XNANO mEDBG (`38400` UART + `pymcuprog` UPDI) + `beaconpi5` camera ([tabletop-lowvolt-20261221.csv](results/tabletop-lowvolt-20261221.csv)) | Rock-solid `120.75 Hz` / `q = 1.00` from `4.20 → 3.65 V`; clean UVLO trip at `3.60 V` PSU (`~3.48 V` chip, `0.0 mA` dark); clean UPDI un-latch recovery (`Ping 1E9221`) |
| **Cleanup & Governance** | Retired legacy `pi/beacon_track.py` & `pi/beacon_display.py` (T067), refreshed `firmware/beacon-receiver/README.md` (T070) & `pi/INSTALL.md`, added `.agents/skills/beacon-bench/SKILL.md` | Zero legacy fallback paths survive (Constitution III) |

---

## 2. Structural Gaps & Key Findings Carried Forward

Deep inspection of `src/core/` at closeout isolated the exact boundaries of Stage 1 so `048` and `049`
start from facts rather than assumptions:

1. **Cold acquisition is still single-code, top-3, and disabled once 1 track confirms:** `acquire.c` runs
   `reduce4_scalar` every 25 frames, `engine.c:457` hardcodes Code B (`1u`), and `engine.c:423` gates
   acquisition on `if (!have_confirmed)` — so a second beacon (Code A) cannot be acquired while Code B
   is locked.
2. **`trail.c` assumes a dark indoor background and an existing track:** single ring per engine, nominates
   candidates by raw brightness `mx` (fails against sunlit ground glints), subtracts only trail mean (no
   spatial/temporal background cancellation across edges), and searches all 31 phases inside the velocity
   loop (~31× wasted MACs once global phase is locked).
3. **Exposure & gain debate settled:** reactive exposure AGC (`agc.c`, unwired in `src_libcamera.cc`) is
   the wrong control against sunlit ground (raises background to rail and clips modulation). Keep **gain
   pinned `1.0`**, **exposure pinned/coarse-stepped**, and use **digital AC-coupling (per-pixel
   differential / local high-pass)** + **local noise-floor thresholding**.
4. **Outdoor clutter promotion bar:** `q_fix = 0.75` keeps broadband moving person/foliage edges out of
   `MEASURED_FIX`, but `q_lock = 0.55` still lets them transiently promote to `CONFIRMED`.
5. **Ego-motion is load-bearing for moving cameras (`049`):** panning outdoors generated `3,635`
   events/frame across 45/64 cells vs `37` for the sun — IMU/AHRS feed-forward derotation before
   differencing is the architectural lever that cancels static terrain by construction.

---

## 3. Clean Routing to Successor Features (`specs/BACKLOG.md`)

- **`048` (Next) — Fixed-Camera Ground-to-Air Tracking out to 100 m + Real-Flight-Track Sim Lab:**
  - **Primary field goal:** tripod-mounted `beaconpi5` camera looking primarily skyward (clean `0.0 ADU`
    backdrop through 850 nm filter), tracking real flight hardware carrying 300 mA Code A + Code B
    emitters flying in and out of FOV — **measured, predictable cold/warm acquisition and tracking out
    to 100 m**.
  - **Core receiver work:** always-on dual-code acquisition (`engine.c`), receiver-global phase sync-first
    / event-differential many-candidate search (`T081`/`T050`), weak-track scale-ladder fix (`T084`),
    tabletop weak-SNR `'P'` ladder + deliberate mirror test (`T055`) + checkerboard lens calibration
    (`T075`) + two-code near-far (`T054`/`T057`).
  - **Real-flight-track simulation & injection research:** build a deterministic synthetic beacon injector
    (`T045`) driven by actual `046/047` M1/M2 flight trajectories (both fixed-camera target tracks and
    moving-chase ego-motion + background motion) onto real recorded outdoor clips to evaluate trackers/filters
    (event-differential, sync-first, beam-TBD, particle filters) and calibrate M2 `REALISTIC` L1–L4 curves.
- **`049` (Wave after `048`) — Moving Quad Camera + Ground/Airborne Target:**
  - Camera carried on a moving quad tracking a fixed ground beacon (sunlit grass/foliage IR clutter +
    IMU/AHRS ego-motion derotation `T071` + outdoor clutter promotion bar `T085` + thermal logging), then
    both platforms moving.

---

## 4. Complete 042 Open-Task Disposition (Zero Dropped Items)

Every one of the 18 unchecked tasks in `specs/042-camera-receiver/tasks.md` at closeout is accounted for:

| 042 Task | Description | Disposition | Where It Lives |
|---|---|---|---|
| **T045** | Synthetic coded point-source injector into real backgrounds | **Carry forward → `048` Pre-Work / US1** | Real-flight-track injection & filter-evaluation lab |
| **T050** *(rem.)* | Cold moving acquisition & `>35 °/s` fast-transit filter rethink | **Carry forward → `048` US2** | Base-filter rethink (many-candidate event/differential + sync-first TBD) |
| **T081** | Sync-first acquisition using receiver-global phase | **Carry forward → `048` US2** | Core of base-filter rethink (31× cheaper hypotheses once locked) |
| **T080** | Accumulated `\|Δ²\|` re-ranking detector | **Fold into `048` US2** | Evaluated alongside event-differential & sync-first in US1 filter lab |
| **T084** | Stop scale-ladder death-spiral on weak-but-located tracks | **Carry forward → `048` US2** | Required for 100 m weak-SNR tracking |
| **T052** | Unit test `test_acquire.c` (injected track at known SNR) | **Carry forward → `048` Pre-Work / US2** | Gates every new acquisition/tracking filter |
| **T075** | Checkerboard lens calibration pass (1.26 mm distortion) | **Carry forward → `048` Pre-Work** | Needed for honest off-axis bearing & `°/s` across the 147° cone |
| **T054** | Code-A flight emitter (300 mA) | **Carry forward → `048` US3** | Hardware for two-code bench + tripod flight craft |
| **T057** | Two-code simultaneous tracking & near-far verification | **Carry forward → `048` US3** | Always-on dual-code acquisition + near-far bench gate |
| **T058** | Cluttered-background false-acquire verification | **Carry forward → `048` US3 / `049`** | Bench & sky false-alarm gate in `048`; sunlit terrain clutter in `049` |
| **T068** | Tracker regression entry point | **Carry forward → `048` Pre-Work** | Automated replay + bench regression runner |
| **T071** | Ego-motion registration (IMU/AHRS feed-forward) | **Sim study in `048` US1 → Hardware in `049`** | Simulated with real `046`/`047` chase flight tracks in `048`; live quad IMU in `049` |
| **T085** *(rem.)* | Outdoor sunlit-clutter promotion bar | **Sim study in `048` US1 → Field in `049`** | Characterised on outdoor clips in `048`; primary gate for moving-quad grass clutter in `049` |
| **T079** | Preprogrammed quad flights | **Split → `048` US4 (tripod) + `049` (moving quad)** | `048` flies real craft past fixed tripod camera; `049` mounts camera on quad |
| **T053** | Off-thread acquisition worker | **Deferred (profile-gated)** | Current Pi 5 tick margin is 38.3 ms / 50 ms; add only if new filter exceeds budget |
| **T073** | NEON-vectorise `mac_i16` correlator | **Deferred (profile-gated)** | 1.07 ms scalar today; ~4× reserve if `048`/`049` filter needs it |
| **T069** | Verify WSL2 `x86_64 → aarch64` cross-build | **Deferred** | Direct Ethernet + Tailscale Pi build works cleanly; verify when field cross-build is needed |
| **T078** | Constant-speed model-railway loop fixture | **Retired** | Superseded by real-flight-track synthetic injector (`048` US1) + pendulum + real flight sorties |

