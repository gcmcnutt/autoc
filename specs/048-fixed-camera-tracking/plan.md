# Implementation Plan: 048 Fixed-Camera Ground-to-Air Tracking (100 m) & Base-Filter Rethink

**Branch**: `048-fixed-camera-tracking` | **Date**: 2026-12-21 | **Spec**: [spec.md](spec.md)
**Input**: Feature specification from `/specs/048-fixed-camera-tracking/spec.md`

## Summary

Deliver **measured, predictable ground-to-air optical beacon acquisition and tracking out to 100 m** from
a fixed upward-tilted tripod camera (**M2-A**: fixed camera, moving target — `beaconpi5` + OV9281 +
1.26 mm + 850 nm bandpass) tracking real flight hardware carrying both **Code A and Code B** 300 mA
wingtip beacons flying intentional close-to-100 m passes in and out of the field of view, while quantifying
the exact slew/latency performance ceiling of the current `~288 fps` camera vs future `500+ fps` sensors
(informing **M2-B [`049`]** moving quad + fixed ground target and **M2-C [`050+`]** moving quad + moving
article at bounded slew rates).

Phase 0 quantitative research ([research.md](research.md)) against live `beaconpi5` hardware, cached
`047` M1/M2 `.dmp.zst` tracks, and real Flight 5 (`2026-12-20`) / Flight 6 (`2026-12-22`, first real-air
M2) v9 flight logs unlocked four decisive architectural findings that govern this plan:
1. **PiSP hardware `640×400 → 320×200` streaming works at `287.85 fps` with 0 drops** (solving the broken
   native `320×200` sensor mode), cutting per-frame DMA read from `~4 ms` to `~1.1 ms` and mapping 1:1 onto
   the M2 grid (`0.548°/px`, `73.5°` circular cone) so **every-frame full-field virtual event processing**
   fits inside one frame period with large margin.
2. **Shared-pixel dual-code CDMA overlap is the dominant regime beyond 40 m** (`25–37%` of ticks `<1 px`,
   `75–89%` `<2 px` on real offset M1 passes), while blind gaps (`1–6 s`) sit far inside T083's phase
   holdover — making **always-on dual-code, per-code clash-free, receiver-global-phase Beam-TBD** the right
   base-filter architecture (jumping from `0%` static acquire / `7%` static sync-first to **`100%` Code A &
   `100%` Code B** in our Phase 0 prototype, in `<18.5 KB` sparse SRAM and `~1.3–15 M ops/s`, portable to
   lighter future non-Pi airborne compute).
3. **Sky reads `0.000 ADU` / `0.0 ev/fr` outdoors through the 850 nm filter**, giving `100 m` single-word
   coherent SNR `= 7.2` at `45 µs` (`14.4` at 4 words) and `31.9` at `200 µs` fixed skyward exposure with
   300 mA 1-die/face emitters.
4. **Flight 6 real-air M2 (`flight-20261222`) anchors the high-slew & latency reality check:** real 7 g
   chase slews at `p50/p95/p99 = 54.8 / 155.9 / 231.2 °/s` (`0.35 / 0.99 / 1.47 px/fr` @ 288 fps,
   `2,053 °/s²` p95 accel) on top of a `21.5 ms` Xiao loop (`fetch 14.0 + eval 1.4 + send 6.1 ms`) —
   making `effective_latency_ms` + `25/50 ms` `x_pred/y_pred` residual and `288 vs 500+ fps` slew ceilings
   first-class US1/US2 metrics (plus physical `camera_mount` / `beacon_mount_m` handoff for post-`047`
   Flight Log v10).

## Technical Context

**Language/Version**: **C11** for `firmware/beacon-receiver/src/core/` (zero external dependencies, integer
hot paths, fixed memory — portable to lightweight non-Pi airborne targets); **C++20** for `src/io/` +
`src/app/` (`libcamera 0.8+` `std::span`); **Python 3.12 / 3.13** (`numpy`, `opencv-contrib-python-headless`)
for offline US1 simulation/injection lab, lens calibration, tripod alignment, and field scoring tools.

**Primary Dependencies**: `libcamera 0.8.0` / `libpisp 1.8.0` (Pi 5 live capture only), `inih` (fail-loud
config), `dmp-dump` (existing C++17 `autoc` tool for reading M1/M2 `.dmp.zst` trajectories into US1),
`numpy` + `cv2.fisheye` (offline tools). **`core/` has zero external dependencies.**

**Storage**: `.bcnr` v1 raw recordings on `beaconpi5` NVMe (`/data`, ~18.4 MB/s at `320×200 @ 288 fps` —
4× smaller than `640×400`), `.bcn1` v1 20 Hz record stream, and explicitly versioned JSON/CSV sidecars
(`<clip>.meta.json`, `<clip>.thermal.csv`, `lens_cal_v1.json`, `m2_calib_v1.json`, truth CSVs).

**Testing**: CTest (`unit`, `equivalence` scalar-vs-NEON, `golden` record vectors + replay parity, plus new
`beacon_unit_test_acquire` & dual-code/T084 tests), automated `tools/regression.py` (including `pend4`
zero-regression gate), and `pytest` for US1 injector determinism & scorer unit tests.

**Target Platform**: `beaconpi5` (Raspberry Pi 5 Model B, Debian 13 arm64, kernel `6.18.65` + patched
`ov9282.ko`) as the `048` field host; `promaxgb10-4331` (aarch64 Linux) for dev/sim/replay; explicit
compute/SRAM budgeting for future lightweight non-Pi airborne compute (Pi Zero 2W / Cortex-A53 / ESP32-P4 /
STM32H7 class).

**Project Type**: Real-time embedded-Linux optical receiver daemon + offline real-flight-track simulation &
field analysis suite.

**Performance Goals**: `320×200 @ ~288 fps` zero-drop capture; `<0.1%` 20 Hz delivery deadline misses
(`≥5 ms` margin); every-frame full-field differential front end `<1.5 ms` total (incl. WC read); US4
two-tier skyward tracking bar (`≤60 m`: `≥90%` duty, `p50 ≤ 0.5 s` / `p90 ≤ 1.0 s` reacq; `60–100 m`:
characterized targeting `≥70%`; `<1%` false tracks; `0` ID swaps).

**Constraints**: Bit-exact replay parity (clockless `core/`, deterministic virtualized scheduler); fixed
manual exposure & gain (no reactive AE/AGC); zero `.bcnr` v1 / `.bcn1` v1 schema breaks; all bench work
governed by `.agents/skills/beacon-bench/SKILL.md`; moving-quad live flight & sunlit-grass clutter
explicitly bounded to feature `049`.

**Scale/Scope**: 16-slot dual-code tracker bank, 74-frame sparse event ring (`18.5 KB` hot SRAM) + optional
dense ring (`4.52 MB`), 30+ real `047` M1/M2 sim scenarios across `15–100 m` & `288/588 fps`, full tabletop
pre-work suite, and outdoor tripod sorties with real Code A + Code B flight aircraft.

## Constitution Check

*Constitution v1.8.0 — Pre-design and Post-design Gate Verification:*

| Principle | Status | How 048 Satisfies It |
|---|---|---|
| **I. Testing-First** | **PASS** | New `core/` modules (`GlobalClock`, `event_diff` scalar+NEON, dual-code `Beam-TBD`, `T084` scale-ladder fix) land with unit + scalar-vs-NEON equivalence + replay-parity tests before/alongside implementation. US1 Python filter prototypes are explicitly scoped as the research lab (Constitution I spike exemption) whose winning design is promoted to tested C11 in US2. |
| **II. Build Stability** | **PASS** | Top-level CMake builds `autoc` + `crrcsim` + `beacon_core`/`beacon_tests`/`beacon_trackd` cleanly; Pi 5 builds cleanly with `BUILD_AUTOC=OFF`; `tools/regression.py` gates zero regression on `pend4`. |
| **III. No Compatibility Shims** | **PASS** | Legacy `beacon_track.py` / `beacon_display.py` already retired at `042` closeout. Rethought `core/` replaces single-code `acquire.c` / raw-brightness `trail.c` cleanly rather than stacking parallel fallback pipelines (preserving `640×400` input geometry cleanly inside the unified `FrameView` interface). |
| **IV. Unified Build** | **PASS** | Any new C11 sources/tests in `firmware/beacon-receiver/CMakeLists.txt` wire into the top-level `CMakeLists.txt` (`all-targets` + CTest) with clean rebuilds on CMakeLists edits. |
| **V. Versioned Persistence Artifacts** | **PASS** | `.bcnr` v1 and `.bcn1` v1 remain unchanged and backward-compatible; all new sidecars (`*.meta.json`, `*.thermal.csv`, `lens_cal_v1.json`, `m2_calib_v1.json`, truth CSVs) embed `format_version: 1` with fail-loud readers. |
| **VI. Type-Domain Discipline** | **PASS (N/A in C11 core; carried in spirit)** | `core/` hot paths remain fixed-point `int16`/`int32`/`int64` with explicit units (`q8`, `us`, `px`); any float in `io/` or calibration LUT generation is documented. |
| **VII. No Silent Fallback Defaults** | **PASS** | All new `[camera]`, `[code]`, `[event]`, `[tbd]`, `[track]` config keys are required in `config.c` with explicit missing-key error tests in `test_config.c`. |
| **VIII. Training-Artifact Lifecycle** | **N/A** | No S3 training uploads; US1 reads local cached M1/M2 `.dmp.zst` read-only. |
| **IX. Detached Training Launch** | **N/A** | No evolution runs launched in `048`. |
| **X. Single Ordered Backlog** | **PASS** | `048` / `049` routing and all 18 carried-forward `042` tasks are recorded cleanly in `specs/BACKLOG.md` and `specs/042-camera-receiver/outcome.md`. |

**Post-Design Re-Check:** **PASS** — zero constitutional violations; Complexity Tracking empty.

## Project Structure

### Documentation (this feature)

```text
specs/048-fixed-camera-tracking/
├── spec.md                     # Clarified feature specification (5 clarifications locked)
├── plan.md                     # This file
├── research.md                 # Phase 0 quantitative sim, PiSP 320x200, photometry & filter research
├── data-model.md               # Phase 1 core structs, sim entities & versioned sidecar schemas
├── quickstart.md               # Phase 1 end-to-end validation guide (US1–US4)
├── contracts/
│   ├── injector-cli.md         # US1 synthetic flight-track injector & filter benchmark contract
│   ├── receiver-config-048.md  # US2 PiSP 320x200, dual-code, event & TBD fail-loud config contract
│   └── sidecar-schemas.md      # US3/US4 meta.json, thermal.csv, lens_cal_v1.json, m2_calib_v1.json
├── checklists/
│   └── requirements.md         # Spec quality checklist (16/16 passing)
└── results/                    # Archived filter benchmark tables, bench pre-work & field envelopes
```

### Source Code (repository root)

```text
firmware/beacon-receiver/
├── CMakeLists.txt              # Adds new core modules + test_acquire + dual-code/T084 CTest targets
├── beacon-320x200.ini          # New 048 standard config (sensor_mode=640x400, mode=320x200, code_mask=3)
├── beacon-event.ini            # Updated cleanly with required 048 keys (preserves 640x400 replay parity)
├── src/
│   ├── core/                   # Zero-dep C11 (portable to lightweight future non-Pi compute)
│   │   ├── clock.c / .h        # Promoted GlobalClock (T083 rate + T081 global phase + blind holdover)
│   │   ├── event_diff.c / .h   # Every-frame 320x200 temporal diff + local tile noise floor (scalar + NEON)
│   │   ├── tbd.c / .h          # Rethought dual-code event-seeded Beam-TBD (replaces raw-mx trail.c)
│   │   ├── engine.c / .h       # Always-on dual-code acquire, per-code clash check, GlobalClock wiring
│   │   ├── track.c / .h        # T084 weak-but-located aperture stability (widen gated on cep, not q)
│   │   ├── bank.c / .h         # Dual-code A+B slot management & multipath rule
│   │   └── config.c / .h       # Fail-loud parser for sensor_mode, code_mask, [event], [tbd], widen_cep
│   ├── io/
│   │   ├── src_libcamera.cc    # Separates sensor_mode (640x400) from ISP output mode (320x200 YUV420)
│   │   ├── sidecar_meta.c/.h   # Writes <clip>.meta.json (NTP wall UTC + tripod metadata)
│   │   └── thermal_log.c/.h    # 1 Hz SoC/NVMe temp + sticky vcgencmd throttle logger (<clip>.thermal.csv)
│   └── app/
│       ├── beacon_record.c     # Wires sidecar_meta + thermal_log
│       └── beacon_trackd.cc    # Wires sidecar_meta + thermal_log
├── tools/
│   ├── sim_lab/                # US1 Offline Real-Flight-Track Simulation & Filter Evaluation Lab
│   │   ├── inject_flight.py    # Deterministic M1/M2 trajectory + dual-code injector onto real .bcnr clips
│   │   ├── filters.py          # Candidate filter prototypes (Event+Sync, Beam-TBD, Ego-TBD) + ops/RAM counters
│   │   └── bench_filters.py    # Head-to-head scoring harness -> JSON/CSV + M2 L1-L4 draft curves
│   ├── calibrate_lens.py       # US3 T075 1.26 mm fisheye checkerboard calibration -> lens_cal_v1.json
│   ├── regression.py           # US2 T068 unified regression gate (CTest + pend4 + injected dual-code)
│   ├── tripod_align.py         # US4 NTP<->INAV/GPS sync & 3-DOF close-pass tripod pointing solver
│   └── score_field.py          # US4 Range-tiered (<=60m / 60-100m) envelope scorer -> m2_calib_v1.json
└── tests/
    ├── unit/
    │   ├── test_acquire.c      # US2 T052 cold/warm dual-code & high-slew injected acquisition tests
    │   └── test_clock_tbd.c    # GlobalClock holdover, T084 weak-track stability & shared-pixel CDMA tests
    └── equivalence/
        └── test_event_neon.c   # Bit-exact scalar-vs-NEON equivalence for event_diff
```

**Structure Decision**: Preserve the proven `042` core/shell split (`src/core/` zero-dep C11 vs thin C++20
`src/io/`+`src/app/`), adding a dedicated offline `tools/sim_lab/` package for US1 so filter comparisons and
framerate/ego-motion sweeps run rapidly in Python before promoting the winning filter into C11 `core/`.

## Phased Execution Strategy (Causal Order)

1. **Phase A — US1 Real-Flight-Track Sim & Filter Research Lab (Offline):** Build `inject_flight.py` +
   `bench_filters.py`, run the full manifest (`047` M1 offset tripods at `0/35/60/80 m`, `047` M2 chase
   ego-motion, sky vs sunlit ground `.bcnr` backgrounds, `288 vs 588 fps` photon trade), compare all 3 filter
   families vs the `042` baseline on accuracy + ops/SRAM, and lock the winning C11 filter design.
2. **Phase B — US2 Base-Filter Redesign in C11 + PiSP `320×200` Capture + Live Bench/Pendulum Gates:**
   Implement `sensor_mode` vs `mode` in `src_libcamera.cc`, land `GlobalClock`, `event_diff` (scalar + NEON
   + equivalence test), clean-cut dual-code `tbd` (retiring legacy `trail.c`/`acquire.c` per Constitution III),
   `T084` weak-track scale-ladder fix, `test_acquire`, and `tools/regression.py`. Verify 100% CTest on dev +
   Pi 5 and zero regression on `/data/pend4.bcnr`, then immediately run two live physical enhancement gates
   on `beaconpi5` that must beat prior `042` bench/pendulum performance: (a) **static emitter UART on/off
   gating (`'D' 31` ↔ `'R'` at arbitrary code phases + `'F'` skew + stepped short camera exposure)** to
   measure cold/warm `GlobalClock` capture & aperture stability, and (b) **live pendulum stand tracking &
   occlusion relock** (`ascii_scope` live visualization + recorded `320×200` benchmark clip).
3. **Phase C — US3 Tabletop Bench Pre-Work (`beacon-bench` skill):** Implement `sidecar_meta` + `thermal_log`;
   run `calibrate_lens.py` (`T075`, offline radial LUT used by `tripod_align.py`/`score_field.py`), **phase-immune
   weak-SNR exposure-step + indoor-range/ND attenuation ladder** down to `100 m`-equivalent flux plus close-in
   saturation check (noting `firmware/beacon-pod/src/main.c:L17-24` `'P'` pulse-shortening aliases against
   short camera shutters), deliberate mirror reflection (`T055`), cluttered false-alarm check (`T058`), and
   dual-code / near-far bench verification (`T054`/`T057`) once the second 300 mA flight emitter is ready.
4. **Phase D — US4 Fixed-Tripod Ground-to-Air Field Campaign (M2-A, 100 m) & M2 Calibration Handoff:** Implement
   `tripod_align.py` (INAV blackbox CSV primary + optional Xiao v9 `.bin`) + `score_field.py`; fly initial
   HB1 fixed-wing sorties (with optional Holybro quad repeatable precision passes as needed) carrying both
   Code A + Code B 300 mA wingtip beacons from close `~10–15 m` passes out to `100 m`; verify the two-tier
   skyward gate (`≤60 m` hard + `60–100 m` envelope) and publish `m2_calib_v1.json` for M2 `REALISTIC` L1–L4
   training and Flight Log v10 hardware-mount metadata.

## Complexity Tracking

*No constitutional violations. Section intentionally empty.*
