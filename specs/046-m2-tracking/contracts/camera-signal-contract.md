# Contract — Camera Geometry, `TrackerSignalMode` & Layered Signal Config

**Feature**: `046-m2-tracking` · **Date**: `2026-12-07` · **Governs**: `autoc-tracker*.ini`, `autoc-basic-m2.ini`, `ConfigManager`, `WorkerInit`, `projectPerceptionTick`, `tools/renderer.cc`

---

## 1. Required `.ini` Keys & Fail-Loud Rules (Constitution VII)

Every `Mode = tracker` configuration file MUST explicitly specify:

```ini
# Source M1 library (045-t3 g800 topology-independent .srctraj.zst or current-layout .dmp.zst; fail-loud on mismatch)
TrackerSourceRun                = <045-t3-srctraj-path-or-s3-key>
TrackerSourceBucket             = autoc-m1
TrackerChaseUseSourceScenarioSeed = 1            # shares subseeds.wind (airspace) ONLY; chase entry/craft/camera/simNoise use M2 seed

# M1/M2 parity keys (FR-005)
ExpectedScenarioCount           = 294
AeroStandardPath3               = randomA
RandomPathSeedA                 = 12345
OobCrashPenaltyWeight           = 10.0           # matches autoc.ini (gentle 29/30 per OOB crash at scale=1.0)
VariationRampStep               = 0              # full shared-source wind from gen 1

# Single wing-leading-edge camera — 042 Field Session 1 flight optic (1.26 mm + 850 nm)
CameraCount                     = 1
CameraPixelsH                   = 320
CameraPixelsV                   = 200
CameraDegPerPixel               = 0.548
CameraMaxHalfAngleDeg           = 73.5
CameraDetectionRangeM           = 100.0

# Signal fidelity mode — REQUIRED, NO SILENT DEFAULT
TrackerSignalMode               = PERFECT      # PERFECT | REALISTIC

# Composable REALISTIC signal layers (ignored in PERFECT; independent in REALISTIC)
SignalLayerSnrQuality           = 0            # 0 | 1 (Layer 1: 1/r^2 SNR, aspect, prop, CDMA, q_fix)
SignalLayerAcquisition          = 0            # 0 | 1 (Layer 2: word/cold/hold/coast FSM)
SignalLayerRateSmear            = 0            # 0 | 1 (Layer 3: image-plane angular-rate knee)
SignalLayerBackdropClutter      = 0            # 0 | 1 (Layer 4: below-horizon terrain clutter penalty)
SignalHoldMode                  = SENTINEL     # SENTINEL | EXPANDING_CONE

# Layer 1-4 parameters (always parsed & validated; active only when corresponding layer = 1)
SignalQFixThreshold             = 0.75         # normalized q in [0, 1]
AcquisitionCodeWordMs           = 258.0        # 042 N=31 @ 120.75 Hz
AcquisitionColdMs               = 500.0        # sky/dark cold lock (existing config.h key); sweepable to 1500-3000 ms
AcquisitionHoldMaxMs            = 150.0        # 042 beacon-event.ini hold_max_age_ms
AcquisitionCoastWindowMs        = 7000.0       # 5-10 s target phase-kept coast; sweepable to 700 ms
SignalRateKneeDps               = 35.0         # 042 trail-search ceiling
SignalRateMaxDps                = 60.0         # full decode cutoff
SignalTerrainPenaltyDb          = 8.0          # below-horizon sunlit foliage penalty (0 dB sky)
```

### Binding Fail-Loud Startup Checks
1. Missing or unrecognized `TrackerSignalMode` when `Mode = tracker` → **abort startup with clear error** (never default to `PERFECT` or `REALISTIC`).
2. `TrackerSignalMode = REALISTIC` with all four `SignalLayer*` keys set to `0` → **log explicit warning** (equivalent to `PERFECT` except emission-darkness gate).
3. `CameraCount != 1` → **abort startup** (`046` is single-camera only).
4. `CameraMaxHalfAngleDeg <= 0 || CameraMaxHalfAngleDeg > 90.0` → **abort startup**.
5. Startup MUST log a single-line summary: `TrackerPerception: lens=320x200@0.548deg/px maxHalf=73.5deg range=100m mode=PERFECT` (or `mode=REALISTIC layers=[L1,L2,...] hold=SENTINEL`).

---

## 2. Perception Semantics per Mode

| Gate / Effect | `PERFECT` | `REALISTIC` (layers off) | Active Layer |
|---|---|---|---|
| Behind-camera (`x ≤ 0`) | **ON** (sentinel) | ON | Geometry (always ON) |
| FOV (`|θx| > halfH`, `|θy| > halfV`, `θ > maxHalfAngle`) | **ON** (sentinel) | ON | Geometry (always ON) |
| `range_m > CameraDetectionRangeM` (`100 m`) | **ON** (sentinel) | ON | Geometry (always ON) |
| Chase airframe obstruction (`wing`, `nose`) | **ON** (sentinel) | ON | Geometry (always ON) |
| Shared detector element (`px_gap ≤ shared_element_px`) | **ON** (geometry flag) | ON | Geometry (always ON; CDMA penalty only in L1) |
| Emission darkness (`emission_gain ≤ 0`) | **OFF** | ON if L1 | **L1** (`SignalLayerSnrQuality`) |
| `1/r²` SNR, prop attenuation, CDMA, `q_fix` gate | **OFF** (`q=9`, `CEP=0.02`) | OFF | **L1** (`SignalLayerSnrQuality`) |
| Acquisition latency, `HOLD`, warm/cold `CoastWindowMs` | **OFF** (`TRACKING`) | OFF | **L2** (`SignalLayerAcquisition`) |
| Image-plane angular-rate smear (`SignalRateKnee/MaxDps`) | **OFF** | OFF | **L3** (`SignalLayerRateSmear`) |
| Below-horizon terrain clutter (`SignalTerrainPenaltyDb`) | **OFF** | OFF | **L4** (`SignalLayerBackdropClutter`) |

---

## 3. Renderer Sync Contract (`tools/renderer.cc`)

- `renderer.cc` MUST read `CameraConfig` / `BeaconConfig` (`mount_offset_body`, `beacon_left/right.mount_body` replacing stale `±0.45 m` with measured `±0.386 m` / `0.772 m` span, `deg_per_px`, `max_half_angle_deg`) from shared `camera_config.h` / loaded config rather than hardcoded local literals (`kBeaconLeftMountBody`, `kBeaconRightMountBody`, `kCamOffsetY`, `kCamOffsetZ`, `kBeaconSepM`).
- M2 playback in `renderer.cc` MUST continue working cleanly on Layout v5 (`70`-input, `3`-output) tracker dumps: 3D chase/target/beacon ribbons, chase→target segments, wide-FOV clamped 3D frustum (`≤ 75°` tan half-angle), 2D equidistant camera POV HUD with circular `max_half_angle_deg` boundary and airframe obstruction contour, per-beacon `TRACKING`/`HOLDING`/`ACQUIRING`/`SEARCHING` indicators, and lock-state event scrubber (`N`/`P`).
- `dmp-dump --obstruction-report` (`tools/dmp_dump.cc`) MUST pass `CameraMaxHalfAngleDeg` into `CameraConfig` so effective-field solid angles and obstruction onset reflect the circular `1.26 mm` lens clip (`73.5°`) rather than unclipped corners.

---

## 4. `042` Hardware-Pushback Report Contract (`SC-005`)

Phase 4 MUST emit a reproducible markdown/CSV sensitivity table (`specs/046-m2-tracking/camera-gaps.md`) evaluating the pinned Phase 3 `PERFECT` elite across:
1. `PERFECT` baseline
2. `+L1` (`1/r²` SNR + `q_fix=0.75`)
3. `+L2` (`AcquisitionCoastWindowMs = 7000 ms` vs `700 ms`, `AcquisitionColdMs = 500 ms` vs `1500 ms`) — directly quantifies value of `042` `5–10 s` phase-kept clock sync
4. `+L3` (`RateKnee = 35/60 °/s` vs `70/120 °/s`) — directly quantifies value of higher fps / event path
5. `+L4` (`TerrainPenalty = 8 dB` vs `12 dB`) — directly quantifies value of higher emitter current (`300 mA` → `1 A`) or `940 nm`
6. Combined mild-to-moderate preset (both zero-bake and after the targeted Phase 4 realistic M2 bake).
