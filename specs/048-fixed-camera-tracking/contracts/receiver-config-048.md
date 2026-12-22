# Contract: Receiver Config & PiSP `320×200` Capture (`048` US2)

**Constitution VII:** Every new `.ini` key is REQUIRED in `048` configs; missing keys fail loudly at load
time naming the key and exiting `1`. Existing `042` `.ini` files are updated cleanly (no silent fallback
defaults).

## 1. `[camera]` Section Extensions (PiSP Hardware `640×400 → 320×200`)

```ini
[camera]
; Sensor hardware capture mode (the OV9281 register mode — 640x400 streams cleanly at 288 fps;
; native 320x200 sensor mode stalls in PiSP CFE).
sensor_mode = 640x400
; ISP output mode delivered to FrameView / recorder / core (320x200 = 1:1 M2 grid, ~1.1 ms WC read;
; 640x400 kept for replay compatibility with archived 042 clips).
mode = 320x200
fps = 300
; Single pinned skyward manual exposure (~100-200 us per FR-009; indoor bench replay uses 53 us in beacon-event.ini)
exposure_min_us = 150
exposure_max_us = 150
gain_min_q8 = 256
gain_max_q8 = 256
```

### `src_libcamera.cc` Contract
- `SensorConfiguration.outputSize` parses `[camera] sensor_mode` (`640×400`, `bitDepth = 8`).
- `StreamConfiguration.size` parses `[camera] mode` (`320×200`, `formats::YUV420`, `bufferCount = 8`).
- `validate()` MUST NOT silently substitute a different output width/height; stride padding (e.g. `384` for
  width `320`) is preserved via `FrameView.stride` and stripped cleanly when writing contiguous `w×h` `.bcnr`
  planes.

## 2. `[code]` Section Extensions (Always-On Dual-Code & Global Phase)

```ini
[code]
; Bitmask of active Gold-31 codes to acquire and track simultaneously:
;   1 = Code A only, 2 = Code B only, 3 = Code A + Code B (048 dual-code standard)
code_mask = 3
; Max blind holdover (ms) before GlobalClock reverts from PHASE/RATE_LOCKED to UNSYNCED
clock_holdover_ms = 60000
```

## 3. `[event]` & `[tbd]` Sections (Modulation-Based Candidate Narrowing)

*(Clean-cut per Constitution Principle III: replaces legacy `042` `acquire.c` / raw-brightness `trail.c` completely — no legacy fallback toggle in `core/`. US1 `baseline_042` comparisons invoke the archived `042` binary.)*

```ini
[event]
; Tile grid for local noise-floor estimation (sky vs horizon simultaneously)
tile_cols = 16
tile_rows = 10
; Minimum absolute delta floor (ADU) and multiplier above local tile floor (q8, e.g. 512 = 2.0x)
delta_floor = 6
floor_mul_q8 = 512
; Max sparse events kept per frame (bounds SRAM and downstream pair cost)
max_events_per_frame = 64

[tbd]
; Velocity-cone search bounds (M2 px/s; 110 px/s ~= 60 deg/s at 0.548 deg/px)
vmax_px_s = 110
vstep_px_s = 4
; Candidate budget per tick per unacquired code
max_cands = 32
; Minimum along-trail differential energy (guards against flat-zero noise false triggers)
min_trail_energy = 200
```

## 4. `[track]` Weak-Signal Scale-Ladder Guard (`T084`)

```ini
[track]
; Widen scale ONLY when localization uncertainty exceeds this threshold (M2 px q8) or after
; consecutive missed fixes — NEVER solely because q_q8 is weak on a well-localized 100 m track.
widen_cep_q8 = 512      ; 2.0 M2 px
```
