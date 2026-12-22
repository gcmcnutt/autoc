# Phase 0 Research: 048 Fixed-Camera Ground-to-Air Tracking (100 m) & Base-Filter Rethink

**Date:** 2026-12-21 | **Branch:** `048-fixed-camera-tracking` | **Spec:** [spec.md](spec.md)

Every decision below is backed by direct hardware measurements on `beaconpi5` or quantitative
simulation against cached `047` M1 (`gen9200.dmp.zst`, 30 scenarios) and M2 (`gen9200.dmp.zst`, 30
scenarios) flight trajectories conducted during Phase 0 planning.

---

## R1 — PiSP Hardware `640×400 → 320×200` Capture Unlocks Every-Frame Full-Field Processing

- **Decision:** Run the OV9281 sensor in its proven `640×400-Y8_1X8` mode (`SensorConfiguration.outputSize = 640×400, bitDepth = 8`) while configuring the Pi 5 PiSP ISP `Viewfinder` output stream to **`320×200-YUV420`** (stride `384`, Y-plane `76.8 KB`, `0` CPU scaling cost). Separate `[camera] sensor_mode` (default `640x400`) from `[camera] mode` (`320x200`) in config/libcamera setup.
- **Measured Evidence (2026-12-21, `beaconpi5`, kernel `6.18.65`, `libcamera 0.8.0`):**
  - Native `320×200` sensor mode (`beacon-lowres.ini`) **still stalls after 1 frame** (`Camera frontend has timed out`) — confirmed dead in the OV9281 register table.
  - PiSP hardware downscale (`--mode 640:400:8 --width 320 --height 200 --framerate 300 --codec yuv420`) streamed cleanly at **287.85 fps** (`562 frames / 2 s`, `dt min/med/max = 3.467 / 3.474 / 3.480 ms`, **0 drops**).
  - Write-combine dmabuf read drops from `~4 ms` (`256 KB` at `640×400`) to **`~1.1 ms` (`76.8 KB` Y-plane)** — fitting comfortably inside the `3.47 ms` frame period and cutting continuous `.bcnr` disk bandwidth **4×** (`73.7 → 18.4 MB/s`).
  - Output grid (`320×200`, `0.548°/px`, `73.5°` circular cone) maps **1:1** onto the M2 `hb1CameraConfig126mm()` contract.
- **Alternatives Considered:**
  - *Keep `640×400` CPU capture:* forces sparse ROI-only reads (~4 ms full-frame WC read > 3.47 ms frame period), blocking every-frame full-field differential/event processing. Kept for replay compatibility with archived `042` clips (`pend4.bcnr`).
  - *Debug OV9281 native `320×200` sensor registers:* high driver-risk rabbit hole with zero benefit at 288 fps once PiSP silicon downscaling works cleanly.

---

## R2 — Real `047` M1 Fixed-Tripod Kinematics & Shared-Pixel CDMA Reality

- **Decision:** Design the `048` base filters around the measured `047` M1 fixed-tripod kinematic envelope (slew `p50 ≈ 18–20 °/s`, `p95 ≈ 28–34 °/s`, `max ≈ 60 °/s`; acceleration `p99 ≈ 71 °/s² = 0.0016 px/frame²`; blind gaps `p50 ≈ 1.2–2.6 s`, `max ≈ 5.6 s`) and treat **shared-pixel dual-code CDMA overlap as the nominal operating state**, not an edge case.
- **Measured Evidence (30 `047-m1-v2 g800` scenarios projected onto `320×200`, `0.548°/px`, `73.5°` cone; arena center `(0,0,0)` at 25 m AGL → ground `z = +25 m`):**

| Tripod Placement | FOV Duty | Passes / Blind Gaps | Range `p10 / p50 / p90 / max` (m) | Slew `p50 / p90 / p99 / max` (°/s) | Accel `p99` (°/s²) | Blind Gap `p50 / max` (s) | Wingtip Sep `<1 px` / `<2 px` |
|---|---:|---:|---:|---:|---:|---:|---:|
| Under arena, straight UP `(0,0,+25)` | `81.2%` | `93 / 63` | `26 / 47 / 54 / 61` | `20.1 / 29.6 / 41.5 / 59.7` | `71.1` | `1.15 / 4.10` | **`33.0%` / `74.6%`** |
| Offset 35 m, tilted 36° UP `(0,-35,+25)` | `80.3%` | `67 / 37` | `36 / 47 / 54 / 66` | `17.8 / 25.0 / 39.2 / 56.4` | `62.6` | `2.55 / 5.55` | **`25.2%` / `89.0%`** |
| Offset 60 m, tilted 23° UP `(0,-60,+25)` | `100.0%` | `30 / 0` | `34 / 61 / 71 / 88` | `12.5 / 24.2 / 30.8 / 35.8` | `50.8` | `—` | **`37.3%` / `89.3%`** |

- **Three Architectural Consequences:**
  1. **Shared-pixel CDMA dominates beyond 40 m:** With a `0.772 m` HB1 wingspan at `0.548°/px`, wingtips fall within `<2 px` on **75–89%** of visible ticks and `<1 px` on **25–37%**. Both Code A and Code B correlators MUST evaluate independently at the **same** pixel/candidate without suppressing each other (`engine.c`'s current 8-M2-px clash suppressor must become **per-code**, not cross-code!).
  2. **Blind gaps (`1–6 s`) sit far inside T083's phase holdover:** Once Pass 1 locks global `chip_hz` + `chip_phase`, every subsequent FOV re-entry is **phase-known** (31× cheaper correlation!), turning re-entry from a cold lottery into a deterministic single-phase hit.
  3. **Constant-velocity trajectories stay coherent across a 74-frame word (`0.258 s`):** At `p50` acceleration (`12.5 °/s²`), quadratic drift `½ a t²` is only `0.75 px` across a full word; a velocity-step grid of `dv = 4 px/s` (`2.2 °/s`, worst-case error `0.52 px/word`) covers `±60 °/s` cleanly.
  4. **Sim-lab offset placement:** Placing virtual tripods at `0 m`, `35 m`, `60 m`, and `80 m` offsets covers the full `15–110 m` range and produces both dense in/out-of-FOV passes and sustained far-field tracks.

---

## R3 — Moving-Chase `047` M2 Kinematics (`049` Preview & Ego-Derotation Role)

- **Decision:** Keep ego-derotation in US1's offline simulation lab (for `049` filter selection and M2 L1–L4 calibration) and design the `048` base filter cleanly so an optional per-frame rotation/shift hook plugs in without rewriting the core in `049`.
- **Measured Evidence (30 `047-m2-perfect g800` scenarios, `7,470` visible samples, median chase range `11.1 m`, `p90 = 23.0 m`):**
  - Raw image-plane target slew: `p50 = 60.9 °/s`, `p90 = 155.8 °/s`, `p99 = 279.6 °/s`, `max = 872.4 °/s`.
  - Ego-derotated residual target slew (exact chase attitude delta removed): `p50 = 38.6 °/s`, `p90 = 108.9 °/s`, `p99 = 216.2 °/s`.
- **Why this matters:** Ego-derotation cancels **100%** of static ground/foliage motion (`3,635 → ~20 ev/fr`) while cutting target slew by ~`1.5×` at 11 m (and >`10×` at 100 m where relative LOS rate is only `~10 °/s`). Even with perfect ego-derotation, close-range M2 tracking still faces `40–110 °/s` relative motion — confirming that **high-slew Beam-TBD** is needed in BOTH `048` and `049`.

---

## R4 — 100 m Skyward Link Budget, Sky-Exposure Lever & `288 vs 588 fps` Trade

- **Decision:** Keep gain pinned `1.0` and manual exposure pinned per sortie (`45–53 µs` sunlit-horizon baseline, with `150–200 µs` evaluated as an optional **sky-only** fixed manual setting if sky/cloud background stays well below rail). Evaluate `288 vs 588 fps` in US1 across both **fixed-exposure** and **exposure-capped** regimes.
- **Measured Outdoor Background Evidence (`beaconpi5:/data`, 45 µs / gain 1.0):**
  - `rng71ft_c.bcnr` **SKY (top 25%):** `mean = 0.000 ADU`, `p99 = 0.0`, `|diff| p99 = 0.0`, **`ev(>8)/fr = 0.0`**!
  - `rng71ft_c.bcnr` **SUNLIT GROUND (bottom 50%):** `mean = 82.25 ADU`, `p99 = 215.0`, `|diff| p99 = 118.0`, **`ev(>8)/fr = 3,742.4`**.
- **Link Budget Anchored to Field Session 1 (`50 mA` 5-LED string @ `45 µs` → `Δ = 85 ADU` at `14.02 m`):**

| Emitter / Exposure / FPS / Backdrop | 15 m (`Δ` / `SNR_1w`) | 30 m (`Δ` / `SNR_1w`) | 60 m (`Δ` / `SNR_1w`) | 80 m (`Δ` / `SNR_1w`) | 100 m (`Δ` / `SNR_1w` / `SNR_4w`) |
|---|---:|---:|---:|---:|---:|
| `300 mA` 1-die/face (`1.2×`), `45 µs`, `288 fps`, **SKY** | `89.1` / `319` | `22.3` / `80` | `5.6` / **`20.0`** | `3.1` / `11.2` | `2.0` / **`7.2`** / **`14.4`** |
| `300 mA` 1-die/face (`1.2×`), `200 µs`, **288 fps**, **SKY** | `255*` / `914` | `99.0` / `355` | `24.8` / **`88.7`** | `13.9` / `49.9` | `8.9` / **`31.9`** / **`63.9`** |
| `300 mA` 1-die/face (`1.2×`), `45 µs`, `588 fps`, **SKY** *(fixed-t)* | `89.1` / `458` | `22.3` / `114` | `5.6` / `28.6` | `3.1` / `16.1` | `2.0` / `10.3` / `20.6` |
| `300 mA` 1-die/face (`1.2×`), `45 µs`, `288 fps`, **SUNLIT GND** | `89.1` / `25.6` | `22.3` / `6.4` | `5.6` / `1.6` | `3.1` / `0.9` | `2.0` / `0.6` / `1.1` |

- **Key Takeaways:**
  1. Against `0.0 ADU` sky, **100 m is physically reachable with 300 mA 1-die/face emitters at 288 fps** (`SNR_1w = 7.2`, `SNR_4w = 14.4` even at `45 µs`; jumping to **`SNR_1w = 31.9`** if fixed skyward exposure can sit at `150–200 µs` without cloud clipping!).
  2. **Frame-rate trade clarified:** At fixed short exposure (`45–200 µs << 1.7 ms` frame period), doubling frame rate `288 → 588 fps` does **not** halve photons/frame — it collects **2× frames/chip** (`+1.5 dB` SNR + `2×` slew headroom). Only in exposure-period-limited dark scenes (`>1.7 ms`) do per-frame photons halve (yielding `0 dB` net word SNR). US1's sim lab will model both regimes explicitly so future hardware selection is data-driven.
  3. **Tabletop `'P'` weak-SNR scaling:** At `2.5 ft (0.76 m)` on the bench, `100 m`-equivalent flux corresponds to ~`1/17,000` power — unreachable by `'P'` alone (`1/256`), so US3 combines `'P'` duty attenuation with range (e.g. hallway 8–16 m + `'P' = 4..64`) or an ND filter to hit exact `Δ = 2–10 ADU` weak-SNR test points!

---

## R5 — Early Filter Family Prototype & Lightweight-Hardware Compute Sizing

- **Decision:** Build the US1 filter evaluation lab to compare **3 filter families** against the `042` baseline, with **Event-Differential Candidate Nomination → Phase-Synced Dual-Code Beam-TBD → Narrow Precision Aperture** as the leading candidate architecture for US2, explicitly sized for lightweight future non-Pi flight hardware.
- **Measured Prototype Result (12 s real offset `047` M1 pass, `31.6–53.5 m`, `p50 = 17.4 °/s`, `p90 = 30.1 °/s`, dual-code A+B with real shared-pixel CDMA overlap):**
  - Static-aperture acquire (`042` style): **`0 / 184 (0.0%)`**
  - Phase-synced static matched filter (`T081` without velocity): **`13 / 184 (7.1%)`**
  - **Phase-synced Beam-TBD (dual-code A+B with CDMA overlap):** **Code A `184 / 184 (100.0%)`, Code B `184 / 184 (100.0%)`**
- **Lightweight Compute & Memory Footprint (`320×200 @ 288 fps`):**
  - Every-frame temporal diff (`cur - prev`) on `320×200`: **`18.4 M ops/s`** (`~0.15 ms` on Pi 5 NEON, `~1.0 ms` on Cortex-A53 / Pi Zero 2W, feasible on ESP32-P4 / STM32H7).
  - **Two-tier memory footprint:**
    - *Dense u8 74-frame ring (`320×200`):* **`4.52 MB` RAM** (trivial on Pi 5, CM5, Pi Zero 2W, ESP32-P4 PSRAM).
    - *Sparse event-list 74-frame ring (`64 events/fr × 4 B`):* **`18.5 KB` SRAM** (fits inside MCU on-chip SRAM!).
  - Event-seeded phase-known Beam-TBD (pairing differential events to nominate velocity hypotheses instead of brute-forcing `V²`): **`~1.3–15 M ops/s`** (`<0.5%` of Pi 5, `<5%` of Cortex-A53).
  - **Why `trail.c` had to be rethought:** replacing raw-brightness `mx` nomination with **per-pixel temporal diff `|Δ|` / local spatial high-pass**, removing the `if (!have_confirmed)` lockout and hardcoded `code_id = 1`, making clash suppression **per-code**, and using **receiver-global phase** (`1` phase instead of `31`) cuts compute ~31× while unlocking dual-code cold moving acquisition!

---

## R6 — NTP↔GPS Time Sync, 3-DOF Tripod Pose Fit & Sidecar Versioning

- **Decision:** Keep `.bcnr` v1 and `.bcn1` v1 binary contracts **frozen and backward-compatible** (zero schema churn for existing tools & golden vectors); place recording metadata (`start_wall_utc_ms`, tripod GPS, rough azimuth/elevation), 1 Hz host thermal/throttle logs, lens radial LUTs, and M2 L1–L4 calibration outputs in **explicitly versioned JSON/CSV sidecar files** (`format_version: 1`, fail-loud readers per Constitution V).
- **Rationale:**
  - Ground tripod `beaconpi5` gets NTP sync via Ethernet/phone hotspot (`start_wall_utc_ms` accurate to `~5–20 ms`), while the beacon aircraft logs INAV/GPS UTC + 3D NED position at 20 Hz (Xiao flight log v9 or INAV blackbox).
  - An offline calibration solver (`tools/tripod_align.py`) fits exact `(Δt_ms, yaw, pitch, roll)` of the fixed tripod camera by minimizing angular reprojection error across high-SNR close passes (`<30 m`), yielding clean FOV entry/exit masks, range bins, and angular rates for every pass out to 100 m with zero extra tripod hardware.
- **Alternatives Considered:**
  - *Bump `.bcnr` to v2 to embed wall-clock UTC and thermal rows:* breaks existing `bcnr_info`, `src_replay.c`, and all archived `/data/*.bcnr` clips for metadata that is naturally per-session or 1 Hz.
  - *Add USB GPS/PPS hardware to the tripod Pi:* extra field wiring/cost when NTP + close-pass fit already solves sub-50 ms alignment cleanly.

---

## R7 — Wide-Angle 1.26 mm Lens Radial Calibration (`T075`)

- **Decision:** Calibrate the 1.26 mm fisheye lens using OpenCV's `cv2.fisheye.calibrate` (equidistant `k1..k4` distortion model on `320×200` / `640×400` checkerboard captures from `targets/checkerboard_8x11sq_20mm_inner7x10.png`), exporting a versioned `lens_cal_v1.json` (camera matrix `K`, distortion `D`, and a 128-entry radial lookup table `r_px → theta_rad` for integer-only C11 core lookup with zero trig/float overhead).
- **Rationale:** Equidistant `f·θ` matches `camera_projection.h` natively; in `048`, `.bcn1` keeps sensor-grid coordinates while `lens_cal_v1.json`'s radial LUT drives offline off-axis bearing and angular-rate scoring in `tripod_align.py` and `score_field.py` (precomputed 128-entry LUT stays ready for integer C11 runtime consumption in `049`).

---

## R7. Real-Air Flight 5 (M1) & Flight 6 (First Real-Air M2) Optics, Slew & Latency Reality Check (Added 2026-12-22 after `origin/main` Merge)

Decoded [flight_log_2026-12-22_flight_001.bin](../../flight-results/flight-20261222/flight_log_2026-12-22_flight_001.bin) (`3` M2 spans / `1,127` ticks, `both_vis = 87.6%`, `blind = 1.4–2.1 s`, `range p50/p95/max = 14.4 / 33.1 / 41.4 m`) and [flight_log_2026-12-20_flight_001.bin](../../flight-results/flight-20261220/flight_log_2026-12-20_flight_001.bin) (`3` M1 spans / `1,397` ticks), verified exact radian bearings against `src/eval/camera_projection.cc`:

1. **Real-air M2 chase slew (`flight-20261222`, `320×200 @ 0.548°/px`):**
   - **Raw image-plane slew (with 7 g ACRO chase ego rotation):** `p50 = 54.8 °/s` (`0.35 px/fr` @ 288 fps), `p90 = 128.4 °/s` (`0.81 px/fr`), `p95 = 155.9 °/s` (`0.99 px/fr`), `p99 = 231.2 °/s` (`1.47 px/fr`), `max = 412.8 °/s` (`2.62 px/fr`).
   - **Chase gyro `|ω|`:** `p50 = 111.3 °/s`, `p95 = 214.7 °/s`, `max = 363.1 °/s`.
   - **Derotated inertial LOS slew:** `p50 = 40.3 °/s`, `p95 = 146.9 °/s`, `p99 = 215.0 °/s`, `max = 396.6 °/s` — even with perfect ego-derotation, close-in `10–15 m` turning passes still cross `1.0–1.5 px/fr` at `288 fps` with image-plane acceleration `p50 = 590 °/s²`, `p95 = 2,053 °/s²`, `p99 = 3,236 °/s²`.
   - **Takeaway for M2-A / M2-B / M2-C roadmap:** Full close-in 7 g M2 pursuit will likely need a `500+ fps` sensor to cut per-frame smear and integration latency in half, while `048` (**M2-A**, fixed camera / moving target) characterizes and predicts the exact operating envelope of the current `~288 fps` OV9281 hardware (which also sets the bounded-slew ceiling for **M2-C** moving-quad + real-article trials).
2. **Real-air latency & `x_pred, y_pred` prediction error (`flight-20261222`):**
   - Xiao airborne loop: `fetch 14.0 + eval 1.4 + send 6.1 = 21.5 ms` mean (`max 33.4 ms`, `dt` `51.0 ms` med). Adding `beacon_trackd` capture-to-emit latency (`~10–25 ms`) gives `~35–55 ms` total vision-to-actuator latency.
   - At Flight 6's `p50/p95 = 54.8/155.9 °/s`, uncompensated `25 ms` lag shifts bearing by `1.4° / 3.9°` (`50 ms` → `2.7° / 7.8°`); constant-velocity prediction (`x_pred, y_pred`) cuts `25 ms` error to **`0.4°` p50 / `1.3°` p95** and `50 ms` error to **`1.5°` p50 / `5.1°` p95**.
3. **Real Flight 5 & Flight 6 seen from a fixed tripod (`M2-A` altitude contrast):**
   - Actual Baylands flight altitude (`~85 m AGL`, `origin_ned.z = -78..-98 m`) puts slant range at `95–119 m` with gentle slew (`8.9–9.7 °/s` p50, `15.9–17.1 °/s` p95) and **`100%` of ticks having `<1 px` wingtip separation (`p50 = 0.61 px`)**.
   - Intentional M2-A close passes (`15–50 m` slant range) will be **much closer** than the 85 m AGL flight logs, driving higher angular slew (`18–93 °/s`) and `>40×` higher optical flux (`~2,500×` dynamic range across `10–100 m`).
- **Decision:** Add real v9 flight-log ingest (`--flight-bin`), widen US1 ego-motion slew sweep to `0–250+ °/s`, score `effective_latency_ms` + `25/50 ms` `x_pred/y_pred` residuals, and include physical `camera_mount` / `beacon_mount_m` fields in `m2_calib_v1.json` (feeding post-`047` Flight Log v10 backlog).
