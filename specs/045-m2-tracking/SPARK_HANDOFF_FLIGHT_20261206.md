# Handoff to Spark — Article 1 Flight 1 (`2026-12-06`, `045-t3-m1 g800`) Raw Logs & Preliminary Analysis

**Date:** `2026-12-06` · **Branch:** `045-m2-tracking` · **Policy flown:** `045-t3-m1 g800` (`weight_id = f9e3217988972c2e`, `firmware_id = 1df4f73961057bd5`, `default:autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/gen9200.dmp.zst`)

---

## 1. Raw Artifacts Committed (`flight-results/flight-20261206/`)

| File | Size | SHA-256 | Notes |
|---|---:|---|---|
| [`flight-results/flight-20261206/flight_log_2026-12-06T19-24-44_flight_001.bin`](../../flight-results/flight-20261206/flight_log_2026-12-06T19-24-44_flight_001.bin) | `381,544 B` | `4e6f63203b80ac5f…31308c5a` | Xiao v7 binary log; **byte-for-byte identical** across USB serial (`xiao_serial_dump.py`, CRC32 `3B29464D` OK) and BLE v2 redownload. Decoded cleanly by `flightlog_decode.py` and `build/renderer -x` (`3,774` states, `2,119` engaged ticks, `1,729` flight-state breadcrumbs, `4` valid spans, `0` gaps, `0` overruns, `0` resyncs, `0` drops). |
| [`flight-results/flight-20261206/blackbox_log_2026-12-06.TXT`](../../flight-results/flight-20261206/blackbox_log_2026-12-06.TXT) | `1,746,944 B` | `f98289b598ec9c9d…65d33056` | INAV 8.0 blackbox (`fc_blackbox_dump.py` over MSP, 5.2% of 32 MB flash). Single log `03:23.039 → 06:35.210` (`03:12.17`), `11,383` I-frames (`59.2 Hz`, `denom=32`), `2,010` G-frames (`9.94 Hz`), `0` unreadable loop iterations. |

### Engaged Spans Summary (Xiao v7)

| Span | Path | Ticks | Duration | Disengage Reason | `origin_ned` (m) | Xiao Timing (min/med/max ms) | `dwtEvalCycles` |
|---:|---:|---:|---:|---|---|---|---|
| 1 | `0` | `341` | `17.05 s` | `5` (path complete) | `(139.3, -49.9, -81.2)` | `13.1 / 20.8 / 35.0` | `40,931` |
| 2 | `2` | `439` | `21.95 s` | `5` (path complete) | `(185.7, -10.9, -96.4)` | `13.0 / 20.8 / 32.4` | `40,931` |
| 3 | `4` | `417` | `20.85 s` | `1` (servo switch) | `(173.5, 5.5, -80.2)` | `13.1 / 20.6 / 33.3` | `40,931` |
| 4 | `3` | `922` | `46.10 s` | `5` (path complete) | `(122.1, -16.3, -60.6)` | `13.0 / 20.9 / 35.4` | `40,931` |

*(Unrolled `nn2cpp` cut Xiao Cortex-M4 eval cycles **4.6×** from `188,845` on 11-08 to `40,931`.)*

---

## 2. Preliminary Gate Evaluation (`10-18` vs `11-08 clean` vs `12-06`)

Computed with the exact Welch formulation of [`specs/044-m1-craft-history/flight_gates.py`](../044-m1-craft-history/flight_gates.py) (20 Hz Xiao inputs, 128-sample Hann window, 50% overlap, power above `0.25 Hz`, median across engaged spans; run via stdlib-only reproduction on laptop since local WSL lacked `numpy` — re-run `flight_gates.py` + `airframe_id.py` + `nav_span_scan.py` on Spark to lock official numbers):

| Metric | `10-18` (`043-t6 g752`) | `11-08` clean (`044-t1 g800`, excl. span 1) | **`12-06` (`045-t3 g800`)** | Δ vs `10-18` / `11-08` | Gate |
|---|---:|---:|---:|---:|---|
| **`roll 3–5 Hz` RMS** (raw / mean-rem) | `101.12` / `99.13` | `39.99` / `39.99` | **`34.18` / `33.83 °/s`** | **−66.2% / −14.5%** | **SC-001 PASS** (`< 82`) |
| **`pitch 3–5 Hz` RMS** (raw / mean-rem) | `56.58` / `49.73` | `50.37` / `42.06` | **`46.56` / `42.81 °/s`** | **−17.7% / −7.6%** | **SC-002 high PASS** (`< 48`) |
| **`pitch 2–3 Hz` RMS** (raw / mean-rem) | `52.00` / `45.72` | `70.67` / `63.75` | **`79.01` / `70.41 °/s`** | +51.9% / +11.8% | **SC-002 low MISS** (`≤ 51`) |
| **`accel_z 1.5–5 Hz` RMS** (mean-rem) | `1.91 g` | `1.79 g` | **`2.21 g`** | +15.3% / +23.5% | **SC-005 MISS** (`< 1.88`) |
| **Median `dist_to_rabbit`** *(S2B `-3 m` goal)* | `12.18 m` | `8.61 m` | **`9.50 m`** *(**`8.05 m`** to goal)* | **−22.0%** vs `10-18` | **SC-003 PASS** (`9–14 m`) |
| **`in_streak` (`step_score ≥ 0.5`)** | `1.52%` | `7.97%` | **`13.09%`** *(Sp3: `17.27%`)* | **8.6× / 1.64×** | — |
| **Roll / Pitch zero-cross flips/s** | `7.26` / `3.77` | `5.41` / `4.26` | **`2.92` / `3.19 /s`** | **−46% / −25%** vs `11-08` | — |
| **Mean `\|Δu\|`/tick (pitch / roll)** | `0.18` / `0.39` | `0.25` / `0.23` | **`0.19` / `0.15`** | **−24% / −35%** vs `11-08` | — |
| **Lag-1 cmd autocorr (pt / rl / th)** | — | — | **`+0.83 / +0.86 / +0.93`** | smooth commands | — |
| **Cap `\|u\| > 0.9` (rl / pt / th)** | `3.3% / 0.7% / 88.0%` | `0.0% / 1.4% / 75.2%` | **`1.7% / 13.9% / 48.5%`** | throttle **−26.7 pp** | — |

### Per-Span Breakdown (`12-06`)

| Span | Path | `roll35` | `pitch35` | `pitch23` (raw / m) | `az_osc_m` | `\|az\|` p50/p95/p99/max | `dist_rabbit` / `dist_goal(-3m)` | `in_streak` | Airspeed med (p10–p90) |
|---:|---:|---:|---:|---:|---:|---|---:|---:|---|
| 1 | `0` | `21.56` | `39.12` | `77.04` / `66.40` | `2.02 g` | `2.11 / 5.88 / 8.00 / 11.29 g` | `9.74 m` / `7.94 m` | `15.25%` | `15.9 m/s` (`11.5–20.9`) |
| 2 | `2` | `32.93` | `53.10` | `78.34` / `68.82` | `2.16 g` | `2.46 / 5.92 / 8.26 / 9.91 g` | `9.25 m` / `8.16 m` | `10.93%` | `15.7 m/s` (`10.8–19.4`) |
| 3 | `4` | `35.43` | `40.92` | `82.30` / `78.39` | `2.25 g` | `2.03 / 6.18 / 7.70 / 9.22 g` | `6.72 m` / `6.08 m` | `17.27%` | `15.4 m/s` (`11.3–18.9`) |
| 4 | `3` | `43.33` | `52.20` | `79.67` / `72.01` | `2.36 g` | `2.47 / 6.07 / 8.16 / 11.71 g` | `13.09 m` / `11.41 m` | `0.65%` | `15.2 m/s` (`10.2–19.3`) |

---

## 3. Platform, Nav, `GPS_ONLY` & V7 Airborne Delay Checks — All Green

- **Xiao v7 `status_flags`:** `2,119 / 2,119` (`100.0%`) `ARMED | MSP_OVERRIDE | RX_LINK_OK | NAV_POS_XY | NAV_POS_Z | GPS_XY | GPS_Z`; **`0` failsafes**, **`0` `state_valid != 1`**, blackbox `failsafePhase = IDLE` on `11,383 / 11,383` frames, `0` RX drops.
- **2-GNSS GPS (`gps_ublox_use_glonass = OFF`):** `2,010` GPS rows (`1,921` unique fixes), median `dt = 100.6 ms` (**`9.94 Hz`**), `p95 = 101.5 ms`, `max = 201.8 ms`; `GPS_numSat = 5/8/8`, `GPS_hdop = 197/198/312`, blackbox `navEPH` `169/244/383 cm` (`≤ 3.83 m` vs `30 m` cap), `navEPV` `279/436/713 cm`, **`0` nav position jumps** (`> 3 m/frame`).
- **`GPS_ONLY` altitude validation:** `BaroAlt - navPos[2]` across the flight swung **`−19.66 m` to `+38.88 m`** (`p05 = −7.66 m`, `p95 = +13.43 m`, intra-span baro-vs-GPS ranges `24.5–51.8 m` across spans 1–4). Switching to `inav_default_alt_sensor = GPS_ONLY` completely protected the nav altitude estimate from fuselage static-port suction / AoA artifacts.
- **Exact airborne command transport delay (`inav_timestamp_us` → blackbox `rcCommand` / `axisRate`):**
  - Clean exact throttle-step arrival (`n = 4` exact prev→new matches at `~17 ms` blackbox spacing): midpoint **`23.2 ± 5.9 ms`** (`median 23.5 ms`, bracket `[14.7, 31.8] ms`). Broader `≥15 µs` step scan (`n = 53`): midpoint `35.0 ± 14.0 ms`, `median 31.7 ms`, bracket `[26.5, 43.5] ms`.
  - ZOH cross-correlation (`r = +0.944..+0.976` across roll/pitch/throttle/expo-`axisRate`): peaks at `+52..+56 ms` (99.5% plateau `42..72 ms`); subtracting `25 ms` half-frame ZOH puts true delay at **`~27–31 ms`**.
  - Confirms our Article 1 bench measurement (`24.3 ± 6.1 ms`) and `045` sim parity model (`25 ± 6.0 ms`) are well-matched in flight.

---

## 4. Root-Cause Diagnostic: Why `3–5 Hz` Fell While `pitch 2–3 Hz` Stayed High

Operator observation from the ground matched the data: high-frequency `3–5 Hz` excitation was visibly smaller (`roll35 = 34.2 °/s`, `pitch35 = 46.6 °/s` — first `< 48 °/s` pass), commands were `25–46%` calmer, and tracking/streaks improved sharply.

However, the pilot-ACRO and AUTOC blackbox segments reveal **why `pitch 2–3 Hz` hit `79.0 °/s` (`az_osc_m = 2.21 g`)**:

### A. Pitch Trim / Balance (Not the Primary Culprit, But Eats Servo Headroom)
- **In `PILOT_MANUAL` (`171.5–192.2 s`, slow landing glide `thr ~1104`):** pilot held **`rcCommand[1] = -69 to -78 µs`** (`elevon pitch (sv0-sv1)/2 = -78 µs`, ~16% up-elevon) to fly level.
- **In `PILOT_ACRO` level flight (`|gyr| < 15 °/s`):** INAV's `axisI[1]` cleanly absorbed the trim (`axisI[1] = -8..-16`, `rcCommand[1] = -1`, `elevon pitch = -11 µs`).
- Mechanically adding reflex / checking CG will recover ~15% elevon headroom during pull-ups (`servoSat` was `30–45%` in AUTOC, down from `36–51%` on 11-08).

### B. Smoking Gun #1 — Pilot ACRO *Already* Overshoots Pitch `2.0–2.6×` at Speed (Untuned INAV `fw_ff_pitch = 70`, `tpa_rate = 0`)
Blackbox header confirms Article 1 flew **`pitchPID: 15, 5, 5, 70`**, **`rollPID: 15, 3, 7, 50`**, **`rc_expo: 65`**, **`tpa_rate: 0`**, **`dterm_lpf_hz: 10`**.
- **Slow `PILOT_ACRO` (`109.6–118.5 s`, `thr ~1240`):** dead calm — `pitch 2–3 Hz = 3.8 °/s` (`0.70×` setpoint), `3–5 Hz = 2.0 °/s`.
- **Fast `PILOT_ACRO` (`41.5–43.8 s` & `48.5–50.0 s`, `17–19 m/s`, `thr ~1720–1765`, Xiao OFF):**
  - `41.80–42.10 s`: Pilot commands **`axisRate[1] = -25..-31 °/s`** (`axisF[1] = -60`, `~13%` elevon) → plane pitches to **`gyroADC[1] = -61 °/s`** (**`2.4×` overshoot!**), rebounds to `+35 °/s` on stick release before `axisP[1] = -16` damps it in 1 cycle.
  - `48.50–49.06 s`: Pilot commands **`-37 °/s`** → **`-74 °/s`** (`2.0×`), then **`+26 °/s`** → **`+68 °/s`** (`2.6×`).

### C. Smoking Gun #2 — Closed-Loop Pitch FRF `|H(f)|` Peaked at `2.43×` (Higher Than `11-08`), Driving a `2.51 Hz` Limit Cycle Under Xiao
Comparing 50 Hz resampled blackbox pitch FRF (`axisRate[1] → gyroADC[1]`):

| Metric / Freq | `11-08` (`044-t1`, clean spans 2–4) | **`12-06` (`045-t3`, all 4 spans)** |
|---|---:|---:|
| `\|axisRate[1]\|` p50 / p90 | `132 / 161 °/s` | **`70–97 / 191–197 °/s`** |
| Median `aP_pitch` (Gaussian atten) | `0.005` | **`0.06–0.23`** *(still kills P/D in turns: med `\|P/F/D\| = 1–3 / 159–218 / 0`)* |
| Elevon saturation (`≤1050` or `≥1950`) | `36–51%` | **`30–45%`** |
| `\|H(0.59 Hz)\|` (`coh²`) | `0.58` (`0.92`) | **`0.55`** (`0.80`) *(steady turn saturation)* |
| **`\|H(2.54 Hz)\|` (`coh²`)** | `1.85` (`0.69`) | **`2.43`** (`0.82`) |
| **`\|H(2.93 Hz)\|` (`coh²`)** | `1.82` (`0.73`) | **`2.23`** (`0.83`) |
| **`\|H(4.10 Hz)\|` (`coh²`)** | `1.19` (`0.80`) | **`2.40`** (`0.84`) |

In **`AUTOC_S1` (`26.5–28.5 s`, `thr ~1985`, `15–18 m/s`)**, Xiao's 20 Hz pitch reversals hit a textbook **`2.51 Hz`, `563 °/s` peak-to-peak closed-loop PIO**:
- `26.71 s`: Xiao `+63 °/s` → `gyroADC[1] = +144 °/s` (`2.3×`)
- `26.81 s`: Xiao `-130 °/s` (`axisP = 0.0` due to Gaussian atten!) → `-269 °/s` (`2.1×`)
- `27.11 s`: Xiao `+93 °/s` (`axisP = -2`) → `+196 °/s` (`2.1×`)
- `28.08 s`: Xiao `+146 °/s` (`axisP = 0`) → **`+282 °/s`**

Because `fw_ff_pitch = 70` overshoots `2.0–2.6×` at `15–20 m/s` (with `tpa_rate = 0`), every Xiao pitch correction overshoots; reversing hard to catch it pushes `|axisRate[1]|` above INAV's `σ = 40.77 °/s` cutoff, shutting off `axisP[1]` and `axisD[1]` — the only damping that stopped the bounce in pilot ACRO!

---

## 5. Recommended Pickup Checklist for Spark

1. **Run canonical analytics on `promaxgb10-4331` (with `numpy`/`scipy`/`matplotlib`):**
   - `specs/044-m1-craft-history/flight_gates.py` (`10-18` vs `11-08` vs `12-06`) to confirm every gate number identically.
   - `specs/043-acro-dual-loop/airframe_id.py` and `specs/044-m1-craft-history/roll_frf_compare.py` on `blackbox_log_2026-12-06.TXT` — fit `Cm_q` / `ζ`, roll corner frequency, and compare against `10-18` (`-3.5 / 0.55`, `5.05 Hz`) and `11-08` (`-1.1 / 0.38`, `2.97 Hz`), plus check pilot-ACRO roll response (`rollPID: 15, 3, 7, 50`).
   - `specs/045-m2-tracking/nav_span_scan.py` + `span_attitude.py` + `nav_heading_check.py` to close `T112d` nav/heading/attitude verification (`align_mag = 1730/0/900` outdoor cal in the air).
   - Compare **`045-t3` sim** (`gen9200.dmp.zst`) pitch FRF `|H(f)|` and `|axisRate[1]|` / airspeed distribution against this flight to pinpoint the exact sim-vs-real gap in pitch effectiveness (`Cm_de` / `fw_ff_pitch` / airspeed `15.5–20 m/s` vs `13 m/s`).
2. **Design Flight 2 INAV pitch-tune A/B (on Article 1 before deciding whether a corrective bake is needed):**
   - Check mechanical pitch-up reflex / CG (`-78 µs` manual glide trim).
   - Evaluate tuning INAV `fw_ff_pitch` down (`70 → ~35–40`, plus `tpa_rate` / `fw_p_pitch` / `fw_d_pitch`) in pilot ACRO first so a `±30 °/s` stick pulse tracks `~1.0×` instead of `2.4×`, then re-fly the same `g800` genome to separate INAV pitch-FF over-gain from policy excitation (and mirror any permanent INAV PID change into `hb1_streamer.xml` + `xiao/inav-hb1.cfg`).
3. **Update `specs/045-m2-tracking/tasks.md` (`T112c` / `T112d`)** and write formal `outcome.md` / flight analysis report once Spark's full suite completes.
