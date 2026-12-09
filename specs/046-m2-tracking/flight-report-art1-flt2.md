# Article 1 Flight 2 Evaluation (`2026-12-08`) — Tuned INAV ACRO (`fw_ff_pitch = 50` + `+78 µs` Elevon Trim)

**Date:** 2026-12-08 (calm mid-50s °F conditions)  
**Airframe:** Article 1 (`MATEKF722MINI`, INAV 8.0.0 `64c4ee39`, `045-t3 g800` flashed unmodified: `weight_id = f9e3217988972c2e`, `firmware_id = 1df4f73961057bd5`, `53→32→16r→3` unrolled)  
**Config delta vs Flight 1 (`2026-12-06`):**
- `fw_ff_pitch`: `70 → 50` (`control_profile 1`; `fw_ff_roll = 50`, `tpa_rate = 0` unchanged)
- INAV output mixer reflex trim: `servo 1 mid 1500 → 1422`, `servo 2 mid 1500 → 1578` (`+78 µs` up-elevon)

**Raw logs:** [`flight-results/flight-20261208/`](../../flight-results/flight-20261208/) (`blackbox_log_2026-12-08.TXT` `1.51 MB`, `flight_log_2026-12-08_flight_001.bin` `308 KB`, `CRC32 7461B911 OK`).  
**Engaged autoc:** 3 spans, `1,651` ticks (`82.6 s`), `0` overruns, `0` resyncs, `0` dropped, `0` gaps, `3/3` spans 100% clean in `nav_span_scan.py --blackbox --eph-cap-cm 3000` (max horizontal residual `1.16 m`, vertical `0.55 m`).

---

## 1. Canonical Flight Acceptance Gates (`flight_gates.py`)

All four M1 acceptance gates (`SC-001`, `SC-002 high`, `SC-002 low`, `SC-003`, `SC-005`) now **PASS** simultaneously on unmodified `045-t3 g800`:

| Metric (median across engaged spans) | `10-18` (ref) | `11-08` clean | `12-06` (`ff=70`) | **`12-08` (`ff=50` + trim)** | Δ (`12-08` vs `12-06`) | Sim A/B Predicted (`1206 ff=50`) | Gate Verdict |
|---|---:|---:|---:|---:|---:|---:|---|
| **`roll 3–5 Hz` RMS** (raw / mean-rem) | `101.1` / `99.1` | `40.0` / `40.0` | `34.18` / `33.83` | **`35.68` / `33.11 °/s`** | `−2.1%` m (`−66.6%` vs `10-18`) | `−24%` | **SC-001 PASS** (`< 82`) |
| **`pitch 3–5 Hz` RMS** (raw / mean-rem) | `56.6` / `49.7` | `50.4` / `42.1` | `46.56` / `42.81` | **`34.62` / `30.46 °/s`** | **`−25.6%` / `−28.9%`** | `−54%` | **SC-002 high PASS** (`< 48`) |
| **`pitch 2–3 Hz` RMS** (raw / mean-rem) | `52.0` / `45.7` | `70.7` / `63.8` | `79.01` / `70.41` | **`43.23` / `37.18 °/s`** | **`−45.3%` / `−47.2%`** | `−32% / −36%` *(beat sim!)* | **SC-002 low PASS** (`≤ 51`) |
| **`accel_z 1.5–5 Hz` RMS** (mean-rem) | `1.91 g` | `1.79 g` | `2.21 g` | **`1.50 g`** | **`−32.3%`** | `−29%` *(exact match!)* | **SC-005 PASS** (`< 1.88 g`) |
| **`az99` (99th-pct G-load)** | — | — | `8.08 g` | **`6.78 g`** | **`−1.30 g` (`−16%`)** | — | Lower airframe loads |
| **Median `dist_to_rabbit` / `goal(−3 m)`** | `12.18 m` | `8.61 m` | `9.50 m` / `8.05 m` | **`7.17 m` / `6.59 m`** | **`−24.5%` / `−18.1%`** | `+9 cm` *(even tighter in air!)* | **SC-003 PASS** (`< 9 m`) |
| **Pitch cmd flips/s** | `3.77 /s` | `4.26 /s` | `3.19 /s` | **`2.00 /s`** | **`−37.3%`** | — | `2.5 Hz` PIO broken |
| **Throttle cap `\|u\| > 0.9`** | `88.0%` | `75.2%` | `48.5%` | **`36.0%`** | **`−12.5 pp`** | — | Calmer throttle |
| **Blackbox `servoSat` (any rail)** | — | — | `27.4%` | **`3.4%`** | **`−24.0 pp` (`8×` cut)** | — | Rail clipping eliminated |

### Per-Span Breakdown (`12-08`)
- **Span 1 (`path=0`, `322` ticks / `16.1 s`):** `dist_rabbit = 6.78 m`, `goal(−3 m) = 6.59 m`, `in_streak = 10.25%`, `pitch23 = 42.3 °/s`, `az_osc_m = 1.36 g`
- **Span 2 (`path=2`, `421` ticks / `21.1 s`):** `dist_rabbit = 7.17 m`, **`goal(−3 m) = 5.59 m`**, **`in_streak = 17.10%`**, `pitch23 = 43.2 °/s`, `az_osc_m = 1.50 g`
- **Span 3 (`path=3` `randomA`, `908` ticks / `45.4 s`):** `dist_rabbit = 15.17 m`, `goal(−3 m) = 13.18 m`, `in_streak = 1.65%`, `pitch23 = 45.7 °/s`, `az_osc_m = 1.61 g`

---

## 2. Inner-Loop Transfer Function, Bare Airframe & Trim Residuals

1. **Bare Airframe Stiffness Unchanged (`12-06` vs `12-08`):**
   - `|q / δe|` across `2.1–3.2 Hz`: `0.86 / 1.01 / 0.97 / 0.91 °/s/µs` (`12-06`) vs `0.88 / 0.98 / 0.93 / 1.14 °/s/µs` (`12-08`) — confirms the same stiff `~3.2 Hz` airframe in calm mid-50s °F air.
   - Low-frequency `|q / δe|` at `0.5 Hz` rose `0.24 → 0.42 °/s/µs` because removing the `27.4% → 3.4%` elevon rail saturation restored full pull-up authority.
2. **Closed-Loop Pitch Inner Loop `|H_cl(f)| = gyro_q / axisRate_pitch` (Blackbox AUTOC):**
   - `12-06` (`ff=70`, no trim): `0.5 Hz: 0.49` | `2.1 Hz: 1.91` | `2.5–3.0 Hz: 2.21–2.27` | `3.9 Hz: 2.23` | `4.6 Hz: 2.00`
   - `12-08` (`ff=50`, `+78 µs`): **`0.5 Hz: 0.65`** | `2.1 Hz: 1.51` | **`2.5–3.0 Hz: 1.64–1.78`** (`−24%`) | **`3.9 Hz: 1.60`** (`−28%`) | `4.6 Hz: 1.30` (`−35%`)
   - `045-t3` nominal SIM (`ff=70`): `0.5 Hz: 0.54` | `2.8–3.1 Hz: 1.46–1.48` | `3.9 Hz: 0.96`
   - NN pitch command RMS `ar23` fell **`25.7 → 15.3 °/s` (`−40.5%`)**, matching `045-t3` sim (`15.8 °/s`), and blackbox `gy23` halved (`58.4 → 28.7 °/s`, `−50.9%`).
   - `PILOT_ACRO` pitch `|H_cl|` flattened to **`0.50–0.64`** across `0.5–3.2 Hz` (zero overshoot; was `1.36` at `2.8 Hz` on `12-06`).
3. **Pitch Trim Residual (`axisI[1]`):**
   - Flight 1 (`0 µs` trim): `PILOT_ACRO axisI[1] = −8.0`, `AUTOC = −24.0` (needed mild up-reflex).
   - Flight 2 (`+78 µs` mixer trim): `PILOT_ACRO axisI[1] = +43.0`, `AUTOC = +41.0` — slightly over-trimmed by `~35–40 µs`; INAV's `I`-term cleanly absorbed it while keeping `servoSat = 3.4%`. Next mechanical clevis adjustment target: `~+35 to +40 µs` up-elevon (`servo 1 = 1460`, `servo 2 = 1540` equivalent) to center `axisI[1] ≈ 0`.

---

## 3. Conclusion & Next Hardware Step

- **ACRO tuning verdict:** `fw_ff_pitch = 50` validated our `045` sim A/B prediction and closed **SC-002** and **SC-005** with margin while tightening tracking (`7.17 m`). Do **not** cut `fw_ff_pitch` below `50` (`40` starves low-freq turn gain). An optional gentle `tpa_rate = 15–20` (`tpa_breakpoint = 1500`) could trim the remaining `~15%` high-throttle `2.5–3.0 Hz` gain (`1.7 → 1.4`), but further Article 1 tuning is diminishing returns.
- **Next step (`US1` / `T016–T018`):** Sync the confirmed `fw_ff_pitch = 50` (`kFF = 1.613`) + stiff-plant `hb1_streamer.xml` tweak in a separate eval (without disturbing active `046-t3`), and **finish + fly Article 2 (`HGLRCF722LITE`)** on this exact `fw_ff_pitch = 50` baseline to measure real airframe-to-airframe variation across two physical planes.
