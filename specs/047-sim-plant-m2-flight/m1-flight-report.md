# 047 Article 1 M1 Acceptance Flight Report — Flight 5 (`2026-12-20`)

**Verdict: PASS (`SC-003` MET — Phase 5 US3 COMPLETE)**

- **Aircraft / Config:** Article 1 (`MATEKF722MINI`, INAV `8.0.0 e681e629`, `xiao/inav-hb1.cfg` 0-diff) + Xiao BLE Sense running **`047-m1-v2 g800`** (`weight_id = 8ffcab9cf9ec46b0`, `firmware_id = 92a759e742732147`, Layout v7 `kCruiseSpeed_mps = 15.5`, Flight Log v9, unified `14.0 m/s` rabbit).
- **Conditions:** Light wind turning southerly ahead of incoming storm — INAV airborne median **`2.35 m/s` (`4.6 kt`) from `132°` (SE)**; `LOITER → AUTOC` wind latch (`flags = 0x07`) locked `133° @ 2.7 kt`, `115° @ 5.3 kt`, `145° @ 4.5 kt` across the 3 spans. Battery `12.52 V → 11.04 V` airborne median (`10.59 V` min).
- **Artifacts:**
  - INAV blackbox: [`flight-results/flight-20261220/blackbox_log_2026-12-20.TXT`](../../flight-results/flight-20261220/blackbox_log_2026-12-20.TXT) ([`.01.csv`](../../flight-results/flight-20261220/blackbox_log_2026-12-20.01.csv), `10,178` I-frames, `2m 50.6s`, `0` unreadable iterations)
  - Xiao v9 flight log: [`flight-results/flight-20261220/flight_log_2026-12-20_flight_001.bin`](../../flight-results/flight-20261220/flight_log_2026-12-20_flight_001.bin) ([`.csv`](../../flight-results/flight-20261220/flight_log_2026-12-20_flight_001.csv), `276,780 B`, CRC32 `1090D445`, `3` spans / `1,397` ticks / `69.85 s`)
  - 6-panel chart: [`flight-results/flight-20261220/flight_analysis_20261220.png`](../../flight-results/flight-20261220/flight_analysis_20261220.png)

---

## 1. Safety, Timing & `SC-003` Flight Gate Scorecard

| Gate / Metric | Target (`SC-003`) | Flight 4 (`046-m1-v2`, 12 m/s) | **Flight 5 (`047-m1-v2`, 14 m/s)** | `047` Sim (`tier1`) | Verdict |
|---|---:|---:|---:|---:|---|
| **Path completion** | Clean spans | `3/3` (`1,580` ticks) | **`3/3` PATH COMPLETE (`1,397` ticks)** | `294/294` | ✅ PASS |
| **Overruns / drops / resyncs / gaps** | `0` | `0 / 0 / 0 / 0` | **`0 / 0 / 0 / 0`** (`loop 13.1/21.5/38.0 ms`, `eval 0.62 ms`) | — | ✅ PASS |
| **AUTOC Pitch `p23` (2–3 Hz)** | `≤ 25 °/s` | `18.5 °/s` (BB `18.4`) | **`15.9 °/s`** (BB **`14.1 °/s`**, `5–9%` share) | `13.8 °/s` | ✅ PASS (matches sim) |
| **AUTOC Roll `r35` (3–5 Hz)** | `≤ 40 °/s` | `32.9 °/s` (BB `29.2`) | **`15.8 °/s`** (BB **`14.8 °/s`**, `3–5%` share) | `11.9 °/s` | ✅ PASS (**−52%**) |
| **Pitch / Roll command cap %** | Low / `0%` | `0.0% / 0.2%` | **`0.0% / 0.0%`** | `0.0% / 0.0%` | ✅ PASS |
| **Stick slew `dPt / dRl / dTh`** | Smoother | `0.169 / 0.231 / 0.275` | **`0.102 / 0.090 / 0.106`** | `0.048 / 0.055 / 0.034` | ✅ **1.7×–2.6× calmer** |
| **Idle throttle chops (`th < -0.5`)** | Fewer vs F4 | `12.6%` (**89 chops**) | **`8.7%`** (**16 chops — 5.6× fewer**) | — | ✅ PASS |
| **Matched tracking (`p0` / `p2`)** | Tighter / cleaner | `d50 11.9 / 9.7 m`, `<5m 6.7 / 15.9%` | **`d50 11.3 / 9.4 m`, `<5m 21.2 / 26.6%`** | `d50 9.8 m` | ✅ **Tighter at 14 m/s** |

### Per-Span Breakdown (Xiao v9 + offline S2B scoring)

| Span | Path | Ticks / Dur | Wind Latch (`0x07`) | `d50` / `<5m` / `<10m` | `turnRatio` | `dz` med (+below) | `p23` / `r35` (°/s) | `dPt/dRl/dTh` | Idle chops | `vAir` med | G `p50/p95/max` |
|---|---|---:|---|---:|---:|---:|---:|---|---:|---:|---:|
| **1** | `p0` (Oval/Level) | `292` / `14.6 s` | `1.39 m/s` (`2.7 kt`) @ `133°` | `11.3 m` / `21.2%` / `43.8%` | `2.53×` | `+1.69 m` | `15.4 / 13.0` | `0.111/0.093/0.120` | `3` (`8.9%`) | `19.2 m/s` | `+2.73/+5.37/+6.36 g` |
| **2** | `p2` (HorizFigure8) | `376` / `18.8 s` | `2.72 m/s` (`5.3 kt`) @ `115°` | `9.4 m` / `26.6%` / `55.3%` | `1.78×` | `+1.88 m` | `15.2 / 16.0` | `0.091/0.089/0.117` | `5` (`12.5%`) | `18.4 m/s` | `+2.63/+5.73/+6.90 g` |
| **3** | `p3` (`randomA`) | `729` / `36.5 s` | `2.31 m/s` (`4.5 kt`) @ `145°` | `16.1 m` / `7.4%` / `25.1%` | `1.27×` | `+3.12 m` | `17.0 / 18.4` | `0.104/0.088/0.080` | `8` (`6.7%`) | `17.5 m/s` | `+1.93/+5.72/+8.16 g` |

### INAV Mode Comparison (Airborne)
- **ACRO (`41.6 s`):** `qRMS = 26.8 °/s`, `p23 = 2.6 °/s`, `pRMS = 29.0 °/s`, `r35 = 6.8 °/s`, `vAir = 19.0 m/s`, `motor = 1540`
- **LOITER (`42.2 s`):** `qRMS = 29.4 °/s`, `p23 = 1.0 °/s`, `pRMS = 19.2 °/s`, `r35 = 2.4 °/s`, `vAir = 18.5 m/s`, `motor = 1551`, `bank = 46.2°`, `AGL = 77.8 m`
- **AUTOC (`72.3 s`):** `qRMS = 87.7 °/s`, `p23 = 14.1 °/s`, `pRMS = 80.1 °/s`, `r35 = 14.8 °/s`, `vAir = 18.6 m/s`, `motor = 1935`, `AGL = 85.6 m`

---

## 2. Key Operator Questions

### A. "Have we gone too sluggish, or is this fine?"
**Not too sluggish — this is right in the sweet spot.**
- Total maneuvering authority was preserved: AUTOC `qRMS = 92.2 °/s` (vs F4 `98.8 °/s`), `pRMS = 83.0 °/s` (vs F4 `90.6 °/s`), and load factors are virtually identical (`G p50/p95/max = 2.26 / 5.62 / 8.16 g` vs F4 `2.32 / 5.51 / 8.58 g`).
- Virtually **all** of the reduction came out of unwanted high-frequency buzz and throttle chatter: roll `3–5 Hz` dropped **52%** (`32.9 → 15.8 °/s`), pitch `2–3 Hz` dropped **14%** (`18.5 → 15.9 °/s`), stick slew dropped `1.7×–2.6×`, and idle throttle chops dropped **5.6×** (`89 → 16`).
- On both matched courses (`p0` and `p2`), Flight 5 tracked **closer** (`< 5 m` jumped `6.7% → 21.2%` on `p0` and `15.9% → 26.6%` on `p2`) with cleaner turn ratios (`2.53×` vs `2.72×`, `1.78×` vs `1.89×`) even at the faster `14 m/s` rabbit. Span 3 (`p3 randomA`, `d50 = 16.1 m`) started **22 m below** the random entry waypoint and climbed smoothly to intercept.

### B. "Is the Article 1 plant reasonably close to the center of the sim variations?"
- **Pitch / Roll aero & Bode — dead-on center.** Flight 5 closed-loop pitch FRF (`0.3–1.0 Hz |H| = 0.86 (-21°)`, `1.2–2.2 Hz |H| = 1.51 (-40°)`, `2.2–3.2 Hz |H| = 1.20 (-59°)`) matches Flight 4 (`0.78 / 1.31 / 1.05`) and `hb1_streamer.xml` (`Cm_a = -0.60, Cm_de = -0.63, kCraftCmQ = -1.35`). Sim `tier1` predicted `p23 = 13.8 °/s` / `r35 = 11.9 °/s`, and Flight 5 measured `14.1 / 14.8 °/s` (INAV BB).
- **Speed / Drag / Thrust — well inside `047`'s `CraftDragSigma = 0.15` envelope, on the slick/fast (`+1.0σ` to `+1.5σ`) side:**
  - Zero-energy-rate (`|acc_net| < 0.8 m/s²`, `1g`) steady cruise across flights:
    - **Flights 1–2 (fresh streamer):** `mid (35–60%) = 14.8–15.1 m/s`, `full = 18.8 m/s`, `sustained idle = 11.6–13.1 m/s` (`~-0.3σ` vs `047` nominal `15.5 / 20.3 / 12.2 m/s`).
    - **Flights 4–5 (current Article 1):** `LOITER (55% PWM) = 18.54–18.59 m/s`, `mid (35–60%) = 18.6–19.0 m/s`, `full = 21.1–22.4 m/s`, `AUTOC vAir med = 18.1–18.6 m/s`.
  - **Physical diagnosis (for `048` backlog):** Idle drag normalized to `15.5 m/s` is `D/m = 3.25 m/s²` in F5 (`3.56 m/s²` in F4, `3.18 m/s²` in F1 — all consistent!), and full-throttle Vmax (`21.1 m/s`) is within `+4%` of `hb1_streamer.xml` (`20.3 m/s`). The `+18–20%` excess speed specifically at **50–55% PWM** (`18.5–19.0 m/s` vs sim `15.5 m/s`) is mostly **BLHeli/ESC throttle-to-thrust nonlinearity** (55% PWM yields ~75–80% of full thrust), not lower airframe drag. Wide `CraftDragSigma = 0.15` (`±37.5%` @ `2.5σ`) already covers Article 1 comfortably for `047` M1 and M2.

### C. "Craft a little low" — Confirmed in Logs
1. **Consistent `~2 m` below-rabbit bias (`dz` positive down):**
   - Span 1 (`p0`): median **`1.7 m` below** rabbit (`mean 2.0 m`, max dip `-7.9 m`).
   - Span 2 (`p2`): median **`1.9 m` below** rabbit (`mean 2.5 m`, one `-15.8 m` swoop at `t = 3 s` down to `~63 m` AGL).
   - Span 3 (`p3`): median **`3.1 m` below** rabbit (`mean 2.9 m`, starting `-22 m` below `randomA`'s elevated start point).
   - Identical to Flight 4 (`dz med = +2.22 m` below rabbit) — combination of slight nose-down trim (`servo diff/2 = -44 µs` vs sim `Cm_0 = +0.015`) and high-G banked-turn altitude sag.
2. **Absolute AGL safety:** All 3 spans engaged at `78.5–83.7 m` AGL (`floor = 48.5–53.7 m`), minimum AUTOC AGL was **`63.2 m`** (`BaroAlt 58.6 m`) — visually lower during the Span 2 `t = 3 s` swoop, with `≥ 14 m` margin above the virtual floor and zero floor exits.
