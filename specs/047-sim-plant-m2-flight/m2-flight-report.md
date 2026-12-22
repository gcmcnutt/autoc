# Flight 6 Report — First Real-Air Virtual-Target M2 Pursuit Flight (`2026-12-22`)

**Feature:** `047-sim-plant-m2-flight` (`T043`, `SC-006`)  
**Aircraft:** Article 1 (`MATEKF722MINI`, INAV `8.0.0 e681e629`, `046` calmed flight config) + Xiao `xiaoblesense_m2_sim`  
**Policy:** `047-m2-perfect g800` (`70→32→16r→3`, `3,107` weights, `PERFECT` synthetic camera, `1.26 mm` circular `73.5°` optic)  
**Identity:** `weight_id = 3564e05c53a87d71` · `firmware_id = bde1a5669571cfdf` · `source_library_id = 671333fbda4b0b22` (`047-m1-v2 g800` `294`-scenario `.srctraj.zst`)  
**Conditions:** Field wind `320° @ 5G9 kt` (`2.6–4.6 m/s`), `49 °F` (`9.4 °C`), 3S LiPo (`12.57 V → 11.34 V`, min `10.56 V`)  
**Artifacts:** `flight-results/flight-20261222/flight_log_2026-12-22_flight_001.bin` (`288,752 B`, Flight Log v9, `70`-in), `flight-results/flight-20261222/blackbox_log_2026-12-22.TXT` (`1.57 MB`, `59.8 Hz`)

---

## Executive Verdict — **SC-006 PASSED**

The first real-air autonomous M2 pursuit sortie — flying purely off onboard synthetic wingtip-beacon bearings (`70` inputs, zero privileged 3D target position/distance inputs) against Flash-embedded `047-m1-v2` virtual target trajectories — succeeded across **3/3 engaged spans** (`1,127` ticks, `56.2 s` total autonomous pursuit):

- **Reliability & Loop Health:** `0` overruns, `0` resyncs, `0` dropped ticks, `0` sequence gaps, `0` NaNs, `0` failsafes, `0` virtual hull contacts (`< 1.0 m`, closest pass `2.72 m`).
- **Onboard CPU/Pipeline Headroom:** `dwtEvalCycles = 48,741` (`0.76 ms` @ 64 MHz for unrolled `70→32→16r→3` forward pass); full tick `eval = 1.0 / 1.4 / 8.2 ms` (unpack + synthetic camera + airframe occlusion + ring + gather + NN), `total = 13.4 / 21.5 / 33.4 ms` (~57% headroom under the 50 ms 20 Hz budget).
- **LOITER → AUTOC Wind Latch:** Latched fresh (`flags = 0x07`) on all 3 spans, converging cleanly onto the reported `320° @ 5G9 kt` wind (`3.5 kt @ 326°`, `6.3 kt @ 334°`, `6.4 kt @ 300°`).
- **Self-Contained v9 Replay:** `build/renderer -i autoc-tracker.ini -x` loaded all `3,231` states (`1,127` ticks, `3` spans) and rendered the chase + virtual-target craft ribbon, live FPV camera-POV HUD (exact logged beacon bearings/CEP, circular vignette, parallax locus, airframe occlusion hatch), and `'d'` 3D FOV dome with zero S3 lookups (requiring `-i <tracker.ini>` until v10 log header embeds camera/beacon metadata).

---

## Per-Span Pursuit, Dynamics & Sim-to-Real Comparison

| Metric | Span 1 (`p0` Straight, `sc=11`) | Span 2 (`p2` Fig-8, `sc=101`) | Span 3 (`p4` Split-S, `sc=216`) |
|---|---:|---:|---:|
| **Ticks / Duration** | `305 / 307` (`15.20 s`) | **`380 / 380`** (`18.94 s`) | **`442 / 442`** (`22.04 s`) |
| **Termination** | Pilot RC9 (`99.3%` complete) | `PATH COMPLETE` | `PATH COMPLETE` |
| **Wind Latch (`LOITER→AUTOC`)** | `1.80 m/s` (`3.5 kt`) from `326°` | `3.25 m/s` (`6.3 kt`) from `334°` | `3.27 m/s` (`6.4 kt`) from `300°` |
| **Engage Heading Δ / Init Range** | `+23°` / `8.1 m` (`dZ = −7.1 m`) | `−21°` / `10.3 m` (`dZ = −0.3 m`) | `+42°` / `4.2 m` (`dZ = −0.9 m`) |
| **Both-Beacon Visibility (Real / Sim)** | **83.9%** / `78.8%` | **83.4%** / `98.4%` | **93.7%** / `88.5%` |
| **Worst Blind Gap (Real / Sim)** | `2.05 s` / `1.80 s` | `1.70 s` / `0.20 s` | **`1.40 s`** / `2.15 s` |
| **Median Bearing Error `|az|` / `|el|`** | `13.7°` / `14.2°` | `8.8°` / `13.7°` | **`7.1°`** / **`7.1°`** |
| **3D Range p25 / med / p75 (min–max)** | `7.0` / **10.1** / `17.1 m` (`4.67–21.0 m`) | `10.1` / **13.7** / `24.5 m` (`2.72–41.4 m`) | `12.6` / **16.7** / `21.9 m` (`4.23–31.6 m`) |
| **3D Range med (Sim `g800`)** | `10.8 m` | `6.9 m` | `10.4 m` |
| **Time `≤ 10 m` / `≤ 15 m` / `≤ 20 m`** | **49.8%** / `63.3%` / **96.4%** | `24.7%` / `57.4%` / `65.8%` | `11.5%` / `40.7%` / `59.7%` |
| **Trail `along` med (neg = behind)** | `−5.9 m` | `−9.6 m` | `−13.4 m` |
| **Vertical `dZ` med (`+` = chase lower)** | `−0.9 m` | `+1.1 m` | `+3.0 m` |
| **Virtual Hull Contact (`< 1.0 m`)** | **0** | **0** | **0** |
| **INAV BB `p23` (2–3 Hz pitch)** | `34.2 °/s` *(Xiao `35.2`; 0–4 s `18.8`, 4 s+ `49.5`)* | **`15.9 °/s`** *(Xiao `16.8`)* | **`11.2 °/s`** *(Xiao `10.8`)* |
| **INAV BB `r35` (3–5 Hz roll)** | `30.4 °/s` *(Xiao `32.2`)* | **`20.6 °/s`** *(Xiao `23.6`)* | **`22.2 °/s`** *(Xiao `22.3`)* |
| **Pre-Engage LOITER `p23` / `r35`** | `1.0` / `2.5 °/s` | `0.6` / `1.6 °/s` | `0.4` / `1.4 °/s` |
| **Command Slew `dPt` / `dRl` (Real / Sim)** | `0.119 / 0.171` vs `0.143 / 0.183` | `0.140 / 0.178` vs `0.099 / 0.154` | `0.118 / 0.172` vs `0.123 / 0.140` |
| **Pitch / Roll Cap (`≥ 0.95`)** | `0.0%` / `0.0%` | `0.0%` / `0.0%` | `0.0%` / `0.0%` |
| **Throttle Mean / Idle Chops (`< −0.5`)** | `+0.58` / `12` | `+0.75` / **`0`** | `+0.77` / `7` |
| **`vAir_est` med / G-load med (max)** | `17.2 m/s` / `2.95g` (`7.08g`) | `18.5 m/s` / `2.58g` (`7.65g`) | `17.3 m/s` / `1.65g` (`7.30g`) |
| **Loop `fetch / eval / send / total` avg (max)** | `14.0 / 1.4 / 6.1 / 21.5 ms` (`33.0 ms`) | `13.9 / 1.3 / 6.2 / 21.4 ms` (`32.8 ms`) | `14.3 / 1.4 / 6.1 / 21.8 ms` (`33.4 ms`) |
| **Min Arena Wall Margin** | `26.0 m` | `29.8 m` | `21.5 m` |

---

## Key Observations & Diagnostics

1. **Zero-shot sim-to-real transfer on turning 3D targets (`Span 2` & `Span 3`):**
   - **Span 3 (`HighPerchSplitS`, `sc=216`)** outperformed sim on both visibility (`93.7%` vs `88.5%`) and worst blind gap (`1.40 s` vs `2.15 s`), holding `7.1°` median azimuth/elevation bearing error across a full 22-second 3D Split-S at **`p23 = 11.2 °/s`** (calmer than M1 Flight 5's `14.1–15.9 °/s`) and **`r35 = 22.2 °/s`**.
   - **Span 2 (`HorizontalFigureEight`, `sc=101`)** completed all `380/380` ticks with `0` idle chops and `p23 = 15.9 °/s`, `r35 = 20.6 °/s`. At `t = 3.7–4.2 s` during initial reacquisition, Article 1 pulled a clean `7.65 g` 180° hairpin reversal (`vel_E: −8.6 → +18.4 m/s` in `0.5 s`; brief GPS/IMU velocity-estimator dip to `3.3 m/s` at the reversal apex, immediately recovering to `17.6 m/s` with zero stall) and closed to `2.72 m` min range.
   - Wider median ranges on Spans 2–3 (`13.7 m` / `16.7 m` vs `6.9 m` / `10.4 m` in sim) reflect the expected virtual-target crosswind mismatch: the real aircraft flew in `6.3–6.4 kt` (`3.25 m/s`) wind while the embedded virtual targets were selected from calm `0.61–0.76 m/s` trajectories, plus non-zero LOITER engage offsets (`−21°` / `+42°`).
2. **Why Span 1 (`StraightAndLevel`, `sc=11`) had higher `p23 = 34.2 °/s` (vs `15.9 / 11.2 °/s` on Spans 2–3):**
   - Not an inner-loop PIO (`ptCap = 0.0%`, LOITER `p23 = 1.0 °/s`, and `p23` was `18.8 °/s` in the first 4 s before rising to `49.5 °/s` once closed inside `5–8 m`).
   - Because `sc=11` flies straight at `~13.5 m/s` while Article 1 naturally cruises at `17.2–20.9 m/s`, once Article 1 closed inside `5–10 m` (`96.4%` of Span 1 stayed `≤ 20 m`, `49.8% ≤ 10 m`!), the policy had to actively pump pitch (`q: −100 ↔ +160 °/s`, `12` throttle chops) to bleed excess speed without overshooting the slower straight-line target.
3. **Pipeline, Battery & Safety Validation:**
   - Every hardware safety layer verified in real air: `0` overruns/drops (`maxLate = 25–27 ms`, `dwtEvalCycles = 48,741` = `0.76 ms`), `0%` pitch/roll saturation, `≥ 21.5 m` arena margin, 3S battery healthy (`12.57 V → 11.34 V`, min `10.56 V`), clean RC9 manual recovery (Span 1), clean `PATH COMPLETE` stop-frame handoff (Spans 2 & 3), and exact blackbox-to-Xiao spectral parity (`34.2/15.9/11.2 °/s` vs `35.2/16.8/10.8 °/s`).

## Self-Contained Replay & Decode Commands

```bash
python3 src/analytics/flightlog_decode.py flight-results/flight-20261222/flight_log_2026-12-22_flight_001.bin -o flight-results/flight-20261222/flight_001.csv
./build/renderer -i autoc-tracker.ini -x flight-results/flight-20261222/flight_log_2026-12-22_flight_001.bin
```
