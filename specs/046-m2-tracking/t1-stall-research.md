# 046-t1 M2 Stall & Historical Plateau Research

**Date:** 2026-12-08  
**Subject:** Forensic diagnosis of `autoc-046-t1-m2-perfect` (stopped at Gen 286, frozen at `-11,218.3` since Gen 193 / `-11,034.7` since Gen 105) synthesized with the full historical M2 record (`030` → `041`), plus the four fixes implemented for `autoc-046-t2-m2-perfect`.

---

## 1. Historical M2 Plateau Table (`030` → `046-t1`)

All prior M2 runs (`030–040`) used pop `5000`, `294` scenarios (`6` aeroStandard paths × `49` winds), `TrailDistance = 3.048 m`, `FitDistScaleBehind = 7.0`, `FitStreakThreshold = 0.5`, `FitStreakMultiplierMax = 5.0`, `CrashHull = 1.0 m` (`p=0.10`). `030–035` ran at 10 Hz; `037–046` at 20 Hz with honest servo v2 and `{800,400,200,100,50,0}` ms lags.

| Run (gens) | Ramp / `oobW` / `posSig` / `camSig` | Gen 1 `best / avg` | Peak `best` (`end avg`) | `sig` | `avgRngMed` | `pctInStreak` | `avgVis` (`maxLost`) | Crashes (hull/OOB) | Key Finding / What Capped It |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| **030 postdiag2** (542, 10 Hz) | `40 / 0 / 0 / 0` | — | `-17,060` | — | `~19 m` | *`0.07` ramp* | `0.70` (`9 s`) | `~14` total | No span/range proxy; `postdiag3` (`32r`) scored worse (`-16,382`), falsifying recurrent capacity. |
| **032 phase-1** (800, 10 Hz) | `40 / 0 / 0 / 0` | — | **`-21,483`** | — | **`12.0 m`** | *`0.158` ramp* | `0.757` | ~15 / 2 | Adding `span+tilt` gave 2.25× lift, but **kamikaze hull attractor** (`62%` hull penetration). |
| **034 t7** (251, 10 Hz) | `40 / 0 / 0 / 0` | — | `-17,766` | — | `14.6 m` | `10.9%` | `0.773` (`9 s`) | 9 / 7 | Hull strikes escalated (peaked 21) chasing sharper `origm1` source. |
| **037 t11** (604, 20 Hz) | `40 / 0 / 0 / 0` | — | `-18,011` | — | `13.6 m` | `12.2%` | `0.765` (`10.2 s`) | **23** / 8 | Clean 20 Hz baseline; hull strikes grew 4→23. |
| **037 t12** (774) | `40 / 0 / 0 / 0` | — | `-14,634` | — | `16.1 m` | `7.6%` | `0.743` (`8.5 s`) | 0 / 22 | Harsh `0.5^K` hull penalty killed hull strikes but displaced crashes to OOB and caused 3.5× raggedness. |
| **037 t13** (14) | `40 / 2* / 0 / 0` | — | `-2,005` | — | `40.0 m` | `3.5%` | `0.300` | 0 / 82 | Unramped linear-clamp OOB penalty collapsed Gen-1 population (`avg = -0.78`). |
| **037 t14** (300) | `40 / 2 / 0 / 0` | — | `-12,821` | — | `18.9 m` | `7.3%` | `0.722` (`9.2 s`) | 0 / 15 | Ramped `0.75^(K·s) × exp(-2·s·K_oob/N)` — safe, parked on shelf (`t15` `0.3` threshold proved reward shaping exhausted). |
| **038 t4** (307) | `40 / 2 / 0 / 0` | `-5,136 / -3,393` | `-14,033` (`-6,362`) | `0.143` | `16.8 m` | `8.4%` | `0.730` (`8.0 s`) | 0 / 3 | Added `inward_body` + `tSee`; same shelf. |
| **038 t6** (344) | `40 / 2 / 0 / 0` | `-5,137 / -3,485` | `-14,089` (`-6,006`) | `0.146` | `17.4 m` | `7.2%` | `0.716` (`8.0 s`) | 0 / 8 | Added passive span predictor (`out[3..6]`); predictor uncalibrated (`r² ≤ 0.06%`) and stole 1/3 lexicase pool. |
| **038 t7** (193) | `40 / 2 / 0 / 0` | `-5,184 / -3,481` | `-13,474` (`-5,721`) | `0.157` | `18.3 m` | `8.1%` | `0.712` (`8.5 s`) | 0 / 9 | Shared M1 source seed + `Ramp=40`: cut early crashes `59%→14.6%`, same shelf. |
| **038 t8** (240) | **`0`** `/ 2 / 0 / 0` | `-3,022 / -424` | `-13,067` (`-2,274`) | `0.143` | `17.4 m` | `7.4%` | `0.770` (`6.6 s`) | 0 / 4 | `Ramp=0` matched M1 wind from Gen 1, **silently un-ramped crash penalties**, cut pop `avg` `2.6×`; same shelf. |
| **038 t9** (430) | `0 / 2 / 0 / 0` | `-3,307 / -418` | `-13,949` (`-2,622`) | `0.137` | `16.9 m` | `7.5%` | `0.795` (`6.7 s`) | 0 / 1 | Equidistant angular NDC; same shelf. |
| **040 t1** (800) | `0 / 2 / 0 / 0` | `-1,948 / -419` | `-15,048` (`-2,017`) | `0.116` | `15.1 m` | `8.0%` | `0.789` (`6.0 s`) | 0 / 2 | Full honest camera (`0.375°/px`, `5 px` = 23.6 m, SNR, acq, occlusion) — no performance loss. |
| **040 t4** (800) | `0 / 2 / 0 / 4°` | `-1,223 / -334` | `-14,663` (`-2,260`) | `0.138` | **`14.7 m`** | `7.4%` | **`0.817`** (`6.6 s`) | 0 / 3 | **±10° camera variation cost 0%** on both train and novel T085 eval (`t2`/`t3` voided by mount-inside-wing bug `7ba6b11`). |
| **046 t1** (286) | **`0 / 10 / 10 m / 4°`** | **`-11.3 / -0.064`** | **`-11,218`** (`-1,141`) | **`0.169`** | `17.0 m` | **`3.2%`** | `0.740` (`7.1 s`) | 0 / 1 | **Stalled since Gen 105**; `w_rms = 0.722`; zero throttle-vs-range control (details below). |

**Why the entire `032–040` series plateaued at `14–17 m` / `7.4–8.4%` streak:**
1. **`beacon_pair_span` was never rescaled after 041's input-conditioning discovery (P2-8):** raw radians sit in the quiet band (`std ≈ 0.03–0.04`, `15×` quieter than CEP / `inward_body`) with `14.7×` `1/r` compression across `5–70 m`.
2. **`span_rate` was ungated across `0 ↔ valid` transitions**, flooding the closing-rate channel with massive fake impulses.
3. **`038-t6` through `040-t4` carried the dead passive predictor head (`out[3..6]`)**, stealing 1/3 of lexicase selection pressure on pure noise (already retired in 046 Layout v5).

---

## 2. Physical Feasibility of `045-t3` M1 Source Paths (`gen9200.srctraj.zst`)

Measured across all `166,607` ticks of `gen9200.srctraj.zst` (294 scenarios, `045-t3 g800`):
- **Target airspeed:** median **`14.68 m/s`**, mean `15.00 m/s`, `p10–p90 = 10.3–20.2 m/s` (chase cruises comfortably at `13.6–22.2 m/s`).
- **Target lateral G & turn rate:** median **`1.13 g`** (`p90 = 3.33 g`, `p95 = 4.03 g`); median turn rate **`46.5 °/s`** (`p90 = 120 °/s`).
- **Target arena clearance:** radial wall margin `min = 4.23 m` (median `39.9 m`); altitude margin `min = 5.19 m` (median `29.3 m`).
- **Oracle ceiling on S2B (`FitDistScaleBehind = 5.0`, `FitGoalAlong = -3.0`, `DecayRatio = 4.0`):**
  - Peak `3 m` behind (`mult = 5×`): `~-368k`.
  - Modest realistic `5–7 m` behind (`stpPt ≈ 0.55–0.75`, `mult ≈ 2.5–3.5×`): **`-115k to -180k`** (`25–45%` streak).
  - Scoring `046-t1 g277`'s exact trajectory on `040`'s surface (`sb=7, trail=3.05, decay=1`) gives `-12,852` vs `-11,607` raw on S2B (`1.11×` surface ratio) — proving `046-t1`'s deficit is genuinely behavioral.
- **Conclusion:** The `045-t3` source paths are 100% physically feasible and well-centered in the arena.

---

## 3. Forensic Diagnosis of `046-t1` Gen 277 (`166,607` Ticks)

### 3.1 Zero Throttle-vs-Range Control
Gen 277 chase holds the **exact same throttle and airspeed at every range** (`+2.4 m/s` faster than the `15.0 m/s` target), orbiting wide at `17.0 m` median range with `mult = 1.00` on `95%` of all ticks:

| Range bin | Tick share | `mean_stp` | `mean_mult` | `mean_thr` | Chase airspeed |
|---|---:|---:|---:|---:|---:|
| `[0, 5) m` | `3.8%` | `0.399` | `1.13` | `+0.709` | `17.2 m/s` |
| `[5, 10) m` | `17.0%` | `0.309` | `1.04` | `+0.730` | `17.3 m/s` |
| `[10, 15) m` | `21.4%` | `0.159` | `1.00` | `+0.726` | `17.4 m/s` |
| `[15, 20) m` | `19.4%` | `0.085` | `1.00` | `+0.718` | `17.3 m/s` |
| `[25, 30) m` | `10.4%` | `0.034` | `1.00` | `+0.720` | `17.5 m/s` |

### 3.2 Four Stacked Root Causes
1. **Unramped `OobCrashPenaltyWeight = 10.0` × `VariationRampStep = 0` (Evolution Killer):**
   - `applyCrashPenalty()` ([autoc.cc:332](../../src/autoc.cc)) scales OOB and hull penalties by `computeVariationScale()`. In M1 (`autoc.ini`), `VariationRampStep = 40` starts `scale = 0.0` so Gen 1 sees zero OOB nuke.
   - In `046-t1`, `VariationRampStep = 0` forced `scale = 1.0` from Gen 1: fresh random NNs were hit with `exp(-10) = 0.000045` (`Gen 1 best = -11.3, avg = -0.064` vs `040-t4`'s `-1,223 / -334` and `045-t3`'s `-3,122 / -955`).
   - Through Gen 286, `avg` stayed stuck `10×` below `best` (`-1,141` vs `-11,218`), `bestSigma` froze at `0.1689`, and `w_rms` climbed to `0.722` (vs `0.41 → 0.22` in `045-t3`).
   - Why `VariationRampStep = 0` had originally been chosen in `038-t8`: `applyVariationScale()` scaled `meta.windDirectionOffset *= scale` alongside entry offsets, which broke wind parity with the full-scale M1 source.
2. **Range-Sensor Blackout (`SeparationMinResolvablePx = 5.0` on `0.548°/px` Lens + Unscaled Raw Radians):**
   - `5.0 px` was chosen for `0.304°/px` (`29.1 m` reach); on the wider `1.26 mm` lens (`0.548°/px`), `5.0 px` cuts off `span` at **`16.1 m`** — right inside `avgRngMed = 17.0 m` (`20.1 m` in `6–8 m/s` wind!).
   - On Gen 277, **`span == 0` on `68.7%` of all ticks (`56.8%` of both-visible ticks!)**. In `PERFECT` mode `CEP = 0.024` is constant, so targets at `17 m` and `40 m` look identical in both `span` and `CEP`.
   - Even inside `16.1 m`, raw `span` had `std = 0.043` (`15×` quieter than `CEP`/`bClR`/`inward_body`), layer-1 weight norm `0.81×` (ignored by ES).
3. **`span_rate` Spike Poisoning (`evaluator.cc:729`):**
   - `(history.span[5] - history.span[4]) / 0.05` had no gating on `0 ↔ valid` transitions.
   - Across `166,607` ticks: **95.0% of all `|dspn| > 2.0` (`952 / 1,002`)** and **94.5% of `|dspn| > 1.0` (`3,845 / 4,070`)** were fake `0 ↔ valid` impulses (`std = 1.580`, `max = -27.32 rad/s`), drowning real valid-to-valid closing rate (`std = 0.214`) by **`7.4×`**. Overall correlation with true physical `-r'/r` was only **`r = +0.079`**.
4. **Full-Scale Entry Position Dither from Gen 1 (`EntryPositionRadiusSigma = 10 m`, `AltSigma = 5 m`):**
   - At `scale = 1.0` from tick 0, **`120 / 294` (`40.8%`) of scenarios started BLIND at tick 0** and **`64 / 294` (`21.8%`) started AHEAD of the target** (`along` up to `+19.6 m`).
   - Across the 294 scenarios, **`windMps` was the #1 performance correlate (`r = +0.460` with `medRng`, `r = -0.399` with `score/tk`)** because high wind creates large target groundspeed swings (`7–23 m/s`) that push a fixed-throttle chase past `16.1 m` where `span` dies. **`camYaw/camPit/camRol` (`±10°`) had near-zero correlation (`r = -0.095..+0.076`)**, confirming `040-t4`.

---

## 4. Fixes Implemented for `046-t2`

1. **Wind-Pinned Variation Ramp (`scenario_meta_apply.h`, `inputdev_autoc.cpp`, `autoc-tracker.ini`):**
   - Added `bool rampWind = true` to `applyVariationScale()`. When `Mode::TRACKER && trackerChaseUseSourceWind`, `makePerEvalMeta()` passes `rampWind = false` so `windDirectionOffset` (and the shared M1 wind/gust/thermal seed) stays pinned at **`scale = 1.0`** from Gen 1 — exact physical airspace parity with M1.
   - Re-enabled **`VariationRampStep = 40`** (20 steps over 800 gens, matching `autoc.ini`): craft and camera stay unramped at `1.0`, while chase's independent entry pose/position dither (`10 m / 5 m / 18° / 30°`) and crash penalties (`OobCrashPenaltyWeight = 10.0`, `HullCrashPenaltyFactor = 0.75`) ramp smoothly `0 → 1`.
2. **Log-Span & Gated 200 ms Fractional Closing-Rate Encoders (`derived_features.h`, `evaluator.cc`):**
   - `history.span[]` stays in physical great-circle radians (`perceivedInEnvelope()` untouched).
   - `encode_log_span(span_rad)`: `0.0f` when unavailable (`span <= 0`), else `log10(max(span_rad, 0.010) / 0.010)`. Uniform `-0.301` per range doubling (`40 m → +0.29`, `20 m → +0.59`, `10 m → +0.89`, `5 m → +1.19`, `3 m → +1.41`, `1 m → +1.87`); empirical Gen-277 `std = 0.359`, `p95|x| = 1.01`.
   - `encode_log_span_rate(span_hist, lags_msec)`: `tanh(d(ln span)/dt / 2.0)` preferring the `200 ms` lag (`slot 2 → 5`, fallback `100 ms` / `50 ms` immediately after lock) to average 1-px quantization jitter at `2–5 px`, returning **strict `0.0f`** across any `0 ↔ valid` gating transition. Empirical Gen-277 `std = 0.321`, `p95|x| = 0.730`, correlation with true `-r'/r` jumped **`+0.079 → +0.381` (~4.8×)**.
3. **`SeparationMinResolvablePx = 2.0` (`autoc-tracker.ini`):**
   - Strictly above `SharedElementPx = 1.5 px` (two distinct blobs); extends `span` reach on the `1.26 mm` (`0.548°/px`) lens from `16.1 m` to **`40.4 m`**, lifting live `span` coverage from `43.2%` to **`92.9%` of both-visible ticks** (`67.3%` of all ticks).
4. **Zero-Behavior-Change M2 Perf Optimizations:**
   - Pre-build `TickRuleConfig` + `applyCameraVariation()` once per scenario in `CrrcsimTrackerHelper::initScenario()`.
   - Skip redundant `computeSignal()` / `std::log10()` inside `projectBeacon()` when `skip_emission_gate == true` (`PERFECT` signal mode).
   - Skip unused world-frame camera-pose quaternion math in `CrrcsimTrackerHelper::projectAndShiftHistory()` when `evalData.liteResults == true`.
