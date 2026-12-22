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

---

## 5. Follow-Up Finding (`046-t3` Gen 201–206): Wind Sensitivity, Groundspeed `vel`, and Crosswind Crab

Forensic analysis of `autoc-046-t3-m2-perfect` Gen 201–206 (`tracking_by_wind.png`, `0.0–7.9 m/s` realized wind) vs M1 baseline `045-t3` g800:

* **Overall wind slope:** M2 tracking score/step drops **`2.15×`** from `0–2 m/s` to `6+ m/s` (`0.139 → 0.115 → 0.092 → 0.065`; `pctInStreak 11.0% → 4.2%`). For reference, M1 `045-t3` g800 (with full 3D target state) already drops **`1.80×`** across the same bins (`0.85 → 0.80 → 0.53 → 0.47`).
* **Tick-level split on `046-t3` Gen 201 (`wind ≥ 4.5 m/s`, all 294 scenarios) by instantaneous wind along target track:**

| Regime (`wind ≥ 4.5 m/s`) | `stpPt` | `vis%` | `along` | `lat` | `vT_air` | `vC_air` | `thrCmd` | `crabT` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Tailwind (`w_along > +3 m/s`) | 0.188 | 78.1% | -4.01 m | 11.49 m | 12.49 m/s | 15.15 m/s | +0.654 | 20.3° |
| Crosswind (`\|w_along\| ≤ 3 m/s`) | 0.149 | 83.7% | -10.45 m | **13.94 m** | 15.68 m/s | 15.67 m/s | +0.585 | **24.8°** |
| Headwind (`w_along < -3 m/s`) | **0.097** | 91.2% | **-18.74 m** | 12.60 m | **19.20 m/s** | **16.00 m/s** | **+0.515** | 10.0° |

### Root Causes & Future-Work Notes

1. **`vel` Input Is GPS Groundspeed — No Airspeed or Wind-Direction Estimator:**
   - The `AIRSPEED` (`vel`) NN input (`include/autoc/nn/nn_inputs.h`, `src/nn/evaluator.cc:483`) reads `state.getRelVel() / 13.0`, which is **groundspeed magnitude** (`corr(vel, v_gnd) = 1.000`, `corr(vel, v_air) = 0.648`), matching real-hardware xiao/INAV (no pitot tube).
   - Chase has **no airspeed sensor, no ground-track course vector, and no wind-direction/wind-speed estimator** mixed into its inputs.
   - Because M1 target tracks ground-paced paths, it pushes to **`19.2 m/s` airspeed** into strong headwinds (`vT_gnd ≈ 13.9 m/s`). At Gen 201, chase still has `corr(thrCmd, v_gnd) = +0.241` — so when headwind cuts groundspeed, chase eases throttle (`+0.515` vs `+0.654` tailwind), stays near `16.0 m/s` airspeed, and drops back to `along = -18.7 m`.
2. **Crosswind Crab & Parallax vs Ground-Velocity Scoring Cone:**
   - By Galilean invariance in steady wind, pure boresight pursuit (`blX0 ≈ 0`) settles behind the target's **air-relative tail** (`-v_T,air`), whereas `computeTrailRabbit()` (`include/autoc/eval/trail_rabbit.h`, `src/eval/tracker_stepper.cc`) aligns the `-3 m` scoring cone with **ground velocity** (`v_T,gnd`).
   - In `6+ m/s` crosswind the target crabs `20–25°` into the wind, shifting the ground-velocity pocket `20–25°` off the target's air-tail (`lat = rng · sin(25°)`). At `< 8 m` range and `|crab| > 15°`, Gen 201 only holds `-4.1°` signed `blX0` offset (`lat` peaks at `13.94 m`).
   - In close pursuit without a wind estimator, a vision tracker must infer any needed crab/lead purely from **visual bearing-drift / parallax cues** on the target over its history window.
3. **Candidate Follow-Ups (Evaluate After `046-t3` Reaches Gen 800):**
   - Re-measure the headwind/crosswind/tailwind table at Gen 400–800 to see how much of the headwind throttle deficit and parallax-driven crab lead `046-t3` closes on its own.
   - Evaluate whether real-world-aligned M2 scoring should orient the trailing cone along **target air-relative velocity / fuselage tail** rather than ground velocity.
   - Evaluate whether a hardware-available **heading-vs-COG (crab) or wind-direction cue** (derivable from INAV GPS velocity vector + AHRS heading, without a pitot) is worth testing if `046-t3` still leaves significant wind performance on the table at convergence.

---

## 6. Overnight `046-t3` Wrap-Up (Stopped Cleanly at Gen 476, 2026-12-09)

`autoc-046-t3-m2-perfect` ran 23h56m to **Gen 476** (`scale = 0.58`, `Best = -16,105.8`, `sigma = 0.115`, `pctInStreak = 8.9%`, `rotRatio = 2.34`, `ctrlEffort = 121,716`, **`0/294` OOB crashes**, `1/294` `HullStrike`) before clean stop for Phase 5B generic fixes:

1. **Speed-Matching & Wind Breakthrough:** By Gen 453, chase learned monotonic throttle-vs-range (`<6 m: +0.225 / 14.5 m/s` → `>35 m: +0.927 / 19.2 m/s`), `corr(spn0, thrCmd) = -0.420`, `corr(dspn, thrCmd) = -0.219`, `corr(tltS, rollCmd) = +0.320`, and flipped the headwind throttle sign (`+0.707` headwind / `18.3 m/s` airspeed > `+0.648` tailwind), narrowing the `0–2 / 6+ m/s` wind gap to **`1.61×`** (`0.134 → 0.083`, beating M1's `1.80×`). Median range fell to **`13.0 m`** (`p10 = 5.9 m`), riding `+2.1 m` below target (clearing wing/nose occlusion to `<0.9%` of ticks).
2. **Spawn-Inside-Hull Root Cause (`scenario_meta_apply.h:115-129`):**
   - `computeTrackerChaseSpawnOffsets()` anchored chase only `4.5 m` behind `targetPos0` (`1.5 × FitGoalAlong`) and added `EntryPositionRadiusSigma = 10.0 m` isotropic dither with **no minimum-separation exclusion sphere**.
   - At Gen 453 (`scale = 0.58`), `5/294` scenarios spawned `< 2.0 m` from target; the **sole crash** (`sc=31`, `HullStrike`, `steps=0`) literally spawned at **`rng0 = 0.65 m`** inside the `1.0 m` `CrashHullRadius` (`sc=47` at `1.39 m` and `sc=228` at `1.31 m` logged 14 more hull ticks at `0.25–0.30 s` = `21%` of all hull ticks).
   - **Fix (Phase 5B):** Anchor chase further behind target and enforce an explicit minimum-separation push-out (`≥ 5.0 m` from `targetPos0`, behind target) before the arena clamp.
3. **Input Conditioning Outliers (`input_investment.png` + Flight 2 Blackbox):**
   - `ACCEL_X` (`sim std = 0.072`, Flight 2 blackbox `std = 0.487 g`, `p95|x| = 1.134 g`) grew the **highest** first-layer weight norm (`1.16–1.30×`) fighting `acZ`'s `÷ 8.0 g` divisor → rescale `acX` (`÷ 2.0 g`).
   - `ACCEL_Y` (`sim std = 0.018`, only `LOW_STD` slot; Flight 2 blackbox `std = 0.128 g`) — noisy/tiny lateral accel.
   - `DIST_TO_BOUNDARY` (`dBnd`, `sim mean = 0.983`, `std = 0.037`) pinned near `1.0` → zero-when-safe warning (`exp(-d/25 m)`).
   - `BOUNDARY_CLOSURE_RATE` (`bClR`, `sim std = 0.776`) `2×` louder than span/gyro/accel_z → rescale (`÷ 26.0 m/s` or `tanh`).
4. **INAV Wind/Airspeed Estimator Audit (Real Flight 2 Blackbox Check):**
   - INAV `getAirspeedEstimate()` (`pitotmeter.c:298`) is **pitot-only**.
   - INAV `wind_estimator.c` (Premerlani 3D fuselage-vs-GPS, `estimatedWind[3]`, `0.98/0.02` LPF) assumes constant airspeed & zero AoA change, with horizontal-only `theta` (`atan2`). On our actual **calm-day** Flight 2 aerobatic blackbox (`flight-20261208`), `wind[2]` (vertical) drifted to **`+2.44 m/s` median / `+6.82 m/s` peak** (nose-up AoA artifact!) and horizontal wind drifted to **`3.64 m/s`** during aerobatics.
   - Therefore raw INAV `wind_estimator.c` is **cruise/level-turn only** — all-attitude aerobatic airspeed requires either (a) a real **I2C pitot** (native INAV `USE_PITOT`, instant all-attitude dynamic pressure), or (b) a **level-gated horizontal-only** wind estimate (`wind_z = 0`, frozen during aerobatics, subtracted from 3D `nav->vel`).
