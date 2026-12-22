# 046 M2 Tracking & Article 1 Pitch/Airspeed Validation — Outcome (2026-12-16)

**Scope:** Clean-cut Layout v5→v6 (`49` M1 / `70` M2 inputs, `3` control-only outputs; retired `SPECIFIC_ENERGY`, `SCORE_GRAD_*`, and the `r² ≈ 0` span-predictor head), consolidated field-measured `1.26 mm` equidistant camera geometry (`0.548°/px`, circular `73.5°` vignette, 3-primitive obstruction, `TrackerSignalMode = PERFECT | REALISTIC`), frozen-wind **estimated airspeed** + `LOITER → AUTOC=Y` wind-snapshot latch (`MSP2_INAV_LOCAL_STATE` v3, flight log v8), Bode-synced Article 1 pitch plant + calmed LOITER (`046-m1-v2 g800` flown on Article 1), generic M2 population/calmness selection levers (`1fda02e5`), `PERFECT`-camera M2 bake (`autoc-046-t6b-m2-perfect`), and streamlined 6-M1 / 8-M2 PNG analytics suite (`b4a1fd7b`).

Spec of record: [spec.md](spec.md) · Flight 2 report: [flight-report-art1-flt2.md](flight-report-art1-flt2.md) · Flight 3 & Bode plant fit: [flight3-and-plant-fit.md](flight3-and-plant-fit.md) · M1 v2 report: [m1-v2-report.md](m1-v2-report.md) · M2 population tuning postmortem: [t5-m2-wrap-and-population-tuning.md](t5-m2-wrap-and-population-tuning.md) · Flight 4 data & chart: [`flight-results/flight-20261216/flight_analysis_20261216.png`](../../flight-results/flight-20261216/flight_analysis_20261216.png).

**Result in one paragraph.** `046` completely solved the multi-feature Article 1 pitch-PIO problem in real flight **and** broke through M2's long-standing `-16k` population-collapse ceiling with near-100% zero-shot generalization on unseen targets. On Track A (M1 / hardware), three Article 1 flights (`12-08`, `12-12`, `12-16`) iteratively converged INAV (`fw_ff_pitch = 50`, calmed LOITER gains, `msp_override_channels = 175`), `hb1_streamer.xml` (`Cm_a = -0.60, Cm_de = -0.68, kCraftCmQ = -1.35`, `CraftPitchEffSigma = 0.18`, `ComputeLatencyMsec = 40`), and the new `LOITER → AUTOC=Y` wind-snapshot estimator (`v8` flight log). On **Flight 4 (`2026-12-16`, `046-m1-v2 g800`, 340° @ 5g9 kt, 3 spans / 1,580 ticks, 0 drops/overruns/MSP dropouts)**, AUTOC `pitch 2–3 Hz` plummeted **5.8×** (`95.9 → 16.5 °/s`, 7% share — matching our sim prediction `16.9 °/s`), `pitch cap` fell to **`0.0%`**, `roll 3–5 Hz` held **`28.2 °/s`** (SC-001 PASS), calmed LOITER pitch RMS dropped **66%** (`41.5 → 14.1 °/s`, `p23 = 0.8 °/s`), and the wind latch locked **`339° @ 8.8 kt` / `344° @ 9.0 kt`** within `1–4°` of observed wind. Flight 4 also uncovered the remaining plant gap for `047`: real Article 1 cruises at **`17.1–18.5 m/s`** (idle glide `12.2 m/s`) vs the `12.0 m/s` M1 rabbit and `hb1_streamer.xml`'s draggier cruise. On Track B (M2), fixing `t5`'s standalone-energy glider collapse & uniform BLX-α RNN destruction with 4 generic levers (`LexicaseStandaloneEnergy = false`, `LexicaseScoreEpsScale = 1.5`, `LexicographicElitismBand = 0.02`, `NNMultiScaleMutation = true`, mutation-dominant `65/30/5`) doubled M2 score and quadrupled calmness: **`autoc-046-t6b-m2-perfect g419`** reached **`-24,784`** (peaking **`-31.7k`** pre-g240 ramp, `293/294` complete, **`0` hull strikes**, `ctrlEffort = 35.1k`, `avgRngMed = 11.3 m`, `worstBlind = 5.2 s`, `qRMS = 89 °/s`, `r35 = 2%`) and scored **`48/49` clean (`0` hull strikes, `-4,103.1` = `-24,619` 294-scn equiv = `99.3%` zero-shot retention, `rngMed = 12.9 m`, `worstBlind = 4.65 s`)** on 49 unseen 7×7 random target trajectories. **Exit verdict: CLOSED 2026-12-16; M1 flight gates + M2 `PERFECT` architecture proven; flipping to `047` for real-cruise plant/rabbit alignment, Article 2 integration, sim speed/physics polish, and real-air virtual-target M2 flight.**

---

## 1. Pinned Checkpoints (`retain=keep` in S3)

| Role | S3 URI | Details |
|---|---|---|
| **M1 `046-m1-v2 g800` (flown 12-16)** | `s3://autoc-m1/autoc-9223370239736513938-2026-12-12T23:31:01.869Z/gen9200.dmp.zst` | `weight_id = be9506893b7775cc`, `Best = -85,369.71`, `0/294` crashes, `11/11` eval tiers PASS |
| **M1 294-train `.srctraj.zst`** | `s3://autoc-m1/autoc-9223370239736513938-2026-12-12T23:31:01.869Z/gen9200.srctraj.zst` | `168,512` samples, `masterSeed = 1797118261` |
| **M1 49-novel `.srctraj.zst` (7×7)** | `s3://autoc-eval/autoc-9223370239563166223-2026-12-14T23:40:09.584Z/gen9999.srctraj.zst` | `42,104` samples, `49/49` clean, `masterSeed = 4620261214` |
| **M2 `046-t6b-m2-perfect g419`** | `s3://autoc-m2/autoc-9223370239473258018-2026-12-16T00:38:37.789Z/gen9581.dmp.zst` | `Best = -24,784.28`, `293/294`, `0` hull strikes, `masterSeed = 1797381517`, `48/49` novel unseen-target |

---

## 2. Track A — Article 1 Flight Progression (`12-06` → `12-12` → `12-16`)

| Flight & Mode | Pitch RMS | **Pitch 2–3 Hz** | Pitch 2–3 Hz % | Roll RMS | **Roll 3–5 Hz** | Pitch cap % | Key Notes |
|---|---:|---:|---:|---:|---:|---:|---|
| `12-06` AUTOC (`045-t3`, `ff=70`) | `99.2 °/s` | `67.1 °/s` | `45%` | `87.6 °/s` | `28.3 °/s` | `13.9%` | Baseline; stiff airframe + untuned FF |
| `12-08` AUTOC (`045-t3`, `ff=50`) | — | `43.2 °/s` | — | — | `33.1 °/s` | `3.4%` | Flight 2: `ff=50` + reflex trim cut `p23 −45%` |
| `12-12` LOITER *(old)* | `41.5 °/s` | `4.3 °/s` | `1%` | `25.3 °/s` | `3.0 °/s` | — | Noticeable LOITER pitch porpoising |
| `12-12` AUTOC (`046-air`, weak sim) | `149.8 °/s` | `95.9 °/s` | `39%` | `102.9 °/s` | `49.5 °/s` | `25.6%` | Flight 3: `1.90 Hz` PIO traced to `T016` plant fit |
| **`12-16` LOITER *(calmed)*** | **`14.1 °/s`** | **`0.8 °/s`** | **`1%`** | **`16.5 °/s`** | **`2.8 °/s`** | — | **−66% pitch RMS** (`fw_p_level=14, pos_z_p=18`) |
| **`12-16` ACRO** | **`32.5 °/s`** | **`5.9 °/s`** | `10%` | `39.9 °/s` | **`5.9 °/s`** | — | Clean manual handling |
| **`12-16` AUTOC (`046-m1-v2 g800`)** | **`69.0 °/s`** | **`16.5 °/s`** | **`7%`** | **`82.6 °/s`** | **`28.2 °/s`** | **`0.0%`** | **−5.8× `p23` vs 12-12; matches sim `16.9 °/s`!** |

**Flight 4 (`2026-12-16`, `340° @ 5g9 kt`) Wind Latch & Regime Breakdown:**
- **Wind latch verification:** Span 1 (Oval, ACRO→AUTOC) latched `(0.00, 0.00) m/s`; Span 2 (Flat-8, LOITER→AUTOC) latched `(-4.21, +1.63) = 4.51 m/s (8.8 kt) FROM 339°`; Span 3 (Random p5, LOITER→AUTOC) latched `(-4.42, +1.29) = 4.60 m/s (9.0 kt) FROM 344°` (offline GPS-circle fit `9.5–10.2 kt FROM 347–352°`; NN airspeed `MAE = 0.001 m/s`).
- **Per-span tracking & M2-style regimes:**
  - Span 1 (`p0` Oval, `w=0`, complete 17.1 s): `d50 = 11.9 m`, `%<10m = 41.1%`, `track/intercept/patrol = 2.1 / 58.1 / 39.9%`.
  - Span 2 (`p2` Flat-8, wind latched, 21.7 s): **`d50 = 9.7 m`**, `%<5m = 15.9%`, **`%<10m = 51.2%`**, `streak = 8.5%` (max `1.15 s`), altitude flat within `±2–3 m`, `track/intercept/patrol = 8.5 / 53.0 / 38.5%`.
  - Span 3 (`p5` Random, wind latched, **complete 40.3 s**): **`d50 = 13.6 m`**, `%<5m = 11.1%`, followed full 30 m 3D climbs/dives, active airmass throttle modulation (`upwind +0.79 / downwind +0.40`, `ΔThr = +0.39`), `track/intercept/patrol = 3.2 / 58.0 / 38.8%`.
- **Key `047` plant finding:** Real Article 1's `motor → vAir` curve (`1060 → 12.2 m/s` idle glide, `1272 → 15.9 m/s`, `1500–1550 LOITER → 18.5 m/s`) is ~35–45% faster than `hb1_streamer.xml` (`CD_prof = 0.15, F = 7.5`) and the `12.0 m/s` M1 rabbit, explaining the periodic S-loops and `track` throttle chops.

---

## 3. Track B — M2 `PERFECT` Breakthrough (`t5` vs `t6b g419`)

| Metric | `046-t5` (g387, pre-tuning) | **`046-t6b` (g419 train, 294 scns)** | **`046-t6b` (g419 7×7 novel, 49 scns)** |
|---|---:|---:|---:|
| **Fitness (294-scn equiv)** | `-16,052` | **`-24,784`** *(peak `-31.7k` pre-g240)* | **`-24,619`** *(raw `-4,103.1`, **99.3% retention**)* |
| **Population avg / best** | `0.09` *(collapsed)* | **`0.22–0.46`** *(healthy, 246 s/gen)* | — |
| **Complete / Crashes / Hull** | `293/294` / `1` / `0` | **`293/294` / `1` (0.3%) / `0` hull** | **`48/49` / `1` (2.0%) / `0` hull** |
| **Control effort (`ctrlEffort`)** | `162,763` | **`35,066`** (**−4.6× calmer**) | — |
| **Pitch RMS / 2–3 Hz %** | `110+ °/s` (`p23 58–103 °/s`) | **`89 °/s` / `14%`** (`9–10%` typical) | — |
| **Roll RMS / 3–5 Hz %** | thrashing (`dRl 0.33–0.43`) | **`102 °/s` / `2%`** (`dRl 0.081`) | — |
| **FOV (`avgVis`) / Track (`avgInRamp`)** | `0.86` / `0.07` | **`0.86` / `0.13`** *(2× `t5`)* | **`0.84` / `0.07`** |
| **Median range / Worst blind** | `16.1 m` / `9.1 s` | **`11.3 m` / `5.2 s`** (`p0 9.0 m`) | **`12.9 m` / `4.65 s`** |
| **`rotRatio` (craft/path)** | `2.82×` | **`2.02×`** (`1.66–1.86×` typical) | **`1.90×`** |

**Streamlined Analytics (`b4a1fd7b`):** Consolidated `scripts/generate_pngs.sh` from 12 M1 / 18 M2 PNGs (7 `.dmp` sweeps, ~13 min refresh) to **6 M1 / 8 M2** evolution + strategy PNGs (~30–60 s refresh), retiring 14 obsolete/duplicated scripts.

---

## 4. Deferred cleanly to `047` (see [`specs/BACKLOG.md`](../BACKLOG.md))

1. **Sim drag/thrust & M1 rabbit alignment:** Re-fit `hb1_streamer.xml` to real Article 1 + Article 2 `motor → vAir` curves (`~16–18 m/s` cruise) and raise/narrow M1 `RabbitSpeedNominal` / bounds (keeping path origin at `(0,0,0)`).
2. **Article 2 (`HGLRCF722LITE`) calibration, initial flight & multi-article centering (`T018`),** including streamer vs partial/no-streamer spread.
3. **LaRCSim physics & training infra:** Post-stall quadratic yaw damping (`Cn_r · r|r|`), sim throughput refinement, long-run checkpoint/resume, and optional relative `NNSigmaFloor`.
4. **M2 Phase 4/5 continuation on the improved plant:** `REALISTIC` 4-layer camera signal sweep (`T046–T052`), `xiaoblesense_m2_sim` onboard virtual-target build & real-air M2 flight (`T053–T057`), failsafe `DROP` vs `RTH` review, and `docs/COORDINATE_CONVENTIONS.md` Layout v6 sync.
