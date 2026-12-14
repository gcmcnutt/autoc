# 046 Phase 5C — Flight 2+3 Bode-Synced M1 Final Run Report (`autoc-046-m1-v2`)

**Date:** `2026-12-14` · **Verdict:** ✅ **STRONG PASS — PINNED AS NEW `046` M1 BASELINE, 11/11 EVAL TIERS PASS, CLEARED FOR M2 `046-t5` LAUNCH & ARTICLE 1 SANITY FLIGHT**

---

## 1. Run Provenance & What Changed vs `046-air`

| Field | Value |
|---|---|
| **Run log** | `logs/autoc-046-m1-v2.log` |
| **S3 archive (`autoc-m1`)** | `s3://autoc-m1/autoc-9223370239736513938-2026-12-12T23:31:01.869Z/` |
| **Pinned `retain=keep` (`autoc-m1`)** | `gen9200.dmp.zst` (Gen 800 elite) & `gen9200.srctraj.zst` (`294` train trajectories, `168,512` samples) |
| **Pinned `retain=keep` (`autoc-eval`)** | `autoc-9223370239563166223-2026-12-14T23:40:09.584Z/gen9999.srctraj.zst` (`7×7 = 49` novel randoms, `49/49` clean, `42,104` samples, `masterSeed = 4620261214`) |
| **Topology / Layout** | Layout **v6**: `49 → 32 → 16r → 3` (`2,435` weights, frozen-wind estimated airspeed) |
| **Master seed & throughput** | `1797118261` (`800` gens, `1,176,235,200` sims in `47h 59m`, `6,807 sims/s`) |
| **Determinism** | `800 / 800` `NN_ELITE_SAME` (`0` diverged); standalone `tier0-repro` bitwise exact (`-85369.706618`) |
| **Xiao `weight_id` / `firmware_id`** | **`be9506893b7775cc`** / `2c5968c04aaa2423` (`xiao/src/generated/nn_program_generated.cpp`, RAM `53.7%`, Flash `46.5%`) |
| **INAV config** | `xiao/inav-hb1.cfg` (`7bfc4adf`) — v3 MSP `e681e6297` + calmed LOITER gains (`fw_p_level=14, nav_fw_pos_z_p=18, d=0, ff=0, alt_resp=20`) + `fw_ff_pitch=50` + `msp_override_channels=175` |

### 4-Knob Flight 2+3 Bode & Robustness Sync Tested in This Bake (`crrcsim 9f72d84`, `autoc b28b13f4`)
Flight 3 (`2026-12-12`) exposed a `1.90 Hz` autoc pitch PIO (`145–158 °/s`) on `046-air g800` traced to an overdamped `T016` pitch model (`H(1.2–2.2 Hz) = 0.81 (-35°)` vs real streamer-on Article 1 `1.31–1.40 (-61°..-69°)`) and underestimated airborne delay (`25 ms` vs measured `46 ms`, range `42–50 ms`):
1. **Pitch aero (`crrcsim/models/hb1_streamer.xml`):** `Cm_a = -0.60`, `Cm_de = -0.68`, `Cm_q = -1.0` (`kFF = 1.613`, `maxRate = 240/360`, `rcExpo = 65` unchanged; production Bode `H(2.2–3.2 Hz) = 1.95 (-80°)` matches real Article 1 `1.90 (-81°)`).
2. **`Cm_q` variation center (`craft_variation.h`):** `-2.25 → -1.35`, clamp `[-2.5, -0.7]`, `CraftCmQSigma = 0.4` (spans heavy streamer to bare/Article 2).
3. **Pitch effectiveness spread (`autoc*.ini`):** `CraftPitchEffSigma: 0.05 → 0.18` (`±45%` at `2.5σ`).
4. **Airborne latency (`autoc*.ini`):** `ComputeLatencyMsec: 25 → 40 ms` (`±6 ms` jitter, `[25, 45] ms`).

---

## 2. Did the Plant, Latency & Wind/Variation Changes Help or Hurt?

**Bottom line: Massive net win — zero regression on any real-plant metric.**
`046-air`'s higher nominal training fitness (`-94.4k` vs `-85.4k`) was an artifact of training on an unrealistically overdamped `25 ms / ±12%` plant. Put both elites on the **actual Flight 2+3 Article 1 plant** (same seed `1797118261`, `variation_scale = 1.0`), and `046-air g800` collapses into severe `78–95 °/s` `2–3 Hz` pitch PIO even in dead calm air, while **`autoc-046-m1-v2 g800` wins every single tier by `5.0–7.1×` on pitch PIO, `+11%` to `+62%` on tracking score, and `-1.0` to `-2.3 m` on median tracking distance**:

### Apples-to-Apples Head-to-Head on Real Article 1 Plant (`eval-results/2026-12-14T23:30:54Z/` vs `23:36:20Z` / `23:37:55Z`)

| Tier (matched seed `1797118261`) | `046-air g800` *(on real plant)* | **`046-m1-v2 g800`** *(on real plant)* | Impact of 4-knob sync |
|---|---|---|---|
| **`sens-080-env` (294)** | `294/294` · score `300.7` · **`p23=89.5`** · `r35=26.6` · `dPt=0.169` · `d50=6.5 m` | **`294/294`** · score **`335.0`** · **`p23=17.5`** · **`r35=15.6`** · **`dPt=0.070`** · **`d50=5.1 m`** | ✅ **`5.1×` less pitch PIO**, `+11.4%` score, `-1.4 m` closer |
| **`sens-100-env` (294)** | `294/294` · score `251.2` (`-73.8k`) · **`p23=90.3`** · `r35=28.8` · `dPt=0.169` · `d50=6.9 m` | **`294/294`** · score **`290.4`** (`-85.4k`) · **`p23=16.9`** · **`r35=17.4`** · **`dPt=0.073`** · **`d50=5.6 m`** | ✅ **`5.3×` less pitch PIO**, `+15.6%` score, `-1.3 m` closer |
| **`sens-120-env` (294 OOD)** | `288/294` (`6` crash) · score `171.7` · **`p23=94.0`** · `r35=31.8` · `d50=7.5 m` | **`290/294` (`4` crash)** · score **`209.1`** · **`p23=18.7`** · **`r35=21.2`** · **`d50=6.4 m`** | ✅ **`5.0×` less pitch PIO**, `+21.8%` score, `-33%` OOD crashes |
| **`tier3-craft` (294, +20% plant)** | `294/294` · score `247.6` · **`p23=90.2`** · `r35=29.1` · `dPt=0.167` · `d50=7.0 m` | **`294/294`** · score **`275.5`** · **`p23=17.0`** · **`r35=18.0`** · **`dPt=0.073`** · **`d50=5.8 m`** | ✅ **`5.3×` less pitch PIO**, `+11.3%` score, `0` crashes at `±54%` pitch eff |
| **`tier3-stress` (144 OOD random)** | `141/144` (`3` crash) · score `132.5` · **`p23=95.1`** · `r35=37.5` · `d50=9.9 m` | **`142/144` (`2` crash)** · score **`179.6`** · **`p23=19.3`** · **`r35=24.6`** · **`d50=8.9 m`** | ✅ **`4.9×` less pitch PIO**, `+35.5%` score, fewer crashes |
| **`tier3-quiet` (calm air)** | `1/1` · score `219.2` · **`p23=77.9`** · `r35=14.7` · `dPt=0.148` · `d50=6.5 m` | **`1/1`** · score **`354.0`** · **`p23=11.0`** · **`r35=6.0`** · **`dPt=0.072`** · **`d50=4.2 m`** | ✅ **`7.1×` less pitch PIO**, `+61.5%` score, `-2.3 m` closer |

### Full Adapted Eval Suite (`eval-results/2026-12-14T23:30:54Z/`) — **11 / 11 PASS**

| Tier | Pass | OK/Total | Score | `maxStrk` | `p23` (°/s) | `r35` (°/s) | `dPt` | `dist p50` |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| `tier0-repro` (`Seed=1797118261`) | ✅ PASS | `294/294` (100.0%) | `290.4` (`-85369.71` exact) | `84.9` | `16.9` | `17.4` | `0.073` | `5.6 m` |
| `tier1-aeroStandard` (novel) | ✅ PASS | `293/294` (99.6%) | `264.0` | `80.8` | `17.9` | `16.0` | `0.074` | `5.8 m` |
| `tier2-progressive` (unseen) | ✅ PASS | `49/49` (100.0%) | `1071.6` | `97.7` | `16.0` | `14.4` | `0.070` | `4.9 m` |
| `tier2-long` (unseen) | ✅ PASS | `49/49` (100.0%) | `228.1` | `78.6` | `17.2` | `12.1` | `0.076` | `5.6 m` |
| `tier2-random` (144 unseen) | ✅ PASS | `144/144` (100.0%) | `221.4` | `57.8` | `19.6` | `21.8` | `0.077` | `8.8 m` |
| `tier3-stress` (144 OOD 120%) | ✅ PASS | `142/144` (98.6%) | `179.6` | `55.4` | `19.3` | `24.6` | `0.080` | `8.9 m` |
| `tier3-craft` (294 +20% plant) | ✅ PASS | `294/294` (100.0%) | `275.5` | `82.5` | `17.0` | `18.0` | `0.073` | `5.8 m` |
| `tier3-quiet` (calm air) | ✅ PASS | `1/1` (100.0%) | `354.0` | `100.0` | `11.0` | `6.0` | `0.072` | `4.2 m` |
| `sens-080-env` (294) | ✅ PASS | `294/294` (100.0%) | `335.0` | `90.1` | `17.5` | `15.6` | `0.070` | `5.1 m` |
| `sens-100-env` (294) | ✅ PASS | `294/294` (100.0%) | `290.4` | `84.9` | `16.9` | `17.4` | `0.073` | `5.6 m` |
| `sens-120-env` (294 OOD) | ✅ PASS | `290/294` (98.6%) | `209.1` | `74.4` | `18.7` | `21.2` | `0.082` | `6.4 m` |
| **7×7 Novel M2 Source (`4620261214`)** | ✅ PASS | `49/49` (100.0%) | — | — | — | — | — | Exported `.srctraj.zst` |

### Control Smoothness & Overshoot Highlights (Gen 800 Final)
- **Calmest M1 ever trained:** `ctrlEffort = 30,917` (vs `045-t3` `31,510` and `046-air` `41,265`), **`pitch cap = 0%`**, **`roll cap = 0%`**, `2–3 Hz pitch power share = 9%`, `3–5 Hz roll power share = 3%`, `1.2 pitch flips/s`, `dctrl` `0.073 / 0.083 / 0.086` (`0/294` over `027` ref `0.27` on all 3 axes), `g-load p50/p95 = +1.43 / +4.36 g`.
- **Overshoot & airmass compensation (`autoc-046-m1-v2_overshoot_progress.png`, gen 800 vs `046-air` g800):**
  - Spiral occupancy: all **`11.1%`** vs `11.4%`, p0 oval **`7.7%`** vs `8.1%`, downwind **`13.2%`** vs `14.7%`
  - Off-track p0 orbits: `0.66` vs `0.66`; throttle split `ΔThr = +0.13` vs `+0.10`; downwind `vAir p05 = 8.3 m/s` (stall floor)
  - `0` crashes in all 4 wind bins (`0–2`, `2–4`, `4–6`, `6+` m/s up to `8.0 m/s` base / `11.0 m/s` peak gust).

---

## 3. Two Backlog Items Observed During This Run (Not Blocking Flight or M2)
1. **Self-adaptive sigma lock-in (`src/nn/population.cc`):** `g278` held for 230 gens (`g278→g507`) and `g508` held for 192 gens (`g508→g699`) at `sigma ≈ 0.103–0.105` before breaking out at `g700→g798` (`sigma 0.105 → 0.0828`, adding `+10k` full-variation fitness and cutting `ctrlEffort` to `30.9k` in the final 100 gens). Adding multi-scale mutation (e.g. a fraction of mutation-only children at `0.3×–0.5×` parent sigma) should prevent 200-gen stalls and let future runs converge well before gen 800.
2. **LaRCSim post-stall flat-spin artifact (`crrcsim/models/hb1_streamer.xml`):** Occasional OOD deep-stall crashes (`tier1-aeroStandard` 1/294, `sens-120-env` 4/294) wind up into an unphysical `3,700–3,970 °/s` (`>10 rev/s`) flat spin because linear `Cn_r = -0.04` has no quadratic `r|r|` rotational drag damping.

---

## 4. Article 1 Sanity Flight Readiness
- **INAV FC (`/dev/ttyACM0`, `MATEKF722MINI`):** Already running v3 MSP `e681e6297` + calmed LOITER config (`xiao/inav-hb1.cfg`, `fw_p_level=14, nav_fw_pos_z_p=18, d=0, ff=0, alt_resp=20, fw_ff_pitch=50, msp_override_channels=175`). **No INAV firmware reflash needed** — just verify live diff matches `xiao/inav-hb1.cfg` and clear blackbox before flight.
- **Xiao (`/dev/ttyACM1`):** Regenerated & built cleanly (`xiao/.pio/build/xiaoblesense_arduinocore_mbed/firmware.zip`, **`weight_id = be9506893b7775cc`**, RAM `53.7%`, Flash `46.5%`), ready to flash (`pio run -e xiaoblesense_arduinocore_mbed -t upload -d xiao`) + props-off bench check (`mspOK=Y`, `LOITER→AUTOC=Y` wind latch, `RC9` escape, `ERASE:ALL`).

---

## 5. Final Gen 800 Plots
- [autoc-046-m1-v2_evolution_progress.png](autoc-046-m1-v2_evolution_progress.png)
- [autoc-046-m1-v2_pitch_cycle.png](autoc-046-m1-v2_pitch_cycle.png)
- [autoc-046-m1-v2_overshoot_progress.png](autoc-046-m1-v2_overshoot_progress.png)
- [autoc-046-m1-v2_tracking_by_wind.png](autoc-046-m1-v2_tracking_by_wind.png)
- [autoc-046-m1-v2_tracking_by_path.png](autoc-046-m1-v2_tracking_by_path.png)
- [autoc-046-m1-v2_dynamics_progress.png](autoc-046-m1-v2_dynamics_progress.png)
- [autoc-046-m1-v2_energy_progress.png](autoc-046-m1-v2_energy_progress.png)
- [autoc-046-m1-v2_per_axis_aggressiveness.png](autoc-046-m1-v2_per_axis_aggressiveness.png)
- [autoc-046-m1-v2_per_axis_time_series.png](autoc-046-m1-v2_per_axis_time_series.png)
- [autoc-046-m1-v2_regime_control.png](autoc-046-m1-v2_regime_control.png)
- [autoc-046-m1-v2_g_load.png](autoc-046-m1-v2_g_load.png)
- [autoc-046-m1-v2_input_investment.png](autoc-046-m1-v2_input_investment.png)
