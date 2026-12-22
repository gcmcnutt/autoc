# 045-t3-m1 Final Run Evaluation, Brittleness Sensitivity & Follow-Ups (`T112` / `T112e`)

**Date:** `2026-12-05` · **Verdict:** ✅ **PASS — CLEARED FOR ARTICLE 1 ACCEPTANCE FLIGHT & PINNED AS `046` M1 BASELINE**

---

## 1. Run Provenance & Convergence Summary

| Field | Value |
|---|---|
| **Run log** | `logs/autoc-045-t3-m1.log` |
| **S3 archive** | `s3://autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/` |
| **Pinned `retain=keep`** | `gen9999.dmp.zst` (gen 1), `gen9346.dmp.zst` (gen 654 calm trough), `gen9200.dmp.zst` (gen 800 elite) — verified via `aws s3api get-object-tagging` |
| **Extracted NN01 weights** | [`artifacts-t3/nn_weights-t3-g800.dat`](artifacts-t3/nn_weights-t3-g800.dat) (`53→32→16r→3`, `2,563` weights, `10,320 B`) |
| **Xiao `weight_id` / `firmware_id`** | **`f9e3217988972c2e`** / **`1df4f73961057bd5`** (unrolled default, RAM `53.9%` / Flash `46.9%`) |
| **Master seed** | `1796343055` |
| **Compute** | `800` gens, `1,176,235,200` sims in `51h 04m` (`183,839 s`, `6,398 sims/s`, ~`4.2 min/gen` at full ramp — **2.1× faster** than pre-`T111b` `~5.4 d`) |
| **Key Phase 0c + 0d levers** | Honest parity (`25±6 ms` latency jitter, `0.6 °/s` gyro bias, `4°` compass yaw, `10m/5m` entry dither, `smix ±100`, 25 Hz PT1 upstream of P/I/D), `InavRcExpo = 65`, Unified `S2B` (`FitGoalAlong = -3.0 m`, `4:1` leaky streak), post-expo `control_effort` tie-break (`τ_s = 2.0`), E1a crash-safe `energy_score`, `0.5%` lex elitism, `NNWeightDecay = 0.003`, `.dmp` v7 zero-fallback provenance |

### How the evolution went
- **No `t2`-style rail-slamming or late hot spikes:** Phase 0d completely prevented `045-t2-m1`'s open-loop `smix` Nyquist-dithering failure (`pt_cap 88.5%`, `rl_flips 10.5/s`, `aP_pitch < 0.05` on `95.6%`).
- **Rock-solid calm basin across the final 4 ramp steps:** The same calm genome family (`w_rms = 0.2233`, `ctrlEffort = 31,510`, `rotRatio = 3.88×`) held **`0/294` crashes** continuously from Gen 445 through Gen 800, absorbing every ramp step cleanly:
  - `g660` (`r = 0.842`): `-103,418`, `pct 47.6%`, `eff 31,355`, `0/294` crashes
  - `g687` (`r = 0.895`): `-101,518`, `pct 47.1%`, `eff 31,546`, `0/294` crashes
  - `g740` (`r = 0.947`): `-99,462`, `pct 46.4%`, `eff 31,604`, `0/294` crashes
  - **`g761–g800` (`r = 1.000`):** **`-97,994.76`**, `pct 45.9%`, **`eff 31,509.6`**, `rotRatio 3.88×`, **`0/294` crashes**
- **Pareto check:** `g800` IS already at the calmest `r = 1.000` effort minimum (`31,509.6` vs `31,603.9` at `g760` and `40–55k` mid-run), so no alternate late-gen trough substitution is needed.

---

## 2. Gate 1 — Equal-Env (`r = 1.000`) Metrics vs Criteria & `044-t1` Baseline

Computed over all `294` scenarios (`167,013` ticks) of cached `gen9200.dmp.zst` (final 11 PNGs refreshed cache-only in `specs/045-m2-tracking/autoc-045-t3-m1_*.png`):

| Metric | `044-t1` g800 *(easier sim)* | `045-t3` g800 *(harder 045 sim)* | Gate 1 Target | Verdict |
|---|---:|---:|---:|---|
| **Crashes (training seed, `r=1.0`)** | `0 / 294` | **`0 / 294`** | `0 / 294` | ✅ PASS |
| **`pitch 2–3 Hz` RMS (mean / med)** | `~18.5 °/s` | **`15.70 / 14.92 °/s`** | `≤ 18–20 °/s` | ✅ PASS (`3.25×` headroom to flight `SC-002 ≤ 51 °/s`) |
| **`pitch 3–5 Hz` RMS (mean / med)** | `~14.5 °/s` | **`12.97 / 11.86 °/s`** | reduced | ✅ PASS |
| **`roll 3–5 Hz` RMS (mean / med)** | `~19.0 °/s` | **`11.40 / 9.66 °/s`** | `≤ 25 °/s` | ✅ PASS (`< 0.5×` ceiling) |
| **`load 1.5–5 Hz` RMS (mean / med)** | `~0.51 g` | **`0.391 / 0.366 g`** | `≤ 0.58 g` | ✅ PASS (`-33%` below ceiling) |
| **Zero-cross sign flips/s (pt / rl / th)** | `5.2 / 5.8 / ~3.6 /s` | **`0.98 / 1.53 / 0.97 /s`** | `rl < 5 /s` | ✅ PASS (`4–5×` cut!) |
| **Lag-1 command autocorr (pt / rl / th)** | `+0.70 / +0.65 / +0.80` | **`+0.971 / +0.958 / +0.975`** | `rl > +0.70` | ✅ PASS |
| **Mean `\|dCtrl\|` (pt / rl / th)** | `0.171 / 0.144 / 0.243` | **`0.064 / 0.072 / 0.068`** | `≤ 0.27` | ✅ PASS (`-51%` to `-72%`!) |
| **INAV 2 kHz `aP_pitch` med (trk / all)** | — | **`0.609` / `0.292`** | `trk > 0.30` | ✅ PASS (`2×` target) |
| **INAV 2 kHz `aP_roll` med (all)** | — | **`0.831`** | `> 0.65` | ✅ PASS |
| **`pt_cap` (`\|u\|>0.90` trk / all; `≥0.95`)** | `0%` *(linear)* | **`4.86%` trk / `14.24%` all / `0.42% ≥0.95`** | `< 5%` trk | ✅ PASS *(note `rc_expo=65`: `\|u\|=0.90` = `78.9%` rate)* |
| **`rotRatio` (craft / path rot)** | `4.27×` (`4.84×` in `6+ m/s`) | **`3.88×`** | lower | ✅ PASS (`-9.1%` overall, flat in wind) |
| **`dist_to_goal` (`-3.0 m` S2B peak)** | `6.6 m` *(to 0 m)* | **`6.62 m` mean / `3.84 m` med** | `≤ 7–8 m` | ✅ PASS (`dist_to_rabbit 8.41 m` reflects `-3 m` goal) |
| **`g_load` p50 / p95 / p99.9 / max / `>8g`** | `1.36 / 4.24 / 7.64 / 12.17 g` (`0.069%`) | **`1.41 / 4.30 / 7.22 / 12.15 g` (`0.040%`)** | reduced tail | ✅ PASS (`-42%` fewer `>8 g` ticks) |

---

## 3. Bit-Accurate Replay, Generalization & `0.8× / 1.0× / 1.2×` Brittleness Sensitivity

Run via updated [`scripts/eval_suite.sh`](../../scripts/eval_suite.sh) → `eval-results/2026-12-06T03:16:56Z/`:

| Tier / Test | Verdict | OK / Total | Completion | Avg Score | Max Streak | Max Mult | Notes |
|---|---|---:|---:|---:|---:|---:|---|
| **`tier0-repro` (`1.0×`, seed `1796343055`)** | ✅ **PASS** | **294 / 294** | **100.0%** | `333.3` | `88.5` | `4.54` | **`-97,994.757580` BIT-EXACT (`Δ = 0.000000`)** |
| **`tier1-aeroStandard` (`1.0×`, novel seed)** | ✅ **PASS** | **293 / 294** | **99.6%** | `310.3` | `88.4` | `4.54` | 1 Eval crash (`[11]`) |
| **`tier2-progressive`** | ✅ **PASS** | **49 / 49** | **100.0%** | `1352.8` | `100.0` | `5.00` | Unseen geometry, zero crashes |
| **`tier2-long`** | ✅ **PASS** | **48 / 49** | **97.9%** | `194.8` | `86.9` | `4.48` | 1 Eval crash (`[3]`) |
| **`tier2-random` (12×12 unseen randoms)** | ✅ **PASS** | **144 / 144** | **100.0%** | `265.5` | `73.1` | `3.92` | **Zero crashes on 144 unseen random paths** |
| **`tier3-stress` (120% 045 env, 12×12 random)** | ✅ **PASS** | **143 / 144** | **99.3%** | `203.7` | `61.6` | `3.47` | Only 1 crash (`[18]`) at 120% OOD randoms |
| **`tier3-quiet` (zero variation)** | ✅ **PASS** | **1 / 1** | **100.0%** | `382.0` | `100.0` | `5.00` | Clean quiet baseline |
| **`sens-080-env` (−20% easier env, seed `1796343055`)** | ✅ **PASS** | **294 / 294** | **100.0%** | **`374.8`** | `91.1` | `4.64` | **`+12.4%` score**, zero crashes |
| **`sens-100-env` (0% nominal env, seed `1796343055`)** | ✅ **PASS** | **294 / 294** | **100.0%** | **`333.3`** | `88.5` | `4.54` | Exact baseline |
| **`sens-120-env` (+20% harder OOD env, seed `1796343055`)** | ✅ **PASS** | **292 / 294** | **99.3%** | **`268.2`** | `83.9` | `4.35` | **`-19.5%` graceful slope**, only 2 crashes (`[257]`, `[270]` on `p5` under up to `9.6 m/s` / `19 kt` winds, `30 m` entry dither, `2.4×` turb, `7.2 ms` latency jitter) |

**Brittleness verdict:** **Zero cliff / zero brittleness.** Performance scales smoothly and monotonically across `0.8× → 1.0× → 1.2×` (`374.8 → 333.3 → 268.2`, completion `100.0% → 100.0% → 99.3%`), and unseen random paths hit `100.0%` at `1.0×` and `99.3%` at `1.2×` OOD stress.

---

## 4. Gate 2 (`T112e`) — Zero-Bake `--zero-input` Ablation on `g800`

Evaluated on `tier0-repro.ini` (`294` scenarios, baseline `-97,994.76`, `0` crashes; logs in `eval-results/2026-12-06T03:16:56Z/t112e_ablation/`):

| Ablated Group | Slots | OK / 294 | Crashes | Eval Fitness | Δ vs `-97,995` | Takeaway for `046` Layout v5 |
|---|---:|---:|---:|---:|---:|---|
| **Baseline (`g800`)** | 0 | 294 | 0 | `-97,994.76` | `0.0%` | Reference |
| **`SPECIFIC_ENERGY`** | −1 | 294 | **0** | **`-99,967.61`** | **`+2.0%` BETTER** | **Cut unconditionally** in `046` Layout v5! |
| **`ACCEL_X, Y, Z`** | −3 | 293 | 1 | `-92,801.29` | `-5.3%` | Small closed-loop effect; cut `ACCEL_X/Y` cleanly, check `ACCEL_Z` G-load before dropping |
| **`SCORE_GRAD_X, Y, Z`** | −3 | 293 | 1 | `-85,718.98` | `-12.5%` | Non-zero closed-loop reliance in trained weights; prune **with fresh training** in `046` (eliminates Xiao `FitnessComputer` + M2 oracle hazard) |
| **`TARGET_TM5/TM4` (`-800/-400 ms`)** | −6 | 294 | 0 | `-81,754.29` | `-16.6%` | Actively used for turn lead; **keep** in `046` unless retrain A/B proves otherwise |
| **`044` `craft_hist_8` (`p/q/r/az @ -50/-100 ms`)** | −8 | 294 | **0** | **`-60,164.06`** | **`-38.6%`** | **Crucial correction to 1-tick Jacobian (`1.80%`):** under `25±6 ms` latency + `0.6 °/s` gyro bias, `g800` leans strongly on craft history for closed-loop damping. **Do NOT drop without a 200-gen retrain A/B.** |
| **Combined 15-slot cut** | −15 | 293 | 1 | `-52,748.55` | `-46.2%` | Dominated by `craft_hist_8` |

---

## 5. Follow-Ups & Next Steps

1. **Immediate (Article 1 Flight Prep):**
   - Xiao BLE Sense is flashed with `g800` (`weight_id = f9e3217988972c2e`, `firmware_id = 1df4f73961057bd5`) and linked cleanly (`mspOK=Y drops=0`).
   - Run powered **bench arm + bench autoc check** (props OFF, battery + TX ON), download & verify FC blackbox + Xiao v7 log, then **`flash_erase` FC + `ERASE:ALL` Xiao**.
   - Install **fresh wing bands** on Article 1, review updated [`pilot-brief.md`](pilot-brief.md), and fly the **`T112c` acceptance card**.
2. **Post-Flight Analysis (`T112d` `outcome.md`):**
   - Compare real air data vs `044` 11-08 (`roll 3–5 Hz ≤ 41 °/s`, `pitch 2–3 Hz ≤ 51 °/s` SC-002, tracking `≤ 9.1 m` med), verify 2-GNSS `10 Hz` `*.gps.csv` (`glonass = OFF`), compare `GPS_ONLY` vs logged `BaroAlt`, and resolve real transport delay via v7 `inav_timestamp_us`.
3. **Training & `046` Follow-Ups:**
   - **Late-gen convergence plateau (`g761–g800`):** The elite froze for the final 40 gens at `bestSigma = 0.058` / `Block CV = 0.037–0.061` under `NNWeightDecay = 0.003`. For future 800-gen bakes (`046`), consider slightly lighter decay (`0.001–0.002`) or micro-segment lexicase (`BACKLOG.md`) so late-gen adaptation stays active on `r = 1.0`.
   - **Informed `046` Layout v5 pruning:** Immediately drop `SPECIFIC_ENERGY` (`+2.0%` when zeroed!) and `SCORE_GRAD_X/Y/Z` (with fresh training, removing Xiao cone/envelope code); keep `craft_hist_8` and `-800/-400 ms` target lags unless a dedicated 200-gen retrain A/B shows zero regression under `25±6 ms` latency.
   - **Post-`045` 200-gen `MANUAL` vs `ACRO + rc_expo=65` sim A/B** (`BACKLOG.md`), then move into **`046-m2-tracking`** seeded from pinned `045-t3-m1 g800`.
