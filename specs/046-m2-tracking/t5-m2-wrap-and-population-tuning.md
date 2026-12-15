# 046 M2 `autoc-046-t5-m2-perfect` Wrap & Generic Population/Calmness Tuning Proposal

**Date:** `2026-12-15` · **Status:** Stopped cleanly at **Gen 387 / 800** (`PID 508061`) to fix M2 population collapse & control thrashing before continuing single-camera `PERFECT → REALISTIC` M2 training.

---

## 1. Run Summary (`autoc-046-t5-m2-perfect` @ Gen 387 vs `046-t4` & `046-t3`)

- **Run ID:** `autoc-9223370239563049130-2026-12-14T23:42:06.677Z` · **Master Seed:** `1797291726`
- **Source library:** `autoc-046-m1-v2 g800` (`294` train scenarios, `gen9200.srctraj.zst`) on the Flight 2+3 resonant HB1 plant (`ComputeLatencyMsec=40 ± 6 ms`, `CraftPitchEffSigma=0.18`, `CraftCmQSigma=0.40`).

| Metric | `046-t3` g476 *(v4/gndspd)* | `046-t4` g562 *(old plant)* | **`046-t5` g376** | **`046-t5` g387 (final)** |
|---|---:|---:|---:|---:|
| **`best` / `avg` fitness** | `-16,106` / `-1,765` | `-15,628` / `-1,290` | `-14,706` / `-1,627` | **`-16,052` / `-1,517`** |
| **Population health (`avg / best`)** | `0.110` | `0.083` | `0.111` | **`0.094`** *(collapsed from `0.348` @ g80)* |
| **Completions / hull strikes** | — | `292/294` (`0` hull) | `290/294` (`1` hull) | **`293/294` (`0` hull, `1` egRadius)** |
| **Visibility (`avgVis`) / Med range** | `0.82` / `13.6 m` | `0.86` / `15.2 m` | `0.864` / `15.3 m` | **`0.858` / `16.1 m`** |
| **In-streak % / `rotRatio`** | `9.5%` / — | `5.8%` / `3.43×` | `7.2%` / `3.40×` | `6.5%` / **`2.82×`** |
| **Raw slew `dPt` / `dRl` / `dTh`** | — | `0.209 / 0.305 / —` | `0.279 / 0.434 / 0.193` | **`0.249 / 0.328 / 0.188`** |
| **`pitch RMS` / `p23` (2–3 Hz)** | — | `128 / 50.3 °/s` | `167 / 103.1 °/s` | **`135 / 57.8 °/s`** *(pitch cap `16.5%`)* |
| **`roll RMS` / `r35` (3–5 Hz)** | — | `176 / 63.0 °/s` | `159 / 65.4 °/s` | **`140 / 51.9 °/s`** |
| **`ctrlEffort` / `#GenSel tbPerSel`** | `121.7k` / `0.25` | `227.3k` / `0.16` | `223.7k` / `0.21` | `162.8k` / **`0.18`** *(vs M1 `30.9k` / `0.53`)* |
| **`bestSigma` / `w_rms`** | `0.115` / `0.477` | `0.118` / `0.507` | `0.133` / `0.535` | `0.131` / `0.542` |
| **Mean ticks/sim across 5k pop** | `366.2` | `353.9` | `~315` | **`321.8`** *(vs M1 `480.7`)* |

**What worked:** Same-airmass chase physics works cleanly across all 4 wind bins (`0–8 m/s`), `0` hull strikes, `293/294` completions, `W_hh` eff-rank `11.59 / 16`, and `g386–387` broke `p23` down from `103 → 57.8 °/s`.
**What's clearly bottlenecked (across ALL THREE runs `t3`, `t4`, `t5`):** All three M2 runs hit the **exact same competence ceiling (`best ≈ -15k to -16k`, `avgVis = 0.86`, `medDist = 15–16 m`)**, suffered the **exact same `4–5×` population collapse (`avg: -6,000 → -1,300..-1,500`)**, and stayed **`3.5–5×` rougher on pitch/roll** than M1 (`p23 = 58–103 °/s` vs M1 `16.9 °/s`).

---

## 2. Root-Cause Diagnosis (Why M2 Collapses While M1 Thrives)

Config & scoring code between [autoc.ini](../../autoc.ini) and [autoc-tracker.ini](../../autoc-tracker.ini) are 100% parity-matched — nothing was missed. The divergence is **purely an evolutionary-dynamics mismatch** when the M1 lexicase + BLX-α breeder meets M2's much harder, sparser visual-pursuit landscape:

1. **Standalone `energy_score` (50% of lexicase cases) breeds passive zero-tracking gliders that poison crossover:**
   - In [selection.cc](../../src/eval/selection.cc#L89-L97), every scenario adds **two** equal-weight standalone cases: `score` (with conditional `control_effort` tie-break) and `energy_score` (throttle-only, **zero tracking requirement**).
   - Because `casesPerSel = 1.90` in M2, ~half of parent selections start with `energy_score` and immediately pick **passive idle-throttle gliders** (`score ≈ -200`, `energy ≈ 10k`, `0` hull strikes) over active pursuers (`score ≈ -16k`, `energy ≈ 55k`).
   - Across `t3`, `t4`, and `t5`, `avg` peaked at gen 40–80 (`-5,855` to `-6,698`) and then **decayed monotonically for 300+ gens** to `-1,290..-1,517` (`avg/best = 0.08–0.11`) as the passive-glider sub-population expanded.
2. **82.6% per-weight uniform BLX-α crossover scrambles tracker × glider (and specialist × specialist) RNNs:**
   - With `CrossoverProbability = 95`, `SwapMutationProbability = 15`, `CreationProbability = 5`, `NNCrossoverAlpha = -1`, **82.6%** of every generation is per-weight random interpolation `w[i] = (1 - a_i) p1[i] + a_i p2[i]` with an independent random `a_i` per weight across all `3,107` weights (`70→32→16r→3`).
   - Blending a real tracker with a passive glider (or two differently-phased recurrent `W_hh` networks) destroys recurrent coordination — explaining why population `meanTicksPerSim` stays stuck at `~310–322` (nearly half of child flights crashing early!) and `avg/best` collapses below `0.10`.
3. **Conditional `control_effort` is starved on `82%` of M2 selections (`tbPerSel = 0.18` vs M1 `0.53`):**
   - Because M2 tracking scores are sparse (`pctInStreak = 6.5%`), the single-case `MAD` score filter collapses to `1` survivor on `82%` of selections before `control_effort` ever runs. And `LexicographicElitismBand = 0.005` (`±75` pts) rarely fires (`10` times in 376 gens).
4. **Self-adaptive `sigma` lock-in (`bestSigma = 0.131`, `w_rms = 0.542`, `sig/w = 0.24`):**
   - `tau = 1 / sqrt(2 × 3107) = 0.0127` (`±1.3%` per gen) + `AddBestToNewPopulation = 1` pins slot 0 at high `sigma`, continuously pulling offspring sigma back up via crossover averaging `(p1.sigma + p2.sigma)/2` (same mechanism behind M1 v2's 230-gen stall).

---

## 3. Proposed Generic Population & Calmness Tuning (Camera-Agnostic)

All 4 levers are mode-generic and camera-agnostic — they apply equally to single-camera `PERFECT`, single-camera `REALISTIC`, and future dual-camera "bird-style" pursuit:

| # | Lever | Proposed Change | Why / Expected Effect |
|---|---|---|---|
| **1** | **Stop breeding passive gliders into the mating pool** ([selection.cc](../../src/eval/selection.cc)) | Make `energy_score` **conditional** (or remove standalone `energy_score` cases in tracker mode / fold throttle energy into the conditional tie-break alongside `control_effort` inside `score` cases). | Zero-tracking gliders can no longer win 50% of parent picks → stops tracker×glider crossover poisoning → lifts `avg/best` from `0.09` back toward `0.25–0.35` and `meanTicksPerSim` from `320` toward `450+`. |
| **2** | **Protect recurrent `W_hh` coherence during breeding** (`autoc-tracker.ini`) | Shift breeding mix from `95%` BLX-α / `15%` mut-only → **`CrossoverProbability = 30`, `SwapMutationProbability = 65`, `CreationProbability = 5`, `AddBestToNewPopulation = 5`** (and optionally uniform layer/whole-genome `NNCrossoverAlpha = 0.5` instead of per-weight random `-1`). | `65%` mutation-only preserves recurrent hidden-state geometry; keeping top `5` elites protects diverse near-elite lineages + lower-sigma variants instead of funneling everything through 1 frozen slot-0 elite. |
| **3** | **Multi-scale mutation sigma** ([population.cc](../../src/nn/population.cc)) | On mutation-only children, draw a clean multi-scale step: e.g. `50%` at `1.0× σ`, `35%` at `0.35× σ` (fine local refinement), `15%` at `1.5× σ` (escape jumps) — updating `child.mutation_sigma` toward the winning scale. | Breaks `sigma` lock-in in both M1 and M2; lets fine edits around a strong elite survive on the resonant `40 ms / ±45%` plant without waiting 200 gens for `tau = 0.013` drift. |
| **4** | **Give `control_effort` real calmness leverage in sparse M2** ([selection.cc](../../src/eval/selection.cc), `autoc-tracker.ini`) | Widen the score-case tie-break entry band when `control_effort` tie-break is active (e.g. `1.5× MAD` or configurable `LexicaseScoreEpsScale = 1.5` for M2) AND widen `LexicographicElitismBand` (`0.005 → 0.02` for M2, i.e., `2%` score band picks calmest zero-crash elite). | Raises `tbPerSel` from `0.18` back to `~0.50+` (matching M1), putting steady downward pressure on `dPt / dRl / p23 / r35` right from gen 50 instead of letting `p23` sit at `58–103 °/s`. |

### Recommended Validation Sequence
1. Implement Levers 1–4 behind clean config keys (defaults preserve M1 backward compatibility / unit tests green).
2. Run a **50–100 gen fast A/B smoke** (`autoc-basic-m2.ini` or 100-gen `autoc-tracker.ini`) comparing `avg/best`, `meanTicksPerSim`, `tbPerSel`, `ctrlEffort`, `p23`, and `best` against `t5`'s g40–100 log.
3. Once verified healthy (`avg/best > 0.25`, `tbPerSel > 0.40`, `p23` dropping below `35 °/s`), launch **`autoc-046-t6-m2-perfect`** (`single-cam PERFECT`) → then **`REALISTIC`** camera signal layers!

---

## 4. Final Gen 387 Plots
- [autoc-046-t5-m2-perfect_evolution_progress.png](autoc-046-t5-m2-perfect_evolution_progress.png)
- [autoc-046-t5-m2-perfect_pitch_cycle.png](autoc-046-t5-m2-perfect_pitch_cycle.png)
- [autoc-046-t5-m2-perfect_per_axis_aggressiveness.png](autoc-046-t5-m2-perfect_per_axis_aggressiveness.png)
- [autoc-046-t5-m2-perfect_mode_progress.png](autoc-046-t5-m2-perfect_mode_progress.png)
- [autoc-046-t5-m2-perfect_intercept_analysis.png](autoc-046-t5-m2-perfect_intercept_analysis.png)
- [autoc-046-t5-m2-perfect_overshoot_progress.png](autoc-046-t5-m2-perfect_overshoot_progress.png)
- [autoc-046-t5-m2-perfect_gen_diag.png](autoc-046-t5-m2-perfect_gen_diag.png)
- [autoc-046-t5-m2-perfect_score_by_path.png](autoc-046-t5-m2-perfect_score_by_path.png)
- [autoc-046-t5-m2-perfect_tracking_by_wind.png](autoc-046-t5-m2-perfect_tracking_by_wind.png)
- [autoc-046-t5-m2-perfect_tracking_by_path.png](autoc-046-t5-m2-perfect_tracking_by_path.png)
- [autoc-046-t5-m2-perfect_dynamics_progress.png](autoc-046-t5-m2-perfect_dynamics_progress.png)
- [autoc-046-t5-m2-perfect_energy_progress.png](autoc-046-t5-m2-perfect_energy_progress.png)
- [autoc-046-t5-m2-perfect_g_load.png](autoc-046-t5-m2-perfect_g_load.png)
- [autoc-046-t5-m2-perfect_regime_control.png](autoc-046-t5-m2-perfect_regime_control.png)
- [autoc-046-t5-m2-perfect_per_axis_time_series.png](autoc-046-t5-m2-perfect_per_axis_time_series.png)
- [autoc-046-t5-m2-perfect_input_investment.png](autoc-046-t5-m2-perfect_input_investment.png)
- [autoc-046-t5-m2-perfect_gen_runtime.png](autoc-046-t5-m2-perfect_gen_runtime.png)
- [autoc-046-t5-m2-perfect_rnn_capacity.png](autoc-046-t5-m2-perfect_rnn_capacity.png)
