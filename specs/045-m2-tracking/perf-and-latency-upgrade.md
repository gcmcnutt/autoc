# 045 M1 Latency/IMU Parity & CRRCSim/autoc Performance Upgrade

**Date:** 2026-12-02  
**Feature:** `045-m2-tracking` (rescoped 2026-11-30 → M1 parity, safety & fresh M1 800-gen baseline)  
**Pre-upgrade aborted run:** `045-t1` @ Gen 173/800 (`autoc-9223370240710190678-2026-12-01T17:03:05.129Z`, `logs/autoc-045-t1-m1.log`)  
**Host:** NVIDIA GB10 (`10× Cortex-X925` P-cores @ `3.90 GHz` + `10× Cortex-A725` E-cores @ `2.81 GHz`, `1.66×` P/E ratio)

---

## Executive Summary & Comparison Methodology

During the initial `045-t1` M1 parity bake (aborted cleanly at Gen 173/800, ~21.6% / ~24 h elapsed, ~87–103 h remaining), two findings motivated stopping and landing a targeted upgrade before investing ~4 more days into the 800-generation baseline that will anchor `046-m2-tracking`:

1. **Unavoidable real-world command latency (`24.3 ± 6.1 ms`) vs `10 ms` sim default:** Article 1 hardware bench measurements (`eval-results/bench-20261201/`, settled via flight log v7 `inav_timestamp_us`) measured **`24.3 ± 6.1 ms`** end-to-end command transport latency at `115200` baud; higher baud rates (`230400` and `460800`) both failed MSP CRC on Arduino-mbed `Serial1`. Evaluating the `045-t1` Gen-171 policy at `25 ms` instead of `10 ms` showed an **`-8.3%` to `-8.5%`** raw score drop across all 6 paths and **`+20%` pitch / `+31%` roll** amplification in `3–5 Hz` oscillation RMS.
2. **~2× CRRCSim/`autoc` CPU throughput headroom:** Unloaded 2000 Hz `SIGPROF` profiling on production `-O3 -g -march=native -flto=auto` binaries identified ~48–55% wall-clock overhead in unnecessary per-individual `EvalResults` TCP serialization (~400 GB/gen, `12.8 GB` parent RSS), headless `SDL_PollEvent` X11 polling (`14.4%`), Dryden gust 3×3 matrix setup (`12.9%`), unvectorized `nn_forward_recurrent` + branching `fast_tanh` (`8.9%`), redundant per-substep IMU `sin/cos`/PT1 `exp()` recomputation, dead `verboseString` formatting, and redundant FDM/scenery transcendentals.

> [!IMPORTANT]
> **Cross-build comparability note (per operator):** Scores and trajectories are **NOT bitwise-comparable** across this upgrade because it intentionally adds realistic command latency (`25 ms`), per-tick latency jitter (`±6.0 ms`), gyro bias (`0.6 °/s`), and compass yaw offset (`4.0°`), alongside minor floating-point reassociations in the optimized math paths. Benchmark evaluation therefore focuses on:
> 1. **Measured wall-clock throughput speedup** (apples-to-apples unloaded GB10 benchmarks vs pre-upgrade baseline);
> 2. **Exact train-vs-eval bitwise parity (`Δ = 0.000000`) within the new build** (proving `EvalResultsLite` training scoring equals full `EvalResults` evaluation and that all new per-scenario/per-tick stochastic draws are 100% deterministic);
> 3. **Clean build/test health** (desktop `ctest`, Xiao Cortex-M4 `pio run`, Xiao safety tests, visual-mode guard, and healthy training convergence).

---

## 1. Pre-Optimization Baseline (Verified Data)

### 1.1 Bake Wall-Clock & `044-t1` vs `045-t1` Comparison

The aborted `045-t1` run (`autoc-9223370240710190678-2026-12-01T17:03:05.129Z`) ran at essentially the same per-tick cost as `044-t1` (`+0.7%` `evalUsPerTick`), but reached long flight survival (`~481 ticks/sim`) much earlier in training:

| Run & Generation Window | Wall Time / Gen | `meanTicksPerSim` | `evalUsPerTick` | Notes |
|---|---:|---:|---:|---|
| `044-t1` Gen 160–173 | `471–479 s/gen` | `397–401` | `16.01–16.16 µs` | Shorter mid-bake flights |
| `044-t1` Gen 791–800 | `559–569 s/gen` | `473–481` | `16.01 µs` | Late-bake survival plateau |
| `045-t1` Gen 160–173 (aborted) | `570–586 s/gen` | `475–485` | `16.11–16.24 µs` | Already at `~481 ticks/sim`; Gen 171–173 hit `16.42–16.67 µs` under box contention |

- **`045-t1` Gen-171 training quality snapshot (pre-abort):** `Best = -69291.71`, `0/294` crashes, mean tracking distance `dist = 7.4 m`, `pctInStreak = 36.9%`, `2–3 Hz` pitch power `13%`.
- **Per-generation wall-clock split (`045-t1` Gen 160–173):** `evalSec = 99.0%` (`565–586 s`), `reevalSec = 0.36%` (`2.1 s`), `dmpSerializeSec = 0.03%` (`0.15 s`), `other = 0.56%` (`3.3 s`, vs `0.93 s` in `044-t1`).
- **Live 20-worker CPU & memory split:** 20 `crrcsim` workers used `~17.8 cores` (`~91.5%` CPU); `autoc` parent (20 worker threads) used `~1.68 cores` (`~8.5%` CPU) with **`12.8 GB` RSS**, deserializing and discarding **`~400 GB/gen`** of uncompressed `EvalResults` loopback TCP traffic (`~80 MB` per non-elite individual × `5,000` individuals/gen; `92.4 MB` uncompressed for elite Gen-171).

### 1.2 Unloaded GB10 Benchmarks (Pre-Optimization)

Measured on the completely unloaded GB10 host (`10× Cortex-X925` P-cores @ `3.90 GHz` on CPUs `5–9, 15–19` + `10× Cortex-A725` E-cores @ `2.81 GHz` on CPUs `0–4, 10–14`; `1.66×` single-core P/E ratio):

| Benchmark | Pre-Opt Measurement | Notes |
|---|---:|---|
| **Benchmark A:** `pop=500`, `EvalThreads=20`, 1 gen (`147,000` sims = `500 × 294`) | **`12.14 s`** (`10,851 sims/s`) | Fastest core count (`EvalThreads=18` = `12.75 s` / `+5.0%`; `EvalThreads=10` P-only = `18.52 s` / `+52.6%`) |
| **Benchmark B (P-core):** Single-worker Gen-171 (`294` scenarios, `taskset -c 5`) | **`2.519 s`** | Cortex-X925 @ `3.90 GHz` |
| **Benchmark B (E-core):** Single-worker Gen-171 (`294` scenarios) | **`4.181 s`** | Cortex-A725 @ `2.81 GHz` (`1.66×` slower than P-core) |
| **`autoc` parent RSS (full `pop=5000` bake)** | **`12.8 GB`** | Driven by ~80 MB/individual `EvalResults` buffers |
| **Per-gen `EvalResults` loopback TCP traffic (`pop=5000`)** | **`~400 GB/gen`** | `~80 MB` × `5,000` individuals/gen, discarded after scoring |

### 1.3 Live `SIGPROF` CPU Hotspot Profile (Pre-Optimization)

Collected via 2000 Hz `SIGPROF` `LD_PRELOAD` sampling on production `-O3 -g -march=native -flto=auto` binaries (`7,281` samples on Gen-171 `crrcsim` worker; `16,448` samples on 20-worker `autoc` parent):

- **`autoc` parent (`~8.5%` total box CPU, `1.68` cores):**
  - **`~94%`** in `EvalResults` deserialization, TCP `recv`, and memory allocation/copy (`__memcpy_sve` `18.2%`, `cereal::loadBinary` `17.2%`, `streambuf::xsgetn` `15.1%`, `EvalResults::serialize`/container churn `19.5%`, `__memset_zva64` `10.1%`, `receiveRPC`/`recv`/`AircraftState::serialize` `8%+`).
  - `computeScenarioScores` itself was only `2.4%` of `autoc` (`~0.2%` of total box CPU).
- **`crrcsim` worker (`~91.5%` total box CPU, `~17.8` cores):**
  - Headless X11/SDL event polling (`scheduler.Run()` → `SDL_PollEvent`): **`14.37%`** (~703M Xvfb Unix-socket syscalls/gen).
  - Dryden turbulence `calculate_gust()` (`Eigen::CommaInitializer` + 3×3 multiplies + duplicate `pow()`): **`~12.9%`**.
  - EOM01 / geodesy (`ls_step` + `ls_aux` + `ls_accel`): **`~12.8%`**.
  - NN forward pass (`nn_forward_recurrent` + branching `fast_tanh` with `fdiv #10.0`): **`8.91%`**.
  - `EvalResults` serialization / `EvalTick` copy: **`~8.5%`**.
  - `Cntrl_InavFwRate::Calc` + `rawImuSample` + per-substep IMU `sin/cos` + PT1 `exp()`: **`~8.2%`**.
  - `Power::step` (`mul=2` → 400 Hz): **`7.00%`** *(retained untouched to avoid propulsion physics risk)*.
  - LaRCSim `aero()` & `update()`: **`~5.6%`**.
  - Dead `Global::verboseString` float formatting (`crrc_main.cpp:1001–1079`): **`~3.5–4.5%`**.

---

## 2. Latency Sensitivity & Hardware Evidence

Hardware bench testing on Article 1 (`eval-results/bench-20261201/`, `MATEKF722MINI` + Xiao Sense) settled the actual command transport latency via flight log v7's `inav_timestamp_us`:

- **Measured transport latency at `115200` baud:** **`24.3 ± 6.1 ms`** (reflecting Xiao fetch/eval/send + INAV `100 Hz` `TASK_SERIAL` beat and serial framing wait).
- **Higher UART baud rates ruled out:** Both `230400` and `460800` baud failed MSP CRC on Arduino-mbed `Serial1`, locking the flight link at `115200` baud.

Evaluating the `045-t1` Gen-171 elite policy (trained at fixed `10 ms` latency) across all `294` scenarios at `10 ms` vs `25 ms` demonstrated clear phase-margin degradation:

| Metric (`294` scenarios, Gen-171 elite) | `scale = 0.21` (`10 ms → 25 ms`) | `scale = 1.0` (`10 ms → 25 ms`) |
|---|---:|---:|
| Raw tracking score | **`-8.3%`** | **`-8.5%`** |
| Pitch `3–5 Hz` oscillation RMS | **`+20.0%`** | **`+20.3%`** |
| Roll `3–5 Hz` oscillation RMS | **`+30.8%`** | **`+28.2%`** |
| Excess rotation ratio (`rotRatio`) | **`+8.8%`** | *(same trend)* |

---

## 3. Upgrade Design Summary

### 3.1 Sim-to-Real Latency, Jitter, Gyro Bias & Compass Yaw Parity (Zero `.dmp` Schema Break)

All four new knobs travel exclusively over RPC in `WorkerInit` (`include/autoc/rpc/protocol.h`) and draw deterministically on the worker from an appended 6th slot `ClassSubSeeds::simNoise` (`include/autoc/util/scenario_prng.h`), preserving slots `0..4` (`wind`, `rabbit`, `entry`, `craft`, `camera`) and leaving `EvalResults` at **cereal v6** (`ScenarioMetadata` and `RecordedRunConfig` untouched; 100% compatible with existing `044-t1` `.dmp` archives):

| `.ini` Config Key | Compiled Default | Live `autoc*.ini` Value | Physical Model & Scope |
|---|---:|---:|---|
| `ComputeLatencyMsec` | `10` | **`25`** | Mean command transport delay (still overridable via `AUTOC_COMPUTE_LATENCY_MSEC`) |
| `ComputeLatencyJitterSigmaMsec` | `0.0` | **`6.0`** | Per-tick Gaussian jitter (`2.5σ` clamped, hard-clamped `[5, 45] ms`, rounded to nearest `5 ms` FDM substep → mean `25.0 ms`, std `~6.1 ms`, matching Article 1 `24.3 ± 6.1 ms`) |
| `CraftGyroBiasSigmaDps` | `0.0` | **`0.6`** | Per-scenario 3-axis gyro bias (`2.5σ = ±1.5 °/s`), applied in `applyImuGyroImperfections()` to **both** NN `rawImuSample()` and ACRO `Cntrl_InavFwRate::Calc()` |
| `CraftCompassYawSigmaDeg` | `0.0` | **`4.0`** | Per-scenario world-Z (NED Down) heading offset (`2.5σ = ±10°`), left-multiplied onto `qObs` only (`qObs = q_z(yaw) * qTrue * qBodyFromImu`) with zero body gyro/accel cross-coupling |

### 3.2 Performance Optimizations Implemented (`#1`–`#8`)

| # | Optimization | Target Area | Est. Wall-Clock Cut |
|---:|---|---|---:|
| **1** | **In-worker `EvalResultsLite` scoring** for `!isEliteReeval && !EvaluateMode` (returns compact per-scenario scores + summary counters; elite reeval & `EvaluateMode=1` retain full `EvalResults`) | `protocol.h`, `src/autoc.cc`, `inputdev_autoc.cpp` | `~14–16%` (+ `5,000×` wire cut, eliminates `12.8 GB` RSS) |
| **2** | **Skip headless `scheduler.Run()` (`SDL_PollEvent`)** when `!Global::gui` in headless AUTOC mode (visual mode untouched) | `crrc_main.cpp` | `~12–13%` |
| **3** | **Collapse Dryden `calculate_gust()`** 3×3 `Eigen::CommaInitializer` multiplies to direct diagonal expressions + single `pow(factor, 0.4)` | `windfield.cpp` | `~7–8%` |
| **4** | **Vectorize `nn_forward_recurrent()`** (4-neuron-wide AArch64 NEON column-broadcast GEMV guarded with `#if defined(__ARM_NEON) && defined(__aarch64__)` + portable Cortex-M4 fallback) & **branchless `fast_tanh()`** (`* 51.2f` + `fminf`/`fmaxf`) | `src/nn/evaluator.cc` | `~6–7%` |
| **5** | **Cache per-scenario IMU 3×3 matrix & quaternion + constant PT1/lag `exp()` alphas** (plus direct `LocalToBody` in `rawImuSample()`) | `inav_fw_rate.h`, `sensor_lpf.h`, `cntrl_inavfwrate.cpp`, `fdm_larcsim.cpp`, `inputdev_autoc.cpp` | `~4–5%` |
| **6** | **Gate dead `Global::verboseString` formatting on `if (Global::gui)`** & hoist `cfgfile->getInt("video.enabled")` | `crrc_main.cpp`, `SimStateHandler.cpp` | `~3–4%` |
| **7** | **Eliminate redundant FDM/scenery transcendentals**: lazy `Phi/Theta/Psi` (`eom01`), `sqrt(U_ref/V)` for `Uexp_CD=-0.5` & skip `exp(0)` when not stalling (`fdm_larcsim`), cache `cos/sin(windDir)` (`crrc_builtin_scenery`), skip visual-only `model->update()` / `Video::UpdateCamera()` when headless (`SimStateHandler`) | `eom01.{h,cpp}`, `fdm_larcsim.cpp`, `crrc_builtin_scenery.cpp`, `SimStateHandler.cpp` | `~5–8%` |
| **8** | **Gate `debugSamples` & `capturePhysicsTrace` pre-extraction on `isEliteReeval`** + cache `EOM01*` / `Cntrl_InavFwRate*` pointers | `inputdev_autoc.cpp`, `fdm_larcsim.cpp` | `~1–1.5%` |

### 3.3 Parallel Clean Build (`scripts/rebuild-perf.sh`)

Audited `scripts/rebuild-perf.sh`, `CMakeLists.txt`, and `crrcsim/**/CMakeLists.txt`:
- `-j` had been omitted historically during early runtime-determinism debugging, even though parallel `.cc/.cpp → .o` compilation does not alter FP codegen.
- Zero CMake parallel-make races exist (`inih_config.h` and `crrc_config.h` are generated at configure/generate time, target dependency edges are explicit, `run_autoc_tests` runs sequentially in one recipe, and `-flto=auto` safely avoids nested job oversubscription).
- Re-enabled `make -j"${BUILD_JOBS:-$(nproc)}"` in `scripts/rebuild-perf.sh` and verified bitwise identical eval fitness against the serial build.

---

## 4. Post-Optimization Measured Results (Verified 2026-12-02)

All measurements below were captured on the completely unloaded GB10 host using the fresh parallel perf binary (`scripts/rebuild-perf.sh`, `-O3 -g -march=native -flto=auto`).

### 4.1 Build, Test & Parity Gates

| Verification Gate | Status | Measured Result / Notes |
|---|---|---|
| Clean parallel perf rebuild (`scripts/rebuild-perf.sh`, `-j20`) | **PASS** | **`47.12 s`** wall (`user 500.84 s`, `sys 51.61 s`) vs **`303 s`** serial (**`6.43×` faster**, `-84.4%`); 0 errors, 0 new warnings |
| Desktop test suite (`ctest --test-dir build --output-on-failure`) | **PASS** | **56/56 PASS** (`15.15 s`), including new Mars Climate Orbiter tests for latency/jitter, gyro bias, compass yaw, `EvalResultsLite`, cached IMU, Dryden diagonals, config validation, and vectorized NN |
| Xiao Cortex-M4 compile (`pio run -d xiao`) | **PASS** | **2/2 PASS** (`xiaoblesense_arduinocore_mbed` `0.83 s`, `xiaoble_arduinocore_mbed` `0.84 s`), proving `src/nn/evaluator.cc` portable fallback & `inav_fw_rate.h` compile cleanly on Cortex-M4 |
| Xiao host safety & log v7 (`xiao/test/test_safety_and_log_v7.cc`) | **PASS** | **8/8 PASS** (`-Ofast -ffast-math -fno-finite-math-only -DEIGEN_DONT_VECTORIZE`) |
| Train-vs-Eval bitwise parity smoke (`Pop=20`, `Gens=2`, `294` scens, `Seed=20261202`, live `25 ± 6 ms`, `0.6 °/s`, `4.0°`, `EvalResultsLite` vs full `EvalResults`) | **PASS** | Training pop (`EvalResultsLite`) vs elite reeval (full `EvalResults`): `NN_ELITE_SAME` gen 1 (`-0.054402`) & gen 2 (`-0.057577`), 0 divergences; `nnextractor -g 2` (local cache, 0 S3 GETs) → Eval Run 1: **`NN_EVAL_SAME: fitness=-0.057577`** (**`Δ = 0.000000`**) |
| Replay determinism (Eval Run 2, same seed) | **PASS** | **`NN_EVAL_SAME: fitness=-0.057577`**, **0 diffs** across all `294` per-scenario lines (`[0]..[293]`) |
| Serial-vs-Parallel build runtime parity | **PASS** | `smoke_g2.dat` trained on serial build (`Seed=424242`, stored `-0.602982`) evaluated on fresh parallel build → **`NN_EVAL_SAME: fitness=-0.602982`** (**`Δ = 0.000000`**) |
| Visual-mode sanity check (`autoc_config-eval.xml`, `video.enabled=1`) | **PASS** | Code-verified `Global::gui != NULL` ⇒ `skipHeadlessAutocScheduler == false` (`crrc_main.cpp:840–843,959–969,1000–1076`) and `headlessMode == false` (`SimStateHandler.cpp:73–76,111–112,125–126`), keeping `scheduler.Run()`, `model->update()`, `Video::UpdateCamera()`, HUD/`verboseString`, and `Video::display()` intact |
| Smoke cleanup | **PASS** | Deleted all 19 temporary `s3://autoc-eval` smoke prefixes, `/tmp/opt_verify*`, and `/tmp/autoc-dmp-cache/autoc-eval`; `s3://autoc-m1` and `/tmp/autoc-dmp-cache/autoc-m1` untouched, 0 stray processes |

### 4.2 Apples-to-Apples Throughput & Resource Speedup (Unloaded GB10)

| Benchmark / Metric | Baseline (Pre-Opt, `10 ms` / `0` sigmas) | New Build (`10 ms` / `0` sigmas, apples-to-apples) | New Build (Live `25 ± 6 ms`, `0.6 °/s`, `4.0°`) | Speedup / Delta vs Baseline |
|---|---:|---:|---:|---:|
| **Clean Build (`scripts/rebuild-perf.sh`)** | `303 s` (serial) | `47.12 s` (`-j20`) | `47.12 s` (`-j20`) | **`6.43×`** (`-84.4%`) |
| **Bench A `evalSec`** (`pop=500`, `EvalThreads=20`, `147,294` sims, `Seed=1796144585`) | `12.14 s` | **`5.78 s`** | **`5.80 s`** (r1: `5.80`, r2: `5.80`) | **`2.10×`** (pure) / **`2.09×`** (live) |
| **Bench A `totalSec` / `reevalSec`** | `13.54 s` / `1.25 s` | `6.67 s` / `0.76 s` | `6.68–6.71 s` / `0.76–0.77 s` | **`2.03×`** (`totalSec`) / **`1.64×`** (`reevalSec`) |
| **Bench A Throughput (`#GenSimStats`)** | `10,851 sims/s` | **`22,005 sims/s`** | **`21,851–21,961 sims/s`** | **`2.03×`** (pure) / **`2.01–2.02×`** (live) |
| **Bench A `evalUsPerTick`** (`meanTicksPerSim`) | `19.11 µs` (`86.5`, `12.71M` ticks) | **`9.10 µs`** (`86.5`, `12.71M` ticks) | **`9.14–9.15 µs`** (`86.3`, `12.68M` ticks) | **`2.10×`** (pure) / **`2.09×`** (live; `<0.5%` realism overhead) |
| **Parent Peak RSS** | `12.8 GB` (`pop=5000` training) | **`664 MiB`** (`680,140 KiB`) | **`653–658 MiB`** (`~668k–674k KiB`) | **`~19.7×`** lower RSS (`EvalResultsLite`) |
| **Bench B P-core** (`taskset -c 5`, Gen-171, `294` scens, full `EvalResults`, `Seed=1796232059`) | `2.519 s` | **`1.545 s`** median (`1.533 / 1.545 / 1.546 s`; `boot→293`: `1.594 s`) | **`1.523 s`** median (`1.521 / 1.523 / 1.525 s`; `boot→293`: `1.576 s`) | **`1.63×`** (pure, full RPC) / **`1.65×`** (live, full RPC) |
| **Bench B E-core** (`taskset -c 0`, Gen-171, `294` scens, full `EvalResults`) | `4.181 s` | **`2.479 s`** (`boot→293`: `2.529 s`) | `—` | **`1.69×`** (`-40.7%`) |
| **Projected full `pop=5000` long-flight gen (`~481 ticks/sim`)** | `~586 s/gen` (`~5.4 days` / 800 gens) | `~279 s/gen` (`~2.58 days` / 800 gens) | **`~279–280 s/gen`** (**`~2.58 days`** / 800 gens) | **`~2.09–2.10×`** (**`~2.8 days`** saved per 800-gen bake) |

### 4.3 Key Observations

- **Why Bench A (`2.09–2.10×`) exceeds Bench B (`1.63–1.69×`):** Bench B runs `EvaluateMode=1` (full `~92 MB` `EvalResults`, no `EvalResultsLite`), isolating the pure worker-side compute optimizations (`#2`–`#8`, `1.63–1.69×`). Training Bench A additionally activates `#1` (`EvalResultsLite`), eliminating ~400 GB/gen of loopback TCP serialization/deserialization and `12.8 GB` parent RSS to deliver **`2.09–2.10×`** end-to-end training speedup.
- **Negligible realism overhead (`<0.5%`):** Enabling live `25 ± 6 ms` latency jitter + `0.6 °/s` gyro bias + `4.0°` compass yaw adds `<0.5%` to `evalUsPerTick` (`9.10 → 9.14–9.15 µs`).
- **Perturbations verified active on Gen-171:** Bench B Gen-171 fitness was `-67676.382651` identically across all 3 P-core trials and E-core (`10 ms` / `0` sigmas), dropping to `-59801.885100` (`-11.6%`, identical across all 3 P-core trials) under the live `25 ± 6 ms + 0.6 °/s + 4.0°` perturbations.

