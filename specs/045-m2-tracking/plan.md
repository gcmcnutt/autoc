# Implementation Plan: 045 — M1 Platform Cleanup, Sim-Real Parity, Safety & Fresh M1 Baseline

**Branch**: `045-m2-tracking` | **Date**: 2026-11-11 *(rescoped 2026-11-30; updated 2026-12-03 Phase 0d)* | **Spec**: [spec.md](spec.md)
**Input**: [spec.md](spec.md) (governs), [`coordinate-audit.md`](coordinate-audit.md), [`t2-m1-postmortem.md`](t2-m1-postmortem.md), [README.md](README.md), [research.md](research.md), [`../046-m2-tracking/README.md`](../046-m2-tracking/README.md)

## Summary

Phase 0 delivered the write-through dmp cache (US1), fast resumable BLE v2 + USB dump (US2), N1 drift report (US3), initial Article 1 accel/board calibration & INAV role study (US4), blackbox offline fault flags (US5), and the safety before-record & pilot brief (US7-A).

**Rescoped 2026-11-30:** Following [`coordinate-audit.md`](coordinate-audit.md), 045 now finishes the M1 foundation cleanly — landing all M1 sim-real parity fixes, `.ini` sync + entry dither + `inih` hardening, INAV/Xiao safety hardening (F-01 semantic flags, L2/L3/L4/L6/L8/C1 — L9 INAV IWDG reverted/deferred, flight log v7 `timestamp_us`), `docs/COORDINATE_CONVENTIONS.md` rewrite, remaining Article 1 hardware calibrations (including F-02 external compass alignment), and a **fresh parity-verified M1 800-gen baseline + flight**. All M2 phases (former US8–US11) moved to [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md).

Research changed the picture in five places:
- Un-aided gyro attitude cannot meet < 1° per span: the policy loops ~1000°+ net in pitch every span, so scale factor dominates.
  The companion frame must be **GNSS-velocity-aided**, and its corrections must be smooth (R4).
- The 11-08 freeze and reset are INAV code behaviour: a 1.5 s pull to a frozen GPS fix, an EPH cap, then a hard reset on
  reacquire. `inav_allow_dead_reckoning` played no part. No setting removes the reset (R5).
- The BLE download almost certainly runs at a **23-byte MTU** and silently truncates every chunk, in a strict stop-and-wait
  protocol with no recovery (R2). *(Measured & fixed in US2 via QSPI spurious-BUSY bypass + BLE v2 windowed streaming.)*
- The MANUAL switch is on an **overridden channel**. The pilot escape is the RC9 override switch, not MANUAL (R8).
- The committed logs cannot show mount resonances; they are aliased at 240 Hz (R7).

### Revision 2026-12-03 — Phase 0d Objective & Control-Interface Cleanup Plan *(pre-`045-t3`, spec § Clarifications 2026-12-03 governs)*

**Context:** Following [`t2-m1-postmortem.md`](t2-m1-postmortem.md), `autoc-045-t2-m1` was stopped cleanly at Gen 367/800 after converging into open-loop elevon-`smix` PWM rail-slamming (`pt_cap = 88.5%`, `rl_flips = 10.5/s`, `ac_rl = -0.05`, `smixClip = 97.3%`, INAV `aP_pitch < 0.05` on `95.6%` of ticks). Phase 0d aligns the action interface, primary scoring surface, secondary effort tie-break, selection hygiene, and ES weight regularization cleanly before launching `045-t3`.

**Design stance (operator 2026-12-03, Constitution III/V/VII):** Prefer clean, direct, un-hacked algorithmic designs — use honest dedicated field/key names, remove obsolete/dead shims, and eliminate silent fallback default parameters (`FitnessComputer` requires all 11 args; `EnvelopeState::advance` requires all 4 args). Zero INAV C code change and zero flight log v7 record change; `.dmp` bumps cleanly **v6 → v7** (`EvalResults::kSchemaVersion = 7`) to persist all 10 Phase 0d `RecordedRunConfig` provenance fields so `renderer` and `dmp-dump` carry zero silent fallback defaults and v6 artifacts fail loud.

#### 1. Exact Mathematical Formulas & Locked Defaults *(Operator Approved 2026-12-03)*

1. **Action Interface — INAV Native `rc_expo` (`include/autoc/control/inav_fw_rate.h`):**
   - Verified verbatim against `~/inav/src/main/fc/rc_curves.c:56-60` (`rcLookup`) and `fc_core.c:397-399`:
     $$\text{rcLookup}(s, \text{expo}) = \operatorname{lrintf}\!\left(\frac{(2500 + \text{expo}\cdot(\text{tmpf}^2 - 25))\cdot\text{tmpf}}{25}\right), \quad \text{tmpf} = \frac{s}{100},\; s \in [-500, 500]$$
     For normalized stick/NN command $x = s / 500 \in [-1, +1]$ and $e = \text{rc\_expo}/100 \in [0, 1]$:
     $$y(x) = x\cdot\big((1 - e) + e\,x^2\big), \qquad \omega_{\text{target}} = y(x)\cdot\text{maxRate}$$
   - **Locked value (2026-12-03):** **`rc_expo = 65`** ($e = 0.65$) on `control_profile 1` (shared across roll and pitch, matching INAV's single `stabilized.rcExpo8` applied to both `ROLL` and `PITCH` in `fc_core.c:397-398`).
     - $|x| = 0.30 \to y = 0.123 \implies a_P = \exp(-17.33\,y^2) = \mathbf{0.771}$ (vs `0.210` at `expo=0`).
     - $|x| = 0.50 \to y = 0.256 \implies a_P = \mathbf{0.320}$ (vs `0.013` at `expo=0` — **25× stronger 2 kHz P/D stabilization**).
     - $|x| = 0.70 \to y = 0.468 \implies 112^\circ/\text{s}$ pitch / $168^\circ/\text{s}$ roll.
     - $|x| = 1.00 \to y = 1.000 \implies$ full `±240 °/s` pitch / `±360 °/s` roll authority preserved.
   - **Pilot MANUAL untouched:** `MANUAL_MODE` reads `manual_rc_expo` (`0` in `xiao/inav-hb1.cfg:1920`), strictly independent of `rc_expo` (`fc_core.c:397-398`).
   - Modeled in `InavFwRateGains::rcExpo` via pure `applyInavRcExpo(command, rcExpo)`, loaded as an explicit required XML attribute `rcExpo="65"` on `<roll>` and `<pitch>` in `crrcsim/models/hb1_streamer.xml` (Constitution VII — no silent fallback).

2. **Primary Objective — Unified M1 + M2 Surface 2 (`S2B` Smooth Dome, 3 m Behind Target/Rabbit; `S2A` via `.ini`) (`src/eval/fitness_computer.cc`):**
   - Given target/rabbit position $\mathbf{r}$, unit path tangent $\mathbf{t}$, aircraft offset $\mathbf{p} = \mathbf{x} - \mathbf{r}$:
     $$a = \mathbf{p}\cdot\mathbf{t}, \qquad \boldsymbol{\ell} = \mathbf{p} - a\,\mathbf{t}, \qquad \ell = \|\boldsymbol{\ell}\| \ge 0, \qquad a_{\text{rel}} = a - a_{\text{goal}}, \qquad d_g = \sqrt{a_{\text{rel}}^2 + \ell^2}$$
   - Three continuous, bounded excess terms centered on the goal point $\mathbf{r} + a_{\text{goal}}\mathbf{t}$ with cone apex offset $+a_{\text{apex}}$ ahead of $\mathbf{r}$:
     $$r_{\text{eff}} = \max(0,\; d_g - d_{\text{core}})$$
     $$a_{\text{ahead}} = \max(0,\; a_{\text{rel}} - d_{\text{core}})$$
     $$z_a = a_{\text{apex}} + \max(0,\; -a), \qquad \theta = \operatorname{atan2}(\ell,\; z_a), \qquad \theta_{\text{eff}} = \max(0,\; \theta - \theta_{\text{core}})$$
   - Step score:
     $$s(a, \ell) = \frac{1}{D}, \qquad D = 1 + \left(\frac{r_{\text{eff}}}{S_{\text{behind}}}\right)^2 + \left(\frac{a_{\text{ahead}}}{S_{\text{ahead}}}\right)^2 + \left(\frac{\theta_{\text{eff}}}{C}\right)^2$$
   - **Locked `S2B` defaults (2026-12-03):** **$a_{\text{goal}} = -3.0\text{ m}$** (`FitGoalAlong`), **$S_{\text{behind}} = 5.0\text{ m}$** (`FitDistScaleBehind`), **$S_{\text{ahead}} = 2.0\text{ m}$** (`FitDistScaleAhead`), **$C = 45^\circ$** (`FitConeAngleDeg`), **$a_{\text{apex}} = 0.5\text{ m}$** (`FitApexOffset`), **$d_{\text{core}} = 0.0\text{ m}$** (`FitCoreRadius`), **$\theta_{\text{core}} = 0.0^\circ$** (`FitCoreAngleDeg`). Switching to **`S2A`** flat-ball mode (`d_core = 1.0`, `θ_core = 15°`, `S_behind = 4.5`, `S_ahead = 1.0`, `C = 30°`) is a pure `.ini` edit with zero code changes. Tracker `.ini`s set `TrailDistance = 0.0` (so `FitGoalAlong = -3.0` owns the 3 m behind-target peak with zero double-offset, while `inputdev_autoc` spawns chase at `1.5 × (trailDistance + max(0, -fitGoalAlong)) = 4.5 m` behind target).
   - **Verified properties at locked `S2B` values:**
     - Goal peak $(-3.0, 0)$: $s = \mathbf{1.000}$, $\nabla s = \mathbf{0}$.
     - Crash-hull clearance $(-1.0, 0)$: $s \approx \mathbf{0.463} < 0.50$ (`S2A`: $0.488 < 0.50$); target origin $(0, 0)$: $s \approx \mathbf{0.277}$; ahead $(+1.0, 0)$: $s \approx \mathbf{0.177}$ (smooth across $a = 0$, no 80% cliff).
     - Gravity-fix check at $\ell = 5.0\text{ m}$: $s(-3, 5) \approx \mathbf{0.286} < 0.50$, $s(-6, 5) \approx \mathbf{0.327} < 0.50$.
     - Outer funnel behind peak: $s(-6, 0) \approx \mathbf{0.735}$, $s(-10, 0) \approx \mathbf{0.338}$; strictly bounded gradient $\max\|\nabla s\| < \mathbf{0.40\text{ /m}}$ everywhere.
   - **Exact closed-form `scoreGradientWorld(offset, tangent)`:** Because $z_a \ge a_{\text{apex}} > 0$ everywhere in $\mathbb{R}^3$, $\|\nabla\theta\| = 1/\sqrt{\ell^2 + z_a^2} \le 1/a_{\text{apex}}$ (zero `1/d` cusp singularity anywhere):
     $$\nabla D = \frac{2 r_{\text{eff}}}{S_{\text{behind}}^2}\,\frac{\mathbf{p} - a_{\text{goal}}\mathbf{t}}{d_g} + \frac{2 a_{\text{ahead}}}{S_{\text{ahead}}^2}\,\mathbf{t} + \frac{2 \theta_{\text{eff}}}{C^2}\,\nabla\theta, \qquad \nabla\theta = \frac{z_a}{\ell^2 + z_a^2}\,\hat{\mathbf{e}}_\ell + \mathbf{1}_{a<0}\,\frac{\ell}{\ell^2 + z_a^2}\,\mathbf{t}, \qquad \nabla s = -\frac{1}{D^2}\nabla D$$

3. **Asymmetric Leaky Streak (`src/eval/fitness_computer.cc` + `include/autoc/eval/envelope_state.h`):**
   - Replace hard `streakCount_ = 0` reset with continuous leaky level `streakLevel_ ∈ [0, streakStepsToMax]` (and wall-clock ms equivalent in `EnvelopeState::accum_msec ∈ [0, ramp_msec]` so `SCORE_GRAD_*` weighting stays cadence-invariant and identical on `crrcsim` and `xiao`):
     - Inside (`stepPoints >= FitStreakThreshold`): `streakLevel_ = min(streakLevel_ + 1.0, streakStepsToMax)` (`accum_msec = min(accum_msec + tick_msec, ramp_msec)`).
     - Outside (`stepPoints < FitStreakThreshold`): `streakLevel_ = max(0.0, streakLevel_ - FitStreakDecayRatio)` (`accum_msec = max(0.0, accum_msec - FitStreakDecayRatio * tick_msec)`).
   - Multiplier formula unchanged: $M_t = 1 + (M_{\max} - 1)\cdot(\text{streakLevel}_t / \text{streakStepsToMax}) \in [1, 5]$.
   - **Locked value (2026-12-03):** **`FitStreakDecayRatio = 4.0`** (`+1/tick` inside, `-4/tick` outside at 20 Hz, `100`-tick / 5 s ramp): a single 50 ms graze drops `100 → 96` (`M: 5.0 → 4.84`, ~`0.16` pts instead of a 76-pt cliff), while `1.25 s` outside drains a full 5.0 s streak cleanly.

4. **Secondary Control-Effort Metric (`#3`), Selection Hygiene & L2 Weight Decay *(locked 2026-12-03)*:**
   - **Composite Control Effort (`ScenarioScore::control_effort`, RPC-only, replacing `excess_rotation` in the conditional tie-break while keeping `excess_rotation`/`rotRatio` logged in `#NNGen`):**
     - **Locked formula (Option A + throttle chatter `Δu_th²`):**
       $$e_t = \big(u_{\text{pt},t}^2 + u_{\text{rl},t}^2\big) + \tau_s^2\big((\Delta u_{\text{pt},t})^2 + (\Delta u_{\text{rl},t})^2 + (\Delta u_{\text{th},t})^2\big), \qquad \tau_s = 2.0 \;(\tau_s^2 = 4.0)$$
       *(Throttle chatter `Δu_th²` explicitly added per operator 2026-12-03 so dither cannot migrate onto throttle; steady throttle magnitude remains priced by standalone `energy_score`.)*
       Nyquist pitch/roll rail flip ($|u|=1, |\Delta u|=2$) costs `18.0/tick` (and full 3-axis bang-bang chatter up to `50.0/tick`) vs calm tracking ($|u|=0.25, |\Delta u|=0.05$) costing `~0.07/tick` (>250× ratio).
     - **Crash-safe aggregation:** For crashed scenarios, pad uncompleted ticks `(steps_total - steps_completed)` at worst-case per-tick effort (`50.0/tick`, i.e. `1^2 + 1^2 + 4·(2^2 + 2^2 + 2^2)`, cadence-scaled identically to active ticks) so a 10-tick crasher never outranks a 300-tick flyer.
     - **All-attitude safety:** Inverted level flight commands $u_{\text{pt}} \approx 0, u_{\text{rl}} \approx 0, \Delta u \approx 0 \implies e_t \approx 0$. Smooth Split-S, loops, and rolls stay unblocked because primary tracking survival always filters candidates before the conditional tie-break runs.
   - **Selection Hygiene (`src/eval/fitness_decomposition.cc`, `src/eval/selection.cc`, `src/nn/population.cc`, `src/autoc.cc`):**
     - **Crash-safe `energy_score` (Locked — E1a):** Pad missing ticks `(steps_total - steps_completed)` on crashed scenarios with full-throttle energy (`1.0^{2.5}\cdot\text{kCadenceTickScale}` per missed tick), keeping `energy_score` as its standalone throttle-efficiency axis while closing the early-crasher Case #1 exploit.
     - **Lexicographic Elitism (Locked — `0.5%` band):** Replace raw `sum(score)` sorting in `nn_evolve_generation` (`src/nn/population.cc:128-141`) and `bestIdx` selection (`src/autoc.cc:1668-1675`) with lexicographic elite selection: among individuals within **`0.5%` of `|best_raw_score|`** (preferring zero-crash), pick minimum aggregate `control_effort`. Log both raw-best and lexicographic elite delta if they differ.
     - **Clean up obsolete tie-break naming:** Give the conditional tie-break a clean config/API surface (`ControlEffortTiebreak` / `ScenarioScore::control_effort`) rather than overloading `EnableExcessRotationAxis` / `excess_rotation`; retire unused `ExcessRotationAxisMode::Independent` / dead `stability_score` baggage cleanly (Constitution III).
   - **Mild L2 Weight Decay (`src/nn/population.cc:77-95`, `autoc.ini`):**
     - **Locked value (2026-12-03):** **`NNWeightDecay = 0.003`** (applied in `nn_gaussian_mutation` only, never on elite clones):
       $$w_i \leftarrow (1 - \lambda)\,w_i + \mathcal{N}(0, \sigma^2)$$
     - Equilibrium random-walk RMS $\approx \sigma / \sqrt{2\lambda} \approx 0.65\text{–}1.29$ for $\sigma \in [0.05, 0.10]$, preventing ~5× Xavier `tanh`-relay inflation while preserving nonlinear expressiveness. Log elite `w_rms` in `#NNGen`.

#### 2. Exact Files Touched & Contract Verification

| Surface | Files | Contract / Compatibility Impact |
|---|---|---|
| **INAV firmware (`~/inav`)** | **NONE** (0 C files touched) | Zero firmware rebuild/flash risk. Pure CLI config `set rc_expo = 65` on `control_profile 1` (`manual_rc_expo = 0` untouched). |
| **INAV configs** | `xiao/inav-hb1.cfg`, `xiao/inav-bench.cfg` (applied via `inav_cli_apply.py` + verified in `T110`) | `control_profile 1`: `set rc_expo = 65`; `manual_rc_expo = 0` verified unchanged. |
| **CRRCSim ACRO** | `include/autoc/control/inav_fw_rate.h`, `crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.cpp`, `crrcsim/models/hb1_streamer.xml` | Adds `applyInavRcExpo` + required XML `rcExpo` attribute. Bit-for-bit vs `rc_curves.c:56-60`. |
| **Shared Objective & `SCORE_GRAD`** | `include/autoc/eval/fitness_computer.h`, `src/eval/fitness_computer.cc`, `include/autoc/eval/envelope_state.h`, `include/autoc/eval/cone_constants.h`, `tools/nn2cpp.cc`, `crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp` | `xiao/platformio.ini:38,66` compiles `src/eval/fitness_computer.cc` directly; extending `ConeConstants` + `nn2cpp` + 1 call site in `xiao/src/msplink.cpp:531-569` keeps sim & flight `SCORE_GRAD_*` bit-identical. **Zero flight log v7 (`flight_log_format.h`) binary format break.** |
| **Xiao firmware** | `xiao/src/msplink.cpp` *(1 call site only: lines 531–569 `FitnessComputer` + `score_envelope.advance`)* | **Zero Xiao change for `rc_expo`**; single shared-header sync for new `ConeConstants` / leaky `EnvelopeState` so flight `SCORE_GRAD_*` matches sim. |
| **Scorer, Selection, ES, Tools & Config** | `include/autoc/rpc/protocol.h` (`WorkerInit`, `ScenarioScore`, `RecordedRunConfig` + `EvalResults::kSchemaVersion = 7`), `include/autoc/eval/fitness_computer.h`, `include/autoc/eval/envelope_state.h`, `include/autoc/eval/fitness_decomposition.h`, `src/eval/fitness_decomposition.cc`, `include/autoc/eval/selection.h`, `src/eval/selection.cc`, `include/autoc/nn/population.h`, `src/nn/population.cc`, `src/autoc.cc`, `tools/renderer.cc`, `tools/dmp_dump.cc`, `include/autoc/util/config.h`, `src/util/config.cc`, all 8 `autoc*.ini` | **Clean `.dmp` v6 → v7 provenance bump** (`RecordedRunConfig` persists all 10 Phase 0d knobs; `renderer` & `dmp-dump` construct `FitnessComputer` with all 11 explicit fields and zero silent defaults; `renderer::replayScore` reads recorded `EvalTick::stepScore`; v6 artifacts fail loud per Constitution V & VII). |
| **Unit / Contract Tests** | `tests/inav_fw_rate_tests.cc`, `tests/fitness_computer_tests.cc`, `tests/envelope_accel_inputs_tests.cc`, `tests/fitness_decomposition_tests.cc`, `tests/selection_tests.cc` (or existing lexicase test), `tests/ini_pair_consistency_tests.cc` | Mars Climate Orbiter tests for `rc_expo`, flat-top `SCORE_GRAD`, leaky streak, all 3 exploits, all-attitude safety, and `.ini` consistency. |

#### 3. Ordered Implementation & Verification Steps

1. **Step 1 — Action Interface (`rc_expo`) + Mars Climate Orbiter Test:**
   - Implement `applyInavRcExpo` in `include/autoc/control/inav_fw_rate.h`, wire `rcExpo` in `Cntrl_InavFwRate::readAxis` (`cntrl_inavfwrate.cpp`), and set `rcExpo="65"` on `<roll>` and `<pitch>` in `crrcsim/models/hb1_streamer.xml`.
   - Add Mars Climate Orbiter unit tests in `tests/inav_fw_rate_tests.cc` asserting exact agreement with INAV `rc_curves.c:56-60` (`rcLookup`) across `x ∈ [-1, +1]`, `expo ∈ {0, 50, 65, 70}`, symmetry `y(-x) = -y(x)`, full-throw invariance `y(±1) = ±1`, and `aP(y(0.5)) ≈ 0.320`.
2. **Step 2 — Flat-Top Flight Tube + Offset Apex + Leaky Streak + `SCORE_GRAD` Tests & Xiao Compile:**
   - Update `FitnessComputer` (`fitness_computer.{h,cc}`), `EnvelopeState` (`envelope_state.h`), `ConeConstants` (`cone_constants.h`), `tools/nn2cpp.cc`, `ScoringParams` / `WorkerInit` (`fitness_decomposition.h`, `protocol.h`), `config.{h,cc}`, `inputdev_autoc.cpp`, and the 1 call site in `xiao/src/msplink.cpp:531-569`.
   - Add unit tests verifying: `s ≡ 1.0` and `∇s ≡ 0` throughout the flat core; continuity across `a = 0` (no 80% cliff); bounded `‖∇s‖` everywhere (no `1/d` cusp); numerical finite-difference match of `scoreGradientWorld`; 022 gravity-fix property; leaky streak single-graze (`-4/100`) vs sustained-exit (`1.25 s → 0`) and cadence invariance across `FitnessComputer` & `EnvelopeState`.
   - Verify Xiao builds clean (`pio run -e xiaoblesense_arduinocore_mbed -d xiao`).
3. **Step 3 — Composite Control Effort + Selection Hygiene + `NNWeightDecay` + Exploit & All-Attitude Tests:**
   - Implement crash-safe `ScenarioScore::control_effort` in `computeSingleScenarioScore()` (`fitness_decomposition.cc`), wire it into the conditional lexicase tie-break (`selection.{h,cc}`), close the early-crasher `energy_score` exploit, align elitism (`population.{h,cc}`, `autoc.cc`) with the lexicographic tie-break, add `NNWeightDecay` to `nn_gaussian_mutation` + `w_rms` to `#NNGen`, and sync all 8 `autoc*.ini` files.
   - Add automated tests proving all 3 exploits are closed (Nyquist roll dithering / `smix` rail-slamming loses tie-break; early crasher cannot win `energy_score` Case #1; lexicographic elitism picks calm flyer within score band over violent outlier), plus all-attitude checks (inverted level = `0` effort; smooth Split-S/loop beats non-tracking passive flyer), plus `NNWeightDecay` bounded RMS and `ini_pair_consistency_tests`.
4. **Step 4 — Clean Build, `ctest`, Xiao Compile & Pre-Bake Diagnostic Smoke Gate (G1c):**
   - Operator runs clean `bash scripts/rebuild-perf.sh`, `cd build && ctest --output-on-failure`, and `pio run -d xiao`, plus bitwise train-vs-eval parity check.
   - Run a **150–200 gen diagnostic smoke** (`scripts/train.sh`) and evaluate against SC-008a (`pt_cap < 5%`, `rl_flips < 7/s`, `ac_rl > +0.3`, `smixClip < 10%`, median `aP_pitch > 0.30`, `dist_mean ≤ 7–8 m`, `0/294` crashes, clean tracking on `p2`/`p4`/`p3`/`p5`).
5. **Step 5 — Smoke Review → 800-Gen `045-t3` Bake + Article 1 Bench Verification (`T110`):**
   - Review smoke diagnostic plots & metrics side-by-side against `044-t1` and `045-t2`.
   - Once G1c passes, launch the full **800-gen `045-t3` bake**, update `xiao/inav-hb1.cfg` (`rc_expo = 65`, `manual_rc_expo = 0`), apply to Article 1 via `inav_cli_apply.py`, and verify both the ACRO expo curve and linear pilot MANUAL stick response on the bench in `T110` before flight.

#### 4. Locked Design Knobs (Operator Approved 2026-12-03)

| # | Knob | Locked Value | Notes & Enforcement |
|---|---|---|---|
| **1** | **INAV `rc_expo`** *(roll & pitch shared on `control_profile 1`)* | **`65`** (`|u|=0.5 → 0.256`, `aP=0.32`; `manual_rc_expo = 0` untouched) | Required XML `rcExpo="65"` in `hb1_streamer.xml`; bit-exact `applyInavRcExpo` vs `rc_curves.c:56-60` (`T117`); applied to Article 1 & bench-verified (`T122`/`T110`). Pilot MANUAL stays 100% linear. |
| **2** | **Unified M1 + M2 Surface 2 (`S2B`)** (`FitGoalAlong`, `FitDistScaleBehind`, `FitDistScaleAhead`, `FitConeAngleDeg`, `FitApexOffset`, `FitCoreRadius`, `FitCoreAngleDeg`) | **`a_goal = -3.0 m`**, **`S_b = 5.0 m`**, **`S_a = 2.0 m`**, **`C = 45°`**, **`a_apex = 0.5 m`**, **`d_core = 0.0 m`**, **`θ_core = 0.0°`** *(configurable to `S2A` via `.ini` only)* | Shared `fitness_computer.{h,cc}` / `cone_constants.h` / `nn2cpp.cc` / `xiao/src/msplink.cpp` (`T118`); peak at `(-3, 0)`, crash-hull clear (`s(-1, 0) = 0.463 < 0.50`), `max ‖∇s‖ < 0.40 /m`, `TrailDistance = 0.0` in tracker `.ini`s. |
| **3** | **Leaky Streak Decay Ratio** (`FitStreakDecayRatio`) | **`4.0`** (`+1` in / `-4` out; `1.25 s` drains 5 s streak) | Shared `FitnessComputer::applyStreak` & `EnvelopeState::advance` (`T118`); single 50 ms graze costs `-4/100` instead of a 76-pt guillotine. |
| **4** | **Composite Control-Effort Formula** (`ScenarioScore::control_effort`) | **Option A + throttle chatter (post-expo `y`):** `y_pt² + y_rl² + τ_s²·(Δy_pt² + Δy_rl² + Δu_th²)` with `y = applyInavRcExpo(u, InavRcExpo=65)`, **`τ_s = 2.0`** (`τ_s² = 4.0`), crash-padded at worst-case per-tick effort (`50.0`) | Strictly convex in physical turn rate `y` (worker fail-louds if `hb1_streamer.xml` `rcExpo` drifts from `InavRcExpo`); linear `Δu_th²` prevents dither migrating onto throttle while throttle magnitude stays priced by `energy_score` (`T119`); zero pitch/roll rate cost when inverted level. |
| **5** | **Selection Hygiene & Regularization** (`energy_score`, `NNWeightDecay`, elitism band) | **E1a** (crash-pad missed ticks at `1.0^{2.5}·kCadenceTickScale`, keep `energy_score` standalone) + **`NNWeightDecay = 0.003`** + **lexicographic elitism band `0.5%`** of `|best_raw_score|` | Closes early-crasher Case #1 exploit, stops `tanh`-relay weight inflation, and aligns elite retention with calm tie-break (`T119`); dead `Independent`/`stability_score` shims retired. |

---

### Revision 2026-11-30 (post-audit rescope; spec § Clarifications 2026-11-30 governs)

- **M2 split to 046:** Former Phases 2–4 (US8–US11: camera model, `TrackerSignalMode=PERFECT`, sim-only M2 bake, realistic signal) move cleanly to [`../046-m2-tracking/README.md`](../046-m2-tracking/README.md).
- **Phase 0c M1 Parity, Config, Safety & Doc Sweep** (4 parallel implementation surfaces, integrated & verified by `ctest`, `pio run`, and INAV ARM builds):
  1. **CRRCSim & ACRO parity:** F-10 (25 Hz PT1 gyro filter upstream of P/I/D in `inav_fw_rate.h` / `cntrl_inavfwrate.cpp`), F-09 (elevon `smix ±100` saturation), F-08 (INAV-matched throttle deadzone/idle-step/slope + 1st-order `craftThrustTau` lag), F-03 (wire all 12 IMU imperfection globals into `rawImuSample()` and ACRO gyro feed), F-05 (`entryNorthOffset` / `entryAltOffset` NED signs), F-06 (remove duplicate thermal `* M_TO_FT`), F-07 (arena-derived `ENTRY_SAFE_ALT` clamps), F-11 (`CD_stall` preserved across reset), F-13c (substep order after `ls_accel()`), F-16/F-17 (`DebugSample`, `PhysicsTraceEntry`, `PidInternals`, scenario-reset `elevator`).
  2. **Core config, entry dither, renderer & cleanup:** F-04 (sync all 8 `autoc*.ini` files + `ini_pair_consistency_tests.cc`), enable modest entry position dither (`EntryPositionRadiusSigma`, `EntryPositionAltSigma`), F-07 (`AccelScaleG` fail-loud + `beaconMountY ±0.386`), `inih` hardening (`;#` comments without poisoning string values, unknown-key fail-loud, parse error line numbers, `INI_MAX_LINE`), F-14 (`tools/renderer.cc` Xiao pitch sign negation, text 26×/16× unscaling, `AIRSPEED` speed, v7 decode), F-15 (direct Tait-Bryan `[roll, pitch, yaw]` in `protocol.h`), dead-code removal (`math_utils.h`, `eval_logger.{h,cc}`, unused `generateVariationsFromGPrand`).
  3. **INAV & Xiao safety + Flight Log v7:** F-01 (`MSP2_INAV_LOCAL_STATE` deterministic semantic `uint32_t` status flags replacing truncated `packBoxModeFlags`, bit 24 reserved = 0), INAV L8 (simplified 1-file `msp_serial.c`: unconditionally skip non-MSP bytes on `USART1..USART8`, zero `PG_SERIAL_CONFIG`/CLI change, USB VCP unaffected), **L9 (INAV IWDG watchdog) reverted/deferred** (false-reboot hazards on `flash_erase`/`serialPassthrough`/`esc4way`/`dump all`/`HAL_IWDG_Init` boot-loop & mid-air disarm + airborne gyro recal; upstream INAV 8/9/10 omits IWDG; watchdog lives on Xiao L6 only), C1 (`mspOverrideInit` recovery window audited & deliberately preserved per `c412bfd76` / T057); Xiao L2/L3/L4/L6, F-13b (fresh quat before `resetHistory()`), F-17 (`-fno-finite-math-only`), BLE boot-hang removal, `embedded_pathgen_selector.h` 0.05 rad sync, flight log v7 (`timestamp_us` + `status_flags`, decoded by `flight_logger.html` + `tools/renderer.cc` + `flightlog_decode.py`), `inav-bench.cfg` `smix ±100` parity.
  4. **Docs & Specs:** Rewrite `docs/COORDINATE_CONVENTIONS.md` (all 9 audit findings + F-12 + exact Ground Verification Protocol), rescope `specs/045-m2-tracking/*`, seed `specs/046-m2-tracking/README.md`, update `specs/BACKLOG.md` and `AGENTS.md`.
- **Mars Climate Orbiter rule:** Every coordinate/sign/unit/polarity tweak has an automated unit/sim cross-check test proving BOTH sign and physical magnitude, and every hardware-facing tweak has an explicit bench verification check before flight.
- **Remaining hardware calibration & fresh M1 baseline:** Complete Article 1 calibration (gyro scale T037, **F-02 external compass alignment** T038, outdoor GNSS/mag cal T043–T044, mount/EMI T039–T042, blackbox B1 T051/T054, `inav-hb1.cfg` writeback T049) BEFORE flight; run clean `rebuild-perf.sh` + regression gate + **fresh M1 800-gen bake** (`retain=keep` in `autoc-m1`); bench-verify and fly staged safety + fresh M1 baseline on Article 1.

### Revision 2026-11-12 (operator tasks review; spec § Clarifications 2026-11-12 governs)

- **N3 companion side deferred.** State message v2, flight log v7 fields and per-tick fault flags are not built before the re-fly.
  The blackbox already carries the signals; US5 is met by B1 + an offline flag tool (`nav_span_scan.py` blackbox mode). The two
  contracts stay as the design of record. A log change now comes only with the shadow record, if US6 is adopted.
- **Safety staged.** Before the re-fly: the bench "before" record, the fault timelines, the ANGLE trace and the pilot brief (no
  behaviour change). The B-1 … B-5, B-2a, R-3, R-4 and R-7 changes become a **ladder after the re-fly, one change per step**, each
  bench-proven and flown on a happy-path flight. R-3 starts with a measurement. There is no INAV fork change before the re-fly, so
  the re-fly's INAV build surface is configuration only.
- **F1 split.** Read-through first, write-through second, each checked with a mini run.
- **US6 after the re-fly** (N4): decided with US3's numbers plus the re-fly data, and flown as its own step. The re-fly tests
  hardened all-attitude flight, better blackbox and the improved field download.
- **Blackbox rate**: write bandwidth may force 1:32 with MAG + NAV_ACC on. Gyro-only propagation at 62.5 Hz is coarse (R4 sampling
  term), so the re-fly's drift analysis leans on the GPS specific-force reference. Mount survey stays bench-only (R7).
- **Pilot escape confirmed in source**: RC9 off ⇒ INAV stops merging MSP channels within about one RX frame, whatever the xiao does
  (R8 note).

## Technical Context

**Language/Version**: C++17 (autoc, crrcsim, tools), C (INAV 8.0 fork, branch `autoc`), C++ / Arduino-mbed (xiao, PlatformIO),
JavaScript (Web Bluetooth page `xiao/web/flight_logger.html`), Python 3.11 (analysis, `specs/045-m2-tracking/*.py`)
**Primary Dependencies**: Eigen, cereal, inih, GoogleTest, AWS SDK C++ (S3), CRRCSim LaRCSim FDM; ArduinoBLE 2.1.0 over mbed Cordio;
INAV MSP v2; numpy (analysis)
**Storage**: S3 per-mode buckets (archive of record) + **new local dmp cache** (`AUTOC_DMP_CACHE`); xiao QSPI flash log (**v6 → v7**);
INAV blackbox (SPI flash)
**Testing**: GoogleTest / ctest (autoc: cache, log v7 round-trip, perfect-signal switch, input-layout gate); PlatformIO build gate
(xiao); bench procedures for hardware ([quickstart.md](quickstart.md)); flight analysis scripts as acceptance
**Target Platform**: Linux training box (DGX Spark), xiao nRF52840 BLE Sense, MATEKF722MINI (article 1) and HGLRCF722LITE (article 2)
flight controllers, Android/desktop Chrome (Web Bluetooth)
**Project Type**: multi-surface embedded + simulation + training pipeline
**Performance Goals**: SC-001 zero self-written dmp GETs per report cycle; SC-002 ~300 kB log in < 60 s; shadow frame (after G2) at 416 Hz
(208 Hz fallback) within ~3 % xiao CPU, without disturbing the 20 Hz tick (p95 21.6 ms, 0 overruns today)
**Constraints**: g800 must fly unchanged on the re-fly (no class A / B delay changes, FR-017); xiao log budget nearly full
(~47 KB slack in v6); no INAV fork change before G2 (configuration only); training is detached via `scripts/train.sh`
(Constitution IX); the operator drives `rebuild-perf.sh` and the regression gate
**Scale/Scope**: 4 build surfaces (autoc/crrcsim, xiao, web page, INAV fork); 2 articles; 1 flight before G2; 1 M2 smoke and 1 M2
training run after G2

## Constitution Check

*GATE: checked before research, re-checked after design (below). No violations.*

| principle | applies to | status |
|---|---|---|
| I Testing-first | dmp cache (unit + integration with a temp dir), log v7 round-trip fixture, state-message decode test, perfect-signal switch test, the input-domain script on a fixture | PASS: tests named in the design |
| II Build stability | autoc `rebuild.sh`, xiao `pio run -e xiaoblesense_arduinocore_mbed`, INAV target builds for MATEKF722MINI + HGLRCF722LITE | PASS: gates per surface |
| III No compatibility shims | log v7 (shadow record, after G2, if US6 is adopted) is a clean cut: every consumer updated, old readers refuse new data (R9 consumer list). State-message v2 deferred | PASS |
| IV Unified build | new test registrations and the v7 fixture touch `CMakeLists.txt` ⇒ clean `rebuild-perf.sh`, operator-driven | PASS (flagged in tasks) |
| V Versioned persistence | xiao log v6 → v7 only with the US6 shadow record; dmp schema **unchanged** (the post-G2 signal mode goes to the log + as-run ini, not the dmp: R13 / data-model) | PASS |
| VI Type-domain | new sim code (perfect-signal switch) uses gp_scalar; raw-ok annotations at byte-format boundaries | PASS |
| VII No silent fallback | `AUTOC_DMP_CACHE` unset ⇒ defaults to created `/tmp/autoc-dmp-cache` (logged once); explicitly disabled via `""`/`0`/`off`/`false`/`none` ⇒ logged once, no cache; unwritable / corrupt ⇒ fail loud. The perfect-signal mode is an explicit ini key with no default and is logged at startup | PASS |
| VIII Artifact lifecycle | 044-t1 already `retain=keep` 800/800; cache eviction follows retain classes; the M2 run is tagged per policy | PASS |
| IX Detached training | the M2 smoke and run launch via `scripts/train.sh`; the pre-run build gate applies | PASS |
| X Single backlog | new items (fork estimator fixes, reduced-role build, MANUAL channel move) go to `specs/BACKLOG.md` if not done here | PASS |

## Project Structure

### Documentation (this feature)

```text
specs/045-m2-tracking/
├── spec.md            # governs
├── README.md          # derivation of record + plan research scope
├── plan.md            # this file
├── research.md        # R1–R15
├── data-model.md      # change set, fault flags, shadow record, log v7 budget, drift report, camera record, signal mode
├── quickstart.md      # bench + outdoor procedures, re-fly card, M2 smoke
├── contracts/
│   ├── msp-autoc-state-v2.md    # INAV → xiao state message (+ estimator fields)
│   ├── flight-log-v7.md         # xiao log v7 (fault flags, shadow record)
│   ├── ble-download-v2.md       # windowed, resumable download protocol
│   └── dmp-cache.md             # cache layout, env var, failure behaviour
├── checklists/requirements.md
├── nav_*.py           # N1 tools (existing)
└── (new) span_attitude.py, input_domain.py, imu_shadow_replay.py   # analysis scripts for this feature
```

### Source Code (repository root)

```text
src/util/s3_run_selector.cc          # F1: cache in s3GetDmpBlob / s3PutDmpBlob
tests/dmp_cache_tests.cc             # F1 (new)
xiao/src/bluetooth.cpp               # F2: instrumentation, MTU, windowed streaming, resume, inactivity timeout
xiao/web/flight_logger.html          # F2: instrumentation + copy log, windowed/resume client; v7 decoder
xiao/src/msplink.cpp                 # N3 flags, N4 engage handover, MANUAL comment fix, box-bit check
xiao/include/MSP.h                   # msp_autoc_state_t v2
xiao/src/imu_local.{cpp,h}           # N4 (new): LSM6DS3 FIFO driver + error-state filter (shadow)
xiao/include/flight_log_format.h     # v7: tick flags + estimator fields, ShadowStateRecord
xiao/src/flight_log.cpp
src/analytics/flightlog_decode.py    # v7
tools/renderer.cc                    # v7 reader
tests/flightlog_roundtrip_tests.cc   # v7 fixture
~/inav (branch autoc): src/main/fc/fc_msp.c   # N3: append estimator fields to MSP2_INAV_LOCAL_STATE
xiao/inav-hb1.cfg, xiao/inav-hb1-art2.cfg    # configuration change sets of record (N2)
# Phase 0c M1 parity, config, safety & doc sweep (2026-11-30):
crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.cpp     # F-09 elevon smix ±100, F-10 upstream 25 Hz gyro PT1
include/autoc/control/inav_fw_rate.h                            # F-10 upstream 25 Hz gyro PT1, default maxRate 240
crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.{cpp,h}  # F-03 12 IMU globals, F-05 entry signs, F-08 throttle curve, F-16/F-17
crrcsim/src/crrc_main.cpp                                       # F-05 entryNorthOffset/entryAltOffset NED signs
crrcsim/src/mod_windfield/arena_thermal.cpp                     # F-06 remove duplicate M_TO_FT
crrcsim/src/mod_fdm/fdm_larcsim/fdm_larcsim.cpp                 # F-08 craftThrustTau lag, F-11 CD_stall, F-13c substep order, F-16 trace
include/autoc/autoc.h, include/autoc/eval/scenario_meta_apply.h # F-07 arena-derived ENTRY_SAFE_ALT clamps
autoc*.ini (all 8 files), include/autoc/util/config.h, src/util/config.cc  # F-04 sync, entry dither, F-07 validation, inih hardening
include/autoc/rpc/protocol.h, tools/renderer.cc                 # F-15 Tait-Bryan RPY, F-14 Xiao pitch sign + 26x/16x unscale + v7 decode
~/inav (branch autoc): fc_msp.c, msp_serial.c, msp_override.c  # 3 tiny files only: F-01 semantic flags (bit 24 reserved), L8 1-file UART non-MSP skip (no PG/CLI), C1 preserved comment (L9 IWDG reverted/deferred)
xiao/: msplink.cpp, MSP.h, state.h, flight_log_format.h, flight_log.cpp, bluetooth.cpp, platformio.ini, embedded_pathgen_selector.h, flight_logger.html, inav-bench.cfg  # F-01, L2/L3/L4/L6, F-13b, F-17, boot-hang, v7 log, smix ±100
docs/COORDINATE_CONVENTIONS.md, AGENTS.md, specs/BACKLOG.md, specs/045-m2-tracking/*, specs/046-m2-tracking/README.md
# Phase 0d Objective & Control-Interface Cleanup (2026-12-03, pre-045-t3):
include/autoc/control/inav_fw_rate.h, crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.cpp, crrcsim/models/hb1_streamer.xml  # INAV native rc_expo (bit-exact vs rc_curves.c)
include/autoc/eval/fitness_computer.h, src/eval/fitness_computer.cc, include/autoc/eval/envelope_state.h, include/autoc/eval/cone_constants.h, tools/nn2cpp.cc, xiao/src/msplink.cpp  # flat-top flight tube + offset apex + leaky streak (shared SCORE_GRAD, zero log v7 break)
include/autoc/eval/fitness_decomposition.h, src/eval/fitness_decomposition.cc, include/autoc/eval/selection.h, src/eval/selection.cc, include/autoc/nn/population.h, src/nn/population.cc, src/autoc.cc, include/autoc/rpc/protocol.h, tools/renderer.cc, tools/dmp_dump.cc, include/autoc/util/config.h, src/util/config.cc, autoc*.ini  # composite control_effort tie-break, crash-safe energy_score, lexicographic elitism, NNWeightDecay, zero-fallback APIs, .dmp v7 provenance
xiao/inav-hb1.cfg, xiao/inav-bench.cfg  # control_profile 1: set rc_expo = 65 (manual_rc_expo = 0 untouched)
# M2 phases (former phases 2–4: camera model, TrackerSignalMode=PERFECT, M2 bake) moved to specs/046-m2-tracking/README.md
```

**Structure Decision**: existing multi-surface layout. One new firmware module (`imu_local`) and one new test file. Everything
else edits in place.

## Design by phase

### 0a — front tasks

- **F1 dmp cache** — [contracts/dmp-cache.md](contracts/dmp-cache.md), research R1. Write-through after a successful S3 put;
  read-through with fill on miss; compressed bytes; tmp + rename; key includes the bucket; env var read once; eviction sweep script
  by retain class.
- **F2 BLE** — [contracts/ble-download-v2.md](contracts/ble-download-v2.md), research R2. **Step 1 is instrumentation only**, then
  one operator bench download with the field phone. Then MTU 247 + fail loud on short notify, windowed streaming with offset acks,
  resume by offset, inactivity timeout, connection-interval / PHY requests, MSP traffic paused while downloading on the ground.

### 0b — pre-tasks to G1

- **N1** (US3): the full drift report = the `nav_*` tools + `span_attitude.py` (gyro-only vs INAV) + a GPS-specific-force attitude
  check (the `nav_accel_fit.py` method per window) as the truth reference. Datasheet error terms for MPU6000 / ICM42688P /
  LSM6DS3TR-C fill the R4 budget table.
- **N2 + FR-007a/b + FR-008/8a** (US4): the class-C / calibration change set from research R5 (table), applied as **one recorded
  change set per article**, each setting read back after reboot. Bench and outdoor steps in quickstart.
- **N6** (FR-010): the reduced-role design written into research R8 (done); the pre-re-fly items are the MANUAL / escape
  correction, the box-bit check and the pilot brief.
- **N3 + B1** (US5): *(revised 2026-11-12)* blackbox MAG + NAV_ACC on, `debug_mode VIBE` kept for accWeight, the rate set by the
  write bandwidth (possibly 1:32); faults flagged offline by `nav_span_scan.py` blackbox mode. The companion side
  ([contracts/msp-autoc-state-v2.md](contracts/msp-autoc-state-v2.md), the tick fields of
  [contracts/flight-log-v7.md](contracts/flight-log-v7.md)) is deferred. Bench-verified with the satellite-block test (outdoor).
- **N4** (US6, shadow; *after G2, its own flight*, 2026-11-12): `imu_local` at 416 Hz FIFO; an error-state filter (attitude, velocity, position, gyro bias; GPS velocity
  update at 10 Hz from the existing state message; no resets inside a span; GPS innovation gating with a coast). Engage handover propagates
  INAV's state forward with a gyro ring buffer. Logged at 20 Hz in the ShadowStateRecord. **Replay-first**: the same filter code is
  built for desktop and run against recorded data (`imu_shadow_replay.py` drives it on the blackbox IMU) before it flies. Board
  orientation from a static + rotation calibration on the bench. **Adopt / narrow / defer is decided after the re-fly** with N1's numbers and the re-fly data.
  If deferred, the driver and logging may still fly to collect raw xiao-IMU data.
- **N5**: specified, not built before G2 (phase 4 runs on perfect navigation state, per clarify).

### 0d & 1 — Phase 0d cleanup, diagnostic smoke (G1c), fresh M1 800-gen `045-t3` bake & staged acceptance flights (updated 2026-12-03)

- Land Phase 0d (Steps 1–3 above: `rc_expo`, flat-top flight tube + leaky streak, composite `control_effort` tie-break, crash-safe `energy_score`, lexicographic elitism, `NNWeightDecay`) with automated Mars Climate Orbiter + exploit + all-attitude tests and Xiao compile check.
- Run operator clean `scripts/rebuild-perf.sh` + `ctest` + bitwise train-vs-eval gate, then run the **150–200 gen pre-bake diagnostic smoke** (`scripts/train.sh`) and verify all SC-008a calm-control & tracking gates (**G1c**) before committing compute to the full 800-gen **`045-t3` bake** (`autoc.ini`), pinning `retain=keep` in `autoc-m1`.
- Complete remaining Article 1 hardware calibrations BEFORE flight (T037 gyro scale, T038 **F-02 external compass alignment**, T039–T042 mount/EMI/baro, T043–T044 outdoor GNSS/mag cal, T051/T054 blackbox B1 & sat-block, T049 `inav-hb1.cfg` writeback including `rc_expo = 65` / `manual_rc_expo = 0`).
- Bench-verify every hardware-facing US9 + Phase 0d change (F-01 TX-off failsafe, F-02 compass, F-08/F-09 throttle/elevon polarity, `rc_expo` ACRO curve + linear MANUAL stick response, L2/L3/L4/L6/L8/C1, flight log v7 `timestamp_us` decode) in `T110` before flashing/flying in staged operator-approved steps, culminating in the fresh 045 M1 baseline flight and `outcome.md`.

### M2 Tracking Phases *(moved 2026-11-30 → [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md))*

Camera consolidation & field geometry (former US8), `TrackerSignalMode = PERFECT` + FR-022 input-domain audit (former US9), simulation-only M2 bake on the fresh 045 M1 baseline (former US10), realistic signal (former US11), F-13a `SPAN_RATE` clipping, 041 predictor E1–E2 / topology decision, `tracker_dmp_inspect` warts, and airframe occlusion / `SignalAmbientKnee` field trials all live in [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md).

## Risks

| risk | effect | mitigation |
|---|---|---|
| Article 1's receiver can't do multi-GNSS | class C's main fix lost | firmware check / swap a receiver from stock (FR-008) |
| `init_gyro_cal = OFF` with a stale zero | gyro bias on the re-fly | re-record zero each session (quickstart) |
| Raising `inav_max_eph_epv` hides faults from INAV's own validity | RTH trusts a worse estimate | N3 logs EPH regardless; RTH is not the escape (R8); value pinned from N1 |
| Log v7 overflows the flash budget (only if US6 lands) | lost ticks | data-model budget: fewer ticks per session + erase per session |
| Shadow IMU drain starves the 20 Hz tick (after G2) | control-loop overrun | FIFO + small batches; measured overrun gate on the bench before flight |
| GPS_ONLY with poor EPV | worse Z | only if bench multi-GNSS EPV ≤ ~5 m; else stay on GPS |
| `rc_expo` mismatch between sim (`hb1_streamer.xml`) and Article 1 (`inav-hb1.cfg`) | policy trained on expo flies linear FC (or vice versa) | Mars Climate Orbiter unit test vs `rc_curves.c:56-60` + mandatory `T110` bench ACRO expo & linear MANUAL verification + post-reboot read-back (`FR-009`) |
| Flat-top core too wide or effort tie-break too strong | sluggish acquisition on `p3`/`p5` or entry dither | Gated by 150–200 gen G1c diagnostic smoke (SC-008a: `dist_mean ≤ 7–8 m`, `0` crashes, all-attitude paths `p2`/`p4`/`p3`/`p5` verified) before 800-gen `045-t3` |

## Complexity Tracking

No constitution violations to justify.

## Post-design Constitution re-check

Re-checked after data-model and contracts: log v7 and state v2 are clean cuts with all consumers listed (III, V); the cache's
failure modes are loud (VII); new CMake registrations are flagged for clean `rebuild-perf.sh` (IV). **PASS.**

---

## Closeout & Success Gate (045-t3 Selection, Flight Acceptance & 046 Handoff)

*(Added 2026-12-04 after cross-era comparison `037-t10 → 045-t3 g342` and the `045-t3 g341` input/architecture simplification audit.)*

### Gate 1 — Equal-Env Gen-800 Pareto Selection (`EvalVariationScale = 1.0`)

Do **NOT** blindly select `g800` if it sits on a transient ~5-gen hot spike (as observed at `g304–g309` before `#EliteLexPick` snapped `045-t3` back into the calm basin at `g310`). Evaluate `g800` **plus** the calmest late-gen Pareto troughs (`ctrlEffort` minima within `~1–2%` of peak score) at full **`EvalVariationScale = 1.0`** (noting live `g342` is at `ramp_scale = 0.42`). Required pass criteria for the selected flight candidate:

- **Zero crashes:** `0 / 294` scenarios.
- **Control saturation & mixer headroom:** `pt_cap < 5–10%` (tracking `< 5%`), `smixClip < 10–15%`.
- **INAV ACRO P/D active:** tracking median `aP_pitch > 0.30` and `aP_roll > 0.65`.
- **Command smoothness:** `rl_flips < 5/s`, `ac_rl > +0.70`.
- **Oscillation & G-load transfer headroom:** **`pitch 2–3 Hz ≤ 18–20 °/s`** (preserving `~2.5×` sim→flight transfer headroom for Article 1's `SC-002 ≤ 51 °/s` flight gate), `roll 3–5 Hz ≤ 25 °/s`, `load 1.5–5 Hz ≤ 0.58 g`.
- **Tracking & all-attitude coverage:** `dist_to_goal ≤ 7–8 m`, clean all-attitude tracking across `p2` (Fig8), `p4` (SplitS), `p3` (randomA), and `p5` (randB).

### Gate 2 — Zero-Bake Input Ablation (`T112e`)

Run zero-bake `--zero-input` ablation on the pinned `045-t3` elite for `SCORE_GRAD_X/Y/Z`, `044` craft history (`p/q/r/az` @ −50/−100 ms), `ACCEL_X/Y/Z` (confirming G-load safety on `ACCEL_Z`), `SPECIFIC_ENERGY`, and `−800/−400 ms` target lags (confirming `p3`/`p5`). Record the exact score, crash, load, and path deltas in `specs/045-m2-tracking/outcome.md` as the empirical gate for `046` Layout v5 input pruning (`specs/BACKLOG.md` § `045 deferrals`).

### Gate 3 — Pre-Flight Hardware & Acceptance Flight (`T112b–T112d`)

- **Article 1 pre-flight readiness:** **Fresh wing bands on Article 1** (removing the `044` 11-08 airframe-damping confound), `rc_expo = 65` / `manual_rc_expo = 0` bench-verified (`T122` / `T110`), and all remaining calibrations (`T035b`, `T037`–`T044` incl. **F-02** external compass alignment, `T049`, `T054`/`T054b`) complete and signed off.
- **Acceptance flight targets (vs `044` 11-08 baseline):** `roll 3–5 Hz ≤ 41 °/s`, **`pitch 2–3 Hz ≤ 51 °/s`** (`SC-002`), `pitch 3–5 Hz` reduced, tracking **`≤ 9.1 m` median**, and **`0` safety or flight log v7 faults**.
- **046 Handoff:** Pin the flight-verified `045-t3` run `retain=keep` in `autoc-m1` and record its S3 prefix, genome hash, flight verdict, and `T112e` ablation table in `outcome.md` as the handoff to [`specs/046-m2-tracking/README.md`](../046-m2-tracking/README.md).
