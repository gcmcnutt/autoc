# `autoc-045-t2-m1` Postmortem & Objective/Interface Redesign Notes

**Date:** 2026-12-03  
**Branch:** `045-m2-tracking`  
**Status:** Stopped cleanly via `SIGTERM` at **Gen 367/800** (diagnostic reference only; **not** a flight candidate). Precedes `045` objective & interface cleanup before `045-t3`.

---

## 1. Run Metadata & Stop Record

| Field | Value |
|---|---|
| Run ID / Log | `autoc-045-t2-m1` (`logs/autoc-045-t2-m1.log`) |
| S3 Archive | `default:autoc-m1/autoc-9223370240618711114-2026-12-02T18:27:44.693Z/` |
| Seed | `1796236064` |
| Stop Condition | Clean `SIGTERM` at **Gen 367/800** (`2026-12-02 10:27:44` → `2026-12-03 09:28:00`, **23h 00m 16s**, **539.6M** sims [`539,597,898`]) |
| Gen 367 Metrics | `best = -70,493.16`, `avg = -28,414.60`, `worst = -7.70`, `bestSigma = 0.1061`, `crashes = 0/294` (`rabbitComplete = 294/294`), `rotRatio = 4.99`, `stability = -48,965.07`, `energy = 47,812.64`, `excessRot = 16,569.4` |
| Diagnostic Plots | 11 plots committed alongside this doc (`autoc-045-t2-m1_*.png`, plotted through Gen 334, cache-only) |

**Headline verdict:** `autoc-045-t2-m1` converged into a severe, self-reinforcing **open-loop bang-bang / elevon-`smix` PWM dithering regime**. Every control-aggressiveness metric worsened monotonically through Gen 344 (`bestSigma` already decayed to `0.106` by Gen 367), bypassing INAV's 2 kHz ACRO P/D stabilizer on **95.6%** of ticks. Flying this policy on Article 1 would drive servo heating, excite the 2–5 Hz airframe modes, and sharply regress SC-001/SC-002/SC-005 relative to `044-t1` (11-08 flight).

---

## 2. Key Measurements vs `044-t1` (`g334` / `g800` / 11-08 Flight)

### 2.1 Fleet-Wide Comparison

*`044-t1 g800` band °/s and 1.5–5 Hz load from `specs/044-m1-craft-history/artifacts-t1/MANIFEST.md §7` (`EvalVariationScale = 1.0`, seed `20261018`). `045-t2` metrics from local cached Gen 334 (`gen9666`) and Gen 344 (`gen9656`) `.dmp` files.*

| Metric | `044-t1` g334 (`r=0.42`) | `044-t1` g800 (`r=1.0`) | `044` 11-08 flight | `045-t2` g178 (`r=0.21`) | `045-t2` g334 (`r=0.42`) | `045-t2` g344 |
|---|---:|---:|---:|---:|---:|---:|
| `best` / `crashes` | `-82,907` / `0` | `-103,752` / `0` | — | `-62,725` / `0` | `-68,527` / `0` | `-70,005` / `0` |
| `pctInStreak` / `rotRatio` | `43.1%` / `5.25×` | `49.5%` / `4.27×` | — | `33.4%` / `5.77×` | `35.7%` / `5.29×` | `36.1%` / `5.06×` |
| `dist_mean` / `p95` (m) | `~6.5` / `~23` | `~6.2` / `~21.5` | `9.1` med (`8.6` ex-s1) | `7.39` / `24.26` | `7.94` / `26.34` | — |
| `occ` track / int / pat (%) | `~48 / 28 / 24` | `49.5 / 29.0 / 21.5` | — | `38.0 / 34.0 / 28.0` | `40.7 / 33.4 / 25.9` | — |
| `stability` Σ (logged only) | `-98,750` | `-118,573` | — | `-32,243` | `-37,625` | `-41,433` |
| `q_rms` / `p_rms` (°/s) | `~85` / `~115` | `71` / `105` | — | `95.2` / `139.6` | `91.4` / `122.9` | `95.1` / `108.8` |
| `\|out_pt\|` / `\|out_rl\|` | `~0.50` / `~0.20` | `0.364` / `0.197` | — | `0.905` / `0.711` | `0.930` / `0.622` | `0.946` / `0.555` |
| **`pt_cap` / `rl_cap` (`>0.9`)** | `~0%` / `~0%` | **`0%` / `0%`** | `—` / `0.1%` | `79.9%` / `44.2%` | **`85.0%`** / `25.3%` | **`88.5%`** / `13.1%` |
| `th_cap` (`>0.9`) / `\|Δth\|` | `~35%` / `~0.30` | `~30%` / `0.243` | `78%` / `0.42` | `66.4%` / `0.424` | `38.6%` / `0.365` | — |
| **`\|Δpt\|` / `\|Δrl\|` per tick** | `~0.30` / `~0.20` | `0.171` / `0.144` | `0.25` / `0.25` | `0.455` / `0.809` | **`0.598` / `0.786`** | — |
| **`pt_flips` / `rl_flips` (/s)** | `~6.5` / `~6.8` | `5.2` / `5.8` | `4.3` / `5.8` | `4.7` / `9.5` | **`6.1` / `10.1`** | `6.0` / **`10.5`** |
| **`ac_pt` / `ac_rl`** | `+0.50 / +0.50` | `+0.70 / +0.65` | — | `+0.50 / +0.06` | **`+0.30 / -0.04`** | `+0.31` / **`-0.05`** |
| **Pitch `2–3 Hz` °/s (%)** | `— (15%)` | `21.5 (14%)` | `70.2` ❌ | `— (16.9%)` | **`30.8` (`16.7%`)** | — |
| **Pitch `3–5 Hz` °/s (%)** | `— (20%)` | `17.9 (9%)` | `50.4` ❌ | `— (39.2%)` | **`37.4` (`22.0%`)** | — |
| **Roll `3–5 Hz` °/s (%)** | `— (18%)` | `31.0 (7%)` | `41` ✅ | `— (31.1%)` | **`55.6` (`21.6%`)** | — |
| `load 1.5–5 Hz` / `>6g` | — | `0.58 g` / `0.64%` | `1.90 g` (`1.79` ex-s1) | — | **`1.04 g` / `1.39%`** | — |
| **`smixClip`** | N/A (no `F-09`) | N/A | — | `96.1%` (`t1` g171) | **`97.3%`** | — |
| **INAV `aP_pitch < 0.05`** | — | — | — | — | **`95.6%`** (med `0.000000`) | — |

**Key diagnostic controls:**
- **Not driven by `25 ms` latency / gyro bias / compass yaw:** `045-t1-m1` at g171 (10 ms latency, zero gyro bias/compass yaw) already sat in the exact same basin (`pt_cap = 79.0%`, `|out_pt| = 0.900`, `rl_flips = 9.4/s`, `smixClip = 96.1%`, `qRMS = 94.4 °/s`, `pRMS = 128.0 °/s`), nearly identical to `045-t2-m1` at g178 (`pt_cap = 79.9%`, `|out_pt| = 0.905`, `rl_flips = 9.5/s`).
- **INAV stabilizer disabled:** At `|out_pt| = 0.930` (`223 °/s` vs `σ = 40.77 °/s`), INAV's Gaussian P/D attenuation `aP_pitch < 0.05` on **95.6%** of ticks (mean `0.022`, **median `0.000000`**; `aP_roll < 0.05` on `71.1%`, median `0.0002`). The NN is flying pure open-loop feedforward (`FF = ±500`).
- **Monotonic degradation:** Across `g51 → g99 → g178 → g251 → g334 → g344`, `pt_cap` climbed `77.1% → 82.3% → 79.9% → 85.2% → 85.0% → 88.5%`, `pt_flips` climbed `2.9 → 4.5 → 4.7 → 5.7 → 6.1/s`, `rl_flips` climbed `5.9 → 8.9 → 9.5 → 9.7 → 10.1 → 10.5/s` (Nyquist at 20 Hz, `ac_rl = -0.05`, failing the `≥ 0` de-alias gate).

### 2.2 Per-Path Proof (`p0` Steady-State vs `p3`/`p5` Physical Ceiling, Gen 334)

| Subset | `dMn` / `p95` (m) | `trk%` | `pt_cap` | `pFlp`/`rFlp` | `ac_rl` | `smixClip` | `aP_pt<.05` | `q99`/`p99` °/s | `nz>4g`/`>6g` | `v<10` m/s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`p0 Straight`** | `5.3`/`10.3` | `58.1` | **`84.3%`** | `6.5`/`10.5` | `-0.07` | `96.8%` | `95.1%` | `198`/`277` | `4.5%`/`0.6%` | `1.2%` |
| `p1 Spiral` | `5.5`/`12.2` | `55.9` | `81.4%` | `7.1`/`10.7` | `-0.09` | `96.8%` | `94.7%` | `200`/`289` | `5.4%`/`1.0%` | `1.2%` |
| `p2 Fig8` | `5.8`/`12.3` | `37.6` | `84.3%` | `5.4`/`10.1` | `-0.01` | `97.4%` | `95.4%` | `219`/`309` | `6.0%`/`1.0%` | `1.7%` |
| **`p3 randomA`** | `11.1`/`33.3` | `28.2` | `86.3%` | `5.9`/`9.9` | `-0.03` | `97.6%` | `96.0%` | **`242`**/`328` | **`10.7%`**/`1.9%` | `2.5%` |
| `p4 SplitS` | `5.3`/`10.8` | `52.2` | `84.0%` | `6.3`/`10.0` | `-0.01` | `97.1%` | `95.4%` | `205`/`282` | `5.4%`/`0.7%` | `1.9%` |
| **`p5 randB`** | `11.8`/`27.7` | `16.8` | `87.2%` | `6.0`/`10.0` | `-0.05` | `97.6%` | `96.0%` | **`246`**/`325` | **`11.6%`**/`2.1%` | `2.4%` |
| `p0-2,4 stdy` (`3s+`) | `5.3`/`11.2` | `58.5` | `81.8%` | `7.1`/`10.8` | `-0.10` | `96.9%` | — | `210`/`298` | — | — |
| `entry 0–3s` | `7.2`/`12.1` | `0.0` | `96.7%` | `1.7`/`7.7` | `+0.25` | `100.0%` | — | `130`/`153` | — | — |

- **Not confined to random paths or entry dither:** Even on `p0 StraightAndLevel` in steady-state tracking (`dist = 4.6 m`), the policy pegs `pt_cap = 84.3%` and flips roll at Nyquist (`rl_flips = 10.5/s`, `ac_rl = -0.07`). Steady state (`3s+`) is *more* violent than entry (`0–3s`).
- **`p3`/`p5` physical ceiling:** Path curvature demand is modest (`29.9–32.7 °/s`), yet the craft hammers **`q99 = 242–246 °/s`** (right at the `240 °/s` pitch ACRO cap) and **`nz > 4g` on `10.7–11.6%`** (`> 6g` on `1.9–2.1%`, peak `11.88 g`). **Aerodynamic stall/energy is NOT binding** (`v_p05 = 10.8–11.0 m/s`, `v < 8.5 m/s` only `0.35–0.57%`, `Es` median flat at `50.2 m`).

---

## 3. Root Cause & Historical Pattern (`015`–`045`)

Evolution is finding the exact mathematical optimum of what we measure. Four mechanisms interlock to lock `045-t2` into bang-bang control:

### (a) Pontryagin Bang-Bang Optimum of `fitness_computer.cc`
Per-tick tracking reward (`src/eval/fitness_computer.cc:18-74,84-127`, `autoc.ini:234-247`):
$$s(d,\theta) = \frac{1}{1 + (d/S)^2 + (\theta_c/C)^2}, \quad S = \begin{cases} 7.0\text{ m} & a \le 0 \\ 2.0\text{ m} & a > 0 \end{cases}, \quad C = 45^\circ, \quad \theta_c = \min(\theta, \tfrac{\pi}{2})$$
multiplied by streak $M_t = 1 + 4\cdot\min(\text{streak}, 100)/100 \in [1, 5]$ (`FitStreakThreshold = 0.5`, **hard reset to 0** on a single tick `< 0.5`):
1. **No flat plateau:** $s(d,0)$ climbs monotonically all the way to $d = 0$ (`3 m → 0.845`, `1 m → 0.980`, `0.5 m → 0.995`); shaving `3 m → 1 m` at $5\times$ pays `+6.8 pts/s`.
2. **`1/d` apex cusp singularity:** $|\nabla_\perp s| \propto 1/d \to \infty$ as $d \to 0$ (and $\nabla s$ is fed directly to the NN via `SCORE_GRAD_X/Y/Z`). At $a = -1\text{ m}$, just `1.0 m` lateral error hits $\theta = 45^\circ \implies s = 0.490 < 0.5 \implies$ hard reset.
3. **Discontinuous `a = 0+` 80% cliff:** Crossing the rabbit from $a = -0.01\text{ m}$ to $+0.01\text{ m}$ flips $\theta: 0 \to \pi$, clamping $\theta_c = \pi/2 \implies s: 1.00 \to \le 0.200$ + streak reset.
4. **76-point 1-tick streak guillotine:** Dropping below `0.5` for a single 50 ms tick forfeits the entire 100-tick (5 s) ramp ($\Delta J \approx 75.8\text{ pts}$, ~20–30% of a scenario score).

By **Pontryagin's Maximum Principle**, for bounded inputs $u \in [-1,1]^3$ and $\partial L/\partial u \equiv 0$ ($R = 0$), the Hamiltonian is linear in $u$, so **bang-bang $u_i^*(t) \in \{-1, +1\}$ IS mathematically optimal** everywhere off the unstable single-point apex.

### (b) `F-09` Elevon `smix ±100` Turns Nyquist Roll into a Pitch PWM Dimmer
When `|rawElev| = 0.50` (pegged pitch rail), `mixElevonSurfaces` clamps `left/right = clamp(elev ± ail, -0.5, +0.5)`, yielding `|effElev| = 0.50 - 0.5·|rawAil|` (**`r = -0.994`** between `|out_rl|` and `|effElev|` whenever `|out_pt| > 0.9`). This clips **`97.3%`** of ticks, cutting mean `|effElev|` `0.471 → 0.310` while 25 Hz PT1 (`F-10`) + 50 Hz servo slew + roll inertia low-pass the `10.1–10.5/s` Nyquist roll flips.
- In `044` (independent surfaces), pegging rails caused `190/320 °/s` early airframe rates, so conditional `excess_rotation` pushed `044-t1` off the rails by Gen 120–230 (`pt_cap: 70% → 0%`).
- In `045`, `F-09` cushioned early `qRMS` (`130 °/s` vs `190 °/s`), letting evolution discover roll-as-pitch-dimmer with airframe `rotRatio = 5.29×` matching `044-t1` g334 (`5.25×`).

### (c) Unbounded ES `tanh` Weight Inflation × INAV's Gaussian `aP(u)` Cliff
- Under isotropic ES Gaussian mutation with zero weight decay, weights drift to **~5× Xavier** (already measured on `044-t1`), turning `tanh` into a hard sign-relay with $\partial\tanh/\partial z \approx 0$ (entropically impossible for isotropic mutation to shrink back into $|z| < 0.4$).
- Simultaneously, INAV's fixed-wing ACRO rate loop (`include/autoc/control/inav_fw_rate.h:108-119`, `σ = 0.170·maxRate` = `40.77 °/s` pitch / `61.15 °/s` roll) attenuates P and D as:
  $$a_P(u) = a_D(u) = \exp(-17.33\,u^2)$$
  At `|u| = 0.10`, $a_P = 84.1\%$; at `|u| = 0.20`, $50.0\%$; at `|u| = 0.35`, $12.0\%$; at `|u| = 0.50`, $1.3\%$; at `|u| = 0.80`, $0.0015\%$. Roughly 80–90% of `tanh`'s output range literally switches OFF the 2 kHz stabilizer.

### (d) Historical Pattern (`015`–`045`) & Honest Verdict on `043-t5` Conditional Tie-Break
Across 10+ attempts from `015` through `045`, a **conservation-of-aggression / whack-a-mole law** repeated whenever the primary objective kept rewarding bang-bang:
- `015` bare `Σ|Δu|` → exploited in 1 day by pegging rails (`Δ = 0`).
- `023` / `026` downstream LPF / ACRO PID on stateless FF → starved early evolution, more bang-bang.
- `027` / `033` / `034` scalar penalties or co-equal smoothness/energy lexicase axes → collapsed/stalled on passive gliders.
- `035` MAD ε-lexicase + convex throttle `energy_score` (`stability_score` OFF) → stopped throttle pegging, shifted bang-bang to roll.
- `043-t4` independent `excess_rotation` axis → stalled on passive flyers.
- **`043-t5` conditional `excess_rotation` tie-break (`src/eval/selection.cc:208-218`):** **Necessary *selection* step** (killed passive-flyer dilution), **NOT a complete objective breakthrough**:
  1. **`ε`-barrier:** When bang-bang outscores smooth flight by `> ε`, the tie-break never even compares them — it only picks the least-rotating bang-bang flyer.
  2. **Shrinking population MAD:** As the population converges, MAD tightens and reduces smooth-vs-rough overlap.
  3. **Blind to low-passed command chatter:** Post-plant `∫‖ω‖dt` cannot see `smix`-cancelled Nyquist roll flips or clipped commands (and is roll-dominated).
  4. **Standalone unnormalized `energy_score`:** Early crashers sum fewer ticks and win ~50% of Case #1 starts.
  5. **Raw-score elitism:** Elitism clones raw `sum(score)` without applying the tie-break.
- `043-t6` / `044-t1` plant honesty halved pitch 2 Hz and cut roll 3–5 Hz 60% in flight, but `045` proved **plant honesty alone hits a wall** once honest `F-09` `smix` creates a physically real PWM-dithering exploit invisible to airframe-only metrics.

---

## 4. Inflection-Point Design Notes (Before `045-t3`)

Fixing only a tie-break proxy without fixing the primary objective and action interface will keep repeating whack-a-mole. Before launching `045-t3`, align all three layers:

### 4.1 Action Interface — INAV `rc_expo` (Source-Verified)
Audited in `~/inav` (`src/main/fc/rc_curves.c:56-60`, `fc_core.c:179-198,389-436,634,925,949`, `rx/rx.c:442,510-512,657-664`, `rx/msp_override.c:155-230`, `flight/pid.c:438-442,791-843,1170,1201-1203,1273`):
- **Exact formula:** `rcLookup` maps normalized stick $x \in [-1, 1]$ (after `deadband = 2` µs = `±0.4%`) with $e = \text{expo}/100 \in [0, 1]$ via:
  $$y(x) = x \cdot \big((1 - e) + e\,x^2\big)$$
- **Unconditional on MSP override:** `mspOverrideChannels` overwrites `rcChannels[ch].data` (`msp_override_channels = 47`) *before* `getAxisRcCommand` applies `stabilized.rcExpo8`. There is **no** bypass for `MSP_SET_RAW_RC` in ACRO.
- **Current Article 1 parity:** Both `xiao/inav-hb1.cfg` and live dump (`/tmp/art1-live-dump-20261202.txt`) match identically on active `control_profile 1`: **`rc_expo = 0`**, `roll_rate = 36` (`360 °/s`), `pitch_rate = 24` (`240 °/s`), `fw_iterm_lock_rate_threshold = 40`, matching CRRCSim's linear `Cntrl_InavFwRate` (`include/autoc/control/inav_fw_rate.h:154`).
- **Deployment lever:** Setting `rc_expo` (e.g., `60–70`) expands fine NN resolution inside INAV's linear damped ACRO well (`|u_eff| < 0.35`, where $a_P$ stays alive and `smix` stays unclipped) while preserving full `240/360 °/s` emergency/aerobatic authority at full stick. It is either a **pure INAV config + 3-line CRRCSim model knob** (zero INAV or Xiao firmware changes), or **Xiao + sim expo** if the pilot prefers linear manual ACRO sticks on `control_profile 1`.

### 4.2 Primary Objective Cleanup (Break Pontryagin Bang-Bang at the Root)
- **Flat-top "flight tube":** Set $s \equiv 1.0$ (strictly zero gradient) inside a physical tracking core (e.g., `2–3 m` behind the rabbit, $\theta \le 25\text{–}30^\circ$), with a **rounded/offset apex** slightly ahead of the rabbit that eliminates both the `1/d` lateral cusp singularity and the `a = 0+` 80% cliff.
- **Gentle outer funnel:** Smooth monotonic pull outside the core for intercept/acquisition (`p3`/`p5` and entry dither) without sharp score cliffs.
- **Leaky / soft duration bonus:** Replace the 76-pt 1-tick hard streak reset with leaky accumulation/decay — preserving whole-flight selection pressure inside each per-scenario score vector without rewarding frantic 50 ms rail-slamming to save a 5-second streak. *(Longer-term alternative: micro-segment lexicase scoring, filed in `specs/BACKLOG.md`.)*

### 4.3 Secondary Effort Metric, All-Attitude Safety & Optimizer Hygiene
- **Composite secondary metric inside conditional tie-break:** Measure command effort and slew per axis — $u^2 + \tau^2 \Delta u^2$ — **or** **excess-over-maneuver-envelope + $\Delta u^2$ + `smix` headroom** (`max(0, |rawE| + |rawA| - 0.5)²`), so sustained all-attitude aerobatics (hard turns, loops, Split-S, inverted flight) are **not** penalized while Nyquist roll dithering (`Δu²`), pegged-rail open-loop flight (`u²` / `smix` clip), and cross-axis substitution are all priced simultaneously.
- **Selection & optimizer hygiene:**
  1. **Lexicographic elitism** matching the conditional tie-break (stop cloning raw `sum(score)` alone).
  2. **Crash-safe `energy_score`** (per-step normalized or conditional on tracking survivors so early crashers stop winning Case #1 starts).
  3. **Mild L2 weight decay** (and optionally layer-scaled mutation $\sigma_l$) in ES mutation to prevent unbounded 5× Xavier `tanh` relay drift.
