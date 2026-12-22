# 045 M1 platform cleanup, sim-real parity, safety & fresh M1 baseline — outcome (2026-12-06)

**Scope:** Rescoped 2026-11-30 (M2 camera/tracking split cleanly to [`046-m2-tracking`](../046-m2-tracking/README.md)) to finish M1 platform cleanup (US1 local dmp cache, US2 BLE v2 + USB log download, US3 N1 drift report, US4 Article 1 hardware calibration & `inav-hb1.cfg`, US5 blackbox nav-fault flags), Phase 0c M1 sim-to-real parity & safety sweep (audit F-01–F-17, L2/L3/L4/L6/L8, flight log v7, `docs/COORDINATE_CONVENTIONS.md`, Mars Climate Orbiter tests), Phase 0d objective & control-interface cleanup (`rc_expo = 65`, Unified `S2B` `-3 m` goal, post-expo `control_effort` tie-break, `E1a`, `0.5%` lex elitism, `NNWeightDecay = 0.003`), and a fresh parity-verified 800-gen M1 baseline (`045-t3 g800`) validated in the air on Article 1.
Spec of record: [spec.md](spec.md) · Eval & ablation: [t3-m1-eval.md](t3-m1-eval.md) · Manifest: [MANIFEST.md](MANIFEST.md) · Flight 1 raw logs: [`flight-results/flight-20261206/`](../../flight-results/flight-20261206/) · Prelim handoff: [SPARK_HANDOFF_FLIGHT_20261206.md](SPARK_HANDOFF_FLIGHT_20261206.md).

**Result in one paragraph.** Every platform, navigation, telemetry, safety, and simulation-parity upgrade worked cleanly on the first flight (`2026-12-06`, 4 engaged spans / `105.9 s` / `2,119` ticks, `0` failsafes, `0` drops, `0` overruns, `0` nav jumps): `GPS_ONLY` halved vertical estimator error vs `11-08` `BARO` (`7.58 → 3.77 m`), `AIR_4G` eliminated high-G GPS velocity clamping (`0.92–0.95×` up to `5 g`), 2-GNSS GPS held `9.94 Hz` cleanly, external compass alignment (`align_mag = 1730/0/900`) verified within `+0.66°` in flight with zero motor EMI, unrolled `nn2cpp` cut Cortex-M4 eval cycles `4.6×` (`188,845 → 40,931`), and flight log v7 (`inav_timestamp_us`) resolved true airborne command transport delay across `n = 2,175` transitions to **`26.6 ms` mean (deconvolved jitter `σ ≈ 0.6–2.0 ms`)**. In the air, **`045-t3 g800`** achieved the best roll smoothness, command calmness, and streak tracking in project history (`roll 3–5 Hz = 34.2 °/s`, `-66.2%` vs `10-18` **SC-001 PASS**; `pitch 3–5 Hz = 46.6 °/s` raw **PASS** / `42.8 °/s` mean-rem `-13.9%`; median `dist_to_rabbit = 9.5 m` / `dist_to_goal(-3 m) = 8.05 m` **SC-003 PASS**; `in_streak = 13.1%`, `1.64×` `11-08`). However, **`pitch 2–3 Hz` rose to `79.0 °/s`** (**SC-002 low MISS**) and **`accel_z 1.5–5 Hz` hit `2.21 g`** (**SC-005 MISS**). **Root cause resolved cleanly:** Article 1 with fresh wing bands has a stiffer `3.22 Hz` short-period airframe (`Cm_a/I_yy ≈ -101` vs XML `-59`) where untuned INAV `fw_ff_pitch = 70` (`tpa_rate = 0`) already overshoots **`1.8–2.4×`** in pure `PILOT_ACRO` (even at idle glide), creating a `|H_cl(2.7 Hz)| = 2.20` inner loop (`1.5×` hotter than sim `1.46`) that trips a `2.5 Hz` closed-loop PIO under Xiao once `aP_pitch` attenuates. Simulation A/B on `g800` confirms **`fw_ff_pitch: 70 → 50`** restores `0/294` crashes on the stiff `12-06` plant and cuts `pitch 2–3 Hz` by `-32%` (`-54%` in `3–5 Hz`, `-29%` load) at only `-2.6%` fitness cost — ready for a quick Article 1 tuned-INAV re-fly while **`045-t3 g800` is pinned as the `046` M1 source baseline**. **Exit verdict: Platform & M1 baseline READY FOR 046; SC-002 / SC-005 carried to tuned-INAV Flight 2 & subtle `046` plant update.**

---

## 1. Flight Acceptance Gates (`10-18` vs `11-08 clean` vs `12-06`)

Canonical [`specs/044-m1-craft-history/flight_gates.py`](../044-m1-craft-history/flight_gates.py) (20 Hz Xiao ticks, 128-sample Hann Welch, median across engaged spans; `11-08` excludes nav-faulted Span 1):

| Metric | `10-18` (`043-t6 g752`, ref) | `11-08` clean (`044-t1 g800`) | **`12-06` (`045-t3 g800`)** | Δ vs `10-18` / `11-08` | Verdict |
|---|---:|---:|---:|---:|---|
| **`roll 3–5 Hz` RMS** (raw / mean-rem) | `101.12` / `99.13` | `39.99` / `39.99` | **`34.18` / `33.83 °/s`** | **−66.2% / −14.5%** | **SC-001 PASS** (`< 82`, `≤ −15%`) |
| **`pitch 3–5 Hz` RMS** (raw / mean-rem) | `56.58` / `49.73` | `50.37` / `42.06` | **`46.56` / `42.81 °/s`** | **−17.7%** raw / **−13.9%** m | **SC-002 high:** raw **PASS**, mean-rem rel MISS |
| **`pitch 2–3 Hz` RMS** (raw / mean-rem) | `52.00` / `45.72` | `70.67` / `63.75` | **`79.01` / `70.41 °/s`** | +51.9% / +11.8% | **SC-002 low MISS** (`≤ 51`) |
| **`accel_z 1.5–5 Hz` RMS** (mean-rem) | `1.91 g` | `1.79 g` | **`2.21 g`** | +15.3% / +23.5% | **SC-005 MISS** (`< 1.88`) |
| **Median `dist_to_rabbit`** *(goal `−3 m`)* | `12.18 m` | `8.61 m` | **`9.50 m`** *(**`8.05 m`** to goal)* | **−22.0%** vs `10-18` | **SC-003 PASS** (`9–14 m`) |
| **`in_streak` (`step_score ≥ 0.5`)** | `1.52%` | `7.97%` | **`13.09%`** *(Sp3 `17.27%`)* | **8.6× / 1.64×** | Strong tracking gain |
| **Cmd zero-cross flips/s (rl / pt / th)** | `7.26 / 3.77 / 2.58` | `5.41 / 4.26 / 5.17` | **`2.92 / 3.19 / 1.21 /s`** | **−46% / −25% / −77%** vs `11-08` | Calmer commands across all 3 axes |
| **Cap `\|u\| > 0.9` (rl / pt / th)** | `3.3% / 0.7% / 88.0%` | `0.0% / 1.4% / 75.2%` | **`1.7% / 13.9% / 48.5%`** | *(note `rc_expo=65`: `0.90` = `78.9%` rate)* | Throttle cap −26.7 pp; pitch cap matches sim `14.2%` |
| **Xiao timing / `dwtEvalCycles`** | — | `188,845` cycles | **`13.0 / 20.8 / 35.4 ms`**, **`40,931`** | **4.6× faster eval** | `0` overruns / resyncs / drops |

*Note on `nav_span_scan.py --blackbox --eph-cap-cm 3000`:* Flagged Span 2 only for a benign `0.65 s` `LOW_SATS` dip (`5` sats, `15.90–16.55 s`). Zero `INVALID_XY/Z`, `UNTRUSTED`, `FROZEN`, `STEP_XY/Z`, `GPS_GAP`, or `FAILSAFE` events across all 4 spans (`navEPH ≤ 3.83 m`, horizontal residual `p99 = 0.69 m`, max `1.54 m`), so all 4 spans are valid.

---

## 2. Platform, Nav, Compass, BARO, GPS & V7 Latency Verification

1. **V7 Airborne Transport Delay (`inav_timestamp_us` → blackbox `rcCommand`):**
   Applying INAV's `rc_expo = 65` cubic lookup (`0.83 µs` MAE on the `+40 ms` ZOH plateau) yields **`n = 2,175` exact step-edge transitions**:
   - **Roll (`n = 988`):** mean **`26.6 ms`**, med `26.4 ms`, raw std `5.0 ms` (deconvolved true `σ = 1.2 ms`)
   - **Pitch (`n = 1,125`):** mean **`26.7 ms`**, med `27.0 ms`, raw std `4.9 ms` (deconvolved true `σ = 0.6 ms`)
   - **Throttle (`n = 62`):** mean **`25.9 ms`**, med `25.4 ms`, raw std `5.3 ms` (deconvolved true `σ = 2.0 ms`)
   - The `±5–6 ms` spread seen in both the bench check and laptop handoff was almost entirely the `59.2 Hz` (`16.9 ms`) blackbox quantization (`16.9 / √12 = 4.88 ms`). True airborne latency is **`26.6 ± 1–2 ms`**, validating our `25 ± 6 ms` sim parity model as accurate in mean and conservative on jitter.
2. **`inav_default_alt_sensor = GPS_ONLY` vs `BARO` (`11-08` comparison):**
   - Engaged G-frames: `std(navPos[2] - GPS_alt)` **halved** (`7.58 m` on `11-08` BARO → **`3.77 m`** on `12-06` `GPS_ONLY`; `p05..p95` narrowed from `[-8.2, +17.2]` to `[-5.5, +7.0] m`). `navVel[2]` vs `GPS_velned_z` RMS fell `4.45 → 3.56 m/s` and lag halved (`0.30 → 0.14 s`).
   - Meanwhile raw `BaroAlt` on `12-06` still had `std(Baro - GPS_alt) = 7.67 m` with AoA/G-load pressure spikes (`dBaro/dt` `−564` to `+602 m/s`, `r = −0.327` with `acc_z`: `+38.9 m` suction at `−4.2 g`, `−19.7 m` ram at `+5.6 g`).
   - *Trade-off noted:* `GPS_ONLY` drifted `−6.64 m` by landing (vs `BaroAlt` `+3.56 m`) and showed `8–13 m` transient lag during rapid 4–5 g climbs/dives under INAV's slow `w_z_gps_p = 0.2 / w_z_gps_v = 0.1`, but remains a `2×` net improvement over un-shielded fuselage BARO.
3. **`gps_dyn_model = AIR_4G` & 2-GNSS (`gps_ublox_use_glonass = OFF`):**
   - `span_attitude.py` confirms `AIR_4G` solved the `10-18`/`11-08` `AIR_2G` load clamping: `|f_gps|/|f_imu|` held **`0.95` at `2.5–3.5 g`** and **`0.92` at `3.5–5.0 g`** (vs `0.70–0.80` on `11-08`), cutting GPS velocity lag from `0.15 s` to **`0.10–0.125 s`**.
   - Cadence held **`9.94 Hz`** (`p95 = 101.5 ms`, `max = 201.8 ms`, `0` nav jumps), with `8` sats on `89%` of frames (`7` on `10%`, `6` on `0.9%`, `5` on `0.4%`). Watch satellite margin in steep banks, though `navEPH ≤ 3.83 m` had `8×` headroom to `30 m`.
4. **External Compass (`align_mag = 1730/0/900`), Vibration & Attitude:**
   - `nav_accel_fit.py`: best heading offset **`−4°`** (flat to `0°`, `13.55` vs `13.59 m/s²`), `clip max = 0`.
   - Adapted 59 Hz `nav_heading_check` (`n = 27` straight-ish blocks across 5 sectors): **`+0.66°` constant mag bias**, cleanly separating a `~2.3 m/s` wind crab (`9.25°` 1st harmonic, `1.74°` residual). *(Follow-up: lower `nav_heading_check.py`'s `m.sum() < 50` gate for 59 Hz blackbox.)*
   - `|magADC|` stayed flat (`974–1006`, `r = −0.053` vs `motor[0]`) from idle to full throttle — **zero ESC/motor EMI**.
   - `span_attitude.py`: whole-span attitude errors `11–18° ± 9–11°` (`~1.5σ` of zero), `gyro-vs-inav` divergence `1–12°`.
5. **US1 dmp cache, US2 BLE v2 + USB dump & Xiao v7:**
   - Local dmp cache (`AUTOC_DMP_CACHE`, fail-fast default) kept training/eval analytics zero-egress; BLE v2 (`~20 s` full dump, reload-persistent resume) and USB `DUMP:` produced **byte-for-byte identical** logs (`SHA-256 4e6f6320…31308c5a`, CRC32 `3B29464D`).
   - Xiao v7 `status_flags`: `2,119 / 2,119` (`100.0%`) clean `ARMED | MSP_OVERRIDE | RX_LINK_OK | NAV_POS_XY | NAV_POS_Z | GPS_XY | GPS_Z`, `0` failsafes (`IDLE` on `11,383 / 11,383` blackbox frames).

---

## 3. Root-Cause Analysis of `pitch 2–3 Hz` & Sim A/B of `fw_ff_pitch`

### Why `pitch 2–3 Hz` hit `79.0 °/s` in flight while `045-t3` sim stayed at `23.2 °/s` (raw) / `14.9 °/s` (mean-rem)
1. **Short-period resonance + `fw_ff_pitch = 70` already overshoots `1.8–2.4×` in `PILOT_ACRO`:** Even with Xiao OFF and at **idle glide** (`t_rel = 168.5 s`, `mot = 1126`, `cmd = −59 → −118 °/s`, `2.00×`), short pitch pulses overshoot `1.8–2.4×`, while sustained `2 s` pulls track `0.85–0.98×` (and roll pulses overshoot `1.5–2.0×` at cruise power `mot = 1765`). Because $q(s)/\delta_e(s) = M_\delta (s - Z_\alpha)/(s^2 + 2\zeta\omega_n s + \omega_n^2)$ has a lead zero at $Z_\alpha$, bare airframe gain rises `~3.5×` from `0.4 Hz` (`0.25 °/s/µs`) to `2.7–3.1 Hz` (`1.01 °/s/µs`). Sizing `fw_ff_pitch = 70` (`2.26 µs/(°/s)`) for `0.4–0.8 Hz` turns (`|H_cl| = 0.50–0.57`) automatically creates **`|H_cl(2.73 Hz)| = 2.20`** when `aP_pitch` is attenuated.
2. **Stiffer real airframe on fresh wing bands vs `hb1_streamer.xml`:** Cross-flight 50 Hz FRF & `airframe_id.py` (verified invariant to `240 → 60 Hz` decimation within `< 3°`) show the exact wing-band stiffness progression:
   - `10-18` (fresh): `f_n = 2.70 Hz, ζ = 0.55`, roll corner `5.05 Hz`, `|H_cl(2.73)| = 1.54`
   - `11-08` (tired bands): `f_n = 2.68 Hz, ζ = 0.38`, roll corner `2.97 Hz`, `|H_cl(2.73)| = 1.86`
   - **`12-06` (fresh bands, `V = 15.4 m/s`)**: **`f_n = 3.22 Hz, ζ = 0.39` (`Cm_a/I_yy ≈ −101`)**, roll corner **`7.45 Hz`**, **`|H_cl(2.73 / 3.91 / 4.69 Hz)| = 2.20 / 2.15 / 1.92`** with `20–25°` less lag on every span.
   - **`045-t3` SIM (`hb1_streamer.xml`, `V = 14.0 m/s`)**: matches flight below `1.25 Hz` (`0.54–0.60` vs `0.50–0.57`), but has `f_n = 2.20–2.44 Hz, ζ = 0.46` (`Cm_a/I_yy = −59`), peaking at `|H_cl| = 1.48` and rolling off to `0.96` (`3.9 Hz`) / `0.38` (`4.7 Hz`).
3. **Closed-loop PIO amplification:** Under the `1.5×` hotter real inner loop (`2.20` vs `1.46`), `g800`'s `craft_hist_8` damping over-corrects, pushing `|axisRate[1]|` median `64 → 84 °/s` (`p90 = 195 °/s`) and collapsing `aP_pitch` (`0.292 → 0.122`, `0.06` in turns). With INAV P/D attenuated out, total 20 Hz loop phase (`26.6 ms` transport + `25 ms` ZOH + `−65°` plant + NN history) hits `−180°` at `~2.5 Hz`, driving NN `ar23` up `2.94×` (`15.8 → 46.4 °/s`) → `79.0 °/s` pitch rate and `2.21 g` load.
4. **Mechanical trim note:** In `PILOT_MANUAL` glide, the pilot held `rcCommand[1] = −69..−78 µs` (~16% up-elevon), eating pull-up servo headroom (`servoSat = 34.6%` in AUTOC).

### Simulation A/B of `fw_ff_pitch` on `045-t3 g800` (294 scenarios, `tier0-repro` seed)

Evaluated `g800` unmodified across nominal `hb1_streamer.xml` (`Cm_a = −0.55, Cm_q = −1.0, Cm_de = −0.36`) and a `12-06`-matched stiff plant (`Cm_a = −0.95, Cm_q = −1.92, Cm_de = −0.58`, preserving DC gain `Cm_de/Cm_a ≈ 0.61` and lifting `f_n` to `3.22 Hz`):

| Case (`hb1_streamer.xml` + INAV pitch) | Fitness | Crashes | `strk%` | `dist` | `ar23` | `p23` / `p23m` | `p35` | `r35` | `az_m` | `aP` | `H(0.5)` | `H(2.8)` | `H(3.1)` | `H(3.9)` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `nom  ff=70 P=15 I=5` *(baseline)* | `-97,994.8` | `0` | `50.7%` | `5.68 m` | `15.8` | `23.2 / 18.4` | `16.8` | `10.5` | `0.44 g` | `0.293` | `0.54` | `1.46` | `1.48` | `0.96` |
| `nom  ff=50 P=15 I=5` | `-89,356.7` | **`0`** | `47.4%` | `5.86 m` | `13.1` | `13.7 / 10.0` | `7.3` | `8.9` | `0.32 g` | `0.077` | `0.47` | `0.97` | `0.95` | `0.53` |
| `nom  ff=40 P=15 I=5` | `-71,918.6` | `2` | `42.3%` | `6.16 m` | `12.9` | `11.3 / 8.0` | `5.8` | `8.3` | `0.27 g` | `0.018` | `0.41` | `0.67` | `0.66` | `0.40` |
| `nom  ff=40 P=25 I=10` | `-74,800.0` | `1` | `42.3%` | `6.17 m` | `12.6` | `11.1 / 7.8` | `5.8` | `8.1` | `0.27 g` | `0.017` | `0.42` | `0.61` | `0.66` | `0.46` |
| `1206 ff=70 P=15 I=5` *(flown twin)* | `-93,980.8` | `1` | `50.4%` | `5.51 m` | `15.5` | `25.1 / 19.8` | `27.8` | `12.7` | `0.41 g` | `0.290` | `0.53` | **`1.85`** | **`1.84`** | **`1.78`** |
| **`1206 ff=50 P=15 I=5` *(sweet spot)*** | **`-91,560.9`** | **`0`** | **`47.9%`** | **`5.60 m`** | **`12.6`** | **`17.1 / 12.7`** | **`12.9`** | **`9.6`** | **`0.29 g`** | `0.114` | **`0.48`** | **`1.32`** | **`1.40`** | **`1.00`** |
| `1206 ff=40 P=15 I=5` | `-74,848.8` | `2` | `43.2%` | `5.91 m` | `12.6` | `14.6 / 10.2` | `10.5` | `8.6` | `0.25 g` | `0.025` | `0.41` | `0.94` | `1.07` | `0.84` |
| `1206 ff=40 P=25 I=10` | `-76,839.6` | `1` | `43.0%` | `5.93 m` | `12.8` | `14.4 / 9.9` | `10.0` | `8.8` | `0.25 g` | `0.024` | `0.42` | `0.98` | `1.05` | `0.81` |

**Takeaway:**
- **`fw_ff_pitch = 50` (`kFF = 1.613`) is the clear sweet spot** for flying unmodified `g800` on Article 1: on the stiff `12-06` plant it eliminates the `1/294` crash, brings `|H_cl(2.3–3.9 Hz)|` (`1.03–1.40`) right back onto the nominal trained plant (`1.30–1.48`), and cuts `pitch 2–3 Hz` by `−32%` (`−36%` mean-rem), `pitch 3–5 Hz` by `−54%`, and `az_osc_m` by `−29%` at only `−2.6%` fitness / `+9 cm` median distance.
- **`fw_ff_pitch = 40` over-cuts** for an un-retrained `g800`: steady-turn gain `H(0.5)` drops to `0.41`, causing the policy to hold larger commands (`aP → 0.02`), costing `−18..27%` fitness and `1–2` crashes even with `P = 25, I = 10` (because Gaussian attenuation suppresses `P` in turns).
- **Recommended Flight 2 tweak (Article 1):** add slight mechanical up-elevon reflex (clearing the `−78 µs` manual trim), set **`fw_ff_pitch = 50`** (optionally gentle `tpa_rate = 20–25` at `tpa_breakpoint = 1500`), verify `PILOT_ACRO` first, then re-fly the same flashed `g800` genome.

---

## 4. `045-t3 g800` Baseline & Gate 2 (`T112e`) Ablation Handoff to `046`

Pinned as the **046 M1 source baseline** (complete report in [t3-m1-eval.md](t3-m1-eval.md)):
- **Gate 1 (`294` scenarios, `r = 1.0`):** `0/294` crashes, `-97,994.757580` bit-exact `tier0-repro` (`Δ = 0.000000`), 10/10 `eval_suite.sh` tiers PASS (`tier2-random 144/144`, `tier3-stress 143/144`, smooth `0.8×/1.0×/1.2×` env slope `374.8 → 333.3 → 268.2`).
- **Gate 2 (`T112e` zero-bake ablation on `g800`):**
  - `SPECIFIC_ENERGY` (`−1`): **`+2.0%` BETTER** (`0` crashes) → **cut unconditionally in `046` Layout v5**.
  - `ACCEL_X/Y/Z` (`−3`): `−5.3%` (`1` crash) → drop `ACCEL_X/Y`, verify `ACCEL_Z` G-load before dropping.
  - `SCORE_GRAD_X/Y/Z` (`−3`): `−12.5%` (`1` crash) → **prune with fresh training in `046`** (eliminates Xiao `FitnessComputer` + M2 oracle hazard).
  - `TARGET_TM5/TM4` (`−6`): `−16.6%` (`0` crashes) → keep unless retrain A/B clears.
  - **`craft_hist_8` (`−8`)**: **`−38.6%`** (`0` crashes) — **reverses the 1-tick Jacobian (`1.80%`)**: under `25 ± 6 ms` latency + gyro bias, `g800` relies heavily on craft history for closed-loop damping; **do NOT prune without a 200-gen retrain A/B**.

---

## 5. Carried Open → `046` & Next Flights

| Item | Destination |
|---|---|
| Slight INAV ACRO tune on Article 1 (`fw_ff_pitch: 70 → 50`, optional `tpa_rate = 20–25`, mechanical pitch reflex `−78 µs`) + re-fly `g800` to close SC-002 / SC-005 | Next Article 1 flight & [`046-m2-tracking/README.md`](../046-m2-tracking/README.md) §1 / §3.10 |
| Article 2 (`HGLRCF722LITE`) calibration & initial M1 flight on the same tuned ACRO baseline | Next field window & `046` §1 |
| Subtle `hb1_streamer.xml` pitch stiffness update (`f_n` `2.4 → 3.0–3.2 Hz` / wider wing-band stiffness variation; sync `kFF = 1.613` once Flight 2 confirms `fw_ff_pitch = 50`) | [`046-m2-tracking/README.md`](../046-m2-tracking/README.md) §3.10 |
| US6 Shadow IMU (`T069` decision): **DEFER** — INAV `GPS_ONLY` + `AIR_4G` + 2-GNSS + external mag delivered `0` nav jumps / `0` freezes across all 4 spans; no shadow IMU needed before M2 | `045` `tasks.md` T069 / `BACKLOG.md` |
| Lower `nav_heading_check.py` `m.sum() < 50` gate to `≥ 15` for 59 Hz blackbox (`denom = 32`); month-end S3 egress check (`T113`) | `BACKLOG.md` / `045` polish |

---

## 6. Record (Constitution VIII.2)

| What | Where |
|---|---|
| **045 M1 bake (`045-t3`)** | `s3://autoc-m1/autoc-9223370240511720344-2026-12-04T00:10:55.463Z/` (`gen9999` g1, `gen9346` g654, `gen9200` g800 pinned **`retain=keep`**; master seed `1796343055`) |
| **Pinned M1 genome** | [`artifacts-t3/nn_weights-t3-g800.dat`](artifacts-t3/nn_weights-t3-g800.dat) (`weight_id = f9e3217988972c2e`, `firmware_id = 1df4f73961057bd5`, `53→32→16r→3`, unrolled) |
| **Eval & ablation suite** | `eval-results/2026-12-06T03:16:56Z/` (10/10 tiers + `t112e_ablation/`); summary [t3-m1-eval.md](t3-m1-eval.md) |
| **Article 1 hardware & INAV** | `INAV/MATEKF722MINI 8.0.0 64c4ee39` (`autoc` branch), [`xiao/inav-hb1.cfg`](../../xiao/inav-hb1.cfg), bench records [`bench-results-20261205.md`](bench-results-20261205.md) & [`bench-results-20261205-out.md`](bench-results-20261205-out.md) |
| **Acceptance flight 1 (`2026-12-06`)** | [`flight-results/flight-20261206/blackbox_log_2026-12-06.TXT`](../../flight-results/flight-20261206/blackbox_log_2026-12-06.TXT) & [`flight_log_2026-12-06T19-24-44_flight_001.bin`](../../flight-results/flight-20261206/flight_log_2026-12-06T19-24-44_flight_001.bin) (regeneratable decodes `.gitignore`d) |
| **Key docs landed** | [`docs/COORDINATE_CONVENTIONS.md`](../../docs/COORDINATE_CONVENTIONS.md), [`coordinate-audit.md`](coordinate-audit.md), [`drift-report.md`](drift-report.md), [`perf-and-latency-upgrade.md`](perf-and-latency-upgrade.md), [`pilot-brief.md`](pilot-brief.md), [`safety-ladder.md`](safety-ladder.md) |
