# 046 Flight 3 (`2026-12-12`) Evaluation, `046-t4` Early-Stop Audit & Pitch-Plant Bode Sync

**Date**: 2026-12-12
**Airframe**: Article 1 (`MATEKF722MINI`, INAV `e681e629` v3 MSP `76 B`, `fw_ff_pitch=50`, `fw_ff_roll=50`, `pitch_rate=24` / `240 °/s`, `roll_rate=36` / `360 °/s`, `rc_expo=65`, `servo 1/2 = 1422/1578` ±78 µs pitch-up reflex, **streamer ON**, `msp_override_channels=175`, `nav_fw_loiter_radius=3000`, `nav_fw_bank_angle=60`, `fw_loiter_direction=LEFT`)
**Xiao**: `autoc-046-m1-airspeed g800` (`weight_id = 3cc791f228f9ee75`, Layout v6, flight log v8)
**Conditions**: Clear, 55 °F, **9G15 kt wind from 310°**
**Raw & decoded logs**: `flight-results/flight-20261212/` (`flight_log_2026-12-12_flight_002.{bin,csv}`, `blackbox_log_2026-12-12.02.csv`)

---

## 1. Flight 3 Executive Summary

1. **`LOITER → AUTOC=Y` Wind Snapshot & Estimated Airspeed — PASS on first flight in 13 kt gusty wind:**
   - Both spans cleanly overrode `NAVPOSHOLD` into pure ACRO (`msp_override_channels = 175`), latched horizontal wind (`flags = 0x07 = LATCHED | FRESH | INAV_VALID`), logged `777` ticks with **`0` overruns / `0` drops / `0` gaps** (`dwtEvalCycles = 41,630` = `0.65 ms`), and Span 2 completed the full `HorizFigure8` (`22.0 s`, `PATH COMPLETE`).
   - Offline GPS circle-fit ground-truth wind during the two pre-engage loiters vs Xiao latched snapshot:

   | Span | Ground-Truth Circle-Fit Wind | Xiao Latched `wind_snap` | Airspeed RMSE (Raw Groundspeed → Xiao Est) |
   |---|---|---|---|
   | **Span 1** (`path=0`, `16.9 s`) | `6.89 m/s` (`13.4 kt`) **FROM `293°`** (`N=-2.72, E=+6.33`) | `2.47 m/s` (`4.8 kt`) **FROM `295°`** (`-1.04, +2.24`) | `4.51 m/s` → **`2.97 m/s` (-34%)** |
   | **Span 2** (`path=2`, `22.0 s`, complete) | `6.24 m/s` (`12.1 kt`) **FROM `297°`** (`N=-2.88, E=+5.53`) | `3.92 m/s` (`7.6 kt`) **FROM `287°`** (`-1.16, +3.74`) | `4.37 m/s` → **`1.81 m/s` (-59%)** |

   - Bearing accuracy: within **2°–10°** of true wind; INAV's `wind[2]` drifted to `+1.08 .. +2.28 m/s` in loiter and was safely zeroed by `airspeed_estimator.h`.
2. **Autoc `1.90 Hz` Pitch PIO (`158 / 145 °/s` vs Flight 2's `38–44 °/s`) — Root-Caused & Reproduced in CRRCSim:**
   - Pilot ACRO launch/cruise/landing was glass smooth (`p12 = 6.5–12.4 °/s`, `p23 = 2.9–5.5 °/s`).
   - Both Flight 2 (`045-t3`) and Flight 3 (`046-air`) flew the **exact same physical streamer-on Article 1** (`fw_ff_pitch = 50`) with identical physical elevon-to-pitch-rate transfer function `H_aero(2.2–3.2 Hz) = 525` vs `519 °/s/de` and closed-loop `H(f) = gyro_q / (expo65(out_p) * 240)`:

   | Source | `0.5–1.2 Hz` | `1.2–2.2 Hz` | `2.2–3.2 Hz` | `3.2–4.5 Hz` |
   |---|---:|---:|---:|---:|
   | **Real Flight 2 (`045-t3`, `fw_ff=50`)** | `0.72 (-24°)` | **`1.31 (-69°)`** | **`1.70 (-118°)`** | `1.68 (-144°)` |
   | **Real Flight 3 (`046-air`, `fw_ff=50`)** | `0.59 (-38°)` | **`1.40 (-61°)`** | **`1.90 (-81°)`** | `1.29 (-94°)` |
   | **Sim `045-t3` (`Cm_a=-.55, Cm_de=-.36, kFF=2.26`)** | `0.57 (-25°)` | `1.03 (-50°)` | `1.66 (-108°)` | `1.30 (-104°)` |
   | **Sim `046-air` (`Cm_a=-.85, Cm_de=-.52, kFF=1.61`)** | `0.54 (-16°)` | **`0.88 (-37°)`** | **`1.29 (-74°)`** | `1.09 (-134°)` |

   - **What broke in `T016` (`0d06bc5`)**: dropping `kFF` (`2.258 → 1.613`) + stiffening `Cm_a` (`-0.55 → -0.85`) while `kCraftCmQCenter = -2.25` over-damped pitch by ~2× dropped sim pitch gain to `0.81–0.88` (`-37°`) — **-40% below real Article 1** and **26° less phase lag**. Combined with razor-thin `CraftPitchEffSigma = 0.05` (`±12.5%` max), `046-air` evolved strong **positive `gyrQ` bootstrapping** (`out_p ≈ -1.07·tz + 0.84·gyrQ + 0.61·acZ`) that was stable in sim (`0.84 × 0.61 = 0.51 < 1`) but crossed unity gain on real Article 1 (`0.84 × 1.41 = 1.18 > 1`) → self-sustaining `1.90 Hz` limit cycle.
   - **Second measured gap — airborne loop delay is `46 ms`, NOT `25 ms`**: cross-correlating Xiao `rc_pitch` against INAV `rcCommand[1]` via `inav_timestamp_us` across all 5 airborne spans gave **`+48, +42, +46 ms`** (Flight 2) and **`+50, +44 ms`** (Flight 3), mean **`46 ms`** (`r = 0.97–0.98`).
   - **Roll Bode already matched**: Real `1.17–1.52 (-82°..-88°)` vs Sim `1.12–1.41 (-79°)` — untouched.
3. **Closed-Loop Sim Reproduction (`046-air g800`, 6–7.5 m/s wind):**
   - Baseline `046-air` XML (`25 ms`): `p23 = 14.9 °/s`, peak `0.91 Hz`, `dctrlP = 0.057`, `H(1.2–2.2 Hz) = 0.81 (-35°)`.
   - `046-air` XML + `45 ms` latency alone: `p23 = 20.1 °/s`, peak `1.11 Hz` (latency alone does NOT trigger PIO).
   - Real-match bare XML (`Cm_a=-0.60, Cm_de=-0.68, Cm_q=-1.0`) + `45 ms`: **`p23 = 83.7 °/s` (5.6×)**, `p35 = 37.8 °/s`, peak **`2.13 Hz`**, `dctrlP = 0.157`, **`H(1.2–2.2 Hz) = 1.27 (-61°)`**, **`H(2.2–3.2 Hz) = 1.75 (-75°)`** — reproducing Flight 3's PIO in CRRCSim.
4. **Loiter `1.30 Hz` Pitch Oscillation (`33–44 °/s`, no NN)**:
   - INAV `NAVPOSHOLD` altitude-hold loop (`nav_fw_pos_z_p = 35`, `nav_fw_alt_control_response = 40`) pumped `rcCommand[1]` (`std = 28`) while banked `38–59°` in `13 kt` gusts. Recommend lowering `nav_fw_pos_z_p: 35 → 20` and `nav_fw_alt_control_response: 40 → 25` on Article 1 before next flight.
5. **Pre-power-cycle glitch (`blackbox .01` / `flight_001.bin`)**: `5.9 s` arm/disarm only (`0` autoc spans); showed `-3.67 m` `navPos[2]` drift on the ground and jittery `rxUpdateRate = 111–188 Hz` after slow cold GPS sync; completely cleared by power cycle.

---

## 2. `046-t4` M2 Early-Stop Summary (Stopped Cleanly at Gen 562 / 800, 70%)

- **Run ID**: `autoc-9223370239832853199-2026-12-11T20:45:22.608Z`, **Seed**: `1797021922`, **Log**: `logs/autoc-046-t4-m2-perfect.log`
- **Final Gen 562 metrics (`scale = 0.68`, `sigma = 0.118`)**: `Best = -15,627.53`, `292/294` complete (`0.7%` crash rate: **`0` hullStrike, `0` floor, `0` ceil, `2` radius**), `avgVis = 0.863`, `avgRngMed = 15.21 m`, `avgRngP95 = 31.11 m`, `pctInStreak = 5.8%`, `rotRatio = 3.43`, `ctrlEffort = 227k`.
- **Why stopped early**:
  - `autoc-tracker.ini` shared the exact same over-damped `046-air` pitch plant (`H = 0.81`) and `CraftPitchEffSigma = 0.05`.
  - `046-t4 g557` evolved the exact same **`+0.81·gyrQ`** positive pitch-rate bootstrapping (`out_pt ≈ -0.76·blY0 + 0.81·gyrQ - 0.32·acZ`). On the real-matched Article 1 plant (`49` novel scenarios), pitch oscillation nearly doubled (`p12: 35.8 → 62.4 °/s`, `p23: 32.5 → 59.8 °/s`, `p35: 44.8 → 62.4 °/s`).
  - All M2 diagnostic questions at this stage were answered cleanly (`0` spawn-hull bugs, `0/49` novel crashes, `tracking_by_wind` slope traced to Q4 M1 target airspeed `16.3 m/s`, `BEACON_PAIR_SPAN` / `SPAN_RATE` throttle modulation verified).

---

## 3. Applied 4-Knob Plant & Robustness Sync for M1 Rebake (`046-m1-v2`)

| Knob | Before (`046-air` / `046-t4`) | After (`046-m1-v2`) | Purpose |
|---|---|---|---|
| `crrcsim/models/hb1_streamer.xml` | `Cm_a=-0.85, Cm_de=-0.52, Cm_q=-1.0` | **`Cm_a=-0.60, Cm_de=-0.68, Cm_q=-1.0`** | Matches Flight 2 + Flight 3 measured streamer-on pitch Bode (`kFF=1.613`, `maxRate=240`, `rcExpo=65` kept) |
| `include/autoc/eval/craft_variation.h` `kCraftCmQ` | center `-2.25`, `[-3.5, -1.0]`, `σ = 0.5` | **center `-1.35`, `[-2.5, -0.7]`, `σ = 0.4`** | Removes 2× streamer over-damping; spans heavy streamer ↔ partial/bare & Article 2 |
| `autoc*.ini` `CraftPitchEffSigma` | `0.05` (`±12.5%` max) | **`0.18`** (`±45%` at 2.5σ → `0.55×..1.45×`) | Kills fragile `+gyrQ` positive feedback automatically; covers Article 1 ↔ Article 2 & band tension |
| `autoc*.ini` `ComputeLatencyMsec` | `25 ms` (`σ = 6 ms`) | **`40 ms`** (`σ = 6 ms`, `[25, 45] ms`) | Aligns sim phase (`-61°`) & `out_p → gyro_q` `+100 ms` peak with measured `42–50 ms` airborne delay |

**Pre-flight PIO stress gate (mandatory before flashing `046-m1-v2`)**: evaluate the Gen 800 elite at `+30%` pitch gain + `Cm_q = -0.8` + `45 ms` latency + `6–8 m/s` wind (`p23 < 40 °/s`, `dctrlP < 0.12`, `0` crashes).
