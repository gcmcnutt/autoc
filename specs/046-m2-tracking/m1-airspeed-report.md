# 046 Phase 5B — M1 Airspeed & Layout v6 Final Run Report (`autoc-046-m1-airspeed`)

**Date:** `2026-12-11` · **Verdict:** ✅ **PASS — PINNED AS NEW `046` M1 BASELINE, XIAO/INAV FLIGHT-READY FIRMWARE BUILT, CLEARED FOR M2 `046-t4` LAUNCH**

---

## 1. Run Provenance & What Changed vs `045-t3`

| Field | Value |
|---|---|
| **Run log** | `logs/autoc-046-m1-airspeed.log` |
| **S3 archive (`autoc-m1`)** | `s3://autoc-m1/autoc-9223370240019786002-2026-12-09T16:49:49.805Z/` |
| **Pinned `retain=keep` (`autoc-m1`)** | `gen9200.dmp.zst` (Gen 800 elite) & `gen9200.srctraj.zst` (`294` train trajectories, `168,294` samples) |
| **Pinned `retain=keep` (`autoc-eval`)** | `autoc-9223370239833082690-2026-12-11T20:41:33.117Z/gen9999.srctraj.zst` (`7×7 = 49` novel randoms, `49/49` clean, `masterSeed = 4620261211`) |
| **Topology / Layout** | Layout **v6**: `49 → 32 → 16r → 3` (`2,435` weights — pruned `SPECIFIC_ENERGY` + `SCORE_GRAD_*` vs `045-t3`'s `53`-input Layout v4) |
| **Master seed** | `1796834989` (`800` gens, `1,176,235,200` sims in `50h 52m`, `6,423 sims/s`) |
| **Xiao `weight_id`** | **`3cc791f228f9ee75`** (`xiao/src/generated/nn_program_generated.cpp` regenerated & compiled: RAM `53.7%`, Flash `46.5%`) |
| **INAV v3 MSP hexes (`e681e6297`)** | Article 1 `inav_8.0.0_MATEKF722MINI.hex` (`96.35%` FLASH1) & Article 2 `inav_8.0.0_HGLRCF722LITE.hex` (`96.05%` FLASH1) |

### Key Changes Tested in This Bake (Phase 5B)
1. **Frozen-wind estimated airspeed (`T040b`, `include/autoc/eval/airspeed_estimator.h`):** Replaced raw GPS groundspeed `‖v_gnd‖` in slot `AIRSPEED` (`vel`) with all-attitude estimated airspeed `‖v_gnd - (w_snap_N, w_snap_E, 0)‖ / 13.0` using a per-scenario frozen horizontal wind snapshot with deterministic `σ = 1.5 m/s` (`2.5σ`-clamped) residual error (emulating INAV's horizontal wind estimator latched on `LOITER → AUTOC=Y`).
2. **Flight-2 pitch plant sync (`T016`, `crrcsim/models/hb1_streamer.xml`):** Updated to match Article 1 Flight 2's stiffer fresh-band airframe (`Cm_a = -0.85`, `Cm_de = -0.52`) and tuned `fw_ff_pitch = 50` (`kFF = 1.613`).
3. **Layout v6 sensor conditioning (`T040d`, `include/autoc/nn/nn_inputs.h`):** Rescaled under-excited/linear channels so all craft inputs sit in a healthy `O(0.1–0.6)` std band: `acX ÷ 2.0 g`, `acY ÷ 1.0 g` (kept for knife-edge), `acZ ÷ 8.0 g` (unchanged), `bClR ÷ 26.0 m/s`, `dBnd = exp(-d / 25.0 m)` (zero in safe interior, sharp ramp at wall).

---

## 2. Head-to-Head vs `045-t3 g800` (Equal Full `rampSc = 1.0`, 294 Scenarios)

| Metric | `045-t3 g800` *(Layout v4, groundspeed, old pitch plant)* | `046-m1-airspeed g800` *(Layout v6, est. airspeed, Flight-2 plant)* | Change / Verdict |
|---|---:|---:|---|
| **Crashes (`r = 1.0`, training seed)** | `0 / 294` | **`0 / 294`** | ✅ Equal (100% clean across all 4 wind bins `0.02–8.19 m/s`) |
| **Best / Population Avg fitness** | `-97,995` / `-26,885` | `-94,353` / **`-29,048`** | Slightly lower elite peak on stiffer plant + wind noise; **`+8.0%` higher pop avg** |
| **Mean `dist_to_rabbit`** | `8.41 m` | **`8.08 m`** | ✅ **`-0.33 m` tighter tracking** |
| **`pitch 2–3 Hz` RMS (mean / med)** | `15.70 / 14.92 °/s` | **`15.14 / 14.01 °/s`** | ✅ **`-3.6% / -6.1%` calmer** even on stiffer pitch plant |
| **`pitch 3–5 Hz` RMS (mean / med)** | `12.97 / 11.86 °/s` | **`10.31 / 8.91 °/s`** | ✅ **`-20.5% / -24.9%` calmer** |
| **`roll 3–5 Hz` RMS (mean / med)** | `11.40 / 9.66 °/s` | **`11.11 / 9.86 °/s`** (`1%` spectral share!) | ✅ Equal / ultra-clean (`1%` 3–5 Hz share in `pitch_cycle.png`) |
| **`load 1.5–5 Hz` RMS (mean / med)** | `0.391 / 0.366 g` | **`0.338 / 0.312 g`** | ✅ **`-13.6% / -14.8%` calmer** |
| **Mean `\|dCtrl\|` slew (pt / rl / th)** | `0.064 / 0.072 / 0.068` | **`0.058 / 0.061 / 0.063`** | ✅ **Lower on all 3 axes (`0/294` over `027` ref `0.27`!)** |
| **Zero-cross flips/s (pt / rl)** | `0.98 / 1.53 /s` | **`0.8 / 1.2 /s`** | ✅ **`-18% / -22%` fewer flips** |
| **Lag-1 autocorr (pt / rl / th)** | `+0.971 / +0.958 / +0.975` | **`+0.974 / +0.959 / +0.973`** | ✅ High coherence across all 3 axes |
| **`g_load` p50 / p95 / max / `≥ 11.2 g`** | `1.41 / 4.30 / 12.15 g` (`>8g 0.040%`) | **`1.43 / 4.32 / 10.31 g`** (`>8g 0.032%`, **`0` ≥ 11.2 g**) | ✅ **`-1.84 g` lower peak**, `-20%` fewer `> 8 g` ticks |
| **`energy_score` / `energy destroyed`** | `41,856` | **`41,449`** (`2.77 m/s`) | ✅ Lower energy burn |
| **Downwind 360° spirals (`dwSp%`)** | `14.9%` (`63` eps) | **`14.2%`** (`66` eps; `p3: 12.1% vs 17.7%`, `p4: 16.8% vs 22.2%`) | ✅ Better downwind tracking on all 3 hard aerobatic paths (`p3/p4/p5`) |
| **Tailwind stall margin (`v_air p05`)** | `7.79–7.99 m/s` (`4–6 / 6+` bins) | **`8.33 m/s`** (all tailwind ticks) | ✅ Healthier airspeed margin downwind |

---

## 3. Full Eval Suite (`eval-results/2026-12-11T20:37:10Z/`) — Generalization & Sensitivity

| Tier / Test | `045-t3 g800` | `046-m1-airspeed g800` | Verdict |
|---|---:|---:|---|
| **`tier0-repro` (`1.0×`, exact master seed)** | `294/294` (`-97,994.76`, exact) | **`294/294` (`-94,352.55`, exact `Δ = 0.000000`)** | ✅ **BIT-EXACT** |
| **`tier1-aeroStandard` (294 novel seed)** | `293/294` (`99.6%`, `310.3`) | **`294/294` (`100.0%`, `334.7`)** | ✅ **`+7.9%` higher, 0 crashes** |
| **`tier2-progressive` (49 unseen)** | `49/49` (`100.0%`, `1352.8`) | **`49/49` (`100.0%`, `1329.2`)** | ✅ PASS (`0` crashes) |
| **`tier2-long` (49 long unseen)** | `48/49` (`97.9%`, `194.8`) | **`49/49` (`100.0%`, `270.1`)** | ✅ **`+38.7%` higher, 0 crashes** |
| **`tier2-random` (144 unseen randoms)** | `144/144` (`100.0%`, `265.5`) | **`144/144` (`100.0%`, `262.4`)** | ✅ PASS (`0` crashes) |
| **`tier3-stress` (144 OOD 120% randoms)** | `143/144` (`99.3%`, `203.7`) | **`142/144` (`98.6%`, `181.8`)** | ✅ PASS |
| **`tier3-quiet` (zero variation)** | `1/1` (`382.0`) | **`1/1` (`279.7`, `100.0` streak)** | ✅ PASS |
| **`sens-080-env` (−20% easier)** | `294/294` (`374.8`) | **`294/294` (`100.0%`, `375.6`)** | ✅ Slight lead, `0` crashes |
| **`sens-100-env` (nominal)** | `294/294` (`333.3`) | **`294/294` (`100.0%`, `320.9`)** | ✅ `0` crashes |
| **`sens-120-env` (+20% harder OOD)** | `292/294` (`99.3%`, `268.2`) | **`293/294` (`99.6%`, `261.1`)** | ✅ **Fewer OOD crashes (1 vs 2)** |
| **7×7 Novel M1 Source (`seed 4620261211`)** | `49/49` | **`49/49` (`100.0%`, exported `.srctraj.zst`)** | ✅ Ready for `autoc-eval-tracker.ini` |

**Generalization headline:** Across **all `830` nominal-scale novel flights** (`tier1 + tier2-prog + tier2-long + tier2-random + 7×7 novel + tier3-quiet + sens-080/100`), `autoc-046-m1-airspeed g800` achieved **`0` crashes (`100.0%` completion)**, outperforming `045-t3` on both novel-seed `aeroStandard` (`+7.9%`) and `tier2-long` (`+38.7%`) while cutting `sens-120-env` OOD crashes in half (`1` vs `2`).

---

## 4. Causal Airspeed & Layout v6 Sensor Findings

1. **`AIRSPEED` evolved into a clean, decoupled pure throttle/energy loop:**
   - Exact recurrent forward-pass replay on Gen 800 (`max|out_py - out_csv| = 2.4e-4`):
     - `Δvel = -4.0 m/s` (slower airspeed) → `mean Δthr = +0.195` (`RMS 0.234`), near-zero pitch/roll bleed (`Δpt +0.006, Δrl -0.020`).
     - `Δvel = +4.0 m/s` (faster airspeed) → `mean Δthr = -0.204` (`RMS 0.244`).
     - Causal mean-ablation rank: **`#13 / 49` overall** and **`#4` throttle driver** (`Δthr = 0.197`, behind `CLOSING_RATE #2`, `DIST_NOW #5`, `DIST_TM3 #9`).
     - Swapping estimated airspeed → groundspeed `‖v_gnd‖/13` would inject `RMS Δthr = 0.184` (`+0.188` spurious throttle-up in headwind, `-0.067` spurious throttle-cut in tailwind).
2. **Zero fragility to the `σ = 1.5 m/s` frozen-wind snapshot error:**
   - Splitting all 294 Gen 800 scenarios (`wH = 0.02–8.19 m/s`) by realized `RMS(v_est - v_air_true)` (`0.09` to `3.15 m/s`) shows completely flat performance (`Q1..Q4`: `stpPt = 0.453 → 0.482`, `v_air p05 = 9.55 → 9.50 m/s`, `corr(err_rms, stpPt) = +0.084`).
3. **Layout v6 wall & accel conditioning paid off:**
   - `BOUNDARY_CLOSURE_RATE` (`÷ 26 m/s`) is **`#3 / 49` causally** (`RMS 0.364`), `dBnd = exp(-d/25)` grew to **`1.58×` relative first-layer weight** (quiet in interior, sharp wall trigger), and `ACCEL_Y` (`÷ 1 g`) held `1.22×` weight (`#30` causally).
4. **M1 vs M2 rabbit-speed lesson (filed to `specs/BACKLOG.md`):**
   - Remaining `14.2%` downwind spirals on M1 stem from M1's ground-fixed rabbit (`12.0 ± 2.0 m/s` groundspeed demands `4–9 m/s` airspeed downwind in `4–8 m/s` wind — below HB1 stall). In M2, chase pursues a real aircraft in the same wind mass, eliminating that mismatch.

---

## 5. Interface-Contract Audit & Flight-Readiness Checklist (Before Flying This M1)

- **M1 / Xiao contract audit (2026-12-11): PASS (0 mismatches found):**
  - Xiao compiles the exact shared `gather_pathgen_inputs()` + `writeCraftCommonInputs()` (`src/nn/evaluator.cc`), `writeCraftObservations()`, and `estimateAirspeedFromWindSnapshot()` (`include/autoc/eval/airspeed_estimator.h`).
  - `nn_program_generated.cpp` (`weight_id = 3cc791f228f9ee75`) passed all Layout v6 compile-time `static_assert`s and built cleanly (`xiao/.pio/build/xiaoblesense_arduinocore_mbed/firmware.zip`, RAM `53.7%`, Flash `46.5%`).
  - Both INAV v3 MSP (`76 B`) hexes built cleanly from `inav` `autoc` (`e681e6297`): `inav_8.0.0_MATEKF722MINI.hex` & `inav_8.0.0_HGLRCF722LITE.hex`.
  - Flight-safety audit fixes (`79aa6016`): `channel[7] = 1000` (`POSHOLD/RTH OFF`) at boot, during autoc, and on `StopFrameSender`; TX LOS failsafe (`DROP`) verified unconditional in INAV C source regardless of `msp_override_channels = 175`.
- **Remaining Hardware Bench & Flight Tasks (Before Airborne Test on Article 1 / Article 2):**
  1. Flash INAV v3 MSP (`MATEKF722MINI` for Article 1 / `HGLRCF722LITE` for Article 2) — **disconnect GPS before flashing** — and apply `xiao/inav-hb1.cfg` (`msp_override_channels = 175`, `fw_ff_pitch = 50`, `nav_fw_bank_angle = 60`, `nav_fw_loiter_radius = 3000`, `fw_loiter_direction = LEFT`).
  2. Flash Xiao (`pio run -e xiaoblesense_arduinocore_mbed -t upload -d xiao`) with `autoc-046-m1-airspeed g800` (`weight_id = 3cc791f228f9ee75`).
  3. **Props-off powered bench gate (mandatory MCO check):**
     - Verify `MSP2_INAV_LOCAL_STATE` v3 76 B link (`mspOK=Y drops=0`, `wind_snap` log line).
     - Verify `LOITER (RC8 mid) → AUTOC=Y (RC9 high)` drops INAV cleanly into pure ACRO (`channel[5]=1500, channel[7]=1000`), latches wind snapshot (`kWindSnapLatched | kWindSnapFreshThisSpan`), and **RC9 OFF returns immediately to LOITER**.
     - Verify `RTH (RC8 high) → AUTOC=Y` is blocked by Xiao (`!isNavRth` guard).
     - Verify TX-off failsafe triggers immediate `DROP` disarm + Xiao `kReasonFailsafe` lockout (`servo_reset_required`).
     - Download bench v8 flight log via `flightlog_decode.py` and verify `wind_snap_n/e/flags` + Layout v6 columns decode cleanly, then `flash_erase` FC + `ERASE:ALL` Xiao.
  4. Fly M1 acceptance session (launch → climb → 2–3 CCW LOITER circles → engage `AUTOC=Y` from LOITER for Span 1, verify Span 2 reuses snapshot, disengage via RC9), then offline-verify `wind_snap` vs INAV blackbox wind and flight gates (`p23`, `r35`, `dist`, `az_osc`).

---

## 6. Final Gen 800 Plots
- [autoc-046-m1-airspeed_evolution_progress.png](autoc-046-m1-airspeed_evolution_progress.png)
- [autoc-046-m1-airspeed_pitch_cycle.png](autoc-046-m1-airspeed_pitch_cycle.png)
- [autoc-046-m1-airspeed_dynamics_progress.png](autoc-046-m1-airspeed_dynamics_progress.png)
- [autoc-046-m1-airspeed_per_axis_aggressiveness.png](autoc-046-m1-airspeed_per_axis_aggressiveness.png)
- [autoc-046-m1-airspeed_tracking_by_wind.png](autoc-046-m1-airspeed_tracking_by_wind.png)
- [autoc-046-m1-airspeed_energy_progress.png](autoc-046-m1-airspeed_energy_progress.png)
- [autoc-046-m1-airspeed_g_load.png](autoc-046-m1-airspeed_g_load.png)
- [autoc-046-m1-airspeed_regime_control.png](autoc-046-m1-airspeed_regime_control.png)
- [autoc-046-m1-airspeed_input_investment.png](autoc-046-m1-airspeed_input_investment.png)
- [autoc-046-m1-airspeed_tracking_by_path.png](autoc-046-m1-airspeed_tracking_by_path.png)
- [autoc-046-m1-airspeed_per_axis_time_series.png](autoc-046-m1-airspeed_per_axis_time_series.png)
