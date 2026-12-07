# Contract — Layout v5 (`NNInputs[49]` / `TrackerInputs[70]`, 3 Outputs) & Dual Xiao Images

**Feature**: `046-m2-tracking` · **Date**: `2026-12-07` · **Governs**: `include/autoc/nn/nn_inputs.h`, `topology.h`, `tools/nn2cpp.cc`, `xiao/`, `src/analytics/flightlog_decode.py`, `xiao/web/flight_logger.html`

---

## 1. Layout v5 Version & Atomic Cutover (Constitution III & V)

- `kNNHistoryLayoutVersion` = **`5`** (was `4`).
- `CraftCommonInputs`: **24 floats** (`specific_energy` and `score_grad_{x,y,z}` deleted).
- `NNInputs` (`PATHGEN`): **49 floats** (`25` M1 target + `24` common), **3 outputs** (`pitch, roll, throttle`).
- `TrackerInputs` (`TRACKER`): **70 floats** (`46` M2 beacon/derived + `24` common), **3 outputs** (`pitch, roll, throttle`; auxiliary span-predictor outputs `out[3..6]` deleted).
- **Signature enforcement:** `kNNInputLayoutSignature` and `kTrackerInputLayoutSignature` (FNV-1a 64 over slot names + layout version `5`) travel in every NN01 weight file, `nn2cpp` generated source (`static_assert`), and Xiao flight log v7 header. Loading a v4 genome in a v5 binary MUST fail loudly with both signatures printed.
- **No compatibility shims:** All call sites (`evaluator.cc`, `inputdev_autoc.cpp`, `crrcsim_tracker_helper.cpp`, `tracker_stepper.cc`, `dmp_dump.cc`, `tracker_dmp_inspect.cc`, `nn2cpp.cc`, `xiao/src/msplink.cpp`, `tests/`) update atomically in the Layout v5 commit. `FitnessComputer` / `ConeConstants` / `EnvelopeState` are removed from Xiao build sources (`xiao/platformio.ini`).

## 2. Flight Log v7 Compatibility

- Flight log v7 header already records `input_count`, `output_count`, `layout_signature`, and the full `slot_names[input_count][24]` table dynamically!
- `flightlog_decode.py` and `xiao/web/flight_logger.html` read slot names dynamically from the v7 header; update `tests/flightlog_roundtrip_tests.cc` and fixtures to verify both `49`-input M1 and `70`-input M2 Layout v5 v7 logs decode cleanly without bumping `kFormatVersion` (stays `7`).

## 3. Cleanly Separated Xiao Firmware Targets (`xiao/platformio.ini`)

| Target | Command | Mode | Purpose |
|---|---|---|---|
| **M1 (`045-final` frozen for Art1/Art2 M1 flights)** | `git checkout 045-final` (or dedicated M1 build) | Layout v4 (`53→32→16r→3`) | Article 1 Flight 2 (already flashed `f9e3217988972c2e`) and Article 2 initial M1 flight |
| **`xiaoblesense_arduinocore_mbed`** *(Constitution II canonical M1 env)* | `pio run -e xiaoblesense_arduinocore_mbed -d xiao` | `-DAUTOC_MODE=PATHGEN` (Layout v5, `49→32→16r→3`) | Future Layout v5 M1 builds & Constitution II compile gate |
| **`xiaoblesense_m2_sim`** | `pio run -e xiaoblesense_m2_sim -d xiao` | `-DAUTOC_MODE=TRACKER` (Layout v5, `70→32→16r→3`) | Virtual target (embedded `pathgen` rabbit + target attitude) + onboard `PERFECT` synthetic camera (`camera_projection.cc` + `tracker_tick_rule.cc`) for `046` bench verification & `047` M2 Flight Phase 1 |

### Mars Climate Orbiter Bench Contract (`xiaoblesense_m2_sim`)
1. Host unit test MUST run identical `(chase_state, target_state)` pairs through desktop `projectPerceptionTick` and Xiao's synthetic-camera gatherer, asserting bit-level / `1e-5` agreement on `beacon_l_{x,y,cep}`, `beacon_r_{x,y,cep}`, `beacon_pair_span`, `span_rate`, `target_tilt_{sin,cos}`, and `time_since_seen` — explicitly proving sign and magnitude under roll, pitch, yaw, crossing, and inverted target attitudes.
2. Powered props-off bench test on Xiao MUST verify `dwtEvalCycles` + synthetic-camera projection time stays well inside the `50 ms` (20 Hz) tick budget with `0` overruns, `0` drops, and valid v7 flight-log capture (`70` inputs / `3` outputs).

---

## 4. `dmp-dump`, Literal Gate & 11-Panel M1+M2 Analytics Contract (`FR-016a`)

- **`scripts/check_input_layout_literals.py`:** Add `49` and `70` to `LAYOUT_WIDTHS` and add `specs/046-m2-tracking` to `SCAN_DIRS` so the index-free layout CTest guards Layout v5.
- **`tools/dmp_dump.cc` (`--csv-only` tracker mode):**
  - Drop retired predictor columns `spP1,spP2,spP3,spdR`.
  - Emit `dist,along,mult` (computed via the shared `FitnessComputer` already constructed from `RecordedRunConfig`, matching M1 semantics) alongside `rampSc,hull,tgX,tgY,tgZ,trX,trY,trZ,stpPt`, every `kTrackerInputMeta` slot (`70`), and unscaled diagnostics `Es_m,Ps_mps,bClR_ms` (so `energy_progress.py` stays green without `SPECIFIC_ENERGY` as an NN input).
- **`scripts/generate_pngs.sh m2` (17 clean panels = 11 common M1 panels + 6 M2 panels):**
  - Retire `predictor_analysis.py` invocation.
  - Pass `--variation-ramp` from `.ini` to `plot_gen_diag.py`.
  - `regime_control.py`, `g_load.py`, `tracking_by_wind.py` operate directly on the new tracker `dist`/`mult` columns.
  - `tracking_by_wind.py` and `tracking_by_path_progress.py` classify crashes via `crash_reason in {"Eval", "HullStrike", "Sim", "Boot"}` (never miscounting `TimeLimit` as a crash).
  - `input_investment.py` parses both `kPathgenInputMeta` and `kTrackerInputMeta` (matching `n_in` automatically) and highlights Layout v5 slots.
  - `intercept_analysis.py` and `score_by_path.py` reference the `3.0 m` `FitGoalAlong` target-trail goal rather than the retired `3.048 m` `TrailDistance` offset.
