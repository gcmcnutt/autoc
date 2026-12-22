# 047 Refined Sim Plant, Speed-Aligned M1 & Virtual-Target M2 Real Flight — Outcome (2026-12-22)

**Scope:** Multi-flight cruise calibration of `hb1_streamer.xml` (`12.2 m/s` idle / `15.5 m/s` mid / `20.3 m/s` Vmax, `CraftDragSigma = 0.15`), singularity-free LaRCSim quadratic post-stall yaw damping (`Cn_r2`), atomic Layout v6 → v7 cutover (`kCruiseSpeed_mps = 15.5`), unified desktop/Xiao pathgen (`pathgen_core.h`) + achievable ground-referenced M1 speed envelope (`14.0 m/s`), self-contained Flight Log v9 (both 49-in M1 and 70-in M2), improved 800-gen M1 bake & Article 1 Flight 5, 800-gen `PERFECT`-vision M2 bake on the refined plant, unified `nn2cpp --mode m1|m2` exporter, dual Xiao firmware (`xiaoblesense_arduinocore_mbed` + `xiaoblesense_m2_sim`), self-contained v9 M2 `renderer -x` playback + exact 3D FOV spherical-cap dome, bench-rig upgrade (`MAMBAF722_2022A` + Xiao M2), and the **first real-air autonomous M2 pursuit flight** on Article 1 (`flight-20261222`).

Spec of record: [spec.md](spec.md) · Plan: [plan.md](plan.md) · Tasks: [tasks.md](tasks.md) · Flight 5 (M1) report: [m1-flight-report.md](m1-flight-report.md) · Flight 6 (M2) report: [m2-flight-report.md](m2-flight-report.md) · Coordinate docs synced: [COORDINATE_CONVENTIONS.md](../../docs/COORDINATE_CONVENTIONS.md).

**Result in one paragraph.** `047` hit every single success criterion (`SC-001` through `SC-006`) from sim physics through two real-air acceptance flights on Article 1, culminating in the project's **first real-air autonomous M2 pursuit sortie**. Re-calibrating `hb1_streamer.xml` to Article 1's multi-flight speed envelope, adding `Cn_r2` post-stall yaw damping, unifying desktop/Xiao pathgen at `14.0 m/s`, and porting M2's multi-scale search levers into M1 produced **`047-m1-v2 g800`** (`0/294` crashes, `11/11` eval tiers + PIO stress PASS), which flew **Flight 5 (`2026-12-20`)** with `3/3` `PATH COMPLETE` (`1,397` ticks, `0` faults), `p23 = 14.1 °/s`, **`r35 = 14.8 °/s` (−52% vs Flight 4)**, **`5.6×` fewer idle chops**, and tighter `< 5 m` tracking. Training **`047-m2-perfect g800`** on `047-m1-v2`'s pinned `.srctraj.zst` library achieved **`-27,464.55`** (`293/294`, `0` hull strikes, `ctrlEffort = 25.8k`, `avgVis = 0.90`, `rngMed = 11.4 m`, **`146/147` = 99.3% unseen 7×7 survival**, PIO stress & slick-Art1 PASS). Unified `nn2cpp --mode m2` exported `047-m2-perfect g800` + 6 Flash-packed lowest-wind trajectories into **`xiaoblesense_m2_sim`** (`40.6%` RAM / `52.2%` Flash, `≤ 1e-5` Mars Climate Orbiter parity, `0.76 ms` DWT forward pass, `1.4 ms` total onboard synthetic-camera + NN eval). On **Flight 6 (`2026-12-22`, `320° @ 5G9 kt`, `49 °F`)**, Article 1 flew **3/3 real-air M2 pursuit spans (`1,127` ticks, `0` overruns/drops/failsafes/hull contacts)** purely from onboard synthetic wingtip-beacon bearings — achieving `83.4–93.7%` visibility, `10.1–16.7 m` median range, `0.0%` command clipping, `p23 = 11.2–15.9 °/s` on turning 3D targets (`Span 3 Split-S` beat sim on visibility `93.7%` vs `88.5%` and worst blind `1.40 s` vs `2.15 s`), and clean self-contained v9 3D replay in `build/renderer -x`. **Exit verdict: CLOSED 2026-12-22 (`SC-001`–`SC-006` ALL MET).**

---

## 1. Pinned Checkpoints (`retain=keep` in S3)

| Role | S3 URI | Key Details |
|---|---|---|
| **M1 `047-m1-v2 g800` (Flight 5)** | `s3://autoc-m1/autoc-9223370239304048180-2026-12-17T23:38:47.627Z/gen9200.dmp.zst` | `weight_id = 8ffcab9cf9ec46b0`, `Best = -46,824.15`, `0/294` crashes, `ctrlEffort = 12,222`, `11/11` tiers + PIO stress PASS |
| **M1 294-train `.srctraj.zst`** | `s3://autoc-m1/autoc-9223370239304048180-2026-12-17T23:38:47.627Z/gen9200.srctraj.zst` | `source_library_id = 671333fbda4b0b22`, `294` scenarios, Layout v7 `14.0 m/s` rabbit |
| **M1 49-novel `.srctraj.zst` (7×7)** | `s3://autoc-eval/autoc-9223370239135616670-2026-12-19T22:25:59.137Z/gen9999.srctraj.zst` | `49/49` clean unseen scenarios, `Seed = 4720261219` |
| **M2 `047-m2-perfect g800` (Flight 6)** | `s3://autoc-m2/autoc-9223370239135483627-2026-12-19T22:28:12.180Z/gen9200.dmp.zst` | `weight_id = 3564e05c53a87d71`, `firmware_id = bde1a5669571cfdf`, `Best = -27,464.55`, `293/294`, `0` hull strikes, `146/147` (99.3%) unseen 7×7 |

### Embedded Virtual-Target Slots (`nn_program_m2.cpp`, `source_library_id = 671333fbda4b0b22`)

| Switch Slot | Course | `source_scenario_index` | Wind Variant | Realized Wind | Sample Count (Duration) | Flown in Flight 6 |
|---|---|---:|---:|---:|---:|---|
| `0` | StraightAndLevel | `11` | `11` | `0.04 m/s` | `307` (`15.4 s`) | ✅ Span 1 (`305/307`, RC9) |
| `1` | SpiralClimb | `58` | `9` | `0.13 m/s` | `364` (`18.2 s`) | — |
| `2` | HorizontalFigureEight | `101` | `3` | `0.61 m/s` | `380` (`19.0 s`) | ✅ Span 2 (`380/380`, complete) |
| `3` | SeededRandomA | `147` | `0` | `0.22 m/s` | `799` (`40.0 s`) | — |
| `4` | HighPerchSplitS | `216` | `20` | `0.76 m/s` | `442` (`22.1 s`) | ✅ Span 3 (`442/442`, complete) |
| `5` | SeededRandomB | `247` | `2` | `0.04 m/s` | `739` (`37.0 s`) | — |

---

## 2. Success Criteria Scorecard (`SC-001`–`SC-006`)

| Criterion | Outcome | Evidence |
|---|---|---|
| **SC-001** Plant cruise, `Cn_r2` stall & Layout v7 | ✅ PASS | `plant_cruise_and_stall_tests` (`12.2 / 15.5 / 20.3 m/s`, deep-stall yaw `< 1,000 °/s`), `nn_layout_tests` (Layout v7 fail-loud), `docs/COORDINATE_CONVENTIONS.md` synced |
| **SC-002** Unified pathgen & `14.0 m/s` speed | ✅ PASS | `pathgen_unified_parity_tests` (desktop == Xiao across all 6 courses), `ini_pair_consistency_tests` (`RabbitSpeedNominal == kDefaultRabbitSpeedMps == 14.0`) |
| **SC-003** Improved M1 bake & Article 1 Flight 5 | ✅ PASS | `047-m1-v2 g800` `11/11` tiers + PIO stress PASS; Flight 5 `3/3` `PATH COMPLETE` (`1,397` ticks), `p23 = 14.1 °/s`, `r35 = 14.8 °/s` (−52%), `5.6×` fewer idle chops ([m1-flight-report.md](m1-flight-report.md)) |
| **SC-004** Big `PERFECT`-vision M2 bake & clearance | ✅ PASS | `047-m2-perfect g800`: `-27,464.55`, `293/294`, `0` hull strikes, `146/147` (99.3%) unseen 7×7, PIO stress `293/294` (`p23 = 22.2 °/s`), slick Art1 `293/294` (`rngMed = 10.1 m`), pinned `retain=keep` |
| **SC-005** Dual Xiao M2 build, MCO parity & bench | ✅ PASS | `62/62` CTest PASS (`nn2cpp_m2_export_tests`, `xiao_m2_synthetic_cam_tests ≤ 1e-5`, `flightlog_roundtrip_m2_tests`); M1 `53.7%` RAM / `46.2%` Flash, M2 `40.6%` RAM / `52.2%` Flash; bench rig `MAMBAF722_2022A e681e629` + Xiao M2 verified `125` ticks `0` faults |
| **SC-006** First real-air virtual-target M2 flight | ✅ PASS | Flight 6 (`2026-12-22`, `320@5G9`): `3/3` spans (`1,127` ticks), `0` overruns/drops/failsafes/hull contacts, `83.4–93.7%` vis, `10.1–16.7 m` med range, `p23 = 11.2–15.9 °/s` on Spans 2–3, wind latch `3.5–6.4 kt @ 300–334°`, v9 `renderer -i autoc-tracker.ini -x` replay with FPV HUD + 3D FOV dome ([m2-flight-report.md](m2-flight-report.md)) |

---

## 3. Routing to `048` (see [`specs/BACKLOG.md`](../BACKLOG.md))

1. **Article 2 (`HGLRCF722LITE`) completion, calibration & flight:** Electronics pre-configured and bench-verified (`xiao/inav-hb1-art2.cfg`); finish airframe mounting, alignments, maiden M1/M2 flights, and multi-article plant centering (including ESC mid-throttle nonlinearity & Z-plane tightness review).
2. **`REALISTIC` L1–L4 camera signal-model M2 training & real beacon-camera hardware integration (`031` bridge):** Train and validate M2 policies under realistic SNR quality, acquisition state machine, rate-smear, and backdrop clutter layers once real camera/receiver hardware is mounted.
3. **Real 2-aircraft M2 safety & flight-recorded virtual targets:** Deterministic `CrashHullProbability = 1.0` before physical 2-craft pursuit; ingest recorded real flights (Xiao v9 / INAV blackbox) as onboard virtual targets.
4. **Compute scale-up & training infra:** Native GPU-batched simulation on host Blackwell GB10 (98% of training wall-clock is CPU CRRCSim workers), long-run `autoc` checkpoint/resume, and failsafe `DROP` vs `RTH` review.
