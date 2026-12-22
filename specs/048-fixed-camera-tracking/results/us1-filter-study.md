# 048 US1 Real-Flight-Track Simulation & Filter Selection Study (`T016`)

**Artifacts:** [sim-manifest.json](../sim-manifest.json), [filter_bench.json](filter_bench.json), [filter_bench.csv](filter_bench.csv)
**Baseline:** Pre-`048` `beacon_trackd` (`/tmp/048-fixtures/beacon_trackd_042`) on `320×200` injected clips.

## 1. Head-to-Head Summary Across 8 Real-Flight Scenarios

| Scenario | `baseline_042` Duty | `event_sync` Duty | `beam_tbd` Duty (`≤60 / 60-100 m`) | `ego_beam_tbd` Duty | `beam_tbd` Reacq p50 | `beam_tbd` `p25` Err | Key Physical Finding |
|---|---|---|---|---|---|---|---|
| `m1_s00_close_sat_288fps` (10–35 m, 150 µs sat) | `0.0%` | `0.0%` | **`60.3%`** / — | `60.3%` | `198 ms` | `0.92°` | Close-in 255 ADU clipping decodes cleanly; static `042` & `event_sync` score `0%` |
| `m1_s00_mid_cdma_288fps` (30–60 m, CDMA) | `0.0%` | `0.0%` | **`67.2%`** / — (`0` swaps) | `67.2%` | `198 ms` | `0.99°` | CDMA SIC boosted shared-pixel duty `+10.1 pp` with `0` swaps |
| `m1_s00_far100m_288fps` (70–105 m, weak) | `0.0%` | `1.5%` | — / **`29.3%`** (`0` swaps) | `29.3%` | `3,448 ms` | `1.11°` | Per-tile local-SNR ranking prevents horizon clutter from starving 100 m sky |
| `f5_real_m1_tripod50m` (Flight 5 real M1) | `0.0%` | `5.6%` | **`59.5%`** / **`100.0%`** | `59.5%` | `1,000 ms` | `0.89°` | Real Article 1 flight tracks cleanly across `<1 px` dual-code overlap |
| `f6_real_m2_tripod30m` (Flight 6 real M2) | `0.0%` | `3.6%` | **`77.1%`** / — (`0` swaps) | `77.1%` | `601 ms` | `0.98°` | Highest real-flight tripod slew (`≤93 °/s`); `0` swaps |
| `m1_s00_sunlit_clutter` (`rng46ft.bcnr` grass) | `0.0%` | `0.0%` | **`25.3%`** / — (`0%` false) | `25.3%` | `474 ms` | `0.98°` | `0.0%` false rate on sunlit grass (`049` baseline) |
| `f6_chase_ego_288fps` (Flight 6 7 g chase) | `4.1%` | `1.6%` | `21.8%` | **`22.6%`** (`0` swaps) | `149–198 ms` | `1.02–1.23°` | 3D roll+pitch+yaw ego-derotation eliminates swaps & cuts `p25` error |
| `f6_chase_ego_588fps` (Flight 6 @ 588 fps) | `0.0%` | `0.8%` | **`21.8–23.4%`** (`0` swaps) | `17.7–19.4%` (`0` swaps) | `150 ms` | **`0.88–1.04°`** | 588 fps cuts `p25` pred error (`1.21° → 0.88°`), but >2,000 °/s² accel still curves trails over a 258 ms word |

## 2. Four Critical Architecture Decisions Locked for US2 C11

1. **Winning Base-Filter Family: Always-On Dual-Code `Beam-TBD` + `GlobalClock` + Per-Tile Local-SNR `EventRing`.**
   - `baseline_042` (`0.0%` on every moving tripod pass) and static `event_sync` (`0–5.6%`) cannot acquire moving flight craft.
   - `Beam-TBD` delivers `60–77%` in Python even before full C11 multi-slot `Bank` + `T084` aperture stability (`31 → 124` chip integration).
2. **Per-Tile Local-SNR Event Ranking (Critical Real-Sensor Discovery on `rng71ft_c.bcnr`):**
   - A global top-64 `|delta|` cap got 100% starved by sunlit foliage/horizon edges at the bottom of the fisheye cone (`|delta| = 80–120` on `35 ADU` floor → `SNR = 2.6`).
   - Selecting top-1 per `20×20` tile (`16×10` grid) and ranking by `snr_q8 = |delta|*256 / max(256, local_floor_q8)` guarantees quiet skyward 100 m beacons always outrank noisy horizon tiles.
3. **Gated CDMA Successive Interference Cancellation (`corr_search_cdma`):**
   - Uncancelled `A + B` on the exact same pixel (100% of ticks beyond 60 m) caps single-code `q` at `~0.50` (`< q_lock`).
   - Unconstrained SIC raised clutter false locks (`0% → 5–10%`); **gating SIC** on orthogonal code energy (`c_other > 0 && c_other * 4 >= energy`) restores shared-pixel dual-code `q` to `~0.95` while keeping pure-clutter false locks at `0.0%`.
4. **Two-Stage `288 vs 588 fps` Limit & Lightweight Compute Budget:**
   - On fixed-tripod M2-A (`0–60 °/s`, `<350 °/s²`), `288 fps` stays inside Stage 1 lock & Stage 2 `p25 ≤ 1.1°` (`< 2.0°` autopilot bar).
   - On Flight 6 7 g chase (`p95 = 156 °/s`, `p99 = 231 °/s`, `p95 = 2,053 °/s²`), quadratic trail curvature over a 258 ms Gold-31 word caps straight-line TBD duty at `~22–23%` at both 288 and 588 fps — confirming that **M2-C** on today's `288 fps` camera should stay bounded to moderate slew (`≤ ~45–60 °/s`), while full 7 g pursuit needs `500+ fps` + shorter word/curved-accel or IMU-coupled sub-word tracking in `049`/`050+`.
   - **Lightweight hardware footprint:** Sparse `EventRing` hot SRAM = **`21.3 KB`** (MCU/ESP32-P4/STM32H7-friendly); dense `320×200` 80-frame ring = **`5.12 MB`** (Pi Zero 2W / CM5 / PSRAM class); `~280k` integer ops/frame (`< 1 ms` NEON on Cortex-A76).
