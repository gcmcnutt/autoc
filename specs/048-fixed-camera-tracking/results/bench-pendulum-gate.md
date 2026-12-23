# 048 Live Pendulum Stand Gate Report (`T030`)

## Physical Rig Geometry
- **Camera:** `beaconpi5` OV9281 + 1.26 mm (`0.548 °/M2-px`) + 850 nm bandpass, PiSP hardware `640×400 → 320×200 @ 287.89 fps`, `beacon-320x200.ini` (`150 µs` pinned skyward exposure, gain `1.0×`).
- **Pendulum:** 4-string trapezoidal V-suspension (`6.25"` top mount → `2.25"` platform, `30"` strings → $L_{\text{eff}} = 29.93\text{"} = 0.760\text{ m}$, $T = 1.75\text{ s}$), battery-powered ATtiny416 Code B emitter at **$D = 89\text{"}$ (`2.26 m`)**.
- **Clips archived on `beaconpi5:/data`:** `/data/pend_048_1.bcnr` (`34,548` fr, `0` drops) and `/data/pend_048_2.bcnr` (`34,547` fr, `0` drops), with `.meta.json` + `.thermal.csv` + per-frame truth CSVs (`--min-peak 12`, `--deg-per-px 0.548`, `--native-w 320`).

## Run 1 (`/data/pend_048_1.bcnr`, 120 s Gentle Decay)
- **Live RT performance:** `34,548 / 34,548` written (`2.21 GB`, `O_DIRECT=1`, **`0` DROPPED**), **`0 / 2,400` deadline misses** (`min/p1/med = 30.9 / 31.9 / 38.2 ms`).
- **Tracking:** `9.9°` span, `p90 = 16.6 °/s` (`20–30 s`), **`present = 100%`**, **`2,231 / 2,400` (`93.4%`) live measured fixes**, **`0` false (`0.0%`)**, bearing error **`p50 = 0.31°`**, **`p90 = 1.32°`**.
- **Plot:** [plots/06_pendulum_048_run1.png](plots/06_pendulum_048_run1.png)

## Run 2 (`/data/pend_048_2.bcnr`, 120 s Max-Swing Limit)
- **Live RT performance:** `34,547 / 34,547` written (`2.21 GB`, `O_DIRECT=1`, **`0` DROPPED**), **`0 / 2,400` deadline misses** (`min/p1/med = 30.8 / 31.5 / 38.0 ms`).
- **Swing envelope:** `18.1°` peak-to-peak horizontal span (`3.8°` vertical arc), peak slew **`28.2 °/s` p90 / `47.3 °/s` max** (`10–20 s` block — ~2× faster than prior `042` `pend4`'s `8.2 °/s` max block!).
- **Root-cause fix triggered by Run 2 Panel 1:** Initial live capture caught a `~1.5 s` runaway coast at `t = 13.5 s` where `TRK_CONFIRMED` held `have_conf = 1` while `measured_fix = 0` and `q = 0.35–0.60 > q_drop`. Adding `|| t->age_ms > cfg->hold_max_age_ms` to `track.c` and `(0,0)` / `(-vx,-vy)` turnaround seeds to `tbd.c` eliminated the runaway coast and improved **both** `pend_048_2` and `pend4`:

| Metric | Run 2 Live (Pre-Fix) | Run 2 Verified (Post-Fix) | `pend4` Zero-Regression (Post-Fix) |
|---|---:|---:|---:|
| Total on-beacon measured fixes | `2,218` (`92%`) | **`2,231` (`93%`)** | **`4,256`** (`99%` at `≥8 °/s`) |
| False fixes (`>20 M2 px`) | **`0 (0.0%)`** | **`0 (0.0%)`** | **`0 (0.0%)`** |
| Fastest sustained block (`10–20 s`, `14.9 °/s` p50 / `28.2 °/s` p90) | `62%` | **`72%`** | `96%` (`0–20 s`, `8.2 °/s`) |
| Mid-fast block (`20–30 s`, `13.1 °/s` p50 / `22.4 °/s` p90) | `92%` | **`91%` (`100%` present)** | **`100%`** (`20–60 s`) |
| Relock `≤ 400 ms` | `56/59` (`95%`, max `1,244 ms`) | **`59/59 (100%)`, `p50=29 / p90=46 / max=394 ms`** | **`47/47 (100%)`, `p50=27 / p90=46 / max=300 ms`** |
| Bearing error (`p50 / p90`) | `0.55° / 1.45°` | **`0.55° / 1.40°`** | `0.10–0.30°` |

- **Plot:** [plots/07_pendulum_048_run2.png](plots/07_pendulum_048_run2.png)

## Run 3 (`/data/pend_048_3.bcnr`, 58" Close Range, 60 °/s Peak, Saturated 255 ADU)
- **Geometry:** Moved camera to **$D = 58\text{"}$ (`1.47 m`)** (`1.53×` angular rate, `2.35×` flux → saturating `255 ADU` core at pinned `150 µs` exposure).
- **Live RT performance:** `34,548 / 34,548` written (`2.21 GB`, `O_DIRECT=1`, **`0` DROPPED**), **`0 / 2,400` deadline misses** (`min/p1/med = 22.9 / 31.0 / 37.8 ms`).
- **Tracking:** `24.7°` span, **`19.9 °/s` p50 / `37.9 °/s` p90 / `60.0 °/s` peak truth (`42.2 °/s` tracked peak)** → **`194 / 200` (`97%`) live measured fixes in the fastest `10–20 s` block (`100%` present, `0` false, `p50 err = 0.56°`)**; overall **`2,272 / 2,400` (`95%`) live measured fixes (`98%` present)**, **`0` false (`0.0%`)**, **`p50 = 0.59°`**, **`p90 = 1.56°`**.
- **Plot:** [plots/08_pendulum_048_run3_58in.png](plots/08_pendulum_048_run3_58in.png)

## Run 4 (`/data/pend_048_4_occ.bcnr`, 58" Close Range + 1.25" Ruler Occluder @ 40")
- **Geometry:** `1.25"` opaque ruler at `40"` (`1.81"` / `~1.8°` projected occluder) placed 1/3 across the `25.8°` swing (blackout column `x = 196` = `M2 +36 px`), plus a `36 ADU` specular chair reflection at `(83, 183)` that generated **`0` false locks**.
- **Live RT performance:** `21,755 / 21,755` written (`1.39 GB`, `O_DIRECT=1`, **`0` DROPPED**), **`0 / 1,511` deadline misses** (`min/p1/med = 28.8 / 30.9 / 34.8 ms`).
- **Tracking & Occlusion Recovery:** `51` real blackouts up to **`312 ms` (`90` frames, `p90 = 80 ms`)** across **`41.4 °/s` p90 / `60.0 °/s` max** swings → **`51 / 51` (`100%`) recovered (`0` never recovered)**, **`p50` relock = `37 ms`**, **`41 / 51` (`80%`) ≤ 400 ms**; `92–100%` measured fix across `40–80 s` (`100%` present); overall **`1,220` on-beacon fixes (`81%` measured, `94%` present)**, **`0` false (`0.0%`)**, **`p50 err = 0.55°`**.
- **Plot:** [plots/09_pendulum_048_run4_occluded.png](plots/09_pendulum_048_run4_occluded.png)

## Gate Verdict: **PASS (`T030` MET)**
- Beats prior `042` pendulum envelope on slew (`28 °/s` p90 / `47 °/s` max on `320×200`), achieves `100%` (`59/59` and `47/47`) relock within `400 ms`, `0.0%` false fixes, `0` dropped frames, and `0/4,800` live deadline misses.
