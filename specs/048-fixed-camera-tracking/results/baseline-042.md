# 048 Baseline Verification Record (`T003`)

- **Date:** 2026-12-22
- **Git commit:** `a728731` (branch `048-fixed-camera-tracking`, merged `origin/main` `0b6550a` + `crrcsim` `50e1c754`)
- **Clean build (`scripts/rebuild-perf.sh` + `-DBEACON_RECEIVER=ON`):** **`72/72` CTest PASS** (62/62 autoc + 10/10 beacon tests; `0` failures).
- **Snapshotted pre-`048` binary:** `/tmp/048-fixtures/beacon_trackd_042` + `/tmp/048-fixtures/beacon-event-042.ini`.
- **Stage 1 `pend4` zero-regression bar (from `042/outcome.md`):**
  - On-beacon fixes: `≥ 4,277`
  - False-fix share: `0.0%` (`0` false)
  - High-rate decode (`≥ 8 °/s`): `100%`
  - Pole-occlusion relock: `100%` (`47/47`, p50 `27 ms`, `< 400 ms`)
- **Tabletop bench health verified (`beaconpi5` `10.42.0.153`, `6.18.65`, `libcamera 0.8.0`):**
  - PSU `4.200 V` ON CV (`101 mA` mean), emitter `38400` UART `'R'` echo OK, `beaconpi5` `34.0°C` / `throttled=0x0`, 2 s live `beacon_trackd`: `0/40` deadline misses (`38.8 ms` med margin), Code B locked (`q=1.00`, `chip_hz=120.75`).
