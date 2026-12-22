# 048 Real-Sensor Outdoor Background Fixtures (`T002`)

Pulled from `beaconpi5:/data` into local dev cache `/tmp/048-fixtures/` (excluded from git via `*.bcnr`).

| Fixture | Local Path | Size | Frames | Span | FPS | Exposure / Gain | Scene Role |
|---|---|---|---|---|---|---|---|
| `rng71ft_c.bcnr` | `/tmp/048-fixtures/rng71ft_c.bcnr` | `2.1 GB` | `8,638` (`0` gaps) | `30.002 s` | `287.88` | `45 µs` / `1.00` | Skyward (`0.000 ADU`) + horizon clutter |
| `rng46ft.bcnr` | `/tmp/048-fixtures/rng46ft.bcnr` | `1.4 GB` | `5,759` (`0` gaps) | `20.000 s` | `287.90` | `45 µs` / `1.00` | Sunlit grass/ground (`~82 ADU` clutter) |

Pre-`048` baseline binary & config snapshotted for US1 `baseline_042` comparisons (Constitution Principle III — avoids keeping legacy shims inside `src/core/`):
- `/tmp/048-fixtures/beacon_trackd_042`
- `/tmp/048-fixtures/beacon-event-042.ini`
