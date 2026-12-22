# 048 Static-Bench Gate Report (`T029`, `T034`, static `T037`)

- **PSU pre-flight:** `0x10  output=ON  mode=CV` / `4.200 V  0.087 A`
- **Emitter UART:** `/dev/serial/by-id/usb-ATMEL_mEDBG_CMSIS-DAP_ATML2795042700006256-if01` (`38400 8N1`, echo verified on every command, restored to `'R'`)
- **Receiver:** `pi@10.42.0.153` running PiSP `640x400 -> 320x200 @ ~288 fps` (`beacon-320x200.ini`)

## Gate A (`T029`) — Live UART `'D' 31` ↔ `'R'` Gating, Holdover & `'F'` Rate Skew

| Metric | Measured |
|---|---|
| Drop detect latency (`0.5 s` blank) | `96.47243900690228` ms |
| Warm reacquisition after `0.5 s` blank | `246.16691598203033` ms |
| Warm reacquisition after `2.0 s` blank | `394.68473696615547` ms |
| Holdover reacquisition after `10.0 s` blank | `291.7941700434312` ms |
| Cold reacquisition after holdover expiry (`>3 s` on 3 s config) | `283.2591400947422` ms |
| Nominal tracked `chip_hz` | `120.75` Hz |
| Skewed `'F' 133` (`+0.58 Hz`) tracked `chip_hz` / `q` | `121.02` Hz / `q=0.983` (`196` ticks) |
| Live deadline misses | `0/840` |

## Gate B (static `T037`) — Phase-Immune Exposure-Step Weak-SNR & Saturation Sweep

| `exposure_us` | Atten vs 150 µs | Equiv Range Mult | Lock Duty | Mean `q` | Mean `lh` | Sat Ticks | Deadline Misses |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 200 | 0.75× | 0.87× | 100.0% | 0.766 | 0.782 | 0/50 | 0 |
| 150 | 1.0× | 1.0× | 100.0% | 1.000 | 0.990 | 0/50 | 0 |
| 100 | 1.5× | 1.22× | 100.0% | 0.999 | 0.990 | 0/50 | 0 |
| 53 | 2.83× | 1.68× | 100.0% | 0.947 | 0.982 | 0/50 | 0 |
| 25 | 6.0× | 2.45× | 100.0% | 0.984 | 0.985 | 0/50 | 0 |
| 12 | 12.5× | 3.54× | 100.0% | 0.998 | 0.990 | 0/50 | 0 |
| 6 | 25.0× | 5.0× | 100.0% | 0.994 | 0.990 | 0/50 | 0 |
| 3 | 50.0× | 7.07× | 100.0% | 0.988 | 0.975 | 0/50 | 0 |

## Gate C (`T034`) — 60 s Continuous PiSP `320×200` NVMe Recording + Sidecar/Thermal Soak

- **Sidecar `.meta.json`:** `format_version=1`, `sensor_mode=640x400`, `output_mode=320x200`, `ntp_synced=True`
- **Recorder:** `17275/17275` written, **`0` DROPPED**
- **Live deadline margin:** min/p1/med = `32659/36995/38771 µs`, misses = **`0/1200`**
- **Thermal sidecar (`bench-thermal.csv`):** `60` rows (1 Hz), SoC `36.4–40.2°C`, NVMe max `32.9°C`, `throttled_hex = ['0x0']`
