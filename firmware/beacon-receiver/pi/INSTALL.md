# Pi install log — beacon receiver rig (Pi 3B → 3A+, same SD card)

Reproducible record of everything done to the card. Order matters only where noted.

## Base image
- Raspberry Pi OS **Bookworm Lite 32-bit** (Imager's "Legacy" slot delivered Bookworm, not Bullseye,
  2026-08-13). Kernel at time of writing: 6.12.93+rpt-rpi-v7.
- Headless setup via boot-partition files: `ssh` (empty), `userconf.txt` (user `pi`), Wi-Fi via
  `raspi-config nonint do_wifi_country US` + `do_wifi_ssid_passphrase` (the wpa_supplicant.conf
  drop-in did NOT take — rfkill-blocked until the country was set).
- `raspi-config nonint do_configure_keyboard us`, `do_change_timezone America/Los_Angeles`.

## /boot/firmware/config.txt (Bookworm path — /boot/config.txt is a decoy)
```
camera_auto_detect=0
dtoverlay=vc4-kms-v3d,cma-320     # KMS display REQUIRED for rpicam preview; cma-320 raises the fps ceiling
dtoverlay=ov9281
```
(Removing the vc4 line to add ov9281 kills the display — both must be present.)

## Packages
| date | package | why |
|---|---|---|
| 2026-08-13 | (rpicam-apps — present in image) | `rpicam-hello/-still/-raw/-vid` |
| 2026-08-13 | tailscale (`curl -fsSL https://tailscale.com/install.sh \| sh`; `tailscale up`) | reach the Pi from the DGX past Wi-Fi client isolation; node `raspberrypi` = 100.110.13.80 |
| 2026-08-16 | `python3-numpy` | frame analysis on-Pi |
| 2026-08-16 | `python3-picamera2` | Python capture API for the decoder prototype (A8-6) |

## Access
- DGX pubkey (`~/.ssh/id_ed25519.pub` on promaxgb10) appended to `pi:~/.ssh/authorized_keys` 2026-08-13.
- Camera FFC: standard 15-pin cable (InnoMaker shipped it + a Zero-style adapter).

## Not done / next
- InnoMaker Bullseye vendor driver (453 fps mode) → **second SD card**, don't disturb this one.
- The 3B is unplugged; this card runs the 3A+ under the same Tailscale identity.

## Card 2 — Trixie arm64 (2026-08-16/17; the high-fps + tracker card, node `beaconpi` 100.87.61.53)
- Image: Raspberry Pi OS **Trixie Lite arm64** (2026-06-18 build), flashed from the DGX (`dd`), pre-seeded
  headless via bootfs `ssh` + `userconf.txt` + cloud-init `user-data`/`network-config`/`meta-data`.
  Lessons: cloud-init's netplan Wi-Fi did NOT come up → NM profile written directly to rootfs
  (`/etc/NetworkManager/system-connections/lyu-guest.nmconnection`, must be 0600); the Pi's clock at
  first boot predates TLS certs → **wait for NTP before any HTTPS** (Tailscale install failed "cert not
  yet valid" until fixed); Tailscale static arm64 binaries pre-placed from the DGX, enrolled with a
  reusable auth key in `runcmd` (key scrubbed after; REVOKE it in the console).
- config.txt: `camera_auto_detect=0`, `dtoverlay=vc4-kms-v3d,cma-320`, `dtoverlay=ov9281`.
- Kernel 6.18.34+rpt-rpi-v8; **experimental `ov9282.ko` installed** (`pi/ov9282-experimental.c`, built
  on-Pi against `linux-headers-rpi-v8`; stock kept as `ov9282.ko.xz.stock`). Modes added: 640x200 (works,
  ~280 fps ceiling), 320x200 (does not stream), 640x392 (does not stream).
- Packages: `python3-numpy` (2026-08-17, for `beacon_track.py`), `i2c-tools`, `build-essential`.
- Scripts in `~pi/`: `fps_probe.py`, `beacon_track.py`; build dir `~pi/ov9282-build/`.

## Flight / Active Bench Host — `beaconpi5` (Pi 5 Model B Rev 1.1 + NVMe, refreshed 2026-12-20)
- **Addresses:** direct Ethernet tether `pi@10.42.0.153` (via `promaxgb10-4331` `enP7s7` `10.42.0.1/24`),
  Tailscale `pi@100.97.242.96` (`beaconpi5`, `tailscale 1.106.6`).
- **Storage:** 15 GB SD root + 916 GB NVMe mounted at `/data` (continuous raw `.bcnr` recordings).
- **NetworkManager profiles:** `Wired connection 1` (autoconnect, `ipv4.dns "1.1.1.1 8.8.8.8"`,
  `ipv4.ignore-auto-dns yes` — bypasses `promaxgb10-4331`'s `/etc/NetworkManager/dnsmasq-shared.d/wifi-assistant.conf`
  DNS hijack `10.92.7.127`), `GregPhone` hotspot (autoconnect, field ops), `lyu-guest` (autoconnect OFF).
- **OS & libraries (2026-12-20):** Debian 13 (Trixie) arm64, kernel `6.18.65+rpt-rpi-2712`,
  `libcamera 0.8.0+rpt20261104-1` (requires C++20 `std::span` in `CMakeLists.txt`), `libpisp v1.8.0`,
  `rpicam-apps 1.15.0-1`, `raspi-firmware 1:1.20260915-1`, `~/cv` Python 3.13 venv (`numpy 2.5.5`,
  `opencv-contrib-python-headless 5.1.0.95`).
- **`/boot/firmware/config.txt`:** `camera_auto_detect=1`, `dtoverlay=vc4-kms-v3d`, `dtoverlay=dwc2,dr_mode=host`,
  `dtoverlay=nospi10`, `dtoverlay=ov9281,cam0`.
- **Patched `ov9282.ko` rebuild recipe (MUST re-run after any `linux-image-rpi-2712` kernel upgrade):**
  ```bash
  KVER="$(ls /lib/modules | grep rpi-2712 | sort -V | tail -n 1)"
  cd ~/ov9282-build   # ov9282.c matches firmware/beacon-receiver/pi/ov9282-patched.c
  rm -f *.o *.ko *.mod* Module.symvers modules.order .*.cmd
  make KDIR=/lib/modules/$KVER/build
  DST="/lib/modules/$KVER/kernel/drivers/media/i2c"
  [ -f "$DST/ov9282.ko.xz" ] && [ ! -f "$DST/ov9282.ko.xz.stock" ] && sudo mv "$DST/ov9282.ko.xz" "$DST/ov9282.ko.xz.stock"
  sudo cp ov9282.ko "$DST/ov9282.ko"
  sudo depmod -a "$KVER"
  ```
- **Sync & clean rebuild from dev box:**
  ```bash
  PI=pi@10.42.0.153 ./firmware/beacon-receiver/pi/sync-to-pi.sh --go
  ssh pi@10.42.0.153 'rm -rf ~/autoc-beacon/build && cmake -S ~/autoc-beacon -B ~/autoc-beacon/build \
    -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBEACON_RECEIVER=ON -DBUILD_AUTOC=OFF && \
    cmake --build ~/autoc-beacon/build -j4 && ctest --test-dir ~/autoc-beacon/build --output-on-failure'
  ```
