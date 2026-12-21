---
name: beacon-bench
description: >-
  Bench hardware runbook, safety guardrails, and control procedures for the autoc
  optical beacon rig: Siglent SPD1168X bench PSU, ATtiny416 XNANO emitter (mEDBG
  UART + UPDI), and Raspberry Pi 5 OV9281 camera receiver (`beaconpi5`). Activate
  whenever touching bench hardware, running power/UVLO/attenuator sweeps, flashing
  or resetting the emitter, syncing/building on `beaconpi5`, or capturing live
  camera clips.
---

# Beacon Bench Hardware Skill

Authoritative runbook for safe, repeatable interaction with the physical beacon bench
from `promaxgb10-4331` (aarch64 Linux dev host). Always pair this with
`specs/031-beacon-camera/bench-journal.md` (living bench state) and
`firmware/beacon-receiver/pi/INSTALL.md` (`beaconpi5` OS/driver record).

---

## 1. Non-Negotiable Safety & Verification Rules

1. **Read the PSU BEFORE changing anything.** Never blindly set voltage or toggle
   output — the bench PSU is periodically repurposed across 1S (4.2 V) and 3S (12.6 V)
   rigs. Always run `psu.py status` and `psu.py meas` first.
2. **Hard PSU guardrails (`firmware/beacon-decoder-stepfpga/host/psu.py`):**
   `MAX_VOLT = 4.5 V`, `MAX_CURR = 1.3 A`. Violations raise `ValueError` (refusal,
   never silent clamping). Raise limits only by deliberate source edit.
3. **Never hardcode `/dev/ttyACM<N>`.** Enumeration order flips across replugs. Always
   resolve via `firmware/beacon-decoder-stepfpga/host/ports.py` (`/dev/serial/by-id`).
4. **Always verify command echo + physical witness.** Every emitter UART byte echoes
   back; every stimulus change must be confirmed on both PSU/UART and camera (`beacon_trackd`
   or raw pixel delta) per the Mars Climate Orbiter rule.
5. **Never leave the bench wedged or at an unexpected rail.** Wrap every automated sweep
   in `try ... finally` that restores nominal (`4.200 V`, `'R'`, and `pymcuprog reset`
   if UVLO tripped) and verifies clean state on exit.
6. **Never use auto-exposure or auto-gain for measurements.** Settling ramps read as
   coded modulation. Always pin exposure & gain (e.g. `beacon-event.ini`).

---

## 2. Instrument Map & Commands (from `promaxgb10-4331`)

All host-side PSU/emitter/UPDI tools run inside **`~/.venvs/avr/bin/python`**
(`PyVISA`, `PyVISA-py`, `pyusb`, `pyserial`, `pymcuprog`, `pyedbglib`).
Device permissions live in `/etc/udev/rules.d/99-beacon-bench.rules` (`f4ec` + `03eb` `MODE="0666"`),
and `gmcnutt` is in group `dialout`.

### A. Bench Power Supply — Siglent SPD1168X (`ID f4ec:1410`, `SPD1XEAX4R0055`)

```bash
PSU="~/.venvs/avr/bin/python firmware/beacon-decoder-stepfpga/host/psu.py"
~/.venvs/avr/bin/python firmware/beacon-decoder-stepfpga/host/psu.py idn
~/.venvs/avr/bin/python firmware/beacon-decoder-stepfpga/host/psu.py status
~/.venvs/avr/bin/python firmware/beacon-decoder-stepfpga/host/psu.py meas
~/.venvs/avr/bin/python firmware/beacon-decoder-stepfpga/host/psu.py set 4.200 1.000
~/.venvs/avr/bin/python firmware/beacon-decoder-stepfpga/host/psu.py out on|off
```

- **Pace SCPI queries:** `psu.py` already inserts `0.4–0.6 s` delays — do not bypass it
  with tight query loops or the SPD USBTMC parser will wedge.
- **Gold-code current aliasing:** At 120 Hz / 31 chips (258 ms word, 51.6% duty), single
  `MEAS:CURR?` samples alias against runs of 1s/0s and bounce `±25 mA` (~95–130 mA around
  a ~110–115 mA mean at `4.200 V`). Average **3–6 samples per station**.

### B. Beacon Emitter — ATtiny416 XNANO (`ID 03eb:2145`, mEDBG CMSIS-DAP)

- **Port discovery:**
  ```bash
  ~/.venvs/avr/bin/python firmware/beacon-decoder-stepfpga/host/ports.py emitter
  # -> /dev/serial/by-id/usb-ATMEL_mEDBG_CMSIS-DAP_*-if01
  ```
- **USB power note:** On the bench test article, USB power is cut from the target MCU —
  the ATtiny416 and LM3410X boost stage are powered strictly from the bench PSU.
- **UART command protocol — `38400 8N1` (NOT 115200!):** defined in
  `firmware/beacon-pod/src/config.h` (`UART_BAUD = 38400UL`). Every received byte is
  echoed back immediately by `USART0_RXC_vect`.
  - `b'R'` — reset all perturbation knobs (`corrupt=0, dropout=0, pulse_w=0`) & keep 120 Hz.
  - `bytes([ord('P'), v])` — pulse-width power attenuator (`v/256` of chip lit; `0` or `255` = full).
    *(Bench-only: production waveform is full-duty chips.)*
  - `bytes([ord('D'), n])` — blank first `n` chips of every 31-chip word (`n=31` = full dark).
  - `bytes([ord('C'), n])` — corrupt `n` random chips per word.
  - `bytes([ord('F'), v])` — skew chip rate around 120 Hz (`v=128` nominal, ~0.096%/step).
- **UVLO & mEDBG trickle-latch recovery (CRITICAL TRAP):**
  - Firmware UVLO trips at `~3.48 V` at chip pins (`~3.60 V` at PSU leads under load),
    shuts down the LM3410X (`0.0 mA`), and puts the MCU in `POWER_DOWN` sleep (`'R'` echo = `b''`).
  - **With USB attached, PSU OFF/ON will NOT clear the UVLO sleep latch** because mEDBG
    signal pins trickle-power the sleeping MCU through ESD diodes.
  - Always restore PSU to `4.200 V` ON and run UPDI reset:
    ```bash
    ~/.venvs/avr/bin/pymcuprog -t medbg -d attiny416 reset
    ```
    Expect `Ping response: 1E9221` → `Done.`, then verify PSU draw (~110 mA) and camera lock.

### C. Camera Receiver Host — Raspberry Pi 5 (`beaconpi5`, OV9281 + 1.26 mm + 850 nm)

- **Links:**
  - Bench direct Ethernet tether: **`pi@10.42.0.153`** (~0.21 ms RTT via `enP7s7` `10.42.0.1/24`)
  - Tailscale VPN: **`pi@100.97.242.96`** (`beaconpi5`)
  - `Wired connection 1` overrides DNS to `1.1.1.1 8.8.8.8` (`ignore-auto-dns yes`) to
    bypass `promaxgb10-4331`'s `/etc/NetworkManager/dnsmasq-shared.d/wifi-assistant.conf`
    captive-portal hijack (`10.92.7.127`).
  - Field phone hotspot (`GregPhone`) is kept `autoconnect=no` on the bench. Before going
    to the field: `ssh pi@10.42.0.153 'sudo nmcli con mod GregPhone connection.autoconnect yes'`.
- **Authoritative repo sync (never ad-hoc `rsync`):**
  ```bash
  PI=pi@10.42.0.153 ./firmware/beacon-receiver/pi/sync-to-pi.sh        # dry-run first!
  PI=pi@10.42.0.153 ./firmware/beacon-receiver/pi/sync-to-pi.sh --go   # apply
  ```
- **Clean build & test on Pi (C++20 required for `libcamera 0.8+`):**
  ```bash
  ssh pi@10.42.0.153 'rm -rf ~/autoc-beacon/build && \
    cmake -S ~/autoc-beacon -B ~/autoc-beacon/build -DCMAKE_BUILD_TYPE=RelWithDebInfo \
      -DBEACON_RECEIVER=ON -DBUILD_AUTOC=OFF && \
    cmake --build ~/autoc-beacon/build -j4 && \
    ctest --test-dir ~/autoc-beacon/build --output-on-failure'
  ```
- **Patched `ov9282.ko` kernel-upgrade trap:**
  - `beaconpi5` runs a custom `ov9282.ko` (`~/ov9282-build`, matching
    `firmware/beacon-receiver/pi/ov9282-patched.c`) exposing 5 R8 modes (`320x200`/`640x200`
    @ 588.93 fps, `640x400` @ 309.79 fps, `1280x720`, `1280x800`).
  - Any `apt full-upgrade` that installs a new `linux-image-rpi-2712` reverts to stock
    `ov9282.ko.xz`. Rebuild and install `ov9282.ko` against `/lib/modules/<new-kver>/build`
    and run `sudo depmod -a <new-kver>` BEFORE rebooting (recipe in `firmware/beacon-receiver/pi/INSTALL.md`).
- **Storage & `/dev/shm` trap:**
  - NVMe `/data` (916 GB) holds continuous `.bcnr` recordings and truth CSVs; run OpenCV
    analysis ON the Pi using `~/cv/bin/python` (`numpy`, `opencv-contrib-python-headless`).
  - `systemd-logind` wipes `/dev/shm` when the last `pi` SSH session closes — either
    capture + analyze inside ONE SSH command, or write to `/data`.
- **Standard live tracker + scope command (bench Ethernet):**
  ```bash
  ssh pi@10.42.0.153 'cd ~/autoc-beacon/firmware/beacon-receiver && \
    ../../build/firmware/beacon-receiver/beacon_trackd --config beacon-event.ini \
    --source live --emit json:- --duration 60' \
    | python3 firmware/beacon-receiver/tools/ascii_scope.py --source json:- --hz 10
  ```

---

## 3. Bench Pre-Flight Checklist (Run Before Any Experiment)

1. `psu.py status` & `psu.py meas` — verify expected voltage (`4.200 V`) and active current (~110 mA mean).
2. `ports.py emitter` — verify mEDBG CDC present; send `b'R'` @ `38400` and verify exact `b'R'` echo.
3. `ssh pi@10.42.0.153 'vcgencmd measure_temp; vcgencmd get_throttled; rpicam-hello --list-cameras | head -n 8'` — verify thermal/power clean (`throttled=0x0`) and patched `ov9281` modes loaded.
4. Run a 2 s live `beacon_trackd --config beacon-event.ini --source live --duration 2 --emit json:-` check — verify `0` deadline misses and expected lock (`q ≈ 1.00`, `chip_hz ≈ 120.75`).
