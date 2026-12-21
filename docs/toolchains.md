# autoc Toolchains & Build Environment

Durable map of *where code builds and how to drive each toolchain*. Referenced from
[`AGENTS.md`](../AGENTS.md) so a session can fetch it on demand instead of carrying it in every context.
Keep this current when a toolchain, host, or invocation path changes.

## Host topology

- **Primary dev session**: WSL2 (Ubuntu) on a **Windows host**. The repo, git, C++/Python tooling, and
  spec-kit all live here.
- **WSL ↔ Windows interop is the integration mechanism** — this session invokes Windows `.exe` directly
  (no SSH). `/mnt/c` is the Windows C: drive, writable from WSL. **Trap:** Windows tools reject
  `\\wsl.localhost\…` (UNC) working directories — keep any Windows-tool build sandbox on `/mnt/c`, source
  in the repo, and copy/sync between them.
- **Training box**: `promaxgb10-4331` via Tailscale (`ssh -i ~/.ssh/tailscale promaxgb10-4331`, user `gmcnutt`; Windows key copy at `/mnt/c/Users/gcmcn/.ssh/tailscale`). Used for
  evolution runs / heavy compute, not local builds.

## Toolchains

| Domain | Toolchain | Where it runs | How driven |
|---|---|---|---|
| **autoc / crrcsim** (C++17) | CMake + GoogleTest, Eigen, cereal, inih | WSL native | `./rebuild.sh` (constitution: unified build) |
| **Python 3.11** (analysis, sim, loaders) | venv / system py + numpy, pytest | WSL native | per-tool `pyproject.toml` / scripts |
| **xiao** (telemetry/AHRS MCU) | PlatformIO (arduino-mbed) | WSL native | `pio run` in `xiao/` |
| **INAV FC firmware** (021/041, fork `~/inav` branch `autoc`) | CMake + **vendored** `arm-gnu-toolchain-13.2.rel1` (auto-fetched to `~/inav/tools/`, nothing on `PATH`) | WSL/Linux native | **One target per build dir — toss and reconfigure when switching targets** (operator 2026-08-22): `cd ~/inav && rm -rf build && mkdir build && cd build && cmake .. && make MAMBAF722_2022A`. Targets: `MAMBAF722_2022A` (**bench**, roll align −16°) / `MATEKF722MINI` (**flight**) — **bench first, always**; a change validated only on the bench target is not validated for flight. ⚠️ **Disconnect the GPS module before flashing.** Flash step is **operator-manual** (not yet captured here — fill in when settled). FC enumerates as `/dev/ttyACM*` `ID_MODEL=STM32_Virtual_ComPort` (`0483:5740`); that VCP speaks MSP, so `specs/041-m2-depth/msp_state_probe.py` can read `MSP2_AUTOC_STATE` from the host with no xiao in the loop. |
| **Beacon emitter MCU** (031) | ATtiny412 / ATtiny416 XNANO — avr-gcc + `pymcuprog` UPDI (`~/.venvs/avr`) | `promaxgb10-4331` / WSL native | `firmware/beacon-pod/Makefile` or `pio run -e xnano416`; UART `38400 8N1` via `ports.py emitter`; UPDI reset `~/.venvs/avr/bin/pymcuprog -t medbg -d attiny416 reset` (see `.agents/skills/beacon-bench/SKILL.md`). |
| **Beacon camera receiver** (042/048) | C11 core + C++20 `libcamera 0.8+` (`beacon_trackd`, `beacon_record`), patched `ov9282.ko` | `beaconpi5` (Pi 5 arm64, `10.42.0.153` Ethernet / `100.97.242.96` Tailscale) + `promaxgb10-4331` (replay/tests) | `PI=pi@10.42.0.153 ./firmware/beacon-receiver/pi/sync-to-pi.sh --go`; clean CMake `-DBEACON_RECEIVER=ON -DBUILD_AUTOC=OFF`; bench PSU via `~/.venvs/avr/bin/python firmware/beacon-decoder-stepfpga/host/psu.py` (see `.agents/skills/beacon-bench/SKILL.md` & `firmware/beacon-receiver/pi/INSTALL.md`). |
| **FPGA — 031 acquisition correlator** | **Lattice Diamond 3.14** (MachXO2 / STEP-MXO2, `LCMXO2-4000HC`, CSBGA132) | **Windows host** (`C:\lscc\diamond\3.14`, licensed) | from WSL via interop: `pnmainc.exe <build.tcl>` (verified working). **Details: [`specs/031-beacon-camera/fpga-toolchain-plan.md`](../specs/031-beacon-camera/fpga-toolchain-plan.md)** |
| **CAD — KiCad schematics** (031 receiver/eval) | **KiCad 10.0.3** (eeschema GUI for placement/ERC; `kicad-cli` for ERC/PDF) | **Windows host, per-user install**: `C:\Users\gcmcn\AppData\Local\Programs\KiCad\10.0\bin\kicad-cli.exe` (callable from WSL via interop; accepts files in a `/mnt/c` sandbox, e.g. `/mnt/c/fpga-build/kicad-check/`). `.kicad_sch` files are hand-editable s-expressions — WSL-side Python generation works (see `cad/beacon-receiver/daylight/` provenance); keep staged coords on the **1.27 mm grid** or ERC flags `endpoint_off_grid`. **One project per directory** (two `.kicad_pro` in one dir confuses the project pane / editor-window reuse), and synthesized sheets must carry the project's own name in every symbol `(instances (project "<name>" …))` block + the `.kicad_pro` `sheets` label. | `kicad-cli.exe sch erc --format report -o out.rpt <sch>`; `sch export pdf` for artifacts |
| **FPGA — HDL simulation** | `iverilog`/`vvp` — open source | WSL native | **harness live**: `firmware/beacon-decoder-stepfpga/sim/run.sh` (compiles the real RTL + `OSCH` stub, `` `ifdef SIM `` ÷100 clock-scaling). Golden reference: `specs/031-beacon-camera/acquisition-sim/a4d_model.py` |
| **FPGA — 040 camera redo** (deferred) | Lattice **Radiant + Propel** (CrossLink-NX / LIFCL-40) | Windows host | **NOT installed** — install only when 040 restarts |

## Artifact stores

- S3 per-mode buckets `autoc-m1` / `autoc-m2` / `autoc-eval`; milestone-preserve prefixes per auto-memory
  `reference_autoc_storage_keeper_runs`.
- **Local dmp cache on the training box** (045 F1, `specs/045-m2-tracking/contracts/dmp-cache.md`). S3 egress was the largest
  item on the bill (Oct 2026: 378 GB): the reports re-downloaded every dmp 2–7 times. When `AUTOC_DMP_CACHE` is unset, tools
  default to `/tmp/autoc-dmp-cache` (auto-created, matching `/tmp/crrcsim`, so it naturally cleans on reboot). Set
  `AUTOC_DMP_CACHE=<dir>` in the training box's login environment for a persistent cache directory across reboots, so
  `scripts/train.sh` and `scripts/generate_pngs.sh` and every tool they spawn inherit it. Set `AUTOC_DMP_CACHE` to `""`, `0`,
  `off`, `false`, or `none` (case-insensitive) to explicitly disable caching.
  It is an env var, not a flag, because the Python reports spawn `dmp-dump` / `nnextractor`.
  - Every dmp GET goes through `s3GetDmpBlob`. A hit reads `<dir>/<bucket>/<key>`; a miss downloads once and fills the cache.
    S3 stays the record and is still written immediately, so other hosts can read any gen at once.
  - Entries are the compressed bytes exactly as in S3, written tmp + rename. Keys are unique per run + gen, so there is no
    invalidation.
  - Fail-loud: a dir that cannot be created or written, or an entry that fails to inflate, stops the tool with the path named.
    Delete a corrupt entry to re-fetch it. Explicitly disabled ⇒ one `dmp cache: disabled` line on stderr and direct S3 I/O.
  - Rebuilding `dmp-dump` changes `generate_pngs.sh`'s DSIG cache key, so the next report pass re-reads the current run once
    (from the cache if it is already filled).
  - Size: one 800-gen M1 run is ~40 GB. Eviction: `scripts/dmp_cache_sweep.sh` (dry-run by default) drops `retain=expire` runs
    older than 30 days and never touches `retain=keep`.
  - LIST calls (`listAll`, renderer listings) still go to S3; they are small.

## Notes

- The FPGA correlator (031) targets a board the operator already owns (STEP-MXO2). Diamond is the *correct*
  tool for it — Radiant is only for the deferred 040 camera path; don't conflate them.
- Board programming is **STEPLink mass-storage, NOT JTAG**: the STEP-MXO2 enumerates as a USB drive
  (Windows `D:\`, label **STEPLink**); **copy the `.jed` onto it → on-board flash + auto-restart**. No
  Diamond Programmer / `ddtcmd`. **WSL cannot see `D:`** (not auto-mounted; `mount -t drvfs D: /mnt/d`
  doesn't surface it) — so the flash is a **Windows-side copy over interop**: `cmd.exe /c copy /Y <jed> D:\`
  (with CWD on `/mnt/c`). No `usbipd` needed. **VERIFIED end-to-end from WSL 2026-06-23** (build + flash) —
  see [`firmware/beacon-decoder-stepfpga/`](../firmware/beacon-decoder-stepfpga/README.md).
