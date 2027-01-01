# 048 Flight Beacon Cube — Assembly & Series Wiring Pattern

**Feature:** `048-fixed-camera-tracking` (unblocks `T039` dual-code bench gate and `T043`–`T045` M2-A outdoor sorties)
**Build target:** Two identical 5-face flight wingtip cubes — **Pod A (`CODE_ID = 0`)** and **Pod B (`CODE_ID = 1`)**, single-rate `120 Hz` Gold-31, `306.5 mA` (`0.62 Ω` sense).
**Reference sketch:** [sketches/cube-winding-sketch.jpeg](sketches/cube-winding-sketch.jpeg)

![5-Face Cube Staircase Series Winding Pattern](sketches/cube-winding-sketch.jpeg)

---

## 1. Orientation & Mechanical Mounting

- **Outboard-facing 5-LED cube:** The unlit 6th face is the **inboard base** that mounts into the 3D-printed wingtip battery/mount housing (so the belly, top, fore, aft, and outboard hemispheres are all unshadowed for both `M2-A` upward-looking tripod and `M2-C` tail-chase cameras).
- **45° edge-forward orientation (pitched 45° around the spanwise axis):**
  - Drag vs. face-forward is essentially neutral (`~1.13 L²` vs. `~1.05 L²`, `<1%` of HB1 total drag), while the `130°–150°` HPBW Lumileds `L1IZ-0850` overlap gives **`+1.51×` to `+1.67×` (+1.8–2.2 dB)** higher flux straight aft, straight forward, straight down, and along shallow `0°–20°` far-field tripod approaches — plus better leading-edge/grass-landing protection and swept airflow across the front copper faces.
  - Target sub-1″ square faces (e.g., `L ≈ 16–20 mm` so diamond vertical height `√2·L ≈ 22.6–28.3 mm` closely matches the wingtip profile).
- **Wingtip 3D-printed mount:** Houses the slide-in 1S LiPo (`SPMX1501S50`) bay with a captured (slightly floating, rear-backstopped) Molex `0530470210` (`1.25 mm` UMX/PicoBlade) header, leaving the cube interior solely for the two 90°-mated breakout boards (and optionally placing the damped `VIN` bulk electrolytic cap in the mount pocket right behind the battery connector).

---

## 2. Five-Face Staircase Series Winding Pattern

All 5 faces are **identical copper-clad FR4 squares** (`C-8`, 1.0 mm double-sided FR4) with a single **diagonal insulating cut** (`\` from top-left to bottom-right in the unfolded net below), dividing each face into two isolated copper triangles:
- **Upper-right (`NE`) triangle** = local **Anode (`+`)** pad
- **Lower-left (`SW`) triangle** = local **Cathode (`-`)** pad
- **LED (`L1IZ-0850`)** bridges across the diagonal cut from `NE → SW` in the **exact same orientation on all 5 tiles** (zero mirrored parts).

### Unfolded 5-Face Staircase Net (Looking at Outer LED Side)

`====` = **hashed inboard edges** that fold onto the open base square seating into the 3D-printed wingtip mount.
`[+]` / `[-]` = the two external chain leads exiting directly into the 3D mount on adjacent sides of the open base.

```text
                       + (V_LED anode)
                       |
                       v
              ========+========
              | \  F2 | \  F1 |
              |  \ -> |<- \   |     F1 (side)   -> wire 1->2 -> F2 (side)
              |   \   |    \  |
              +---+---+-------+
              |   | \ |       |
              |   v  \|       |
        +-----+-------+
        # \  F4 | \  F3 |           F2 (side)   -> wire 2->3 -> F3 (OUTBOARD APEX)
        #  \  <-|<- \   |           F3 (apex)   -> wire 3->4 -> F4 (side)
        #   \   |    \  |
        +---+---+-------+
        #   | \ |
        #   v  \|
        +-------+
        # \  F5 |                   F4 (side)   -> wire 4->5 -> F5 (side)
    - <-#  \    |                   F5 (side)   -> - (Cathode return to R1/FB)
        #   \   |
        +-------+
```
*(In the diagram, `====` along the top of `F1`/`F2` and `#` along the left of `F4`/`F5` are the 4 hashed inboard mounting edges.)*

### 3D Fold Mapping & Edge-Insulation Matrix

Folding 90° inward along the **4 shared chain edges** places `F3` on the **outboard apex**, `F1/F2/F4/F5` on the **4 perimeter faces**, and aligns all 4 hashed edges (`F1` top, `F2` top, `F4` left, `F5` left) onto the single **open inboard base** that seats into the 3D mount.

| Edge Pair | Role | Electrical Nodes Meeting | Assembly Requirement |
|---|---|---|---|
| `F1 (left) ↔ F2 (right)` | **Chain seam 1→2** | `Node 1` (F1 SW ↔ F2 NE) | Bridge with assembly wire |
| `F2 (bottom) ↔ F3 (top)` | **Chain seam 2→3** | `Node 2` (F2 SW ↔ F3 NE) | Bridge with assembly wire |
| `F3 (left) ↔ F4 (right)` | **Chain seam 3→4** | `Node 3` (F3 SW ↔ F4 NE) | Bridge with assembly wire |
| `F4 (bottom) ↔ F5 (top)` | **Chain seam 4→5** | `Node 4` (F4 SW ↔ F5 NE) | Bridge with assembly wire |
| `F1 (bottom) ↔ F3 (right)` | Non-chain mating edge | `Node 1` vs. `Node 2` | **INSULATE** (shorting skips LED 2) |
| `F2 (left) ↔ F4 (top)` | Non-chain mating edge | `Node 2` vs. `Node 3` | **INSULATE** (shorting skips LED 3) |
| `F3 (bottom) ↔ F5 (right)` | Non-chain mating edge | `Node 3` vs. `Node 4` | **INSULATE** (shorting skips LED 4) |
| **`F1 (right) ↔ F5 (bottom)`** | **Non-chain mating edge** | **`+V_LED` vs. `-Cathode`** | **⚠️ MUST INSULATE (full-string short if touched!)** |

---

## 3. Step-by-Step Cube Assembly Sequence

1. **Fabricate 5 identical face squares:** Cut 5 equal squares from the copper-clad FR4 sheet (`C-8`). File/bevel copper slightly back (`~0.5 mm`) along all outer edges so folded edges cannot inadvertently touch, and verify back-side interior copper is isolated from the front pads (apply Kapton tape on interior backs before final assembly).
2. **Score the diagonal insulating line:** Cut a clean copper-free diagonal groove across the front face of every square (`NE` anode triangle vs. `SW` cathode triangle) and verify open-circuit (`∞ Ω`) across the cut with a multimeter. *(If using bare `L1IZ-0850` dies, confirm thermal pad isolation does not bridge the diagonal.)*
3. **Solder the 5 LEDs flat:** Reflow/solder one `L1IZ-0850` across the diagonal on each of the 5 squares in identical polarity (`anode → NE`, `cathode → SW`). Bench-test each individual tile at `~2.0 V` current-limited to `50 mA` (phone camera check) before folding.
4. **Fold the cube & insulate edges:** Assemble the 5 squares into the open cube per the staircase net above (`F3` = outboard apex, all 4 hashed edges forming the open inboard rim), keeping all 4 non-chain seams (especially `F1↔F5`) insulated via edge relief, Kapton/epoxy gap, or 3D-printed corner ribs.
5. **Add inter-face series wires & end leads:**
   - Solder the 4 short assembly wire bridges across the 4 chain seams (`F1→F2`, `F2→F3`, `F3→F4`, `F4→F5`).
   - Solder the **`+` (`V_LED`)** lead to `F1`'s hashed inboard edge (`NE` triangle) and the **`-` (cathode return to `R1`/`FB`)** lead to `F5`'s hashed inboard edge (`SW` triangle).
6. **Verify completed 5-LED chain:** Apply `~9.5–10.0 V` current-limited to `50 mA` across `+` and `-`; confirm all 5 faces emit evenly on a phone camera (no skipped/shorted LEDs) and check continuity from the LED string to interior back-side copper (`∞ Ω`).

---

## 4. Internal Electronics Summary (Back-to-Back Stacked Mini Breakout Boards)

Two small `0.1″`-pitch breakout boards (`SOT-23-6` for `LM3410X` + `SOIC-8` for `ATtiny412`) stacked **back-to-back (ICs facing outward)** on a single straight **3-pin `0.1″` header** (`VIN/VDD`, `GND`, `DIM`). Authoritative circuit details live in [verified-bom-eval.md](../beacon-eval/verified-bom-eval.md) and [config.h](../../firmware/beacon-pod/src/config.h).

- **Verified driver mechanical layout:** [sketches/driver-mechanical-layout.jpeg](sketches/driver-mechanical-layout.jpeg)
- **Verified MCU board & back-to-back 3-pin stack layout:** [sketches/mcu-stack-layout.jpeg](sketches/mcu-stack-layout.jpeg)

- **Driver board (`LM3410X` on `SOT-23-6` breakout — `ALSO 2` ground-bridge trick):**
  - Unused middle-left pad (between Pin 4 `DIM` and Pin 5 `VIN`) is jumpered on the **BOTTOM side** with insulated `24 AWG` wire to Pin 2 (`GND`), creating a clean contiguous 3-pin left edge (`5 = V_BAT`, `ALSO 2 = GND`, `4 = DIM`) for direct back-to-back header mating to the `ATtiny412` board while keeping `R1` Kelvin-referenced directly at Pin 2 (`U1.2`).
  - **TOP side (facing outward):** `U1` (`LM3410X`, `1=BR, 2=MR, 3=TR, 4=TL, 5=BL` CCW), `R2` (`10 kΩ` Pin 4 ↔ `ALSO 2`), `C5` (`2.2–4.7 µF` Pin 5 ↔ `ALSO 2`, optional stacked `100 nF`), `L1` (`4.7 µH` `SPM4020T` Pin 5 ↔ Pin 1), `D1` (`SS1030` Pin 1 → `ANODE`), `C1` (`4.7 µF / 25 V` Pin 2 ↔ `ANODE`), `D2` (`15.2 V` zener `BZX55C15`, anode → Pin 3 `FB`, cathode band → `ANODE` — jumping clear of `GND`, using `D2`'s stiff cathode lead as the vertical `ANODE` bus bar).
  - **BOTTOM side (facing inward toward MCU bottom, X-axis top↔bottom flip):** Insulated `24 AWG` `GND` bridge (`ALSO 2 ↔ Pin 2`, Kapton over `SC70-6` pads), `R1` (`0.62 Ω` Pin 2 ↔ `CATHODE`), `R3` (`1 kΩ` Pin 3 ↔ `CATHODE`).
- **MCU board (`ATtiny412` on `SOIC-8` breakout — 1 cap + 1 cross wire):**
  - **TOP side (facing outward):** `ATtiny412` (`SOIC-8`), `100 nF` decoupling cap directly across **Pin 1 (`VDD`) ↔ Pin 8 (`GND`)**, single cross wire from **Pin 8 (`GND`) → Pin 2 (`PA6` = header `GND`)**.
  - **3-pin back-to-back header mate:** MCU **Pin 1 (`VDD`) ↔ Driver Pin 5 (`VIN`)**, MCU **Pin 2 (`PA6` tied to Pin 8 `GND`) ↔ Driver `ALSO 2` (`GND`)**, MCU **Pin 3 (`PA7` = `DIM`) ↔ Driver Pin 4 (`DIM`)**.
  - **Reprogramming access (`UPDI`):** No external pull-up or cap on **Pin 6 (`PA0 / UPDI`)** (tinyAVR-1 internal pull-up handles UPDI). Bring a single thin wire from Pin 6 out to a 1-pin test pad/header in the battery bay; unplugging the LiPo and plugging the SerialUPDI harness into the existing **Molex `0530470210` (`VDD`/`GND`) + that 1 `UPDI` pin** allows field/future reprogramming (e.g., `500+ fps` rate or alternate codes) with zero risk of fighting the LiPo.
  - **Flight firmware (`beaconA` / `beaconB` vs. `xnano416`):** `ATtiny412` flight builds map `DIM_PIN = 7` (`PA7`, Pin 3), keep `PA6` (Pin 2) permanently tri-state high-Z (`ISC = INPUT_DISABLE`), disable `USART0` RX (preventing EMI on floating `PA2` from triggering spurious bench-command perturbation interrupts), and build two explicit targets: **`beaconA` (`CODE_ID = 0`)** and **`beaconB` (`CODE_ID = 1`)** at `120 Hz` (`TCA_TOP_BENCH = 5208`, `F_CPU = 10 MHz`), leaving `xnano416` unchanged. Verify `SPMX1501S50` polarity on Molex `0530470210` before first power-up.

---

## 5. Parametric 3-Piece Zero-Bridge 3D-Printed Wingtip Mount (FreeCAD 1.1)

- **Generator & FreeCAD model:** [beacon_mount.py](beacon_mount.py) → [beacon_mount.FCStd](beacon_mount.FCStd) (`Params` VarSet + `BeaconBase_PartA_Body` + `BeaconBase_PartA_Back` + `BeaconCarrier_PartB` + toggleable `FitCheckRefs`), preview in [beacon_mount_preview.png](beacon_mount_preview.png), anchored to real battery measurements in [sketches/battery-connector-sketch.jpeg](sketches/battery-connector-sketch.jpeg).
- **Print-ready STLs (ALL 3 parts print flat with ZERO supports, ZERO bridges, strictly `Z ↔ -Z` symmetric so Left == Right; `5.68 g` combined PLA):**
  - **[beacon_base_partA_body.stl](beacon_base_partA_body.stl)** (`3.38 g` PLA, `49.8 × 31.4 × 8.0 mm`, mating-face-down): Open-trough wingtip base — battery tunnel (`13.0 × 6.8 mm` → `2 mm` funnel → last-`5 mm` `12.4 × 5.4 mm` guide), Molex cradle with **`0.8 mm` `±Z` RTV mechanical anchor grooves**, `1.4 mm` rear bulkhead & heavy-wire pin bay, **4× blind `7.0 mm`-deep `M1.5` pilot holes** (supports **`M1.5 × 5 mm` through `M1.5 × 8 mm`** screws on the `Y_split` cube-mount face only — `0.8–1.0 mm` solid blind floor toward `PartA_Back`), closed `45°` swept aero nose, and **heavy-duty protruding rear dental-band horns** (`2.6 mm` proud × `1.6 mm` thick × `3.0 mm` tall) + rear screw bosses (`7.8 mm` tall) sitting **dead flat on the `Y_split` print bed (0 supports!)**.
  - **[beacon_base_partA_back.stl](beacon_base_partA_back.stl)** (`1.29 g` PLA, `46.1 × 15.8 × 3.2 mm`, wingtip-face-down): Clean solid wingtip backplate (no screw holes — glues permanently to `PartA_Body`) with **face-up** flared polarity keyway grooves at **`7.5 mm` on-center (`Z = ±3.75 mm`)** and a **`1.35 mm` tall (`+0.8 mm`) raised Molex vertical anchor key** with generous `0.40 mm`/side clearance so it drops straight into `PartA_Body`. Starts at `X = 3.7 mm`, leaving a full `1.8 mm` open rear gap for dental-braces bands.
  - **[beacon_carrier_partB.stl](beacon_carrier_partB.stl)** (`1.04 g` PLA, `40.6 × 31.4 × 3.5 mm`, mating-face-down): Removable 45° cube carrier plate + `2.0 mm` internal cube registration lip + `17.3 mm` open inboard service window + flush `45°` beveled front nose bridge + rear bridge & 4× `M1.5` outboard clearance holes (add a ~`2 mm` foam plug under the front bridge over the Molex).
