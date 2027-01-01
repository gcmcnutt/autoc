#!/usr/bin/env python3
"""
Parametric FreeCAD 1.1 generator for the 048/049 2-piece serviceable symmetric wingtip beacon mount.

Run with GUI metadata (so FreeCAD opens with visibility, colors & isometric camera):
    xvfb-run -a /snap/bin/freecad -c "import os, FreeCADGui; FreeCADGui.showMainWindow(); __file__ = os.path.abspath('cad/beacon-pod/beacon_mount.py'); exec(open(__file__).read()); os._exit(0)"

Or headless (no GuiDocument.xml):
    /snap/bin/freecad.cmd cad/beacon-pod/beacon_mount.py

Outputs:
    cad/beacon-pod/beacon_mount.FCStd        (editable FreeCAD doc: Params VarSet, PartA, PartB, FitCheckRefs)
    cad/beacon-pod/beacon_base_partA.stl     (mating-face-down STL: permanent wingtip base, 9.5 mm tall, 0 supports)
    cad/beacon-pod/beacon_carrier_partB.stl  (mating-face-down STL: removable 45-deg cube carrier, 3.5 mm tall, 0 supports)
    cad/beacon-pod/beacon_base_partA.step    (B-rep STEP for Part A)
    cad/beacon-pod/beacon_carrier_partB.step (B-rep STEP for Part B)

Rev 6 — Exact Keyed SPMX1501S50 Channel & Back-of-Bulkhead Drop-In Molex Retention
(anchored to caliper sketch cad/beacon-pod/sketches/battery-connector-sketch.jpeg):
    - Stepped battery tunnel matching the real SPMX1501S50 profile:
        * Pouch zone (X = 0 .. 29.0 mm): 12.6 mm (Z) x 6.5 mm (Y = 1.8 .. 8.3 mm) for the 6 mm pouch.
        * Keyed black end-cap throat (X = 29.0 .. 36.0 mm): outboard roof steps down 1.1 mm to Y = 7.2 mm
          (5.4 mm clear for the 5.0 mm black cap) while two symmetric polarity keyway grooves (1.2 mm wide
          x 0.7 mm deep at Z = +-4.375 mm, 8.0 mm inner gap) sit in the inboard floor (Y = 1.8 -> 1.1 mm).
          -> Blocks reverse-polarity insertion 7 mm before pins meet AND aligns the centered female plug
             to (Y = 4.30 mm, Z = 0.00 mm) within +-0.2 mm!
    - Floating Molex 0530470210 pocket (X = 36.0 .. 40.3 mm, centered on Y = 4.30 mm end-cap axis!):
        * 0.0 mm obstruction ahead of X = 36.0 mm so the black end-cap mates 100% flush (4.0 mm mated depth).
        * +X plug-in stop : 1.4 mm bulkhead shoulders at X = 40.3 .. 41.7 mm with 2.8 mm open-top pin slot.
        * -X pull-out stop: fold the 2 Molex pins 90 deg outward (+-Z) or solder a tiny 5 mm wire/FR4 T-bar
          across the pins in the X = 41.7 .. 44.3 mm rear pin bay behind the bulkhead! Because the cradle,
          slot, and rear bay are ALL open to Y_split (+Y), Part B + Molex still drops straight in/out!
        * +Y retention    : closed by Part B's flat screw bridge (+ ~2 mm foam/silicone cushion pad).
    - BOTH Part A and Part B print FLAT ON THEIR MATING SURFACE (Y_split = 9.5 mm) with ZERO supports,
      ZERO brim, 4x vertical M1.5 outboard screws, 45-deg flush aero nose, rear dental-band friction
      clamp, and exact Z <-> -Z symmetry (Left == Right wingtip!).

Coordinate convention (right-wingtip view; roll 180 deg about X for identical left wingtip):
    +X : Forward (45-deg swept aero nose / Molex 0530470210 / 2x front M1.5 screws)
     0 : Rear (battery insertion mouth + dental-band friction clamp saddle)
    +Y : Outboard (Y = 0 flat wingtip glue face; Y_split = 9.5 mm parting plane)
     Z : Vertical (Z = 0 strict symmetry midplane)
"""

import math
import os

import FreeCAD as App
import Mesh
import Part

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------
# Default parametric dimensions (mm) — mirrored into FreeCAD VarSet 'Params'
# ---------------------------------------------------------------------------
DEFAULTS = {
    # Battery (Spektrum SPMX1501S50 measured in sketches/battery-connector-sketch.jpeg)
    "BatPouchLenX": 29.0,     # silver LiPo pouch length (generous loose tunnel X = 0 .. 29.0 mm)
    "BatCapLenX": 7.0,        # black molded end-cap length (X = 29.0 .. 36.0 mm)
    "GuideLenX": 5.0,         # last 5 mm precision keyed guide throat (X = 31.0 .. 36.0 mm)
    "FunnelLenX": 2.0,        # smooth 3-wall alignment funnel (X = 29.0 .. 31.0 mm)
    "BatWidthZ": 12.0,        # battery & end-cap width (along Z)
    "BatPouchThickY": 6.0,    # pouch max thickness (~5 mm cap + 1 mm offset toward non-ridged +Y side)
    "BatCapThickY": 5.0,      # black end-cap thickness (excluding 0.5 mm polarity ridges)
    "PouchClearZ": 1.0,       # generous Z slide clearance in bulk pouch tunnel (+0.5 mm/side -> 13.0 mm)
    "PouchClearY": 0.8,       # generous Y slide clearance in bulk pouch tunnel (+0.4 mm/side -> 6.8 mm)
    "GuideClearZ": 0.4,       # tight Z registration clearance in last 5 mm guide (+0.2 mm/side -> 12.4 mm)
    "GuideClearY": 0.4,       # tight Y registration clearance in last 5 mm guide (+0.2 mm/side -> 5.4 mm)
    "RidgeInnerGapZ": 8.0,    # measured inner spacing between the two polarity ridges (Z = +-4.0 mm)
    "RidgeWidthZ": 0.75,      # measured width of each polarity ridge
    "RidgeHeightY": 0.5,      # measured height of each polarity ridge (on inboard -Y face)
    "GrooveClearZ": 0.45,     # extra width for FDM groove clearance (-> 1.20 mm groove width)
    "GrooveClearY": 0.25,     # extra depth for FDM groove clearance (-> 0.75 mm groove depth)

    # Male battery connector (Molex 0530470210: 4.25 W x 3.2 D x 4.0 mated depth to back of housing)
    "ConnWidthZ": 4.25,       # Molex 0530470210 outer shroud width across 2 pins (along Z)
    "ConnDepthY": 3.2,        # Molex 0530470210 outer shroud thickness (along Y)
    "ConnMatedX": 4.0,        # measured distance from black end-cap face to BACK of mated Molex
    "ConnAxialPlay": 0.3,     # tiny axial tolerance in cradle
    "ConnFloat": 0.35,        # radial float clearance per side in cradle (Y, Z)
    "ConnBulkheadX": 1.4,     # solid +X/-X stop bulkhead behind Molex housing
    "ConnPinSlotZ": 2.8,      # open-top pin slot width through bulkhead (< 4.25 mm Molex, > 1.25 mm pins)
    "ConnPinBayX": 2.6,       # rear bay behind bulkhead for 90-deg bent pins / T-bar wire lock
    "NoseTaperLen": 5.5,      # 45-deg aerodynamic nose cone length ahead of pin bay (+X)

    # 5-LED cube (45-deg diamond on Part B outboard face, FR4 tile = 1.0 mm thick)
    "CubeFace": 21.2,         # single FR4 tile face width
    "CubeTileThick": 1.0,     # FR4 tile thickness -> outer side = CubeFace + CubeTileThick
    "CubeLipClear": 0.25,     # per-side glue clearance between inner cube wall & lip
    "CubeLipHeight": 2.0,     # protrusion of 45-deg internal registration lip (+Y)
    "CubeLipWall": 1.2,       # wall thickness of internal registration lip
    "CubeCornerCut": 3.0,     # 45-deg corner relief width for internal cube solder fillets

    # Housing walls & 2-piece split parameters (BOTH parts print flat on Y_split, 0 supports!)
    "WallInboard": 1.8,       # Part A flat wingtip glue face (leaves 1.05 mm solid under 0.75 mm grooves)
    "WallOutboard": 1.2,      # Part A outboard deck thickness (up to Y_split)
    "WallSideZ": 1.4,         # Part A top/bottom (+/-Z) battery tunnel wall thickness
    "RearBandReliefY": 1.2,   # raised inboard gap at rear tail (X=0..RearBandReliefX) for dental band
    "RearBandReliefX": 3.5,   # length of raised rear tail for easy dental-band replacement
    "BandSaddleAboveFloorY": 1.5,  # open band saddle height above battery floor (clamps 6 mm pouch!)
    "BandZoneX": 2.2,         # rear open-top band saddle length (X = 0 .. BandZoneX)
    "BandNotchW": 1.6,        # rear retention dental-band notch width (X)
    "BandNotchD": 0.9,        # rear retention dental-band notch depth (Z)
    "CarrierPlateT": 1.5,     # Part B flat diamond plate + screw ears thickness
    "ScrewPilotDia": 1.25,    # Part A M1.5 self-tapping pilot hole diameter (vertical print!)
    "ScrewClearDia": 1.75,    # Part B M1.5 clearance hole diameter (vertical print!)
    "FrontScrewZ": 5.4,       # front symmetric +/-Z screw location (flanks Molex cradle)
    "RearScrewX": 4.6,        # rear symmetric screw X location (ahead of band zone, clear of cube)
    "RearScrewZ": 8.8,        # rear symmetric +/-Z screw location (clear of +-6.5 mm pouch tunnel!)
    "RearEarRad": 2.1,        # outer radius of rear M1.5 screw bosses
    "ScrewDepthY": 7.8,       # pilot depth into Part A from Y_split (fits M1.5 x 6..8 mm screws)
}


def make_rotated_box_y(cx, cz, y0, dy, side_a, side_b=None, angle_deg=45.0):
    """Box in X-Z rotated by angle_deg about Y, extruded from y0 to y0 + dy."""
    if side_b is None:
        side_b = side_a
    box = Part.makeBox(side_a, dy, side_b)
    box.translate(App.Vector(-side_a / 2.0, y0, -side_b / 2.0))
    box.rotate(App.Vector(0, y0, 0), App.Vector(0, 1, 0), angle_deg)
    box.translate(App.Vector(cx, 0, cz))
    return box


def make_diamond_prism_y(cx, y0, y1, half_diag_0, half_diag_1=None):
    """Symmetric 45-deg diamond loft along Y from y0 (half-diag 0) to y1 (half-diag 1)."""
    if half_diag_1 is None:
        half_diag_1 = half_diag_0

    def wire_at(y, hd):
        pts = [
            App.Vector(cx + hd, y, 0.0),
            App.Vector(cx, y, hd),
            App.Vector(cx - hd, y, 0.0),
            App.Vector(cx, y, -hd),
            App.Vector(cx + hd, y, 0.0),
        ]
        return Part.makePolygon(pts)

    w0 = wire_at(y0, half_diag_0)
    w1 = wire_at(y1, half_diag_1)
    if abs(half_diag_0 - half_diag_1) < 1e-6:
        return Part.Face(w0).extrude(App.Vector(0, y1 - y0, 0))
    return Part.makeLoft([w0, w1], True, True)


def make_aero_nose_mating_down(x0, x1, y_split, hz_base, hz_tip):
    """Symmetric 45-deg swept aerodynamic prow (0 supports when printed flat on Y = y_split)."""
    dx = x1 - x0                                    # 5.5 mm
    y_knee = max(0.0, y_split - dx)                 # 9.5 - 5.5 = 4.0 mm (exact 45-deg slope!)

    def rect_xz(x_end, y_val, hz):
        pts = [
            App.Vector(x0, y_val, -hz_base),
            App.Vector(x_end, y_val, -hz),
            App.Vector(x_end, y_val, hz),
            App.Vector(x0, y_val, hz_base),
            App.Vector(x0, y_val, -hz_base),
        ]
        return Part.makePolygon(pts)

    w_bed = rect_xz(x0 + 0.3, y_split, hz_base)
    w_knee = rect_xz(x1, y_knee, hz_tip)
    nose_slope = Part.makeLoft([w_bed, w_knee], True, True)
    nose_vert = Part.Face(w_knee).extrude(App.Vector(0, -y_knee, 0))
    return nose_slope.fuse(nose_vert)


def build_two_piece_mount(p):
    """Build Part A (permanent wingtip base) and Part B (removable beacon carrier)."""
    slot_z_pouch = p["BatWidthZ"] + p["PouchClearZ"]     # 13.0 mm (generous bulk pouch tunnel)
    slot_z_guide = p["BatWidthZ"] + p["GuideClearZ"]     # 12.4 mm (last 5 mm precision guide)
    slot_y_pouch = p["BatPouchThickY"] + p["PouchClearY"]# 6.8 mm (generous bulk pouch tunnel)
    slot_y_guide = p["BatCapThickY"] + p["GuideClearY"]  # 5.4 mm (last 5 mm precision guide)

    y_bat_0 = p["WallInboard"]                      # 1.8 mm (inboard battery floor; ridges face -Y!)
    y_cap_1 = y_bat_0 + slot_y_guide                # 7.2 mm (precision roof over last 5 mm black cap!)
    y_bat_1 = y_bat_0 + slot_y_pouch                # 8.6 mm (generous roof over 6.0 mm pouch)
    y_split = y_bat_1 + p["WallOutboard"]           # 9.8 mm (mating plane == PRINT BED for BOTH parts!)
    body_half_z = slot_z_pouch / 2.0 + p["WallSideZ"]  # 7.9 mm (15.8 mm housing height)

    # CRITICAL ALIGNMENT: connector is centered on the 5.0 mm BLACK END-CAP (NOT the 6.0 mm pouch!)
    y_conn_mid = y_bat_0 + p["BatCapThickY"] / 2.0  # 1.8 + 2.5 = 4.30 mm!

    # Keyway groove geometry on inboard floor (last ~6 mm ONLY, symmetric about Z = 0!)
    groove_w = p["RidgeWidthZ"] + p["GrooveClearZ"] # 1.20 mm
    groove_d = p["RidgeHeightY"] + p["GrooveClearY"]# 0.75 mm (leaves 1.05 mm solid inboard wall!)
    groove_cz = (p["RidgeInnerGapZ"] + p["RidgeWidthZ"]) / 2.0  # 4.375 mm

    # X stations:
    #   [0 .. x_funnel_0]     : generous 13.0 x 6.8 mm bulk pouch tunnel (0 grooves, zero snag!)
    #   [x_funnel_0 .. x_guide_0]: 2.0 mm 3-wall alignment funnel (13.0x6.8 -> 12.4x5.4 mm)
    #   [x_guide_0 .. x_conn_0]  : last 5.0 mm precision keyed guide throat + twin polarity grooves
    #   [x_conn_0 .. x_conn_1]   : floating Molex 0530470210 cradle (centered Y = 4.30 mm)
    x_cap_0 = p["BatPouchLenX"]                     # 29.0 mm
    x_conn_0 = x_cap_0 + p["BatCapLenX"]            # 36.0 mm (black end-cap front face == Molex front rim!)
    x_guide_0 = x_conn_0 - p["GuideLenX"]           # 31.0 mm (start of strict last-5 mm guide)
    x_funnel_0 = x_guide_0 - p["FunnelLenX"]        # 29.0 mm (start of 2.0 mm tapered alignment funnel)
    x_conn_1 = x_conn_0 + p["ConnMatedX"] + p["ConnAxialPlay"]  # 40.3 mm (back of Molex housing)
    x_bhd_1 = x_conn_1 + p["ConnBulkheadX"]         # 41.7 mm (back of +X/-X stop bulkhead)
    x_pin_1 = x_bhd_1 + p["ConnPinBayX"]            # 44.3 mm (front of rear pin/T-bar bay == Part B nose!)
    x_nose = x_pin_1 + p["NoseTaperLen"]            # 49.8 mm (aerodynamic nose tip)

    x_fscrew = x_conn_0 + 2.2                       # 38.2 mm
    x_rscrew = p["RearScrewX"]                      # 4.6 mm
    z_rscrew = p["RearScrewZ"]                      # 8.8 mm
    ear_r = p["RearEarRad"]                         # 2.1 mm

    cube_outer = p["CubeFace"] + p["CubeTileThick"]          # 22.2 mm
    cube_inner = p["CubeFace"] - p["CubeTileThick"]          # 20.2 mm
    diamond_outer_hd = cube_outer / math.sqrt(2.0)           # 15.70 mm half-diagonal
    lip_outer = cube_inner - 2.0 * p["CubeLipClear"]         # 19.7 mm
    lip_inner = lip_outer - 2.0 * p["CubeLipWall"]           # 17.3 mm

    # Place 45-deg cube so front diamond tip clears front M1.5 screw heads cleanly
    x_cube = x_conn_0 - diamond_outer_hd - 0.3               # 20.00 mm (front tip 35.7, rear tip 4.3)

    cw = p["ConnWidthZ"] + 2.0 * p["ConnFloat"]              # 4.95 mm
    cd = p["ConnDepthY"] + 2.0 * p["ConnFloat"]              # 3.90 mm
    y_conn_0 = y_conn_mid - cd / 2.0                         # 2.35 mm (solid 2.35 mm below Molex!)
    nose_tip_hz = 3.0

    # ==================================================================
    # PART A: PERMANENT WINGTIP BASE (Y: 0 .. y_split; prints FLAT ON Y = y_split!)
    # ==================================================================
    body_rect = Part.makeBox(x_pin_1, y_split, 2.0 * body_half_z)
    body_rect.translate(App.Vector(0.0, 0.0, -body_half_z))

    # Support-free 45-deg swept aerodynamic nose cone (X: x_pin_1 .. x_nose)
    nose_a = make_aero_nose_mating_down(x_pin_1, x_nose, y_split, body_half_z, nose_tip_hz)
    part_a = body_rect.fuse(nose_a)

    # Wide-base-down 45-deg diamond under-gussets
    flare_dz = max(0.0, diamond_outer_hd - body_half_z)
    y_flare_0 = max(0.0, y_split - p["WallOutboard"] - flare_dz)
    flange_a = make_diamond_prism_y(x_cube, y_split - p["WallOutboard"], y_split, diamond_outer_hd)
    hd_bot = max(body_half_z, diamond_outer_hd - (y_split - p["WallOutboard"] - y_flare_0))
    gusset = make_diamond_prism_y(x_cube, y_flare_0, y_split - p["WallOutboard"], hd_bot, diamond_outer_hd)
    g_wall = 1.4 * math.sqrt(2.0)
    if hd_bot - g_wall > 2.0:
        gusset_in = make_diamond_prism_y(
            x_cube, y_flare_0 - 0.1, y_split - p["WallOutboard"] + 0.1,
            hd_bot - g_wall, diamond_outer_hd - g_wall
        )
        gusset = gusset.cut(gusset_in)
    part_a = part_a.fuse(flange_a).fuse(gusset)

    # Two symmetric rear M1.5 screw bosses at (x_rscrew, +-z_rscrew)
    for sz in (-1.0, 1.0):
        boss_cyl = Part.makeCylinder(
            ear_r, y_split,
            App.Vector(x_rscrew, 0.0, sz * z_rscrew),
            App.Vector(0, 1, 0)
        )
        z_lo = min(sz * body_half_z, sz * z_rscrew)
        z_hi = max(sz * body_half_z, sz * z_rscrew)
        ear_web = Part.makeBox(2.0 * ear_r, y_split, (z_hi - z_lo) + 1.0)
        ear_web.translate(App.Vector(x_rscrew - ear_r, 0.0, z_lo - 0.5))
        part_a = part_a.fuse(boss_cyl).fuse(ear_web)

    # ------------------------------------------------------------------
    # GENEROUS BULK TUNNEL -> 2 mm TAPERED FUNNEL -> LAST 5 mm KEYED PRECISION GUIDE
    # ------------------------------------------------------------------
    # 1) Generous oversize bulk pouch tunnel (X = 0 .. x_funnel_0 = 29.0 mm; 13.0 x 6.8 mm, NO grooves!)
    #    Allowing plenty of room for battery cell tolerance/offset and effortless sliding.
    #    Note: include 0.6 mm extra clearance below y_bat_0 ONLY in the pouch zone? No, keep floor
    #    flat at y_bat_0 - groove_d? Wait: the 0.5 mm ridges on the black end-cap pass through X=0..29!
    #    Because pouch tunnel is 6.8 mm tall (vs 5.5 mm cap+ridges!), the cap+ridges sail straight
    #    through X=0..29 with 1.3 mm vertical clearance without needing grooves until X = 29 mm!
    pouch_cut = Part.makeBox(x_funnel_0 + 0.5, slot_y_pouch, slot_z_pouch)
    pouch_cut.translate(App.Vector(-0.5, y_bat_0, -slot_z_pouch / 2.0))
    part_a = part_a.cut(pouch_cut)

    # 2) Smooth 3-wall tapered alignment funnel (X = x_funnel_0 .. x_guide_0 = 29.0 .. 31.0 mm)
    #    Lofts smoothly from 13.0 x 6.8 mm -> 12.4 x 5.4 mm to self-center the black end-cap!
    def tunnel_wire(x_val, y_top, hz):
        pts = [
            App.Vector(x_val, y_bat_0, -hz),
            App.Vector(x_val, y_top, -hz),
            App.Vector(x_val, y_top, hz),
            App.Vector(x_val, y_bat_0, hz),
            App.Vector(x_val, y_bat_0, -hz),
        ]
        return Part.makePolygon(pts)

    funnel_loft = Part.makeLoft([
        tunnel_wire(x_funnel_0 - 0.05, y_bat_1, slot_z_pouch / 2.0),
        tunnel_wire(x_guide_0 + 0.05, y_cap_1, slot_z_guide / 2.0),
    ], True, True)
    part_a = part_a.cut(funnel_loft)

    # 3) Last 5.0 mm strict precision guide throat (X = 31.0 .. 36.0 mm; 12.4 x 5.4 mm)
    guide_cut = Part.makeBox(p["GuideLenX"] + 0.2, slot_y_guide, slot_z_guide)
    guide_cut.translate(App.Vector(x_guide_0 - 0.05, y_bat_0, -slot_z_guide / 2.0))
    part_a = part_a.cut(guide_cut)

    # 4) Twin polarity keyway grooves ONLY in the last ~6.5 mm (X = x_funnel_0 .. x_conn_0 = 29.0 .. 36.0 mm)
    #    with a tapered 1.5 mm lead-in funnel in Z & Y at X = 29.0 .. 30.5 mm so the 0.75 x 0.5 mm
    #    ridges catch smoothly as the battery enters the final 5 mm guide!
    for sz in (-1.0, 1.0):
        zc = sz * groove_cz
        # Straight precision groove over X = 30.5 .. 36.5 mm
        g_straight = Part.makeBox((x_conn_0 - (x_funnel_0 + 1.5)) + 0.5, groove_d + 0.1, groove_w)
        g_straight.translate(App.Vector(x_funnel_0 + 1.5, y_bat_0 - groove_d, zc - groove_w / 2.0))
        part_a = part_a.cut(g_straight)
        # Flared lead-in mouth over X = 29.0 .. 30.5 mm (wider 2.0 mm mouth funneling into 1.2 mm groove!)
        def g_wire(xv, y_bot, hw):
            pts = [
                App.Vector(xv, y_bot, zc - hw),
                App.Vector(xv, y_bat_0 + 0.1, zc - hw),
                App.Vector(xv, y_bat_0 + 0.1, zc + hw),
                App.Vector(xv, y_bot, zc + hw),
                App.Vector(xv, y_bot, zc - hw),
            ]
            return Part.makePolygon(pts)
        g_lead = Part.makeLoft([
            g_wire(x_funnel_0, y_bat_0 - 0.15, groove_w * 0.85),
            g_wire(x_funnel_0 + 1.55, y_bat_0 - groove_d, groove_w / 2.0),
        ], True, True)
        part_a = part_a.cut(g_lead)

    # ------------------------------------------------------------------
    # FLOATING MOLEX 0530470210 CRADLE + BACK-OF-BULKHEAD DROP-IN T-LOCK
    #   - 0.0 mm plastic in front of X = 36.0 mm -> black end-cap mates 100% flush (4.0 mm mated depth!)
    #   - Centered on Y = 4.30 mm (exact 5.0 mm black end-cap axis!) with +-0.35 mm radial float
    #   - Bulkhead (X = 40.3 .. 41.7 mm) takes +X plug-in force on its front face AND -X pull-out force
    #     on its back face via the 90-deg outward-folded Molex pins (or tiny 5 mm wire/FR4 T-bar) sitting
    #     in the X = 41.7 .. 44.3 mm rear bay — ALL open to Y_split (+Y) for drop-in removal with Part B!
    # ------------------------------------------------------------------
    conn_pocket = Part.makeBox(x_conn_1 - x_conn_0 + 0.1, y_split - y_conn_0 + 0.5, cw)
    conn_pocket.translate(App.Vector(x_conn_0 - 0.05, y_conn_0, -cw / 2.0))
    part_a = part_a.cut(conn_pocket)

    # Bulkhead pin-passthrough slot (2.8 mm wide, open to Y_split)
    ps_z = p["ConnPinSlotZ"]
    pin_slot = Part.makeBox(p["ConnBulkheadX"] + 0.4, y_split - (y_conn_mid - 1.2) + 0.5, ps_z)
    pin_slot.translate(App.Vector(x_conn_1 - 0.2, y_conn_mid - 1.2, -ps_z / 2.0))
    part_a = part_a.cut(pin_slot)

    # Rear pin-fold / T-bar retention bay (X = x_bhd_1 .. x_pin_1, open to Y_split, closed nose ahead!)
    pin_bay_z = 5.4
    pin_bay = Part.makeBox(p["ConnPinBayX"], y_split - y_conn_0 + 0.5, pin_bay_z)
    pin_bay.translate(App.Vector(x_bhd_1, y_conn_0, -pin_bay_z / 2.0))
    part_a = part_a.cut(pin_bay)

    # Open central wire-pass & service window in Part A's outboard deck (Y: y_bat_1 .. y_split)
    win_z = slot_z_pouch - 3.4                      # 9.6 mm (keeps 1.7 mm battery rails top/bot)
    win_diamond = make_rotated_box_y(
        x_cube, 0.0, y_bat_1 - 0.3, p["WallOutboard"] + 0.6, lip_inner - 1.0, angle_deg=45.0
    )
    win_band = Part.makeBox(40.0, p["WallOutboard"] + 1.0, win_z)
    win_band.translate(App.Vector(x_cube - 20.0, y_bat_1 - 0.5, -win_z / 2.0))
    part_a = part_a.cut(win_diamond.common(win_band))

    # Recessed wire-routing channel on top of Part A's stepped cap-roof (Y = y_cap_1 + 0.9 .. y_split)
    # leading from the rear Molex pin-bay straight back into the open cube window!
    wire_ch = Part.makeBox(x_conn_0 - x_cube + 0.5, (y_split - (y_cap_1 + 0.9)) + 0.4, 3.6)
    wire_ch.translate(App.Vector(x_cube, y_cap_1 + 0.9, -1.8))
    part_a = part_a.cut(wire_ch)

    # Weight-relief window in flat inboard wingtip wall (kept strictly inside X = 8..27 mm so it
    # stays cleanly behind the X = 29..36 mm polarity keyway grooves!)
    inb_win_z = 7.6
    inb_window = Part.makeBox(19.0, p["WallInboard"] + 0.6, inb_win_z)
    inb_window.translate(App.Vector(8.0, -0.3, -inb_win_z / 2.0))
    part_a = part_a.cut(inb_window)

    # Raised rear inboard step (X = 0 .. RearBandReliefX, Y = 0 .. RearBandReliefY) — 100% solid floor!
    ry = p["RearBandReliefY"]
    rx = p["RearBandReliefX"]
    if ry > 0.1 and rx > 0.5:
        band_pts = [
            App.Vector(-0.5, -0.5, -body_half_z - 1.0),
            App.Vector(rx + ry, -0.5, -body_half_z - 1.0),
            App.Vector(rx, ry, -body_half_z - 1.0),
            App.Vector(-0.5, ry, -body_half_z - 1.0),
            App.Vector(-0.5, -0.5, -body_half_z - 1.0),
        ]
        band_relief = Part.Face(Part.makePolygon(band_pts)).extrude(App.Vector(0, 0, 2.0 * body_half_z + 2.0))
        part_a = part_a.cut(band_relief)

    # Open rear dental-band friction clamp saddle (X = 0 .. BandZoneX = 2.2 mm, 1.5 mm above battery floor)
    bz = p["BandZoneX"]
    y_saddle = y_bat_0 + p["BandSaddleAboveFloorY"] # 3.3 mm (vs 7.8 mm exposed pouch face!)
    rear_center_cut = Part.makeBox(bz + 0.5, y_split - y_saddle + 2.0, slot_z_pouch)
    rear_center_cut.translate(App.Vector(-0.5, y_saddle, -slot_z_pouch / 2.0))
    part_a = part_a.cut(rear_center_cut)

    side_ramp_pts = [
        App.Vector(-0.5, y_saddle, -body_half_z - 1.0),
        App.Vector(bz, y_saddle + bz, -body_half_z - 1.0),
        App.Vector(bz, y_split + 1.0, -body_half_z - 1.0),
        App.Vector(-0.5, y_split + 1.0, -body_half_z - 1.0),
        App.Vector(-0.5, y_saddle, -body_half_z - 1.0),
    ]
    side_ramp_cut = Part.Face(Part.makePolygon(side_ramp_pts)).extrude(App.Vector(0, 0, 2.0 * body_half_z + 2.0))
    part_a = part_a.cut(side_ramp_cut)

    nw, nd = p["BandNotchW"], p["BandNotchD"]
    nx0 = bz - nw                                   # 0.6 mm
    for sz in (-1.0, 1.0):
        notch = Part.makeBox(nw, y_split + 1.0, nd + 0.5)
        z0 = (body_half_z - nd) if sz > 0 else (-body_half_z - 0.5)
        notch.translate(App.Vector(nx0, -0.5, z0))
        part_a = part_a.cut(notch)

    # 4x symmetric vertical M1.5 self-tapping pilot holes (2 front + 2 rear)
    r_pilot = p["ScrewPilotDia"] / 2.0
    screw_coords = [
        (x_fscrew,  p["FrontScrewZ"]),
        (x_fscrew, -p["FrontScrewZ"]),
        (x_rscrew,  z_rscrew),
        (x_rscrew, -z_rscrew),
    ]
    for sx, sz in screw_coords:
        hole = Part.makeCylinder(
            r_pilot, p["ScrewDepthY"] + 0.4,
            App.Vector(sx, y_split - p["ScrewDepthY"], sz),
            App.Vector(0, 1, 0)
        )
        part_a = part_a.cut(hole)

    part_a = part_a.removeSplitter()

    # ==================================================================
    # PART B: REMOVABLE BEACON CARRIER (Y: y_split .. y_split + CarrierPlateT + CubeLipHeight)
    # ==================================================================
    y_b0 = y_split
    y_b1 = y_b0 + p["CarrierPlateT"]                # 11.0 mm

    plate_b = make_diamond_prism_y(x_cube, y_b0, y_b1, diamond_outer_hd)

    # Front mounting bridge — flush 45-deg bevel ending right at X = x_pin_1 (0 overhang!)
    bridge_x0 = x_cube + 11.5
    bridge_bevel_x0 = x_pin_1 - p["CarrierPlateT"]  # 42.8 mm
    bridge_rect = Part.makeBox(bridge_bevel_x0 - bridge_x0, p["CarrierPlateT"], 2.0 * body_half_z)
    bridge_rect.translate(App.Vector(bridge_x0, y_b0, -body_half_z))
    bevel_pts = [
        App.Vector(bridge_bevel_x0, y_b0, -body_half_z),
        App.Vector(x_pin_1, y_b0, -body_half_z),
        App.Vector(x_pin_1, y_b0 + 0.25, -body_half_z),
        App.Vector(bridge_bevel_x0, y_b1, -body_half_z),
        App.Vector(bridge_bevel_x0, y_b0, -body_half_z),
    ]
    bridge_bevel = Part.Face(Part.makePolygon(bevel_pts)).extrude(App.Vector(0, 0, 2.0 * body_half_z))
    front_bridge = bridge_rect.fuse(bridge_bevel)

    # Rear mounting bridge + 2 symmetric M1.5 screw ears at (x_rscrew, +-z_rscrew)
    rear_x0 = x_rscrew - ear_r                      # 2.5 mm (clear ahead of BandZoneX = 2.2 mm!)
    rear_x1 = x_cube - 8.5                          # 11.5 mm
    rear_bridge = Part.makeBox(rear_x1 - rear_x0, p["CarrierPlateT"], 2.0 * body_half_z)
    rear_bridge.translate(App.Vector(rear_x0, y_b0, -body_half_z))
    for sz in (-1.0, 1.0):
        ear_b = Part.makeCylinder(
            ear_r, p["CarrierPlateT"],
            App.Vector(x_rscrew, y_b0, sz * z_rscrew),
            App.Vector(0, 1, 0)
        )
        z_lo = min(sz * body_half_z, sz * z_rscrew)
        z_hi = max(sz * body_half_z, sz * z_rscrew)
        web_b = Part.makeBox(2.0 * ear_r, p["CarrierPlateT"], (z_hi - z_lo) + 1.0)
        web_b.translate(App.Vector(x_rscrew - ear_r, y_b0, z_lo - 0.5))
        rear_bridge = rear_bridge.fuse(ear_b).fuse(web_b)

    part_b = plate_b.fuse(front_bridge).fuse(rear_bridge)

    # 45-deg internal cube registration lip + 4 corner solder-fillet reliefs
    lip_out = make_rotated_box_y(x_cube, 0.0, y_b1, p["CubeLipHeight"], lip_outer, angle_deg=45.0)
    lip_in = make_rotated_box_y(x_cube, 0.0, y_b1 - 0.2, p["CubeLipHeight"] + 0.4, lip_inner, angle_deg=45.0)
    lip = lip_out.cut(lip_in)

    lip_hd = lip_outer / math.sqrt(2.0)
    cc = p["CubeCornerCut"]
    for dx, dz in ((lip_hd, 0.0), (-lip_hd, 0.0), (0.0, lip_hd), (0.0, -lip_hd)):
        rcut = Part.makeBox(cc, p["CubeLipHeight"] + 0.6, cc)
        rcut.translate(App.Vector(x_cube + dx - cc / 2.0, y_b1 - 0.1, dz - cc / 2.0))
        lip = lip.cut(rcut)
    part_b = part_b.fuse(lip)

    # Wide-open 17.3 mm 45-deg inboard service window straight through Part B
    service_win = make_rotated_box_y(
        x_cube, 0.0, y_b0 - 0.5, p["CarrierPlateT"] + p["CubeLipHeight"] + 1.0, lip_inner, angle_deg=45.0
    )
    part_b = part_b.cut(service_win)

    # 4x symmetric M1.5 clearance holes in Part B
    r_clear = p["ScrewClearDia"] / 2.0
    for sx, sz in screw_coords:
        hole = Part.makeCylinder(
            r_clear, p["CarrierPlateT"] + 1.0,
            App.Vector(sx, y_b0 - 0.5, sz),
            App.Vector(0, 1, 0)
        )
        part_b = part_b.cut(hole)

    part_b = part_b.removeSplitter()

    return part_a, part_b, {
        "x_nose": x_nose,
        "x_pin_1": x_pin_1,
        "x_cube": x_cube,
        "x_cap_0": x_cap_0,
        "x_conn_0": x_conn_0,
        "x_conn_1": x_conn_1,
        "x_bhd_1": x_bhd_1,
        "screw_coords": screw_coords,
        "y_bat_0": y_bat_0,
        "y_cap_1": y_cap_1,
        "y_bat_1": y_bat_1,
        "y_split": y_split,
        "y_b1": y_b1,
        "y_conn_mid": y_conn_mid,
        "groove_cz": groove_cz,
        "cube_outer": cube_outer,
        "cube_inner": cube_inner,
    }


def main():
    doc = App.newDocument("beacon_mount")

    vs = doc.addObject("App::VarSet", "Params")
    for name, val in DEFAULTS.items():
        vs.addProperty("App::PropertyLength", name, "Mount", f"{name} (mm)")
        setattr(vs, name, val)

    shape_a, shape_b, info = build_two_piece_mount(DEFAULTS)

    feat_a = doc.addObject("Part::Feature", "BeaconBase_PartA")
    feat_a.Shape = shape_a

    feat_b = doc.addObject("Part::Feature", "BeaconCarrier_PartB")
    feat_b.Shape = shape_b

    # Ghost reference solids matching the EXACT measured SPMX1501S50 + Molex 0530470210!
    ref_grp = doc.addObject("App::DocumentObjectGroup", "FitCheckRefs")

    # 1) Exact SPMX1501S50: 29x12x6 mm pouch + 7x12x5 mm black cap + 2x (0.75x0.5 mm) ridges + centered plug
    pouch = Part.makeBox(DEFAULTS["BatPouchLenX"], DEFAULTS["BatPouchThickY"], DEFAULTS["BatWidthZ"])
    pouch.translate(App.Vector(0.0, info["y_bat_0"] + 0.15, -DEFAULTS["BatWidthZ"] / 2.0))
    cap = Part.makeBox(DEFAULTS["BatCapLenX"], DEFAULTS["BatCapThickY"], DEFAULTS["BatWidthZ"])
    cap.translate(App.Vector(info["x_cap_0"], info["y_bat_0"] + 0.15, -DEFAULTS["BatWidthZ"] / 2.0))
    bat_ref = pouch.fuse(cap)
    for sz in (-1.0, 1.0):
        ridge = Part.makeBox(DEFAULTS["BatCapLenX"] - 1.0, DEFAULTS["RidgeHeightY"], DEFAULTS["RidgeWidthZ"])
        ridge.translate(App.Vector(
            info["x_cap_0"] + 0.5,
            info["y_bat_0"] + 0.15 - DEFAULTS["RidgeHeightY"],
            sz * info["groove_cz"] - DEFAULTS["RidgeWidthZ"] / 2.0
        ))
        bat_ref = bat_ref.fuse(ridge)
    bat_plug = Part.makeBox(1.8, 2.2, 3.2)
    bat_plug.translate(App.Vector(info["x_conn_0"], info["y_conn_mid"] - 1.1, -1.6))
    bat_ref = bat_ref.fuse(bat_plug)
    f_bat = doc.addObject("Part::Feature", "Ref_Battery_SPMX1501S50")
    f_bat.Shape = bat_ref
    ref_grp.addObject(f_bat)

    # 2) 5-LED cube shell seated on Part B
    c_out = make_rotated_box_y(info["x_cube"], 0.0, info["y_b1"], info["cube_outer"], info["cube_outer"], angle_deg=45.0)
    c_in = make_rotated_box_y(
        info["x_cube"], 0.0, info["y_b1"] - 0.1, info["cube_inner"] + 0.1, info["cube_inner"], angle_deg=45.0
    )
    f_cube = doc.addObject("Part::Feature", "Ref_LED_Cube_22p2mm")
    f_cube.Shape = c_out.cut(c_in)
    ref_grp.addObject(f_cube)

    # 3) Molex 0530470210 + 90-deg outward-folded rear pins behind the bulkhead!
    conn_body = Part.makeBox(DEFAULTS["ConnMatedX"], DEFAULTS["ConnDepthY"], DEFAULTS["ConnWidthZ"])
    conn_body.translate(App.Vector(
        info["x_conn_0"] + 0.15, info["y_conn_mid"] - DEFAULTS["ConnDepthY"] / 2.0, -DEFAULTS["ConnWidthZ"] / 2.0
    ))
    # Two pins passing through the 1.4 mm bulkhead and bending 90 deg outward (+-Z) behind it!
    pins = Part.makeBox(DEFAULTS["ConnBulkheadX"] + 1.0, 0.6, 1.8)
    pins.translate(App.Vector(info["x_conn_1"] - 0.15, info["y_conn_mid"] - 0.3, -0.9))
    tbar = Part.makeBox(0.8, 0.6, 4.4)
    tbar.translate(App.Vector(info["x_bhd_1"] + 0.4, info["y_conn_mid"] - 0.3, -2.2))
    conn_ref = conn_body.fuse(pins).fuse(tbar)
    f_conn = doc.addObject("Part::Feature", "Ref_Molex_0530470210")
    f_conn.Shape = conn_ref
    ref_grp.addObject(f_conn)

    # 4) Stacked PCB bundle (16 x 13 x 7 mm)
    pcb_ref = make_rotated_box_y(info["x_cube"], 0.0, info["y_b1"] + 2.2, 7.0, 16.0, 13.0, angle_deg=45.0)
    f_pcb = doc.addObject("Part::Feature", "Ref_PCB_Stack_16x13x7")
    f_pcb.Shape = pcb_ref
    ref_grp.addObject(f_pcb)

    # 5) 4x M1.5 screws
    screws = []
    for sx, sz in info["screw_coords"]:
        sh = Part.makeCylinder(0.75, 8.0, App.Vector(sx, info["y_b1"] - 8.0, sz), App.Vector(0, 1, 0))
        hd = Part.makeCylinder(1.4, 1.2, App.Vector(sx, info["y_b1"], sz), App.Vector(0, 1, 0))
        screws.append(sh.fuse(hd))
    f_scr = doc.addObject("Part::Feature", "Ref_Screws_4x_M1p5")
    f_scr.Shape = Part.makeCompound(screws)
    ref_grp.addObject(f_scr)

    doc.recompute()

    # Automated B-rep validity, exact Z <-> -Z symmetry, and zero-collision checks
    for label, shp in (("PartA", shape_a), ("PartB", shape_b)):
        assert shp.isValid(), f"{label} solid is invalid!"
        mir = shp.mirror(App.Vector(0, 0, 0), App.Vector(0, 0, 1))
        sym_err = shp.cut(mir).Volume + mir.cut(shp).Volume
        assert sym_err < 1e-3, f"{label} is NOT Z-symmetric (err={sym_err} mm^3)!"

    ab_inter = shape_a.common(shape_b).Volume
    bat_inter = shape_a.common(bat_ref).Volume + shape_b.common(bat_ref).Volume
    conn_inter = shape_a.common(conn_ref).Volume + shape_b.common(conn_ref).Volume
    pcb_inter = shape_a.common(pcb_ref).Volume + shape_b.common(pcb_ref).Volume
    cube_inter = shape_a.common(f_cube.Shape).Volume + shape_b.common(f_cube.Shape).Volume

    assert ab_inter < 1e-3, f"Part A and Part B interfere ({ab_inter} mm^3)!"
    assert bat_inter < 1e-3, f"Battery interferes ({bat_inter} mm^3)!"
    assert conn_inter < 1e-3, f"Molex interferes ({conn_inter} mm^3)!"
    assert pcb_inter < 1e-3, f"PCB stack interferes ({pcb_inter} mm^3)!"
    assert cube_inter < 1e-3, f"5-LED cube interferes ({cube_inter} mm^3)!"

    # Also prove REVERSE-POLARITY insertion is physically blocked! (Flip battery 180 deg about X -> ridges hit stepped roof!)
    bat_rev = bat_ref.copy()
    bat_rev.rotate(App.Vector(0.0, info["y_bat_0"] + 3.0, 0.0), App.Vector(1, 0, 0), 180.0)
    rev_inter = shape_a.common(bat_rev).Volume
    assert rev_inter > 5.0, f"Reverse-polarity battery was NOT blocked (inter={rev_inter:.2f} mm^3)!"

    if App.GuiUp:
        import FreeCADGui as Gui
        Gui.ActiveDocument = Gui.getDocument(doc.Name)

        feat_a.ViewObject.Visibility = True
        feat_a.ViewObject.ShapeColor = (0.22, 0.56, 0.86)
        feat_a.ViewObject.Transparency = 0

        feat_b.ViewObject.Visibility = True
        feat_b.ViewObject.ShapeColor = (0.92, 0.48, 0.16)
        feat_b.ViewObject.Transparency = 0

        for obj, col, tr in (
            (f_bat, (0.95, 0.80, 0.15), 45),
            (f_conn, (0.94, 0.94, 0.94), 20),
            (f_pcb, (0.15, 0.65, 0.28), 35),
            (f_cube, (0.78, 0.44, 0.20), 72),
            (f_scr, (0.75, 0.78, 0.82), 0),
        ):
            obj.ViewObject.ShapeColor = col
            obj.ViewObject.Transparency = tr
            obj.ViewObject.Visibility = False

        ref_grp.ViewObject.Visibility = False

        view = Gui.ActiveDocument.ActiveView
        if view is not None:
            view.viewIsometric()
            view.fitAll()

    fcstd_path = os.path.join(SCRIPT_DIR, "beacon_mount.FCStd")
    doc.saveAs(fcstd_path)

    def export_part(shp, stem, mode):
        step_p = os.path.join(SCRIPT_DIR, f"{stem}.step")
        stl_p = os.path.join(SCRIPT_DIR, f"{stem}.stl")
        shp.exportStep(step_p)
        bed = shp.copy()
        if mode == "partA_mating_down":
            bed.rotate(App.Vector(0, 0, 0), App.Vector(1, 0, 0), -90.0)
        elif mode == "partB_mating_down":
            bed.rotate(App.Vector(0, 0, 0), App.Vector(1, 0, 0), 90.0)
        bed.translate(App.Vector(-bed.BoundBox.XMin, -bed.BoundBox.YMin, -bed.BoundBox.ZMin))
        Mesh.Mesh(bed.tessellate(0.05)).write(stl_p)

    export_part(shape_a, "beacon_base_partA", "partA_mating_down")
    export_part(shape_b, "beacon_carrier_partB", "partB_mating_down")


if __name__ in ("__main__", "beacon_mount"):
    main()
