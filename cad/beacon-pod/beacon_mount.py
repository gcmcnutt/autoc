#!/usr/bin/env python3
"""
Parametric FreeCAD 1.1 generator for the 048/049 3-piece ZERO-BRIDGE serviceable wingtip beacon mount.

Run with GUI metadata (so FreeCAD opens with visibility, colors & isometric camera):
    xvfb-run -a /snap/bin/freecad -c "import os, FreeCADGui; FreeCADGui.showMainWindow(); __file__ = os.path.abspath('cad/beacon-pod/beacon_mount.py'); exec(open(__file__).read()); os._exit(0)"

Or headless (no GuiDocument.xml):
    /snap/bin/freecad.cmd cad/beacon-pod/beacon_mount.py

Outputs:
    cad/beacon-pod/beacon_mount.FCStd             (editable FreeCAD doc: Params, PartA_Body, PartA_Back, PartB, FitCheckRefs)
    cad/beacon-pod/beacon_base_partA_body.stl     (mating-face-down STL: open-trough wingtip base, 8.0 mm tall, 0 bridges!)
    cad/beacon-pod/beacon_base_partA_back.stl     (wingtip-face-down STL: flat glued backplate, 3.15 mm tall, 0 bridges!)
    cad/beacon-pod/beacon_carrier_partB.stl       (mating-face-down STL: removable 45-deg cube carrier, 3.5 mm tall, 0 bridges!)
    cad/beacon-pod/*.step                         (B-rep STEP files for all 3 parts)

Rev 9 — Physical Test-Print Calibration Fixes (post Creality glass-bed fit check):
    1. PartA_Back raised Molex alignment key: increased clearance 0.15 -> 0.40 mm/side (drops cleanly
       into PartA_Body without sanding) AND raised +0.80 mm (0.55 -> 1.35 mm tall, Y_top = 3.15 mm)
       to positively anchor the vertical alignment face of the Molex 0530470210.
    2. PartA_Back screw holes removed: PartA_Back glues permanently to PartA_Body (clean solid wingtip
       glue face, no rear screw ears on PartA_Back); 4x M1.5 screws fasten PartB onto PartA_Body.
    3. Polarity keyway grooves narrowed to exact 7.5 mm on-center (Z = +-3.75 mm, down from 8.75 mm OC).
    4. Molex pull-out retention: added 0.8 mm vertical RTV-silicone mechanical anchor grooves in the
       cradle side walls alongside the 1.4 mm rear bulkhead & heavy-wire T-bar pin bay so RTV + stiff
       wires lock mechanically against battery pull-out while keeping compliant float.
    5. Heavy-duty protruding rear dental-band horns (2.6 mm proud x 1.6 mm thick x 3.0 mm tall with
       45-deg support-free print ramps) on +-Z edges of PartA_Body, forming a wide 2.1 mm x 2.6 mm
       band channel ahead of each horn (bounded forward by the rear M1.5 screw bosses) + 1.8 mm open
       inboard gap behind PartA_Back.

Coordinate convention (right-wingtip view; ALL 3 parts strictly Z <-> -Z symmetric -> Left == Right!):
    +X : Forward (45-deg swept aero nose / Molex 0530470210 / 2x front M1.5 screws)
     0 : Rear (battery insertion mouth + heavy-duty dental-band retention horns)
    +Y : Outboard (Y = 0 flat wingtip glue face; Y = 1.8 mm glue split; Y = 9.8 mm screw split)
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
    # Battery (Spektrum SPMX1501S50 measured in sketches/battery-connector-sketch.jpeg + Rev 8 print check)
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
    "GrooveCenterSpanZ": 7.5, # calibrated center-to-center spacing of polarity grooves (Z = +-3.75 mm!)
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
    "ConnFloorKeyH": 1.35,    # raised Molex vertical anchor shelf on PartA_Back (+0.8 mm over Rev 8's 0.55!)
    "ConnBulkheadX": 1.4,     # solid +X/-X stop bulkhead behind Molex housing
    "ConnPinSlotZ": 2.8,      # open-top pin slot width through bulkhead (< 4.25 mm Molex, > 1.25 mm pins)
    "ConnPinBayX": 2.6,       # rear bay behind bulkhead for heavy wires / 90-deg pins / RTV anchor
    "RtvGrooveDepthZ": 0.8,   # mechanical RTV keying groove depth on +-Z cradle walls
    "RtvGrooveWidthX": 1.6,   # mechanical RTV keying groove width along X
    "NoseTaperLen": 5.5,      # 45-deg aerodynamic nose cone length ahead of pin bay (+X)

    # 5-LED cube (45-deg diamond on Part B outboard face, FR4 tile = 1.0 mm thick)
    "CubeFace": 21.2,         # single FR4 tile face width
    "CubeTileThick": 1.0,     # FR4 tile thickness -> outer side = CubeFace + CubeTileThick
    "CubeLipClear": 0.25,     # per-side glue clearance between inner cube wall & lip
    "CubeLipHeight": 2.0,     # protrusion of 45-deg internal registration lip (+Y)
    "CubeLipWall": 1.2,       # wall thickness of internal registration lip
    "CubeCornerCut": 3.0,     # 45-deg corner relief width for internal cube solder fillets

    # Housing walls & 3-piece zero-bridge split parameters
    "WallInboard": 1.8,       # PartA_Back thickness (Y = 0 .. 1.8 mm; 1.05 mm solid under 0.75 mm grooves)
    "WallOutboard": 1.2,      # PartA_Body outboard deck thickness (up to Y_split)
    "WallSideZ": 1.4,         # PartA_Body top/bottom (+/-Z) battery tunnel wall thickness
    "RearBandGapX": 3.7,      # PartA_Back starts at X = RearBandGapX -> full 1.8 mm open rear band gap!
    "BandZoneX": 3.6,         # rear open-roof battery exposure length (X = 0 .. 3.6 mm)
    "HornThickX": 1.6,        # heavy-duty rear dental-band horn thickness (X = 0 .. 1.6 mm)
    "HornProudZ": 2.6,        # heavy-duty horn protrusion outward past housing wall (+-Z)
    "HornHeightY": 3.0,       # horn thickness on Y_split (PartB/bed) face -> FLAT ON BED, 0 supports!
    "CarrierPlateT": 1.5,     # Part B flat diamond plate + screw ears thickness
    "ScrewPilotDia": 1.25,    # PartA_Body M1.5 self-tapping pilot hole diameter (vertical print!)
    "ScrewClearDia": 1.75,    # Part B M1.5 clearance hole diameter (vertical print!)
    "ScrewPilotDepthY": 7.0,  # blind pilot depth from Y_split (supports M1.5 x 5..8 mm: 6.5 mm max bite + 0.5 mm clr, 1.0 mm solid floor)
    "RearBossHeightY": 7.8,   # rear M1.5 boss height on Y_split (PartB/bed) face -> 0.8 mm blind floor, clears PartA_Back!
    "FrontScrewZ": 5.4,       # front symmetric +/-Z screw location (flanks Molex cradle)
    "RearScrewX": 5.8,        # rear screw X (boss starts at X=3.7 mm -> crisp 2.1 mm band channel behind it!)
    "RearScrewZ": 8.8,        # rear symmetric +/-Z screw location (clear of +-6.5 mm pouch tunnel!)
    "RearEarRad": 2.1,        # outer radius of rear M1.5 screw bosses
    "BackKeyClear": 0.40,     # generous per-side FDM clearance on PartA_Back raised Molex key (drops right in!)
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
    """Symmetric 45-deg swept aerodynamic prow (0 supports when PartA_Body prints flat on Y_split)."""
    dx = x1 - x0                                    # 5.5 mm
    y_knee = max(0.0, y_split - dx)                 # 9.8 - 5.5 = 4.3 mm (exact 45-deg slope!)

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


def build_three_piece_mount(p):
    """Build PartA_Body (open trough), PartA_Back (flat glued backplate), and PartB (cube carrier)."""
    slot_z_pouch = p["BatWidthZ"] + p["PouchClearZ"]     # 13.0 mm
    slot_z_guide = p["BatWidthZ"] + p["GuideClearZ"]     # 12.4 mm
    slot_y_pouch = p["BatPouchThickY"] + p["PouchClearY"]# 6.8 mm
    slot_y_guide = p["BatCapThickY"] + p["GuideClearY"]  # 5.4 mm

    y_bat_0 = p["WallInboard"]                      # 1.8 mm (PartA_Back / PartA_Body glue plane!)
    y_cap_1 = y_bat_0 + slot_y_guide                # 7.2 mm (precision roof over last 5 mm black cap)
    y_bat_1 = y_bat_0 + slot_y_pouch                # 8.6 mm (generous roof over 6.0 mm pouch)
    y_split = y_bat_1 + p["WallOutboard"]           # 9.8 mm (PartA_Body / PartB screw mating plane!)
    body_half_z = slot_z_pouch / 2.0 + p["WallSideZ"]  # 7.9 mm (15.8 mm housing height)

    # Calibrated Molex vertical anchor floor (PartA_Back raised shelf top = 1.8 + 1.35 = 3.15 mm!)
    y_conn_0 = y_bat_0 + p["ConnFloorKeyH"]         # 3.15 mm (+0.8 mm higher than Rev 8!)
    y_conn_mid = y_conn_0 + p["ConnDepthY"] / 2.0   # 3.15 + 1.60 = 4.75 mm

    # Calibrated polarity keyway grooves: exact 7.5 mm on-center (Z = +-3.75 mm!)
    groove_w = p["RidgeWidthZ"] + p["GrooveClearZ"] # 1.20 mm
    groove_d = p["RidgeHeightY"] + p["GrooveClearY"]# 0.75 mm
    groove_cz = p["GrooveCenterSpanZ"] / 2.0        # 3.75 mm!

    x_cap_0 = p["BatPouchLenX"]                     # 29.0 mm
    x_conn_0 = x_cap_0 + p["BatCapLenX"]            # 36.0 mm
    x_guide_0 = x_conn_0 - p["GuideLenX"]           # 31.0 mm
    x_funnel_0 = x_guide_0 - p["FunnelLenX"]        # 29.0 mm
    x_conn_1 = x_conn_0 + p["ConnMatedX"] + p["ConnAxialPlay"]  # 40.3 mm
    x_bhd_1 = x_conn_1 + p["ConnBulkheadX"]         # 41.7 mm
    x_pin_1 = x_bhd_1 + p["ConnPinBayX"]            # 44.3 mm
    x_nose = x_pin_1 + p["NoseTaperLen"]            # 49.8 mm

    x_fscrew = x_conn_0 + 2.2                       # 38.2 mm
    x_rscrew = p["RearScrewX"]                      # 5.8 mm (boss spans X = 3.7 .. 7.9 mm!)
    z_rscrew = p["RearScrewZ"]                      # 8.8 mm
    ear_r = p["RearEarRad"]                         # 2.1 mm

    cube_outer = p["CubeFace"] + p["CubeTileThick"]          # 22.2 mm
    cube_inner = p["CubeFace"] - p["CubeTileThick"]          # 20.2 mm
    diamond_outer_hd = cube_outer / math.sqrt(2.0)           # 15.70 mm half-diagonal
    lip_outer = cube_inner - 2.0 * p["CubeLipClear"]         # 19.7 mm
    lip_inner = lip_outer - 2.0 * p["CubeLipWall"]           # 17.3 mm

    x_cube = x_conn_0 - diamond_outer_hd - 0.3               # 20.00 mm (front tip 35.7, rear tip 4.3)

    cw = p["ConnWidthZ"] + 2.0 * p["ConnFloat"]              # 4.95 mm
    pin_bay_z = 5.4
    ps_z = p["ConnPinSlotZ"]                                 # 2.8 mm
    nose_tip_hz = 3.0

    screw_coords = [
        (x_fscrew,  p["FrontScrewZ"]),
        (x_fscrew, -p["FrontScrewZ"]),
        (x_rscrew,  z_rscrew),
        (x_rscrew, -z_rscrew),
    ]

    # ==================================================================
    # PART A MASTER ENVELOPE (Y: 0 .. y_split), THEN SPLIT AT Y = y_bat_0 (1.8 mm)
    # ==================================================================
    body_rect = Part.makeBox(x_pin_1, y_split, 2.0 * body_half_z)
    body_rect.translate(App.Vector(0.0, 0.0, -body_half_z))
    nose_a = make_aero_nose_mating_down(x_pin_1, x_nose, y_split, body_half_z, nose_tip_hz)
    part_a_base_env = body_rect.fuse(nose_a)

    # Wide-base-down 45-deg diamond under-gussets (sit strictly in Y >= y_bat_0 on PartA_Body)
    flare_dz = max(0.0, diamond_outer_hd - body_half_z)
    y_flare_0 = max(y_bat_0, y_split - p["WallOutboard"] - flare_dz)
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

    # ------------------------------------------------------------------
    # PART A_BODY (Y = y_bat_0 .. y_split; 100% OPEN BACK = ZERO BRIDGES!)
    # ------------------------------------------------------------------
    body_slab = Part.makeBox(x_nose + 4.0, y_split - y_bat_0 + 2.0, 40.0)
    body_slab.translate(App.Vector(-2.0, y_bat_0, -20.0))
    part_a_body = part_a_base_env.common(body_slab).fuse(flange_a).fuse(gusset)

    # Rear symmetric M1.5 screw bosses on PartA_Body's Y_split (PartB / PRINT-BED!) face ONLY!
    #   Spans Y = y_split - RearBossHeightY .. y_split (4.6 .. 9.8 mm, 5.2 mm tall right off print bed!)
    #   -> 100% flat on bed (0 supports!), stops cleanly 2.8 mm clear of PartA_Back (Y = 1.8 mm)!
    rb_h = p["RearBossHeightY"]                     # 5.2 mm
    y_rb_0 = y_split - rb_h                         # 4.6 mm
    for sz in (-1.0, 1.0):
        boss_cyl = Part.makeCylinder(
            ear_r, rb_h,
            App.Vector(x_rscrew, y_rb_0, sz * z_rscrew),
            App.Vector(0, 1, 0)
        )
        z_lo = min(sz * body_half_z, sz * z_rscrew)
        z_hi = max(sz * body_half_z, sz * z_rscrew)
        ear_web = Part.makeBox(2.0 * ear_r, rb_h, (z_hi - z_lo) + 1.0)
        ear_web.translate(App.Vector(x_rscrew - ear_r, y_rb_0, z_lo - 0.5))
        part_a_body = part_a_body.fuse(boss_cyl).fuse(ear_web)

    # Heavy-duty protruding rear dental-band retaining horns on +-Z edges (X = 0 .. HornThickX = 1.6 mm):
    #   - Full height Y = y_bat_0 .. y_split (1.8 .. 9.8 mm) -> sits DEAD FLAT ON PRINT BED (0 supports!)
    #     AND catches the dental rubber band at every Y height (impossible to slip off the rear!)
    #   - Combined with the 45-deg self-supporting recessed saddle cut in X = 1.6 .. 3.6 mm (down to
    #     Y = 5.3 mm, which is 2.5 mm BELOW the battery's Y = 7.8 mm outboard face!), the dental band
    #     clamps firmly against the battery with zero supports and zero bridges!
    hx = p["HornThickX"]                            # 1.6 mm
    hz_p = p["HornProudZ"]                          # 2.6 mm
    for sz in (-1.0, 1.0):
        z_lo = (body_half_z - 0.4) if sz > 0 else -(body_half_z + hz_p)
        z_hi = (body_half_z + hz_p) if sz > 0 else -(body_half_z - 0.4)
        horn = Part.makeBox(hx, y_split - y_bat_0, z_hi - z_lo)
        horn.translate(App.Vector(0.0, y_bat_0, z_lo))
        part_a_body = part_a_body.fuse(horn)

    # 1) Generous 13.0 x 6.8 mm pouch trough (OPEN through Y = y_bat_0 -> ZERO bridges!)
    pouch_cut = Part.makeBox(x_funnel_0 + 0.5, slot_y_pouch + 1.0, slot_z_pouch)
    pouch_cut.translate(App.Vector(-0.5, y_bat_0 - 1.0, -slot_z_pouch / 2.0))
    part_a_body = part_a_body.cut(pouch_cut)

    # 2) Smooth 3-wall tapered alignment funnel (X = 29.0 .. 31.0 mm, OPEN at Y = y_bat_0!)
    def tunnel_wire(x_val, y_top, hz):
        pts = [
            App.Vector(x_val, y_bat_0 - 1.0, -hz),
            App.Vector(x_val, y_top, -hz),
            App.Vector(x_val, y_top, hz),
            App.Vector(x_val, y_bat_0 - 1.0, hz),
            App.Vector(x_val, y_bat_0 - 1.0, -hz),
        ]
        return Part.makePolygon(pts)

    funnel_loft = Part.makeLoft([
        tunnel_wire(x_funnel_0 - 0.05, y_bat_1, slot_z_pouch / 2.0),
        tunnel_wire(x_guide_0 + 0.05, y_cap_1, slot_z_guide / 2.0),
    ], True, True)
    part_a_body = part_a_body.cut(funnel_loft)

    # 3) Last 5.0 mm precision guide throat (X = 31.0 .. 36.0 mm, OPEN at Y = y_bat_0!)
    guide_cut = Part.makeBox(p["GuideLenX"] + 0.2, slot_y_guide + 1.0, slot_z_guide)
    guide_cut.translate(App.Vector(x_guide_0 - 0.05, y_bat_0 - 1.0, -slot_z_guide / 2.0))
    part_a_body = part_a_body.cut(guide_cut)

    # 4) Molex cradle, RTV side-wall anchor grooves, bulkhead slot & rear pin bay — ALL open through Y=y_bat_0!
    conn_pocket = Part.makeBox(x_conn_1 - x_conn_0 + 0.1, (y_split - y_bat_0) + 2.0, cw)
    conn_pocket.translate(App.Vector(x_conn_0 - 0.05, y_bat_0 - 1.0, -cw / 2.0))
    part_a_body = part_a_body.cut(conn_pocket)

    # Mechanical RTV-silicone keying grooves in +-Z cradle walls (X = 37.4 .. 39.0 mm, 0.8 mm deep)
    # -> RTV flows into these pockets and mechanically locks the Molex against battery pull-out!
    rtv_w = p["RtvGrooveWidthX"]
    rtv_d = p["RtvGrooveDepthZ"]
    rtv_x0 = 0.5 * (x_conn_0 + x_conn_1) - rtv_w / 2.0
    rtv_cut = Part.makeBox(rtv_w, (y_split - y_bat_0) + 2.0, cw + 2.0 * rtv_d)
    rtv_cut.translate(App.Vector(rtv_x0, y_bat_0 - 1.0, -(cw / 2.0 + rtv_d)))
    # Keep RTV grooves clear of the front M1.5 screw pilot holes at (38.2, +-5.4):
    # cw/2 + rtv_d = 2.475 + 0.8 = 3.275 mm -> still 1.50 mm solid wall to pilot hole edge (4.775 mm)!
    part_a_body = part_a_body.cut(rtv_cut)

    pin_slot = Part.makeBox(p["ConnBulkheadX"] + 0.4, (y_split - y_bat_0) + 2.0, ps_z)
    pin_slot.translate(App.Vector(x_conn_1 - 0.2, y_bat_0 - 1.0, -ps_z / 2.0))
    part_a_body = part_a_body.cut(pin_slot)

    pin_bay = Part.makeBox(p["ConnPinBayX"], (y_split - y_bat_0) + 2.0, pin_bay_z)
    pin_bay.translate(App.Vector(x_bhd_1, y_bat_0 - 1.0, -pin_bay_z / 2.0))
    part_a_body = part_a_body.cut(pin_bay)

    # 5) Open central wire-pass window & wire channel in PartA_Body's outboard deck
    win_z = slot_z_pouch - 3.4
    win_diamond = make_rotated_box_y(
        x_cube, 0.0, y_bat_1 - 0.3, p["WallOutboard"] + 0.6, lip_inner - 1.0, angle_deg=45.0
    )
    win_band = Part.makeBox(40.0, p["WallOutboard"] + 1.0, win_z)
    win_band.translate(App.Vector(x_cube - 20.0, y_bat_1 - 0.5, -win_z / 2.0))
    part_a_body = part_a_body.cut(win_diamond.common(win_band))

    wire_ch = Part.makeBox(x_conn_0 - x_cube + 0.5, (y_split - (y_cap_1 + 0.9)) + 0.4, 3.6)
    wire_ch.translate(App.Vector(x_cube, y_cap_1 + 0.9, -1.8))
    part_a_body = part_a_body.cut(wire_ch)

    # 6) Open outboard rear battery exposure + recessed 45-deg self-supporting band saddle!
    #    - Over X = 0 .. BandZoneX (3.6 mm), center +-6.5 mm roof is open so battery face (Y = 7.8 mm) is exposed.
    #    - In the 2.0 mm band channel between the full-height horns (X = 0..1.6) and rear screw bosses (X = 3.7),
    #      recess BOTH side walls (Z = +-6.5 .. +-7.9 mm) from Y = 9.8 mm down to Y = 5.3 mm (2.5 mm BELOW
    #      the battery's Y = 7.8 mm face!) with a peaked 45-deg arch roof -> ZERO supports, ZERO bridges,
    #      and strong downward band tension straight onto the battery!
    bz = p["BandZoneX"]                             # 3.6 mm
    rear_center_cut = Part.makeBox(bz + 0.5, p["WallOutboard"] + 1.5, slot_z_pouch)
    rear_center_cut.translate(App.Vector(-0.5, y_bat_1 - 0.5, -slot_z_pouch / 2.0))
    part_a_body = part_a_body.cut(rear_center_cut)

    # Peaked 45-deg arched saddle cutout across the side walls in X = hx .. bz (1.6 .. 3.6 mm):
    #   At Y_split (bed): open from X = 1.6 .. 3.6 mm (2.0 mm wide).
    #   Rises vertically in Print Z up to Y = 5.5 mm, then tapers at exact 45 deg to apex at (X = 2.6, Y = 4.5 mm)!
    #   -> Leaves 2.7 mm solid side wall bar at Y = 1.8 .. 4.5 mm, 0 supports, and band crosses 2.5+ mm BELOW battery!
    x_mid_ch = 0.5 * (hx + bz)                      # 2.6 mm
    half_ch = 0.5 * (bz - hx)                       # 1.0 mm
    y_saddle_shoulder = 5.5                         # 2.3 mm below battery outboard face (Y = 7.8 mm)
    y_saddle_apex = y_saddle_shoulder - half_ch     # 4.5 mm (exact 45-deg self-supporting peak!)
    arch_pts = [
        App.Vector(hx, y_split + 1.0, -body_half_z - 0.5),
        App.Vector(bz, y_split + 1.0, -body_half_z - 0.5),
        App.Vector(bz, y_saddle_shoulder, -body_half_z - 0.5),
        App.Vector(x_mid_ch, y_saddle_apex, -body_half_z - 0.5),
        App.Vector(hx, y_saddle_shoulder, -body_half_z - 0.5),
        App.Vector(hx, y_split + 1.0, -body_half_z - 0.5),
    ]
    arch_cut = Part.Face(Part.makePolygon(arch_pts)).extrude(App.Vector(0, 0, 2.0 * body_half_z + 1.0))
    part_a_body = part_a_body.cut(arch_cut)

    # 7) 4x BLIND vertical M1.5 pilot holes entering ONLY from the Y_split (PartB cube-mount) face!
    #    Depth = 4.5 mm (M1.5 x 5 mm screw through 1.5 mm PartB -> 3.5 mm bite + 1.0 mm tip clearance),
    #    stopping cleanly short of the Y = 1.8 mm PartA_Back glue face!
    r_pilot = p["ScrewPilotDia"] / 2.0
    p_depth = p["ScrewPilotDepthY"]                 # 4.5 mm blind depth
    for sx, sz in screw_coords:
        hole = Part.makeCylinder(
            r_pilot, p_depth + 0.3,
            App.Vector(sx, y_split - p_depth, sz),
            App.Vector(0, 1, 0)
        )
        part_a_body = part_a_body.cut(hole)

    part_a_body = part_a_body.removeSplitter()

    # ==================================================================
    # PART A_BACK: FLAT GLUED INBOARD BACKPLATE (Y = 0 .. 1.8 mm + 1.35 mm Molex vertical anchor key)
    #   - NO screw holes / NO rear screw ears (glues cleanly & permanently onto PartA_Body!)
    #   - Prints FLAT ON WINGTIP FACE Y = 0 -> 7.5 mm-OC polarity grooves print FACE-UP!
    #   - Generous 0.40 mm/side clearance on raised Molex key -> drops straight into PartA_Body!
    # ==================================================================
    back_slab = Part.makeBox(x_nose - p["RearBandGapX"] + 2.0, y_bat_0, 40.0)
    back_slab.translate(App.Vector(p["RearBandGapX"], 0.0, -20.0))
    part_a_back = part_a_base_env.common(back_slab)

    # Raised 1.35 mm Molex vertical anchor shelf + T-key (Y = 1.80 .. 3.15 mm, +0.40 mm/side FDM fit!)
    kc = p["BackKeyClear"]                          # 0.40 mm/side -> drops cleanly into PartA_Body!
    key_h = p["ConnFloorKeyH"]                      # 1.35 mm (+0.8 mm higher than Rev 8!)
    key_conn = Part.makeBox((x_conn_1 - x_conn_0) - 2.0 * kc, key_h, cw - 2.0 * kc)
    key_conn.translate(App.Vector(x_conn_0 + kc, y_bat_0, -(cw - 2.0 * kc) / 2.0))
    key_slot = Part.makeBox(p["ConnBulkheadX"] + 2.0 * kc + 0.2, key_h, ps_z - 2.0 * kc)
    key_slot.translate(App.Vector(x_conn_1 - kc - 0.1, y_bat_0, -(ps_z - 2.0 * kc) / 2.0))
    key_pin = Part.makeBox(p["ConnPinBayX"] - 2.0 * kc, key_h, pin_bay_z - 2.0 * kc)
    key_pin.translate(App.Vector(x_bhd_1 + kc, y_bat_0, -(pin_bay_z - 2.0 * kc) / 2.0))
    part_a_back = part_a_back.fuse(key_conn).fuse(key_slot).fuse(key_pin)

    # Twin polarity keyway grooves cut FACE-UP at exact 7.5 mm ON-CENTER (Z = +-3.75 mm!)
    for sz in (-1.0, 1.0):
        zc = sz * groove_cz
        g_straight = Part.makeBox((x_conn_0 - (x_funnel_0 + 1.5)) + 0.4, groove_d + 0.2, groove_w)
        g_straight.translate(App.Vector(x_funnel_0 + 1.5, y_bat_0 - groove_d, zc - groove_w / 2.0))
        part_a_back = part_a_back.cut(g_straight)

        def g_wire(xv, y_bot, hw):
            pts = [
                App.Vector(xv, y_bot, zc - hw),
                App.Vector(xv, y_bat_0 + 0.2, zc - hw),
                App.Vector(xv, y_bat_0 + 0.2, zc + hw),
                App.Vector(xv, y_bot, zc + hw),
                App.Vector(xv, y_bot, zc - hw),
            ]
            return Part.makePolygon(pts)

        g_lead = Part.makeLoft([
            g_wire(x_funnel_0, y_bat_0 - 0.15, groove_w * 0.85),
            g_wire(x_funnel_0 + 1.55, y_bat_0 - groove_d, groove_w / 2.0),
        ], True, True)
        part_a_back = part_a_back.cut(g_lead)

    # Weight-relief window in flat backplate (X = 9..27 mm, clear of front grooves)
    inb_win_z = 7.6
    inb_window = Part.makeBox(18.0, y_bat_0 + 0.6, inb_win_z)
    inb_window.translate(App.Vector(9.0, -0.3, -inb_win_z / 2.0))
    part_a_back = part_a_back.cut(inb_window)

    part_a_back = part_a_back.removeSplitter()

    # ==================================================================
    # PART B: REMOVABLE BEACON CARRIER (Y: y_split .. y_split + CarrierPlateT + CubeLipHeight)
    # ==================================================================
    y_b0 = y_split
    y_b1 = y_b0 + p["CarrierPlateT"]                # 11.3 mm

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
    rear_x0 = x_rscrew - ear_r                      # 3.7 mm (clear ahead of BandZoneX = 3.6 mm!)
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

    return part_a_body, part_a_back, part_b, {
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
        "y_conn_0": y_conn_0,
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

    shape_body, shape_back, shape_b, info = build_three_piece_mount(DEFAULTS)

    feat_body = doc.addObject("Part::Feature", "BeaconBase_PartA_Body")
    feat_body.Shape = shape_body

    feat_back = doc.addObject("Part::Feature", "BeaconBase_PartA_Back")
    feat_back.Shape = shape_back

    feat_b = doc.addObject("Part::Feature", "BeaconCarrier_PartB")
    feat_b.Shape = shape_b

    # Ghost reference solids (toggleable via Spacebar in Model Tree)
    ref_grp = doc.addObject("App::DocumentObjectGroup", "FitCheckRefs")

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

    c_out = make_rotated_box_y(info["x_cube"], 0.0, info["y_b1"], info["cube_outer"], info["cube_outer"], angle_deg=45.0)
    c_in = make_rotated_box_y(
        info["x_cube"], 0.0, info["y_b1"] - 0.1, info["cube_inner"] + 0.1, info["cube_inner"], angle_deg=45.0
    )
    f_cube = doc.addObject("Part::Feature", "Ref_LED_Cube_22p2mm")
    f_cube.Shape = c_out.cut(c_in)
    ref_grp.addObject(f_cube)

    # Molex resting squarely on the 3.15 mm raised vertical anchor shelf (+0.05 mm air gap for check)
    conn_body = Part.makeBox(DEFAULTS["ConnMatedX"], DEFAULTS["ConnDepthY"], DEFAULTS["ConnWidthZ"])
    conn_body.translate(App.Vector(
        info["x_conn_0"] + 0.15, info["y_conn_0"] + 0.05, -DEFAULTS["ConnWidthZ"] / 2.0
    ))
    pins = Part.makeBox(DEFAULTS["ConnBulkheadX"] + 1.0, 0.6, 1.8)
    pins.translate(App.Vector(info["x_conn_1"] - 0.15, info["y_conn_mid"] - 0.3, -0.9))
    tbar = Part.makeBox(0.8, 0.6, 4.4)
    tbar.translate(App.Vector(info["x_bhd_1"] + 0.4, info["y_conn_mid"] - 0.3, -2.2))
    conn_ref = conn_body.fuse(pins).fuse(tbar)
    f_conn = doc.addObject("Part::Feature", "Ref_Molex_0530470210")
    f_conn.Shape = conn_ref
    ref_grp.addObject(f_conn)

    pcb_ref = make_rotated_box_y(info["x_cube"], 0.0, info["y_b1"] + 2.2, 7.0, 16.0, 13.0, angle_deg=45.0)
    f_pcb = doc.addObject("Part::Feature", "Ref_PCB_Stack_16x13x7")
    f_pcb.Shape = pcb_ref
    ref_grp.addObject(f_pcb)

    screws = []
    for sx, sz in info["screw_coords"]:
        sh = Part.makeCylinder(0.75, 8.0, App.Vector(sx, info["y_b1"] - 8.0, sz), App.Vector(0, 1, 0))
        hd = Part.makeCylinder(1.4, 1.2, App.Vector(sx, info["y_b1"], sz), App.Vector(0, 1, 0))
        screws.append(sh.fuse(hd))
    f_scr = doc.addObject("Part::Feature", "Ref_Screws_4x_M1p5x5to8")
    f_scr.Shape = Part.makeCompound(screws)
    ref_grp.addObject(f_scr)

    doc.recompute()

    # Automated B-rep validity, exact Z <-> -Z symmetry, zero-collision & reverse-polarity lockout checks
    parts = (("PartA_Body", shape_body), ("PartA_Back", shape_back), ("PartB", shape_b))
    for label, shp in parts:
        assert shp.isValid(), f"{label} solid is invalid!"
        mir = shp.mirror(App.Vector(0, 0, 0), App.Vector(0, 0, 1))
        sym_err = shp.cut(mir).Volume + mir.cut(shp).Volume
        assert sym_err < 1e-3, f"{label} is NOT Z-symmetric (err={sym_err} mm^3)!"

    assert shape_body.common(shape_back).Volume < 1e-3, "PartA_Body & PartA_Back interfere!"
    assert shape_body.common(shape_b).Volume < 1e-3, "PartA_Body & PartB interfere!"
    assert shape_back.common(shape_b).Volume < 1e-3, "PartA_Back & PartB interfere!"

    for hw_name, hw in (("battery", bat_ref), ("molex", conn_ref), ("pcb", pcb_ref), ("cube", f_cube.Shape)):
        inter = sum(shp.common(hw).Volume for _, shp in parts)
        assert inter < 1e-3, f"{hw_name} interferes with mount ({inter:.4f} mm^3)!"

    bat_rev = bat_ref.copy()
    bat_rev.rotate(App.Vector(0.0, info["y_bat_0"] + 3.0, 0.0), App.Vector(1, 0, 0), 180.0)
    rev_inter = shape_body.common(bat_rev).Volume + shape_back.common(bat_rev).Volume
    assert rev_inter > 5.0, f"Reverse-polarity battery was NOT blocked (inter={rev_inter:.2f} mm^3)!"

    if App.GuiUp:
        import FreeCADGui as Gui
        Gui.ActiveDocument = Gui.getDocument(doc.Name)

        feat_body.ViewObject.Visibility = True
        feat_body.ViewObject.ShapeColor = (0.22, 0.56, 0.86)
        feat_body.ViewObject.Transparency = 0

        feat_back.ViewObject.Visibility = True
        feat_back.ViewObject.ShapeColor = (0.16, 0.72, 0.68)
        feat_back.ViewObject.Transparency = 0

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
        if mode == "mating_down_A":
            bed.rotate(App.Vector(0, 0, 0), App.Vector(1, 0, 0), -90.0)
        elif mode == "wingtip_down_back":
            bed.rotate(App.Vector(0, 0, 0), App.Vector(1, 0, 0), 90.0)
        elif mode == "mating_down_B":
            bed.rotate(App.Vector(0, 0, 0), App.Vector(1, 0, 0), 90.0)
        bed.translate(App.Vector(-bed.BoundBox.XMin, -bed.BoundBox.YMin, -bed.BoundBox.ZMin))
        Mesh.Mesh(bed.tessellate(0.05)).write(stl_p)

    export_part(shape_body, "beacon_base_partA_body", "mating_down_A")
    export_part(shape_back, "beacon_base_partA_back", "wingtip_down_back")
    export_part(shape_b, "beacon_carrier_partB", "mating_down_B")


if __name__ in ("__main__", "beacon_mount"):
    main()
