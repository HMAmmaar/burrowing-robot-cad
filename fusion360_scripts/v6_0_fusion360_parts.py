"""
Fusion 360 Script: Burrowing Robot v6.0 (Straight-Sided Option C Sand-Seal Release)
-----------------------------------------------------------------------------------
Generates all v6.0 upgrade components in ONE run:

  1. Fairing_Top_v6.0    : +Y half of straight-tapered hull (X=[-82, +92], hz=28.0->39.0,
                           zero rear waist zigzag!), recessed Option C PE accordion track
                           & top C-channel behind a 1.8 mm outer visor lip, internal sand-dam
                           ridge, PE end-anchor slots, dust-trap crank groove, 6 tapered
                           snap-hook release windows, and 2 M3 counterbored screw bosses.
  2. Fairing_Base_v6.0   : -Y half with mirrored Option C PE accordion track & bottom
                           C-channel, bottom gravity sand-drain slit (Y=-20.0 -> -17.0),
                           stepped sand-seal tenons, 6 tapered cantilever snap-hooks,
                           2 captive M3 hex-nut traps, and twin Tail_Skeg mortise slots.
  3. BE_Seal_Collar_v6.0 : Clip-on PLA sleeve (10.0 x 8.0 x 4.6 mm outer, 4.4 mm slot)
                           that grips the folded polyethylene sheet right around BE_Base.

How to run standalone inside Fusion 360:
  Utilities -> Scripts and Add-Ins (Shift+S) -> '+' -> Create -> Python -> "v6_0_Parts"
"""

import math
import adsk.core
import adsk.fusion
import traceback

MM = 0.1  # Fusion 360 internal API unit is centimeters (1 mm = 0.1 cm)

# ==============================================================================
# PARAMETRIC DIMENSIONS (all values in mm, matched to v5.1/v6.0 hardware)
# ==============================================================================
FAIRING_ZC_MM = 32.0
CRANK_SHAFT_X_MM = 8.0
CRANK_SHAFT_Z_MM = 19.0
CRANK_BORE_DIA_MM = 10.60

# Straight tapered rear/midbody outer half-width (5.71 deg taper, clears Paddle_Base by 1.52 mm)
REAR_X_MIN = -82.0
SHOULDER_X = 28.0
NOSE_TIP_X = 92.0
HZ_BACK = 28.0
HZ_SHOULDER = 39.0
TAPER_SLOPE = (HZ_SHOULDER - HZ_BACK) / (SHOULDER_X - REAR_X_MIN)  # 0.10


def hz_outer(x_mm: float) -> float:
    return HZ_BACK + TAPER_SLOPE * (x_mm - REAR_X_MIN)


# Internal bay dimensions (X=[-72, +26.75])
CAVITY_Y_HALF = 18.10
LOWER_Y_HALF = 7.55
REAR_POCKET_X_MIN = -73.0
REAR_POCKET_X_MAX = -50.25
REAR_POCKET_Y_HALF = 16.50  # preserves 3.50 mm belly wall for Tail_Skeg slots

# Option C Shielded PE Accordion channel parameters (relative to outer tapered wall)
SEAL_WALL_THICK = 8.50       # solid tapered wall along exit slot X=[-73, -4]
PE_X_MIN = -74.5
PE_X_MAX = 1.0
SLOT_X_MIN = -73.0
SLOT_X_MAX = -4.0

# Captive M3 screw bosses (exact v5.0/v5.1 positions; nose hz_outer(44) = 30.125 -> Y_outer = 15.625)
BOLT_SPECS = [
    (-77.0, 32.0, 20.0),
    ( 44.0, 32.0, 15.625),
]

# 6 Tapered-wall cantilever snap-hooks (x0, x1) on Y in [0, 5.1]
SNAP_X_STATIONS = [
    (-80.5, -76.5),
    (-44.0, -38.0),
    ( 14.0,  20.0),
]

# 4 Alignment sand-seal tenons in flat X/Z interior solid zones
SEAL_BARS = [
    (-80.0, -74.0, 14.0, 16.0),
    (-80.0, -74.0, 48.0, 50.0),
    ( 31.0,  39.0, 16.0, 18.0),
    ( 31.0,  39.0, 46.0, 48.0),
]

# Twin Tail_Skeg press-fit belly mortise slots (exact v5.1 geometry)
SKEG_MORTISE_SLOTS_XZ = [
    (-72.0, -62.0, 30.55, 33.45),
    (-59.0, -51.0, 30.55, 33.45),
]


def p3(x_mm: float, y_mm: float, z_mm: float = 0.0) -> adsk.core.Point3D:
    return adsk.core.Point3D.create(x_mm * MM, y_mm * MM, z_mm * MM)


def add_world_polyline(sketch: adsk.fusion.Sketch, world_pts_mm, close: bool = True):
    lines = sketch.sketchCurves.sketchLines
    sk_pts = [sketch.modelToSketchSpace(p3(x, y, z)) for (x, y, z) in world_pts_mm]
    n = len(sk_pts)
    for i in range(n if close else n - 1):
        lines.addByTwoPoints(sk_pts[i], sk_pts[(i + 1) % n])


def offset_plane(comp: adsk.fusion.Component, base_plane, dist_mm: float):
    planes = comp.constructionPlanes
    inp = planes.createInput()
    inp.setByOffset(base_plane, adsk.core.ValueInput.createByReal(dist_mm * MM))
    return planes.add(inp)


def extrude_largest_profile(comp, sketch, dist_mm: float, op):
    prof = max(sketch.profiles, key=lambda p: p.areaProperties().area)
    extrudes = comp.features.extrudeFeatures
    inp = extrudes.createInput(prof, op)
    inp.setDistanceExtent(False, adsk.core.ValueInput.createByReal(dist_mm * MM))
    return extrudes.add(inp)


def extrude_all_profiles(comp, sketch, dist_mm: float, op):
    col = adsk.core.ObjectCollection.create()
    for i in range(sketch.profiles.count):
        col.add(sketch.profiles.item(i))
    extrudes = comp.features.extrudeFeatures
    inp = extrudes.createInput(col, op)
    inp.setDistanceExtent(False, adsk.core.ValueInput.createByReal(dist_mm * MM))
    return extrudes.add(inp)


def cut_polys_xz(comp, plane_xz, y_plane_mm: float, polys_xz, depth_mm: float, name: str):
    sk = comp.sketches.add(plane_xz)
    sk.name = name
    for poly in polys_xz:
        add_world_polyline(sk, [(x, y_plane_mm, z) for (x, z) in poly], close=True)
    extrude_all_profiles(comp, sk, depth_mm, adsk.fusion.FeatureOperations.CutFeatureOperation)


def join_polys_xz(comp, plane_xz, y_plane_mm: float, polys_xz, depth_mm: float, name: str):
    sk = comp.sketches.add(plane_xz)
    sk.name = name
    for poly in polys_xz:
        add_world_polyline(sk, [(x, y_plane_mm, z) for (x, z) in poly], close=True)
    extrude_all_profiles(comp, sk, depth_mm, adsk.fusion.FeatureOperations.JoinFeatureOperation)


def rect_poly(x0: float, x1: float, z0: float, z1: float):
    return [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]


def taper_strip_poly(x0: float, x1: float, d_in0: float, d_in1: float, side_sign: float):
    """Parallelogram in XZ strictly parallel to outer tapered wall (d_in measured inward toward Z=32)."""
    zw0_out = FAIRING_ZC_MM + side_sign * (hz_outer(x0) - d_in0)
    zw1_out = FAIRING_ZC_MM + side_sign * (hz_outer(x1) - d_in0)
    zw1_in = FAIRING_ZC_MM + side_sign * (hz_outer(x1) - d_in1)
    zw0_in = FAIRING_ZC_MM + side_sign * (hz_outer(x0) - d_in1)
    return [(x0, zw0_out), (x1, zw1_out), (x1, zw1_in), (x0, zw0_in)]


def _half_ring(x_mm: float, s_y: float, yt_abs: float, hz: float, ch: float):
    zc = FAIRING_ZC_MM
    return [
        (x_mm, 0.0,                 zc - hz),
        (x_mm, 0.0,                 zc + hz),
        (x_mm, s_y * (yt_abs - ch), zc + hz),
        (x_mm, s_y * yt_abs,        zc + hz - ch),
        (x_mm, s_y * yt_abs,        zc - hz + ch),
        (x_mm, s_y * (yt_abs - ch), zc - hz),
    ]


def _full_ring(x_mm: float, yt_abs: float, hz: float, ch: float):
    zc = FAIRING_ZC_MM
    return [
        (x_mm, -yt_abs,      zc - hz + ch),
        (x_mm, -(yt_abs-ch), zc - hz),
        (x_mm, +(yt_abs-ch), zc - hz),
        (x_mm, +yt_abs,      zc - hz + ch),
        (x_mm, +yt_abs,      zc + hz - ch),
        (x_mm, +(yt_abs-ch), zc + hz),
        (x_mm, -(yt_abs-ch), zc + hz),
        (x_mm, -yt_abs,      zc + hz - ch),
    ]


# ==============================================================================
# 1 & 2. FAIRING_TOP_v6.0 & FAIRING_BASE_v6.0 (Straight Tapered Wall + Option C)
# ==============================================================================
def build_fairing_v60(root_comp: adsk.fusion.Component, is_top_half: bool) -> adsk.fusion.Component:
    occ = root_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "Fairing_Top_v6.0" if is_top_half else "Fairing_Base_v6.0"

    yz = comp.yZConstructionPlane
    sgn_x = 1.0 if yz.geometry.normal.x > 0 else -1.0
    xz = comp.xZConstructionPlane
    sgn_y = 1.0 if xz.geometry.normal.y > 0 else -1.0
    s_y = 1.0 if is_top_half else -1.0
    keep_dir = sgn_y * s_y
    exit_sign = 1.0 if is_top_half else -1.0   # +Z on Top, -Z on Base
    non_exit_sign = -exit_sign

    def add_seg_loft(x0, yt0, hz0, ch0, x1, yt1, hz1, ch1, op, tag):
        pl0 = offset_plane(comp, yz, sgn_x * x0)
        sk0 = comp.sketches.add(pl0)
        sk0.name = f"{tag}_S0"
        add_world_polyline(sk0, _half_ring(x0, s_y, yt0, hz0, ch0), close=True)

        pl1 = offset_plane(comp, yz, sgn_x * x1)
        sk1 = comp.sketches.add(pl1)
        sk1.name = f"{tag}_S1"
        add_world_polyline(sk1, _half_ring(x1, s_y, yt1, hz1, ch1), close=True)

        li = comp.features.loftFeatures.createInput(op)
        li.isSolid = True
        li.loftSections.add(sk0.profiles.item(0))
        li.loftSections.add(sk1.profiles.item(0))
        comp.features.loftFeatures.add(li)

    # --- A) Two clean linear lofts: continuous 5.71 deg straight wall + 22 deg sharp nose ---
    add_seg_loft(REAR_X_MIN, 20.0, HZ_BACK, 2.0, SHOULDER_X, 20.0, HZ_SHOULDER, 2.0,
                 adsk.fusion.FeatureOperations.NewBodyFeatureOperation, "RearToShoulder_Loft")
    add_seg_loft(SHOULDER_X, 20.0, HZ_SHOULDER, 2.0, NOSE_TIP_X, 2.5, 3.5, 0.7,
                 adsk.fusion.FeatureOperations.JoinFeatureOperation, "Nose_Loft")

    # --- B) Tapered Internal Cavities (Lower Gearbox Bay + Upper Linkage Bay) ---
    # Lower bay (Y=0 -> +/-7.55): clears Case_Base (hz=31 @ X=-25) & Gear_1_1 (hz=31.3 @ X=-18)
    lower_poly = [
        (-50.25, FAIRING_ZC_MM - (hz_outer(-50.25) - 2.50)),
        (-50.25, FAIRING_ZC_MM + (hz_outer(-50.25) - 2.50)),
        ( 26.75, FAIRING_ZC_MM + (hz_outer( 26.75) - 2.50)),
        ( 26.75, FAIRING_ZC_MM - (hz_outer( 26.75) - 2.50)),
    ]
    cut_polys_xz(comp, xz, 0.0, [lower_poly], keep_dir * LOWER_Y_HALF, "Lower_Gearbox_Bay_XZ")

    # Upper main bay (X=[-50.25, +26.75], Y=+/-7.55 -> +/-18.10) leaving 8.50 mm seal wall on exit side
    pl_up = offset_plane(comp, xz, sgn_y * (s_y * LOWER_Y_HALF))
    z_out_nx_f = FAIRING_ZC_MM + non_exit_sign * (hz_outer( 26.75) - 2.60)
    z_out_nx_r = FAIRING_ZC_MM + non_exit_sign * (hz_outer(-50.25) - 2.60)
    z_ex_f = FAIRING_ZC_MM + exit_sign * (hz_outer(26.75) - 2.60)
    z_ex_step_f = FAIRING_ZC_MM + exit_sign * (hz_outer(10.5) - 2.60)
    z_ex_step_r = FAIRING_ZC_MM + exit_sign * (hz_outer( 4.5) - SEAL_WALL_THICK)
    z_ex_r = FAIRING_ZC_MM + exit_sign * (hz_outer(-50.25) - SEAL_WALL_THICK)
    upper_main_poly = [
        (-50.25, z_out_nx_r),
        ( 26.75, z_out_nx_f),
        ( 26.75, z_ex_f),
        ( 10.50, z_ex_step_f),
        (  4.50, z_ex_step_r),
        (-50.25, z_ex_r),
    ]
    cut_polys_xz(comp, pl_up, s_y * LOWER_Y_HALF, [upper_main_poly],
                 keep_dir * (CAVITY_Y_HALF - LOWER_Y_HALF), "Upper_Linkage_Bay_XZ")

    # Rear sweep pocket (X=[-73.0, -50.25], Y=0 -> +/-16.50, leaves 3.50 mm belly for Tail_Skeg slots)
    # Kept narrower than Tail_Skeg/BE_Base sweep, clears both edges cleanly
    rear_poly = [
        (-73.00, FAIRING_ZC_MM + non_exit_sign * (hz_outer(-73.00) - 3.00)),
        (-50.25, FAIRING_ZC_MM + non_exit_sign * (hz_outer(-50.25) - 3.00)),
        (-50.25, FAIRING_ZC_MM + exit_sign     * (hz_outer(-50.25) - SEAL_WALL_THICK)),
        (-73.00, FAIRING_ZC_MM + exit_sign     * (hz_outer(-73.00) - SEAL_WALL_THICK)),
    ]
    cut_polys_xz(comp, xz, 0.0, [rear_poly], keep_dir * REAR_POCKET_Y_HALF, "Rear_Sweep_Pocket_XZ")

    # --- C) Internal Case_Base/Case_Top clamping pads (stops at Y = +/-7.45 mm) ---
    y_pad_top = s_y * CAVITY_Y_HALF
    pl_pad = offset_plane(comp, xz, sgn_y * y_pad_top)
    side_z = (FAIRING_ZC_MM, 63.20) if is_top_half else (0.80, FAIRING_ZC_MM)
    pad_polys = [
        rect_poly(16.5, 26.75, 0.80, 63.20),
        rect_poly( 0.0, 16.50, side_z[0], side_z[1]),
    ]
    join_polys_xz(comp, pl_pad, y_pad_top, pad_polys,
                  -keep_dir * (CAVITY_Y_HALF - 7.45), "Case_Clamping_Pads_XZ")

    # --- D) OPTION C: Shielded Polyethylene Accordion Channels (parallel to 5.71 deg wall) ---
    # 1. Outer exit slit behind 1.80 mm outer visor lip (Y=+/-[9.8, 16.2])
    pl_out_slit = offset_plane(comp, xz, sgn_y * (s_y * 9.80))
    cut_polys_xz(
        comp, pl_out_slit, s_y * 9.80,
        [taper_strip_poly(SLOT_X_MIN, SLOT_X_MAX, -2.5, 2.0, exit_sign)],
        keep_dir * 6.40,
        "Outer_Visor_Exit_Slit_XZ",
    )

    # 2. Open-top PE accordion C-channel trench & anchor slots (Y=+/-[8.0, 20.1]) + flush 2.2 mm lid rebate
    pl_pe = offset_plane(comp, xz, sgn_y * (s_y * 8.00))
    pe_polys = [
        taper_strip_poly(PE_X_MIN, PE_X_MAX, 1.80, 6.80, exit_sign),            # 5.0 mm PE zig-zag track
        taper_strip_poly(-76.0,    -74.3,    3.50, 5.10, exit_sign),            # rear PE anchor slot
        taper_strip_poly(  0.7,      2.5,    3.50, 5.10, exit_sign),            # front PE anchor slot
    ]
    cut_polys_xz(comp, pl_pe, s_y * 8.00, pe_polys, keep_dir * 12.10, "PE_Accordion_C_Channel_XZ")

    pl_lid_seat = offset_plane(comp, xz, sgn_y * (s_y * 17.80))
    cut_polys_xz(
        comp, pl_lid_seat, s_y * 17.80,
        [taper_strip_poly(-76.5, 3.0, 1.50, 7.10, exit_sign)],
        keep_dir * 2.30,
        "Channel_Lid_Rebate_XZ",
    )

    # 3. Inner staggered sand-dam slit (stepped to Y=+/-[10.2, 16.2])
    pl_in_slit = offset_plane(comp, xz, sgn_y * (s_y * 10.20))
    cut_polys_xz(
        comp, pl_in_slit, s_y * 10.20,
        [taper_strip_poly(SLOT_X_MIN, SLOT_X_MAX, 6.50, 10.50, exit_sign)],
        keep_dir * 6.00,
        "Inner_Sand_Dam_Slit_XZ",
    )

    # --- E) Crank shaft bore (Dia 10.60) + 1.2 mm top dust-trap groove (Fairing_Top) ---
    if is_top_half:
        pl_cr = offset_plane(comp, xz, sgn_y * 14.0)
        sk_cr = comp.sketches.add(pl_cr)
        sk_cr.name = "Crank_Shaft_Bore"
        sk_cr.sketchCurves.sketchCircles.addByCenterRadius(
            sk_cr.modelToSketchSpace(p3(CRANK_SHAFT_X_MM, 14.0, CRANK_SHAFT_Z_MM)),
            (CRANK_BORE_DIA_MM / 2.0) * MM,
        )
        extrude_largest_profile(comp, sk_cr, sgn_y * 8.0, adsk.fusion.FeatureOperations.CutFeatureOperation)

        pl_ring = offset_plane(comp, xz, sgn_y * 20.0)
        sk_ring = comp.sketches.add(pl_ring)
        sk_ring.name = "Crank_Dust_Trap_Ring"
        cpt = sk_ring.modelToSketchSpace(p3(CRANK_SHAFT_X_MM, 20.0, CRANK_SHAFT_Z_MM))
        sk_ring.sketchCurves.sketchCircles.addByCenterRadius(cpt, 6.10 * MM)
        sk_ring.sketchCurves.sketchCircles.addByCenterRadius(cpt, 7.30 * MM)
        # Pick smaller annulus area profile cleanly
        ring_prof = min(sk_ring.profiles, key=lambda p: p.areaProperties().area)
        ext_r = comp.features.extrudeFeatures.createInput(
            ring_prof, adsk.fusion.FeatureOperations.CutFeatureOperation
        )
        ext_r.setDistanceExtent(False, adsk.core.ValueInput.createByReal(-sgn_y * 1.20 * MM))
        comp.features.extrudeFeatures.add(ext_r)

    # --- F) Stepped sand-seal perimeter alignment lip ---
    if is_top_half:
        grooves = [rect_poly(x0 - 0.2, x1 + 0.2, z0 - 0.2, z1 + 0.2) for (x0, x1, z0, z1) in SEAL_BARS]
        cut_polys_xz(comp, xz, 0.0, grooves, sgn_y * 1.75, "Sand_Seal_Grooves_XZ")
    else:
        tenons = [rect_poly(x0, x1, z0, z1) for (x0, x1, z0, z1) in SEAL_BARS]
        join_polys_xz(comp, xz, 0.0, tenons, sgn_y * 1.50, "Sand_Seal_Tenons_XZ")

    # --- G) 6 Cantilever snap-hooks parallel to tapered outer wall (Y in [0, 5.1]) ---
    if is_top_half:
        slot_polys = []
        win_polys = []
        for x0, x1 in SNAP_X_STATIONS:
            for side in (-1.0, 1.0):
                slot_polys.append(taper_strip_poly(x0 - 0.3, x1 + 0.3, 0.50, 1.65, side))
                win_polys.append(taper_strip_poly(x0 - 0.3, x1 + 0.3, -0.50, 0.90, side))
        cut_polys_xz(comp, xz, 0.0, slot_polys, sgn_y * 5.6, "Snap_Slots_XZ")
        pl_win = offset_plane(comp, xz, sgn_y * 3.3)
        cut_polys_xz(comp, pl_win, 3.3, win_polys, sgn_y * 1.8, "Snap_Windows_XZ")
    else:
        post_polys = []
        barb_polys = []
        for x0, x1 in SNAP_X_STATIONS:
            for side in (-1.0, 1.0):
                post_polys.append(taper_strip_poly(x0, x1, 0.70, 1.50, side))
                barb_polys.append(taper_strip_poly(x0, x1, 0.05, 1.05, side))
        join_polys_xz(comp, xz, 0.0, post_polys, sgn_y * 5.1, "Snap_Posts_XZ")
        pl_barb = offset_plane(comp, xz, sgn_y * 3.45)
        join_polys_xz(comp, pl_barb, 3.45, barb_polys, sgn_y * 1.35, "Snap_Barbs_XZ")

    # --- H) 2 Backup M3 Screw Bosses ---
    sk_m3 = comp.sketches.add(xz)
    sk_m3.name = "M3_Through_Holes_XZ"
    for bx, bz, _ in BOLT_SPECS:
        sk_m3.sketchCurves.sketchCircles.addByCenterRadius(
            sk_m3.modelToSketchSpace(p3(bx, 0.0, bz)), 1.70 * MM
        )
    extrude_all_profiles(comp, sk_m3, keep_dir * 25.0, adsk.fusion.FeatureOperations.CutFeatureOperation)

    for idx, (bx, bz, y_surf) in enumerate(BOLT_SPECS):
        if is_top_half:
            y_cb_start = y_surf - 3.5
            pl_cb = offset_plane(comp, xz, sgn_y * y_cb_start)
            sk_cb = comp.sketches.add(pl_cb)
            sk_cb.name = f"M3_Counterbore_{idx}"
            sk_cb.sketchCurves.sketchCircles.addByCenterRadius(
                sk_cb.modelToSketchSpace(p3(bx, y_cb_start, bz)), 3.10 * MM
            )
            extrude_largest_profile(
                comp, sk_cb, sgn_y * 6.0, adsk.fusion.FeatureOperations.CutFeatureOperation
            )
        else:
            y_hex_start = -(y_surf - 3.0)
            pl_hex = offset_plane(comp, xz, sgn_y * y_hex_start)
            sk_hex = comp.sketches.add(pl_hex)
            sk_hex.name = f"M3_Hex_Nut_Trap_{idx}"
            r_hex = 5.75 / math.sqrt(3.0)
            hex_pts = [
                (bx + r_hex * math.cos(math.radians(k * 60.0)), y_hex_start, bz + r_hex * math.sin(math.radians(k * 60.0)))
                for k in range(6)
            ]
            add_world_polyline(sk_hex, hex_pts, close=True)
            extrude_largest_profile(
                comp, sk_hex, -sgn_y * 6.0, adsk.fusion.FeatureOperations.CutFeatureOperation
            )

    # --- I) Tail_Skeg Twin Belly Mortise Slots (exact v5.1 coordinates) ---
    if not is_top_half:
        pl_belly = offset_plane(comp, xz, sgn_y * (-20.0))
        cut_polys_xz(
            comp,
            pl_belly,
            -20.0,
            [rect_poly(x0, x1, z0, z1) for (x0, x1, z0, z1) in SKEG_MORTISE_SLOTS_XZ],
            sgn_y * 2.20,
            "Skeg_Mortise_Slots_XZ",
        )

    if comp.bRepBodies.count != 1:
        raise RuntimeError(f"Expected 1 solid body in {comp.name}, got {comp.bRepBodies.count}")
    comp.bRepBodies.item(0).name = comp.name
    return comp


# ==============================================================================
# 3. BE_SEAL_COLLAR_v6.0 (1-Piece Asymmetric Open-Bottom U-Saddle Sliding Shuttle)
# ==============================================================================
def build_be_seal_collar(root_comp: adsk.fusion.Component) -> adsk.fusion.Component:
    occ = root_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "BE_Seal_Collar_v6.0"

    xy = comp.xYConstructionPlane
    sgn_z = 1.0 if xy.geometry.normal.z > 0 else -1.0

    # 1. Solid sliding base rail (20.00 x 4.40 x 2.90 mm, sits at |Y_fairing| = 8.30..11.20 below BE_Base)
    sk_base = comp.sketches.add(xy)
    sk_base.name = "Shuttle_BaseRail_XY"
    add_world_polyline(
        sk_base,
        [(-10.00, -2.20, 0.0), (10.00, -2.20, 0.0), (10.00, 2.20, 0.0), (-10.00, 2.20, 0.0)],
        close=True,
    )
    extrude_largest_profile(
        comp, sk_base, sgn_z * 2.90, adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    )

    # 2. Asymmetric flared U-saddle cheeks (Z = 2.90 -> 9.20 mm, clears 10.0 mm BE_Base -47.4..+17.3 deg)
    pl_ch = offset_plane(comp, xy, sgn_z * 2.90)
    sk_ch = comp.sketches.add(pl_ch)
    sk_ch.name = "Shuttle_FlaredCheeks_XY"
    rear_cheek = [
        (-10.00, -0.80, 2.90),
        ( -8.65, -0.80, 2.90),
        ( -7.80,  0.00, 2.90),
        ( -6.35,  2.20, 2.90),
        (-10.00,  2.20, 2.90),
    ]
    front_cheek = [
        ( 10.00,  0.80, 2.90),
        (  8.65,  0.80, 2.90),
        (  7.80,  0.00, 2.90),
        (  6.35, -2.20, 2.90),
        ( 10.00, -2.20, 2.90),
    ]
    add_world_polyline(sk_ch, rear_cheek, close=True)
    add_world_polyline(sk_ch, front_cheek, close=True)
    extrude_all_profiles(
        comp, sk_ch, sgn_z * 6.30, adsk.fusion.FeatureOperations.JoinFeatureOperation
    )

    # 3. Twin vertical PE accordion end-anchor pinch slits (Z = 0.0 -> 9.20 mm)
    sk_slit = comp.sketches.add(xy)
    sk_slit.name = "Shuttle_PE_Slits_XY"
    add_world_polyline(
        sk_slit,
        [(-10.00, 0.20, 0.0), (-7.80, 0.20, 0.0), (-7.80, 1.10, 0.0), (-10.00, 1.10, 0.0)],
        close=True,
    )
    add_world_polyline(
        sk_slit,
        [(  7.80, -1.10, 0.0), (10.00, -1.10, 0.0), (10.00, -0.20, 0.0), ( 7.80, -0.20, 0.0)],
        close=True,
    )
    extrude_all_profiles(
        comp, sk_slit, sgn_z * 9.20, adsk.fusion.FeatureOperations.CutFeatureOperation
    )

    if comp.bRepBodies.count != 1:
        raise RuntimeError(f"Expected 1 solid body in {comp.name}, got {comp.bRepBodies.count}")
    comp.bRepBodies.item(0).name = "BE_Seal_Collar_v6.0"
    return comp


# ==============================================================================
# 3b. CHANNEL_LID_v6.0 (Flush Snap-In Lid Strip for Open-Top C-Channel Trench)
# ==============================================================================
def build_channel_lid(root_comp: adsk.fusion.Component) -> adsk.fusion.Component:
    occ = root_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "Channel_Lid_v6.0"

    xy = comp.xYConstructionPlane
    sgn_z = 1.0 if xy.geometry.normal.z > 0 else -1.0
    sk = comp.sketches.add(xy)
    sk.name = "Channel_Lid_XY"

    # 79.10 mm long x 5.20 mm wide x 2.15 mm thick (0.20 mm clearance in [-76.5..+3.0] x [1.5..7.1])
    # Includes twin 0.15 mm press-fit snap nibs at u = +/-32 mm for positive retention
    u0, u1 = -39.55, 39.55
    v0, v1 = -2.60, 2.60
    pts = [
        (u0, v0, 0.0),
        (-33.0, v0, 0.0), (-32.5, v0 - 0.15, 0.0), (-31.5, v0 - 0.15, 0.0), (-31.0, v0, 0.0),
        ( 31.0, v0, 0.0), ( 31.5, v0 - 0.15, 0.0), ( 32.5, v0 - 0.15, 0.0), ( 33.0, v0, 0.0),
        (u1, v0, 0.0), (u1, v1, 0.0),
        ( 33.0, v1, 0.0), ( 32.5, v1 + 0.15, 0.0), ( 31.5, v1 + 0.15, 0.0), ( 31.0, v1, 0.0),
        (-31.0, v1, 0.0), (-31.5, v1 + 0.15, 0.0), (-32.5, v1 + 0.15, 0.0), (-33.0, v1, 0.0),
        (u0, v1, 0.0),
    ]
    add_world_polyline(sk, pts, close=True)
    extrude_largest_profile(
        comp, sk, sgn_z * 2.15, adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    )

    if comp.bRepBodies.count != 1:
        raise RuntimeError(f"Expected 1 solid body in {comp.name}, got {comp.bRepBodies.count}")
    comp.bRepBodies.item(0).name = "Channel_Lid_v6.0"
    return comp


# ==============================================================================
# 4. Watertight Outer RFT Skin Hull (MuJoCo Solid Shell)
# ==============================================================================
def build_v60_outer_hull(root_comp: adsk.fusion.Component) -> adsk.fusion.Component:
    occ = root_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "Fairing_Outer_Hull_v6.0"

    yz = comp.yZConstructionPlane
    sgn_x = 1.0 if yz.geometry.normal.x > 0 else -1.0

    def loft_full(x0, yt0, hz0, ch0, x1, yt1, hz1, ch1, op, tag):
        pl0 = offset_plane(comp, yz, sgn_x * x0)
        sk0 = comp.sketches.add(pl0)
        sk0.name = f"{tag}_S0"
        add_world_polyline(sk0, _full_ring(x0, yt0, hz0, ch0), close=True)

        pl1 = offset_plane(comp, yz, sgn_x * x1)
        sk1 = comp.sketches.add(pl1)
        sk1.name = f"{tag}_S1"
        add_world_polyline(sk1, _full_ring(x1, yt1, hz1, ch1), close=True)

        li = comp.features.loftFeatures.createInput(op)
        li.isSolid = True
        li.loftSections.add(sk0.profiles.item(0))
        li.loftSections.add(sk1.profiles.item(0))
        comp.features.loftFeatures.add(li)

    loft_full(REAR_X_MIN, 20.0, HZ_BACK, 2.0, SHOULDER_X, 20.0, HZ_SHOULDER, 2.0,
              adsk.fusion.FeatureOperations.NewBodyFeatureOperation, "Hull_RearToShoulder")
    loft_full(SHOULDER_X, 20.0, HZ_SHOULDER, 2.0, NOSE_TIP_X, 2.5, 3.5, 0.7,
              adsk.fusion.FeatureOperations.JoinFeatureOperation, "Hull_Nose")

    if comp.bRepBodies.count != 1:
        raise RuntimeError(f"Expected 1 solid body in {comp.name}, got {comp.bRepBodies.count}")
    comp.bRepBodies.item(0).name = "Fairing_Outer_Hull_v6.0"
    return comp


def _bbox_str_mm(comp: adsk.fusion.Component) -> str:
    b = comp.bRepBodies.item(0).boundingBox
    dx = (b.maxPoint.x - b.minPoint.x) / MM
    dy = (b.maxPoint.y - b.minPoint.y) / MM
    dz = (b.maxPoint.z - b.minPoint.z) / MM
    return f"{comp.name:22s}: {dx:6.2f} x {dy:5.2f} x {dz:5.2f} mm"


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox("Please open or create a Fusion 360 Design first.")
            return

        root = design.rootComponent
        comps = [
            build_fairing_v60(root, is_top_half=True),
            build_fairing_v60(root, is_top_half=False),
            build_be_seal_collar(root),
        ]

        app.activeViewport.fit()
        report = "Created v6.0 Upgrade Parts (Bounding Boxes):\n\n" + "\n".join(
            _bbox_str_mm(c) for c in comps
        )
        print(report)
        ui.messageBox(report, "Burrowing Robot v6.0 Parts Ready")

    except Exception:
        if ui:
            ui.messageBox("Failed:\n{}".format(traceback.format_exc()))
