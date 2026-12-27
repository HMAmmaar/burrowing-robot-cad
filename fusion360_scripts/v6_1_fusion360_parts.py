"""
Burrowing Robot v6.1 — Option 1 External Sandproof 2-Position Eccentric Coin-Dial + Lock Pin
==============================================================================================
Runs inside Autodesk Fusion 360 (Utilities -> Scripts and Add-Ins, or via Fusion MCP).

Key v6.1 Design:
  1. Eccentric_Dial_C_v6.1 (x2, 16.00 x 16.00 x 15.25 mm, 100% support-free FDM print, coin-face down):
       - Dial axis at (X_0, Z_0) = (-37.92, 19.80) mm [Top] & (-37.92, 44.20) mm [Base]
         (tilted 22.62 deg along vector between Intended (-36.00, 19/45) and Longer (-39.84, 20.60/43.40))
       - Seated with Z=0 at |Y_world| = 20.90 mm (0.50 mm recessed below 21.40 mm fairing hull)
       - Eccentric pin C offset e = 2.08 mm (Dia 5.10 mm -> 0.20 mm radial fit in CF's Dia 5.50 mm bore):
           * Position 1 (Intended Baseline, 180 deg): C = (-36.00, 19.00 / 45.00) -> |AC| = 18.00 mm
           * Position 2 (Longer Reach, 0 deg flip):    C = (-39.84, 20.60 / 43.40) -> |AC| = 21.90 mm
       - Stepped Dia 16.00 / Dia 12.00 mm labyrinth + O-ring barrel (Z=1.80..4.90, stopping at |Y|=16.00 mm
         above BE_Base) + slim Dia 6.80 mm washer collar concentric with Pin C (Z=4.90..9.40, |Y|=16.00..11.50 mm)
       - Captures CF vertically at |Y| = 11.50 mm (eliminates Cotter_Pin 7 & 8)
       - ONLY 2 opposing rim-lock notches (R = 3.00 mm, Z = 0..1.20 mm at 0 & 180 deg) locked from
         outside by Dial_Lock_Pin_v6.1 (or an M3 x 6 mm socket screw) at (-46.97, 23.57 / 40.43) mm.
  2. Dial_Lock_Pin_v6.1 (x2, 5.60 x 5.60 x 6.30 mm, printable rim-lock pin):
       - Dia 5.60 mm slotted head + Dia 2.70 mm x 4.80 mm shank for blind M2.90 tap bore.
  3. BE_Seal_Collar_v6.1 (x2, 20.00 x 4.40 x 9.20 mm):
       - Widened asymmetric flared U-saddle cheeks clearing the 10.00 mm BE_Base bar across both positions.
  4. Non-destructive v6.1 modifiers for live cloud v6.0 components:
       - apply_fairing_dial_features_v61(comp, is_top_half): stepped dial bore, blind lock-pin boss, 2 index
         ticks, and (on Fairing_Base) rounded U-peninsula + recessed inner window seating lip.
       - apply_window_notch_v61(comp): matching R=4.25 mm rounded U-notch in Fairing_Base_Window_3mm_v6.1.
       - apply_case_guide_cup_v61(comp, is_case_base): fills entire old v5.0 steering pocket cleanly and cuts
         only the circular Dia 9.80 mm double-shear guide cup at (-37.92, 19.80 / 44.20) mm.
"""

import math
import traceback
import adsk.core
import adsk.fusion

MM = 0.1  # Fusion internal unit is cm (1 mm = 0.1 cm)

# 2-Position dial geometry: midpoint of Intended (-36.00, 19.00/45.00) & Longer (-39.84, 20.60/43.40)
DIAL_X_MM = -37.92
DIAL_Z_TOP_MM = 19.80
DIAL_Z_BASE_MM = 44.20
ECCENTRIC_E_MM = 2.08  # hypot(1.92, 0.80) = 2.080 mm exact
DIAL_TILT_RAD = math.atan2(0.80, 1.92)  # 22.619865 deg
LOCK_DIST_MM = 9.80
LOCK_X_MM = DIAL_X_MM - LOCK_DIST_MM * math.cos(DIAL_TILT_RAD)       # -46.966 mm
LOCK_Z_TOP_MM = DIAL_Z_TOP_MM + LOCK_DIST_MM * math.sin(DIAL_TILT_RAD)  # 23.569 mm
LOCK_Z_BASE_MM = DIAL_Z_BASE_MM - LOCK_DIST_MM * math.sin(DIAL_TILT_RAD) # 40.431 mm

FAIRING_OUTER_Y_MM = 21.40
FAIRING_INNER_Y_MM = 18.10


def p3(x_mm: float, y_mm: float, z_mm: float = 0.0) -> adsk.core.Point3D:
    return adsk.core.Point3D.create(x_mm * MM, y_mm * MM, z_mm * MM)


def add_world_polyline(sketch: adsk.fusion.Sketch, pts_xyz_mm, close: bool = True):
    lines = sketch.sketchCurves.sketchLines
    s_pts = [sketch.modelToSketchSpace(p3(x, y, z)) for (x, y, z) in pts_xyz_mm]
    n = len(s_pts)
    limit = n if close else n - 1
    for i in range(limit):
        lines.addByTwoPoints(s_pts[i], s_pts[(i + 1) % n])


def add_rounded_u_sketch(
    sketch: adsk.fusion.Sketch,
    x0: float,
    x1: float,
    z_bot: float,
    z_top_l: float,
    z_top_r: float,
    r_bot: float,
    y_mm: float,
):
    """Draws a U-shaped profile in XZ (filleted r_bot on the two bottom z_bot corners, sloped top z_top_l..z_top_r)."""
    lines = sketch.sketchCurves.sketchLines
    arcs = sketch.sketchCurves.sketchArcs
    k = r_bot * math.sqrt(0.5)

    p_bl_v = sketch.modelToSketchSpace(p3(x0, y_mm, z_bot + r_bot))
    p_bl_m = sketch.modelToSketchSpace(p3(x0 + r_bot - k, y_mm, z_bot + r_bot - k))
    p_bl_h = sketch.modelToSketchSpace(p3(x0 + r_bot, y_mm, z_bot))

    p_br_h = sketch.modelToSketchSpace(p3(x1 - r_bot, y_mm, z_bot))
    p_br_m = sketch.modelToSketchSpace(p3(x1 - r_bot + k, y_mm, z_bot + r_bot - k))
    p_br_v = sketch.modelToSketchSpace(p3(x1, y_mm, z_bot + r_bot))

    p_tr = sketch.modelToSketchSpace(p3(x1, y_mm, z_top_r))
    p_tl = sketch.modelToSketchSpace(p3(x0, y_mm, z_top_l))

    arcs.addByThreePoints(p_bl_v, p_bl_m, p_bl_h)
    lines.addByTwoPoints(p_bl_h, p_br_h)
    arcs.addByThreePoints(p_br_h, p_br_m, p_br_v)
    lines.addByTwoPoints(p_br_v, p_tr)
    lines.addByTwoPoints(p_tr, p_tl)
    lines.addByTwoPoints(p_tl, p_bl_v)


def offset_plane(comp: adsk.fusion.Component, base_plane, offset_mm: float):
    planes = comp.constructionPlanes
    inp = planes.createInput()
    inp.setByOffset(base_plane, adsk.core.ValueInput.createByReal(offset_mm * MM))
    return planes.add(inp)


def extrude_largest_profile(comp: adsk.fusion.Component, sketch: adsk.fusion.Sketch, dist_mm: float, op):
    prof = max(sketch.profiles, key=lambda p: p.areaProperties().area)
    extrudes = comp.features.extrudeFeatures
    inp = extrudes.createInput(prof, op)
    inp.setDistanceExtent(False, adsk.core.ValueInput.createByReal(dist_mm * MM))
    return extrudes.add(inp)


def extrude_all_profiles(comp: adsk.fusion.Component, sketch: adsk.fusion.Sketch, dist_mm: float, op):
    col = adsk.core.ObjectCollection.create()
    for i in range(sketch.profiles.count):
        col.add(sketch.profiles.item(i))
    extrudes = comp.features.extrudeFeatures
    inp = extrudes.createInput(col, op)
    inp.setDistanceExtent(False, adsk.core.ValueInput.createByReal(dist_mm * MM))
    return extrudes.add(inp)


# ==============================================================================
# 1. ECCENTRIC_DIAL_C_v6.1 (100% Support-Free Print: Z=0 is Outer Coin Face)
# ==============================================================================
def build_eccentric_dial_c_v61(root_comp: adsk.fusion.Component) -> adsk.fusion.Component:
    """
    Local printing frame (flat on XY build plate, zero overhangs > 45 deg):
      - Z = 0.00 .. 1.80 mm: Dia 16.00 mm outer flange (sits at |Y_world| = 20.90 -> 19.10 mm)
      - Z = 1.80 .. 4.90 mm: Dia 12.00 mm labyrinth + O-ring journal (|Y_world| = 19.10 -> 16.00 mm, above BE_Base)
      - Z = 4.90 .. 9.40 mm: Dia 6.80 mm (R = 3.40 mm) stepped washer collar concentric with Pin C at (-2.25, 0)
                             (|Y_world| = 16.00 -> 11.50 mm, clears BE_Base >= 0.42 mm & axially captures CF)
      - Z = 9.40 .. 15.25 mm: Dia 5.10 mm eccentric pin C at (x = -2.25, y = 0) (|Y_world| = 11.50 -> 5.65 mm)
        Note: at dial angle 0 deg (identity X, Z->-Y_world), pin at x = -2.25 mm places C at X = -40.50 mm
        (|AC| = 22.50 mm); rotating 180 deg places C at X = -36.00 mm (|AC| = 18.00 mm baseline).
    """
    occ = root_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "Eccentric_Dial_C_v6.1"

    xy = comp.xYConstructionPlane
    sgn_z = 1.0 if xy.geometry.normal.z > 0 else -1.0

    # A) Outer Dia 16.00 mm flange (Z = 0.00 -> 1.80 mm)
    sk_fl = comp.sketches.add(xy)
    sk_fl.name = "Dial_Flange_XY"
    sk_fl.sketchCurves.sketchCircles.addByCenterRadius(
        sk_fl.modelToSketchSpace(p3(0.0, 0.0, 0.0)), 8.00 * MM
    )
    extrude_largest_profile(
        comp, sk_fl, sgn_z * 1.80, adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    )

    # B) Middle Dia 12.00 mm journal barrel (Z = 1.80 -> 4.90 mm, +3.10 mm, stops at |Y|=16.00 above BE_Base)
    pl_jr = offset_plane(comp, xy, sgn_z * 1.80)
    sk_jr = comp.sketches.add(pl_jr)
    sk_jr.name = "Dial_Journal_XY"
    sk_jr.sketchCurves.sketchCircles.addByCenterRadius(
        sk_jr.modelToSketchSpace(p3(0.0, 0.0, 1.80)), 6.00 * MM
    )
    extrude_largest_profile(
        comp, sk_jr, sgn_z * 3.10, adsk.fusion.FeatureOperations.JoinFeatureOperation
    )

    # B2) Slim Dia 6.80 mm (R = 3.40 mm) stepped washer collar concentric with Pin C (Z = 4.90 -> 9.40 mm, +4.50 mm)
    pl_col = offset_plane(comp, xy, sgn_z * 4.90)
    sk_col = comp.sketches.add(pl_col)
    sk_col.name = "Dial_Collar_PinC_XY"
    sk_col.sketchCurves.sketchCircles.addByCenterRadius(
        sk_col.modelToSketchSpace(p3(-ECCENTRIC_E_MM, 0.0, 4.90)), 3.40 * MM
    )
    extrude_largest_profile(
        comp, sk_col, sgn_z * 4.50, adsk.fusion.FeatureOperations.JoinFeatureOperation
    )

    # C) Eccentric Pin C: Dia 5.10 mm at x = -2.25 mm, y = 0.00 (Z = 9.40 -> 15.25 mm, +5.85 mm)
    pl_pin = offset_plane(comp, xy, sgn_z * 9.40)
    sk_pin = comp.sketches.add(pl_pin)
    sk_pin.name = "Eccentric_Pin_C_XY"
    sk_pin.sketchCurves.sketchCircles.addByCenterRadius(
        sk_pin.modelToSketchSpace(p3(-ECCENTRIC_E_MM, 0.0, 9.40)), 2.55 * MM
    )
    extrude_largest_profile(
        comp, sk_pin, sgn_z * 5.85, adsk.fusion.FeatureOperations.JoinFeatureOperation
    )

    # D) Coin / flathead screwdriver slot + triangular direction pointer toward Pin C (-X) on Z = 0..1.15 mm
    sk_coin = comp.sketches.add(xy)
    sk_coin.name = "Coin_Slot_And_Pointer_XY"
    coin_poly = [
        ( 4.80, -0.95, 0.0),
        ( 4.80,  0.95, 0.0),
        (-4.50,  0.95, 0.0),
        (-4.50,  1.65, 0.0),
        (-6.35,  0.00, 0.0),
        (-4.50, -1.65, 0.0),
        (-4.50, -0.95, 0.0),
    ]
    add_world_polyline(sk_coin, coin_poly, close=True)
    extrude_all_profiles(
        comp, sk_coin, sgn_z * 1.15, adsk.fusion.FeatureOperations.CutFeatureOperation
    )

    # E) ONLY 2 Opposing Rim-Lock Notches (R = 3.00 mm, cut Z = 0.00 -> 1.20 mm ONLY):
    #    0 deg (+LOCK_DIST_MM, 0) locks Position 1 (Intended Baseline); 180 deg (-LOCK_DIST_MM, 0) locks
    #    Position 2 (Longer Reach). Leaves Z = 1.20 -> 1.80 mm as a continuous axial retention shelf.
    notch_centers = [(LOCK_DIST_MM, 0.0), (-LOCK_DIST_MM, 0.0)]
    sk_n_head = comp.sketches.add(xy)
    sk_n_head.name = "Rim_Lock_Head_Notches_XY"
    for nx, ny in notch_centers:
        sk_n_head.sketchCurves.sketchCircles.addByCenterRadius(
            sk_n_head.modelToSketchSpace(p3(nx, ny, 0.0)), 3.00 * MM
        )
    extrude_all_profiles(
        comp, sk_n_head, sgn_z * 1.20, adsk.fusion.FeatureOperations.CutFeatureOperation
    )

    # F) 45-deg self-supporting O-ring / grease labyrinth groove on Dia 12.00 journal (Z = 2.10..3.70 mm)
    xz = comp.xZConstructionPlane
    sk_or = comp.sketches.add(xz)
    sk_or.name = "ORing_Groove_XZ"
    or_poly = [
        (6.05, 0.0, 2.10),
        (4.85, 0.0, 2.65),
        (4.85, 0.0, 3.15),
        (6.05, 0.0, 3.70),
    ]
    add_world_polyline(sk_or, or_poly, close=True)
    prof_or = max(sk_or.profiles, key=lambda p: p.areaProperties().area)
    rev_inp = comp.features.revolveFeatures.createInput(
        prof_or, comp.zConstructionAxis, adsk.fusion.FeatureOperations.CutFeatureOperation
    )
    rev_inp.setAngleExtent(False, adsk.core.ValueInput.createByReal(math.pi * 2.0))
    comp.features.revolveFeatures.add(rev_inp)

    if comp.bRepBodies.count != 1:
        raise RuntimeError(f"Expected 1 solid body in {comp.name}, got {comp.bRepBodies.count}")
    comp.bRepBodies.item(0).name = "Eccentric_Dial_C_v6.1"
    return comp


# ==============================================================================
# 1B. DIAL_LOCK_PIN_v6.1 (Printable Slotted Lock Pin for Fairing Rim-Lock Bore)
# ==============================================================================
def build_dial_lock_pin_v61(root_comp: adsk.fusion.Component) -> adsk.fusion.Component:
    """
    Printable lock pin matching the blind R = 1.45 mm tap bore + R = 3.00 mm counterbore:
      - Z = 0.00 .. 1.50 mm: Dia 5.60 mm (R = 2.80 mm) head with 3.80 x 0.90 x 0.70 mm pry/driver slot
      - Z = 1.50 .. 6.30 mm: Dia 2.70 mm (R = 1.35 mm) shank engaging the fairing bore and holding
                             the dial's Z = 1.20..1.80 mm rim shelf axially + rotationally.
    """
    occ = root_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "Dial_Lock_Pin_v6.1"

    xy = comp.xYConstructionPlane
    sgn_z = 1.0 if xy.geometry.normal.z > 0 else -1.0

    # A) Dia 5.60 mm head (Z = 0.00 -> 1.50 mm)
    sk_hd = comp.sketches.add(xy)
    sk_hd.name = "LockPin_Head_XY"
    sk_hd.sketchCurves.sketchCircles.addByCenterRadius(
        sk_hd.modelToSketchSpace(p3(0.0, 0.0, 0.0)), 2.80 * MM
    )
    extrude_largest_profile(
        comp, sk_hd, sgn_z * 1.50, adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    )

    # B) Dia 2.70 mm shank (Z = 1.50 -> 6.30 mm, +4.80 mm)
    pl_sh = offset_plane(comp, xy, sgn_z * 1.50)
    sk_sh = comp.sketches.add(pl_sh)
    sk_sh.name = "LockPin_Shank_XY"
    sk_sh.sketchCurves.sketchCircles.addByCenterRadius(
        sk_sh.modelToSketchSpace(p3(0.0, 0.0, 1.50)), 1.35 * MM
    )
    extrude_largest_profile(
        comp, sk_sh, sgn_z * 4.80, adsk.fusion.FeatureOperations.JoinFeatureOperation
    )

    # C) Small driver slot on outer face (Z = 0.00 -> 0.70 mm)
    sk_sl = comp.sketches.add(xy)
    sk_sl.name = "LockPin_Slot_XY"
    add_world_polyline(
        sk_sl,
        [(-1.90, -0.45, 0.0), (1.90, -0.45, 0.0), (1.90, 0.45, 0.0), (-1.90, 0.45, 0.0)],
        close=True,
    )
    extrude_all_profiles(
        comp, sk_sl, sgn_z * 0.70, adsk.fusion.FeatureOperations.CutFeatureOperation
    )

    if comp.bRepBodies.count != 1:
        raise RuntimeError(f"Expected 1 solid body in {comp.name}, got {comp.bRepBodies.count}")
    comp.bRepBodies.item(0).name = "Dial_Lock_Pin_v6.1"
    return comp


# ==============================================================================
# 2. BE_SEAL_COLLAR_v6.1 (Closed Top-Bridged Box Frame, Clears [-48..+18] deg)
# ==============================================================================
def build_be_seal_collar_v61(root_comp: adsk.fusion.Component) -> adsk.fusion.Component:
    occ = root_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "BE_Seal_Collar_v6.1"

    xy = comp.xYConstructionPlane
    sgn_z = 1.0 if xy.geometry.normal.z > 0 else -1.0

    # 1. Solid sliding base rail (20.00 x 4.40 x 2.90 mm)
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

    # 2. Widened asymmetric flared U-saddle towers (Z = 2.90 .. 7.95 mm, 5.05 mm clear window)
    pl_ch = offset_plane(comp, xy, sgn_z * 2.90)
    sk_ch = comp.sketches.add(pl_ch)
    sk_ch.name = "Shuttle_FlaredCheeks_XY"
    rear_cheek = [
        (-10.00, -0.80, 2.90),
        ( -8.95, -0.80, 2.90),
        ( -8.05,  0.00, 2.90),
        ( -6.35,  2.20, 2.90),
        (-10.00,  2.20, 2.90),
    ]
    front_cheek = [
        ( 10.00,  0.80, 2.90),
        (  8.95,  0.80, 2.90),
        (  8.05,  0.00, 2.90),
        (  6.35, -2.20, 2.90),
        ( 10.00, -2.20, 2.90),
    ]
    add_world_polyline(sk_ch, rear_cheek, close=True)
    add_world_polyline(sk_ch, front_cheek, close=True)
    extrude_all_profiles(
        comp, sk_ch, sgn_z * 5.05, adsk.fusion.FeatureOperations.JoinFeatureOperation
    )

    # 3. Solid top bridge arch connecting both towers (Z = 7.95 .. 10.20 mm, +2.25 mm)
    pl_top = offset_plane(comp, xy, sgn_z * 7.95)
    sk_top = comp.sketches.add(pl_top)
    sk_top.name = "Shuttle_TopBridge_XY"
    add_world_polyline(
        sk_top,
        [(-10.00, -2.20, 7.95), (10.00, -2.20, 7.95), (10.00, 2.20, 7.95), (-10.00, 2.20, 7.95)],
        close=True,
    )
    extrude_largest_profile(
        comp, sk_top, sgn_z * 2.25, adsk.fusion.FeatureOperations.JoinFeatureOperation
    )

    # 4. Twin PE accordion end-anchor pinch slits (1.20 mm deep x 0.70 mm wide, Z = 0.0 -> 10.20 mm)
    sk_slit = comp.sketches.add(xy)
    sk_slit.name = "Shuttle_PE_Slits_XY"
    add_world_polyline(
        sk_slit,
        [(-10.00, 0.40, 0.0), (-8.80, 0.40, 0.0), (-8.80, 1.10, 0.0), (-10.00, 1.10, 0.0)],
        close=True,
    )
    add_world_polyline(
        sk_slit,
        [(  8.80, -1.10, 0.0), (10.00, -1.10, 0.0), (10.00, -0.40, 0.0), ( 8.80, -0.40, 0.0)],
        close=True,
    )
    extrude_all_profiles(
        comp, sk_slit, sgn_z * 10.20, adsk.fusion.FeatureOperations.CutFeatureOperation
    )

    if comp.bRepBodies.count != 1:
        raise RuntimeError(f"Expected 1 solid body in {comp.name}, got {comp.bRepBodies.count}")
    comp.bRepBodies.item(0).name = "BE_Seal_Collar_v6.1"
    return comp


# ==============================================================================
# 2B. PADDLE_BASE_v6.1 (Reinforced Keyhole Socket, 2.31x Spine, Gusset & Ears)
# ==============================================================================
def build_paddle_base_v61(root_comp: adsk.fusion.Component) -> adsk.fusion.Component:
    occ = root_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "Paddle_Base_v6.1"

    xz = comp.xZConstructionPlane
    sgn = 1.0 if xz.geometry.normal.y > 0 else -1.0

    # A) Slab 0: Monolithic bottom cap + beefed-up bottom clevis ear (Y = -4.25 -> -1.80)
    pl_s0 = offset_plane(comp, xz, sgn * (-4.25))
    sk_s0 = comp.sketches.add(pl_s0)
    sk_s0.name = "Slab0_BottomCap_Ear_XZ"
    add_world_polyline(sk_s0, [
        (66.20, -4.25, -6.80), (66.20, -4.25,  6.80), (77.50, -4.25,  6.80), (80.50, -4.25,  8.20), (98.50, -4.25,  8.20),
        (98.50, -4.25, -6.20), (81.50, -4.25, -6.20), (81.50, -4.25, -8.50), (76.50, -4.25, -8.50), (76.50, -4.25, -6.80),
    ], close=True)
    extrude_largest_profile(comp, sk_s0, sgn * 2.45, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)

    # B) Slabs 1+2: Socket block + fold bumper + +Z tie bar + spine root (Y = -1.80 -> +6.20)
    pl_s1 = offset_plane(comp, xz, sgn * (-1.80))
    sk_s1 = comp.sketches.add(pl_s1)
    sk_s1.name = "Slab12_Socket_TieBar_XZ"
    add_world_polyline(sk_s1, [
        (66.20, -1.80, -6.80), (66.20, -1.80,  6.80), (77.50, -1.80,  6.80), (80.50, -1.80,  8.20), (98.50, -1.80,  8.20),
        (98.50, -1.80,  1.70), (90.50, -1.80,  1.70), (90.50, -1.80,  5.30), (77.50, -1.80,  5.30),
        (77.50, -1.80, -4.75), (81.50, -1.80, -4.75), (81.50, -1.80, -8.50), (76.50, -1.80, -8.50), (76.50, -1.80, -6.80),
    ], close=True)
    extrude_largest_profile(comp, sk_s1, sgn * 8.00, adsk.fusion.FeatureOperations.JoinFeatureOperation)

    # Cut open-front Keyhole T-Slot through Y = -0.10 -> +6.30
    pl_key = offset_plane(comp, xz, sgn * (-0.10))
    sk_key = comp.sketches.add(pl_key)
    sk_key.name = "Keyhole_TSlot_Cut_XZ"
    add_world_polyline(sk_key, [
        (65.80, -0.10, -3.15), (69.85, -0.10, -3.15), (69.85, -0.10, -5.15), (75.65, -0.10, -5.15),
        (75.65, -0.10,  5.15), (69.85, -0.10,  5.15), (69.85, -0.10,  3.15), (65.80, -0.10,  3.15),
    ], close=True)
    extrude_largest_profile(comp, sk_key, sgn * 6.40, adsk.fusion.FeatureOperations.CutFeatureOperation)

    # C) Heavy 0-deg open thrust stop spine (Y = +6.20 -> +34.90, X=[90.5, 98.5], Z=[1.7, 8.2])
    pl_sp = offset_plane(comp, xz, sgn * 6.20)
    sk_sp = comp.sketches.add(pl_sp)
    sk_sp.name = "Heavy_OpenStop_Spine_XZ"
    add_world_polyline(sk_sp, [
        (90.50, 6.20, 1.70), (98.50, 6.20, 1.70), (98.50, 6.20, 8.20), (90.50, 6.20, 8.20),
    ], close=True)
    extrude_largest_profile(comp, sk_sp, sgn * 28.70, adsk.fusion.FeatureOperations.JoinFeatureOperation)

    # Cut O-ring return-spring hook notch at Y = 15.00 -> 18.50 (leaves X=[90.5, 96.8])
    pl_nt = offset_plane(comp, xz, sgn * 15.00)
    sk_nt = comp.sketches.add(pl_nt)
    sk_nt.name = "Spring_Hook_Notch_XZ"
    add_world_polyline(sk_nt, [
        (96.80, 15.00, 1.70), (98.60, 15.00, 1.70), (98.60, 15.00, 8.20), (96.80, 15.00, 8.20),
    ], close=True)
    extrude_largest_profile(comp, sk_nt, sgn * 3.50, adsk.fusion.FeatureOperations.CutFeatureOperation)

    # D) 3-Step 45-deg self-supporting upper +Z ear-root gusset (Y = 28.90 -> 34.90)
    for y0, x_reach, tag in [(28.90, 87.50, "G1"), (30.90, 83.50, "G2"), (32.90, 79.50, "G3")]:
        pl_g = offset_plane(comp, xz, sgn * y0)
        sk_g = comp.sketches.add(pl_g)
        sk_g.name = f"TopEar_Gusset_{tag}_XZ"
        add_world_polyline(sk_g, [
            (x_reach, y0, 5.30), (90.50, y0, 5.30), (90.50, y0, 8.20), (x_reach, y0, 8.20),
        ], close=True)
        extrude_largest_profile(comp, sk_g, sgn * 2.00, adsk.fusion.FeatureOperations.JoinFeatureOperation)

    # E) Beefed-up Top Clevis Hinge Ear (Y = 34.90 -> 37.50, X=[76.50, 98.50], Z=[-6.20, +8.20])
    pl_te = offset_plane(comp, xz, sgn * 34.90)
    sk_te = comp.sketches.add(pl_te)
    sk_te.name = "Slab7_TopHingeEar_XZ"
    add_world_polyline(sk_te, [
        (76.50, 34.90, -6.20), (98.50, 34.90, -6.20), (98.50, 34.90, 8.20), (76.50, 34.90, 8.20),
    ], close=True)
    extrude_largest_profile(comp, sk_te, sgn * 2.60, adsk.fusion.FeatureOperations.JoinFeatureOperation)

    # F) Coaxial Lock_Pin (Dia 3.20) & Hinge_Pin (Dia 5.20) through-bores
    sk_br = comp.sketches.add(xz)
    sk_br.name = "Pin_Through_Bores_XZ"
    sk_br.sketchCurves.sketchCircles.addByCenterRadius(sk_br.modelToSketchSpace(p3(72.80, 0.0, 0.0)), 1.60 * MM)
    sk_br.sketchCurves.sketchCircles.addByCenterRadius(sk_br.modelToSketchSpace(p3(82.50, 0.0, 0.0)), 2.60 * MM)
    bcol = adsk.core.ObjectCollection.create()
    for i in range(sk_br.profiles.count):
        bcol.add(sk_br.profiles.item(i))
    ext_br = comp.features.extrudeFeatures.createInput(bcol, adsk.fusion.FeatureOperations.CutFeatureOperation)
    ext_br.setSymmetricExtent(adsk.core.ValueInput.createByReal(90.0 * MM), True)
    comp.features.extrudeFeatures.add(ext_br)

    if comp.bRepBodies.count != 1:
        raise RuntimeError(f"Expected 1 solid body in {comp.name}, got {comp.bRepBodies.count}")
    comp.bRepBodies.item(0).name = "Paddle_Base_v6.1"
    return comp


# ==============================================================================
# 3. NON-DESTRUCTIVE MODIFIERS FOR LIVE CLOUD v6.0 COMPONENTS -> v6.1
# ==============================================================================
def apply_fairing_dial_features_v61(comp: adsk.fusion.Component, is_top_half: bool):
    """
    Adds top-loadable stepped 2-position eccentric dial bore, M3 through-hole + internal captive hex nut
    trap pocket, and 2 exterior index ticks.
    On Fairing_Base (is_top_half=False), joins a rounded U-peninsula (R=4.00 mm bottom corners, upper
    edge sloped 5.71 deg inside the flat window frame at z = 61.50 + 0.10*x so it stays well below the
    outer hull chamfer) plus a matching stepped inner window seating lip (R=5.70 mm corners, +1.70 mm).
    """
    xz = comp.xZConstructionPlane
    sgn_y = 1.0 if xz.geometry.normal.y > 0 else -1.0
    s_y = 1.0 if is_top_half else -1.0
    zc = DIAL_Z_TOP_MM if is_top_half else DIAL_Z_BASE_MM
    z_lock = LOCK_Z_TOP_MM if is_top_half else LOCK_Z_BASE_MM
    out_z_sgn = -1.0 if is_top_half else 1.0
    ux = math.cos(DIAL_TILT_RAD)
    uz = out_z_sgn * math.sin(DIAL_TILT_RAD)

    # 0. On Fairing_Base, join sloped-top rounded dial peninsula (Y = -21.40 -> -18.40) + stepped inner lip (Y = -18.40 -> -17.90)
    if not is_top_half:
        pl_pen = offset_plane(comp, xz, sgn_y * (-FAIRING_OUTER_Y_MM))
        sk_pen = comp.sketches.add(pl_pen)
        sk_pen.name = "Base_Dial_Peninsula_XZ"
        add_rounded_u_sketch(sk_pen, -53.50, -27.50, 33.50, 56.15, 58.75, 4.00, -FAIRING_OUTER_Y_MM)
        extrude_largest_profile(
            comp, sk_pen, sgn_y * 3.00,
            adsk.fusion.FeatureOperations.JoinFeatureOperation,
        )

        # Stepped inner window seating lip (+1.70 mm wider around the 3 window-facing edges, Y = -18.40 -> -17.90)
        pl_lip = offset_plane(comp, xz, sgn_y * (-18.40))
        sk_lip = comp.sketches.add(pl_lip)
        sk_lip.name = "Base_Dial_Window_Lip_XZ"
        add_rounded_u_sketch(sk_lip, -55.20, -25.80, 31.80, 55.98, 58.92, 5.70, -18.40)
        extrude_largest_profile(
            comp, sk_lip, sgn_y * 0.50,
            adsk.fusion.FeatureOperations.JoinFeatureOperation,
        )

    # 1. Join internal captive M3 hex-nut boss at (LOCK_X_MM, z_lock), |Y| = 15.80 -> 18.50 mm (R = 4.60 mm, clears BE_Base |Y|=15.75)
    y_boss_in = s_y * 15.80
    pl_boss = offset_plane(comp, xz, sgn_y * y_boss_in)
    sk_boss = comp.sketches.add(pl_boss)
    sk_boss.name = "M3_Lock_Nut_Boss_XZ"
    sk_boss.sketchCurves.sketchCircles.addByCenterRadius(
        sk_boss.modelToSketchSpace(p3(LOCK_X_MM, y_boss_in, z_lock)), 4.60 * MM
    )
    extrude_largest_profile(
        comp, sk_boss, sgn_y * (s_y * 2.70),
        adsk.fusion.FeatureOperations.JoinFeatureOperation,
    )

    # 2. Cut Dial through-bore (Dia 12.40 mm -> R=6.20, |Y| = 14.00 -> 21.50 mm; trims boss crescent cleanly)
    y_cut0 = s_y * 14.00
    pl_cut0 = offset_plane(comp, xz, sgn_y * y_cut0)
    sk_bore = comp.sketches.add(pl_cut0)
    sk_bore.name = "Dial_Journal_Bore_XZ"
    sk_bore.sketchCurves.sketchCircles.addByCenterRadius(
        sk_bore.modelToSketchSpace(p3(DIAL_X_MM, y_cut0, zc)), 6.20 * MM
    )
    extrude_largest_profile(
        comp, sk_bore, sgn_y * (s_y * 7.60),
        adsk.fusion.FeatureOperations.CutFeatureOperation,
    )

    # 3. Cut Outer Stepped Counterbore for Dia 16.00 mm Dial Flange (Dia 16.30 mm -> R=8.15, |Y| = 19.00 -> 21.50 mm)
    y_cb = s_y * 19.00
    pl_cb = offset_plane(comp, xz, sgn_y * y_cb)
    sk_cb = comp.sketches.add(pl_cb)
    sk_cb.name = "Dial_Outer_Counterbore_XZ"
    sk_cb.sketchCurves.sketchCircles.addByCenterRadius(
        sk_cb.modelToSketchSpace(p3(DIAL_X_MM, y_cb, zc)), 8.15 * MM
    )
    extrude_largest_profile(
        comp, sk_cb, sgn_y * (s_y * 2.55),
        adsk.fusion.FeatureOperations.CutFeatureOperation,
    )

    # 4. Cut M3 outer screw head counterbore (Dia 6.00 mm, |Y| = 19.80 -> 21.50 mm) + Dia 3.20 mm through-hole + internal captive M3 hex nut pocket (|Y| = 15.60 -> 18.40 mm)
    y_m3_cb = s_y * 19.80
    pl_m3_cb = offset_plane(comp, xz, sgn_y * y_m3_cb)
    sk_m3_cb = comp.sketches.add(pl_m3_cb)
    sk_m3_cb.name = "M3_Lock_Head_CB_XZ"
    sk_m3_cb.sketchCurves.sketchCircles.addByCenterRadius(
        sk_m3_cb.modelToSketchSpace(p3(LOCK_X_MM, y_m3_cb, z_lock)), 3.00 * MM
    )
    extrude_largest_profile(
        comp, sk_m3_cb, sgn_y * (s_y * 1.75),
        adsk.fusion.FeatureOperations.CutFeatureOperation,
    )

    y_m3_th = s_y * 15.50
    pl_m3_th = offset_plane(comp, xz, sgn_y * y_m3_th)
    sk_m3_th = comp.sketches.add(pl_m3_th)
    sk_m3_th.name = "M3_Lock_Through_Hole_XZ"
    sk_m3_th.sketchCurves.sketchCircles.addByCenterRadius(
        sk_m3_th.modelToSketchSpace(p3(LOCK_X_MM, y_m3_th, z_lock)), 1.55 * MM
    )
    extrude_largest_profile(
        comp, sk_m3_th, sgn_y * (s_y * 6.10),
        adsk.fusion.FeatureOperations.CutFeatureOperation,
    )

    y_hex = s_y * 15.60
    pl_hex = offset_plane(comp, xz, sgn_y * y_hex)
    sk_hex = comp.sketches.add(pl_hex)
    sk_hex.name = "M3_Lock_Inner_HexNut_XZ"
    r_hex = 5.75 / math.sqrt(3.0)  # 5.75 mm across flats matching fairing M3 hex traps
    base_ang = math.atan2(uz, ux) - math.pi / 6.0  # orient a flat directly toward the dial bore
    hex_pts = [
        (LOCK_X_MM + r_hex * math.cos(base_ang + k * math.pi / 3.0), y_hex,
         z_lock + r_hex * math.sin(base_ang + k * math.pi / 3.0))
        for k in range(6)
    ]
    add_world_polyline(sk_hex, hex_pts, close=True)
    extrude_largest_profile(
        comp, sk_hex, sgn_y * (s_y * 2.80),
        adsk.fusion.FeatureOperations.CutFeatureOperation,
    )

    # 5. Cut ONLY 2 exterior 0.40 mm deep index ticks along the 22.62 deg axis (Intended vs Longer past lock bore)
    y_tick = s_y * (FAIRING_OUTER_Y_MM - 0.40)
    pl_tick = offset_plane(comp, xz, sgn_y * y_tick)
    sk_tick = comp.sketches.add(pl_tick)
    sk_tick.name = "Dial_Index_Ticks_XZ"
    px, pz = -uz, ux  # perpendicular unit vector in XZ
    for r0, r1 in [(8.4, 10.2), (-14.7, -13.1)]:
        w = 0.42
        tpoly = [
            (DIAL_X_MM + r0 * ux - w * px, y_tick, zc + r0 * uz - w * pz),
            (DIAL_X_MM + r1 * ux - w * px, y_tick, zc + r1 * uz - w * pz),
            (DIAL_X_MM + r1 * ux + w * px, y_tick, zc + r1 * uz + w * pz),
            (DIAL_X_MM + r0 * ux + w * px, y_tick, zc + r0 * uz + w * pz),
        ]
        add_world_polyline(sk_tick, tpoly, close=True)
    extrude_all_profiles(
        comp, sk_tick, sgn_y * (s_y * 0.50),
        adsk.fusion.FeatureOperations.CutFeatureOperation,
    )


def apply_window_notch_v61(comp: adsk.fusion.Component):
    """Cuts a matching R=4.25 mm rounded U-notch with 0.25 mm clearance in Fairing_Base_Window_3mm_v6.1."""
    xz = comp.xZConstructionPlane
    sgn_y = 1.0 if xz.geometry.normal.y > 0 else -1.0
    pl = offset_plane(comp, xz, sgn_y * (-0.5))
    sk = comp.sketches.add(pl)
    sk.name = "Window_Dial_Peninsula_Clearance_XZ"
    add_rounded_u_sketch(sk, -53.75, -27.25, 33.25, 63.00, 63.00, 4.25, -0.5)
    extrude_largest_profile(
        comp, sk, sgn_y * 4.50, adsk.fusion.FeatureOperations.CutFeatureOperation
    )


def apply_case_guide_cup_v61(comp: adsk.fusion.Component, is_case_base: bool):
    """
    Completely fills the old v5.0 Steering_Pin_C pocket flush to |Y| = 7.25 mm, then cuts a single
    clean circular Dia 9.80 mm (R = 4.90 mm) 360-deg double-shear guide cup centered at
    (DIAL_X_MM, DIAL_Z_TOP/BASE) down to |Y| = 5.45 mm.
    """
    xz = comp.xZConstructionPlane
    sgn_y = 1.0 if xz.geometry.normal.y > 0 else -1.0
    s_y = 1.0 if is_case_base else -1.0
    zc_old = 19.00 if is_case_base else 45.00
    zc_dial = DIAL_Z_TOP_MM if is_case_base else DIAL_Z_BASE_MM

    # 1. Fill ENTIRE old Steering_Pin_C pocket (X=[-47.00,-32.00], Z=[zc_old-5.10, zc_old+5.10], |Y|=5.40->7.25)
    y_floor = s_y * 5.40
    pl_fill = offset_plane(comp, xz, sgn_y * y_floor)
    sk_fill = comp.sketches.add(pl_fill)
    sk_fill.name = "Fill_Old_Pin_Pocket_XZ"
    fill_poly = [
        (-47.00, y_floor, zc_old - 5.10),
        (-32.00, y_floor, zc_old - 5.10),
        (-32.00, y_floor, zc_old + 5.10),
        (-47.00, y_floor, zc_old + 5.10),
    ]
    add_world_polyline(sk_fill, fill_poly, close=True)
    extrude_largest_profile(
        comp, sk_fill, sgn_y * (s_y * 1.85),
        adsk.fusion.FeatureOperations.JoinFeatureOperation,
    )

    # 2. Cut clean circular Dia 9.80 mm (R = 4.90 mm) double-shear cup from |Y| = 5.45 -> 7.50 mm
    y_cup = s_y * 5.45
    pl_cup = offset_plane(comp, xz, sgn_y * y_cup)
    sk_cup = comp.sketches.add(pl_cup)
    sk_cup.name = "Eccentric_DoubleShear_Cup_XZ"
    sk_cup.sketchCurves.sketchCircles.addByCenterRadius(
        sk_cup.modelToSketchSpace(p3(DIAL_X_MM, y_cup, zc_dial)), 4.90 * MM
    )
    extrude_largest_profile(
        comp, sk_cup, sgn_y * (s_y * 2.10),
        adsk.fusion.FeatureOperations.CutFeatureOperation,
    )


def _bbox_str_mm(comp: adsk.fusion.Component) -> str:
    b = comp.bRepBodies.item(0).boundingBox
    dx = (b.maxPoint.x - b.minPoint.x) / MM
    dy = (b.maxPoint.y - b.minPoint.y) / MM
    dz = (b.maxPoint.z - b.minPoint.z) / MM
    return f"{comp.name:24s}: {dx:6.2f} x {dy:5.2f} x {dz:5.2f} mm"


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
            build_eccentric_dial_c_v61(root),
            build_be_seal_collar_v61(root),
            build_paddle_base_v61(root),
        ]
        app.activeViewport.fit()
        report = "Created v6.1 New Standalone Parts:\n\n" + "\n".join(_bbox_str_mm(c) for c in comps)
        print(report)
        ui.messageBox(report, "Burrowing Robot v6.1 Parts Ready")
    except Exception:
        if ui:
            ui.messageBox("Failed:\n{}".format(traceback.format_exc()))
