"""
Master Parametric Specification for Burrowing Robot v6.0
======================================================

Coordinate Frame (exact native Fusion 360 frame inherited from v5.0 / v5.1):
  - MM = 0.1  (Fusion 360 internal API units are centimeters)
  - +X : Forward nose direction  (X = -82.0 square back .. +92.0 nose tip)
  - +Y : Vertical UP             (Fairing_Top / Case_Base on +Y; Fairing_Base / Case_Top on -Y)
  - +Z : Lateral axis            (centered at FAIRING_ZC_MM = 32.0 mm; +Y arm at Z=19.0, -Y arm at Z=45.0)

Batch 1 Scope:
  - External Rear M3 Leadscrew Stroke Adjuster (X_C in [-42.0, -33.0] mm)
  - Captive 45-deg Dovetail Rail & Pivot_Carrier_C_v6.0
  - Staggered-Plane Y-Axis Stack-Up (Order A: CF lower, AB middle, BE_Base upper)
  - Positive Shouldered CF_v6.0 Joint + Flush CF_Retainer_Cap_v6.0 + M2x6 FHCS
  - Clamshell Rear Sand-Seal Bulkhead (O-ring + flush M3 SHCS + inner Nyloc lock)
  - Shared keep-out envelopes for Batch 2 (3.0 mm acrylic windows, Tail_Skeg, Case/Fairing walls)
"""

from __future__ import annotations

import math
from typing import Dict, Tuple

MM = 0.1  # Fusion 360 cm-to-mm scale factor

# ==============================================================================
# 1. GLOBAL ASSEMBLY & HOEKEN 4-BAR KINEMATIC CONSTANTS (mm)
# ==============================================================================
FAIRING_ZC_MM = 32.0

A_TOP_XZ_MM: Tuple[float, float] = (-18.0, 19.0)   # Gear_1_1 (+Y) crank center
A_BOT_XZ_MM: Tuple[float, float] = (-18.0, 45.0)   # Gear_1_2 (-Y) crank center
PINION_XZ_MM: Tuple[float, float] = (8.0, 19.0)    # Input_Pinion (+Y) center

L_AB_MM = 9.0
L_BF_MM = 22.5
L_CF_MM = 22.5

# BE_Base tip / hinge stations (v5.1 vs v6.0 +10 mm / +16 mm options)
BE_TIP_V51_MM = 75.5
BE_HINGE_V51_MM = 82.5
BE_EXTEND_V60_NOM_MM = 10.0
BE_TIP_V60_NOM_MM = BE_TIP_V51_MM + BE_EXTEND_V60_NOM_MM      # 85.5 mm
BE_HINGE_V60_NOM_MM = BE_HINGE_V51_MM + BE_EXTEND_V60_NOM_MM  # 92.5 mm

# Grashof-valid stroke adjustment range for Pivot C
XC_MIN_MM = -42.0      # Steep high-torque dig (55.5 mm v5.1 / 62.7 mm v6.0 stroke)
XC_NOM_MM = -36.0      # Nominal balanced cruise (78.5 mm v5.1 / 88.3 mm v6.0 stroke)
XC_MAX_MM = -33.0      # Long flat cruise (96.2 mm v5.1 / 108.0 mm v6.0 stroke)
XC_AUDIT_VALUES_MM: Tuple[float, ...] = (-33.0, -36.0, -39.0, -42.0)

Z_C_TOP_MM = 19.0
Z_C_BOT_MM = 45.0

# Existing gear envelope (from fusion_v5.1_assembly_truth.json)
GEAR_TIP_RADIUS_MM = 14.99
GEAR_X_MIN_MM = -32.99          # Gear_1_2 reaches -32.989 mm; Gear_1_1 reaches -32.690 mm
GEAR_SHAFT_A_OD_MM = 7.50       # Gear_1_1 / Gear_1_2 upper D-shaft OD (R = 3.75 mm)
INPUT_PINION_SHAFT_OD_MM = 10.00  # Input_Pinion D-shaft OD (R = 5.00 mm)

# ==============================================================================
# 2. MASTER Y-AXIS STACK-UP (Order A: CF lower, AB middle, BE_Base upper)
#    All values are +Y distances in mm; -Y side is exact mirror around Y = 0.
# ==============================================================================
Y_GEAR_HALF_MM = 4.70           # Gears occupy Y in [-4.70, +4.70]
Y_CASE_INNER_MM = 5.00          # 0.30 mm axial gear clearance
Y_CASE_OUTER_MM = 9.00          # 4.00 mm Case wall (3.0 mm acrylic + 1.0 mm ledge)

# Pivot_Carrier_C_v6.0 (on +Y side; mirrored on -Y side)
Y_CARRIER_DOVETAIL_BOT_MM = 6.40    # +0.40 mm clear above M3 leadscrew top (Y=6.00)
Y_CARRIER_DOVETAIL_TOP_MM = 9.00    # Flush with Case outer face
Y_CARRIER_THRUST_TOP_MM = 9.30      # Integral dust-shield thrust pad (0.30 mm proud)
Y_CARRIER_JOURNAL_TOP_MM = 12.00    # Ø6.00 mm journal shoulder stops at cap seat Y=12.00

# CF_v6.0 (LOWER linkage plane)
Y_CF_BOT_MM = 9.40                  # +0.10 mm clear of thrust pad, +0.40 mm clear of Case
Y_CF_HUB_TOP_MM = 11.80             # 2.40 mm hub thickness -> 0.30 mm axial play in [9.30, 12.00]
Y_CF_CAP_BOT_MM = 12.00             # Clamps onto journal shoulder at Y=12.00
Y_CF_CAP_TOP_MM = 13.30             # 1.30 mm thick flush retainer cap (M2x6 FHCS flush)
Y_CF_BEAM_TOP_MM = 13.40            # 4.00 mm thick CF beam & F-boss

# AB_v6.0 (MIDDLE linkage plane)
Y_AB_BOT_MM = 13.80                 # +0.40 mm above CF beam, +0.50 mm above retainer cap
Y_AB_TOP_MM = 17.40                 # 3.60 mm thick crank link

# BE_Base_v6.0 (UPPER linkage plane)
Y_BE_BOT_MM = 17.80                 # +0.40 mm above AB
Y_BE_TOP_MM = 22.00                 # 4.20 mm thick coupler link

# Joint pins & Cotter_Pin retention above BE_Base
Y_PIN_SHOULDER_MM = 22.00
Y_COTTER_BOT_MM = 22.25
Y_COTTER_TOP_MM = 23.65
Y_PIN_TIP_MM = 23.95

# Fairing_Top_v6.0 / Fairing_Base_v6.0 outer envelope (Batch 2 interface)
Y_FAIRING_INNER_MM = 24.50          # +0.55 mm clear above pin tip
Y_FAIRING_OUTER_MM = 28.50          # 4.00 mm roof/belly wall (3.0 mm acrylic + 1.0 mm ledge)

# ==============================================================================
# 3. BATCH 1 STROKE MECHANISM DIMENSIONS & FDM CLEARANCES (mm)
# ==============================================================================
# --- Case_v6.0 Rear Rail & Bulkheads ---
CASE_X_MIN_MM = -57.50
CASE_X_MAX_MM = 27.50
CASE_Z_MIN_MM = 0.20
CASE_Z_MAX_MM = 63.80
CASE_WALL_PERIM_MM = 3.50           # Rear wall X in [-57.50, -54.00]
CASE_REAR_BULKHEAD_INNER_X_MM = -54.00
CASE_GEAR_BULKHEAD_X0_MM = -34.60   # Solid internal wall separating gear cavity from screw bay
CASE_GEAR_BULKHEAD_X1_MM = -33.20   # 1.40 mm thick, clears gears (-32.99) by 0.21 mm

# Dovetail rail in Case_Base (+Y) and Case_Top (-Y)
RAIL_X_MIN_MM = -54.00
RAIL_X_MAX_MM = -28.00
RAIL_SLOT_FLOOR_Y_MM = 6.20         # 0.20 mm below carrier dovetail bottom (6.40) -> 1.20 mm solid above gear cavity
RAIL_SLOT_TOP_W_MM = 9.00           # Z_rel in [-4.50, +4.50] at Y=9.00
RAIL_SLOT_BOT_W_MM = 14.60          # 45-deg flanks from Y=9.00 down to Y=6.20 (drop 2.80 -> +5.60 width)
RAIL_DOVETAIL_ANGLE_DEG = 45.0

# --- Pivot_Carrier_C_v6.0 ---
CARRIER_DOVETAIL_X0_REL_MM = -10.50 # Full-length dovetail over nut lug -> monolithic roof above M3 nut
CARRIER_DOVETAIL_X1_REL_MM = 3.50
CARRIER_DOVETAIL_LEN_X_MM = CARRIER_DOVETAIL_X1_REL_MM - CARRIER_DOVETAIL_X0_REL_MM  # 14.00 mm
CARRIER_DOVETAIL_TOP_W_MM = 8.40    # Z_rel in [-4.20, +4.20] at Y=9.00 (0.30 mm/side -> 0.212 mm perp gap)
CARRIER_DOVETAIL_BOT_W_MM = 13.60   # Z_rel in [-6.80, +6.80] at Y=6.40
CARRIER_THRUST_PAD_OD_MM = 9.40
CARRIER_JOURNAL_OD_MM = 6.00        # Bearing journal for CF_v6.0 (0.20 mm radial clearance)
CARRIER_BORE_M2_DIA_MM = 2.30       # M2 through bore

# Captive M2 hex-nut trap (side-loaded from +Z inside dovetail block)
M2_NUT_AF_MM = 4.00
M2_NUT_THICK_MM = 1.60
M2_NUT_TRAP_AF_MM = 4.25            # +0.25 mm AF FDM clearance
M2_NUT_TRAP_Y0_MM = 7.20            # +1.20 mm solid wall above M3 screw top (Y=6.00); 0.80 mm solid floor above Y=6.40
M2_NUT_TRAP_Y1_MM = 9.00            # 1.80 mm tall (+0.20 mm axial clearance), capped by Ø9.40 thrust pad

# Rear M3 nut lug on Pivot_Carrier_C_v6.0 (drops into Case rear screw bay)
CARRIER_LUG_X0_REL_MM = -10.50
CARRIER_LUG_X1_REL_MM = -4.50       # At X_C=-33: X=-37.50 (2.90 mm clear of gear bulkhead -34.60)
                                    # At X_C=-42: X=-52.50 (0.50 mm clear of Case rear wall -53.00)
CARRIER_LUG_Y0_MM = 0.60            # +0.60 mm clear above Y=0 Case parting plane
CARRIER_LUG_Y1_MM = 6.40
CARRIER_LUG_W_Z_MM = 9.00           # Z_rel in [-4.50, +4.50]

# Captive M3 hex-nut trap inside lug (side-loaded from +Z, captured by Case bay)
M3_NUT_AF_MM = 5.50
M3_NUT_THICK_MM = 2.40
M3_NUT_TRAP_AF_MM = 5.75            # +0.25 mm AF FDM clearance (Y in [4.5 - 2.875, 4.5 + 2.875] = [1.625, 7.375]?)
# NOTE: Wait — check M3 nut trap vertical span vs Y=0.60 and Y=6.40!
# With flat-top/flat-bottom hex orientation (flats perpendicular to Y):
#   Half-flat = 5.75 / 2 = 2.875 mm -> centered at Y_SCREW = 4.50: Y in [1.625, 7.375]!
#   That extends 0.975 mm ABOVE Y=6.40 into the dovetail floor (safe if X_rel in [-8.775, -6.225] is behind M2 zone [-2.5, +2.5]!)
#   In X_rel in [-8.775, -6.225], there is NO M2 screw and NO journal — the dovetail body goes continuously up to Y=9.00!
#   So Y=7.375 leaves 9.00 - 7.375 = 1.625 mm solid roof in the rear of the dovetail, and 1.625 - 0.60 = 1.025 mm solid floor at bottom!
Y_SCREW_MM = 4.50                   # Horizontal M3 leadscrew centerline (OD 3.0 -> Y in [3.0, 6.0])
M3_NUT_CENTER_X_REL_MM = -7.50      # Centered in lug [-10.50, -4.50]
M3_NUT_TRAP_W_X_MM = 2.55           # X_rel in [-8.775, -6.225] (+0.15 mm axial clearance on 2.40 mm nut)
M3_SCREW_CLEAR_BORE_MM = 3.40       # Clearance hole through lug for M3 screw

# --- External Rear M3 Leadscrew & Clamshell Sand Seal (Fairing Rear Bulkhead) ---
FAIRING_REAR_X_MM = -82.00
FAIRING_REAR_INNER_X_MM = -74.00    # 8.00 mm rear bulkhead block (X in [-82.0, -74.0])
LEADSCREW_HEAD_POCKET_X1_MM = -78.50  # 3.50 mm deep pocket (0.5 mm washer + 3.0 mm SHCS head flush at -82.0)
LEADSCREW_HEAD_POCKET_DIA_MM = 8.00
LEADSCREW_SHANK_LEN_MM = 40.00      # Standard M3 x 40 mm SHCS: tip at -78.50 + 40.0 = -38.50 mm!
LEADSCREW_TIP_X_MM = LEADSCREW_HEAD_POCKET_X1_MM + LEADSCREW_SHANK_LEN_MM  # -38.50 mm
LEADSCREW_SEAL_BORE_MM = 3.30       # Tight sliding bore in thrust wall
LEADSCREW_ORING_OD_MM = 6.20        # 3.0 mm ID x 1.5 mm CS silicone O-ring (compressed OD 6.0 -> 6.20 gland)
LEADSCREW_ORING_GLAND_X0_MM = -76.50
LEADSCREW_ORING_GLAND_X1_MM = -74.80  # 1.70 mm wide x 1.25 mm radial gland
LEADSCREW_PITCH_MM = 0.50           # Standard M3 coarse pitch (18 turns = 9.00 mm stroke)
LEADSCREW_PITCH_DIA_MM = 2.675      # M3 ISO pitch diameter

# --- CF_v6.0 & CF_Retainer_Cap_v6.0 ---
CF_C_HUB_OD_MM = 10.40
CF_C_BORE_DIA_MM = 6.40             # 0.20 mm radial clearance on Ø6.00 mm journal
CF_BEAM_W_MM = 7.00                 # 3.50 mm half-width (clears Gear_1_1 shaft by >= 1.48 mm)
CF_F_BOSS_OD_MM = 8.40
CF_F_PIN_OD_MM = 5.00               # Mates AB / BE_Base Ø5.20 mm bores
CF_F_GROOVE_OD_MM = 3.70            # Cotter_Pin groove Y in [22.25, 23.65]

CAP_OD_MM = 9.80                    # Fits cleanly inside CF_C_HUB_OD (10.40) and below AB (Y=13.80)
CAP_THICK_MM = 1.30                 # Y in [12.00, 13.30]
CAP_BORE_MM = 2.25
CAP_CSK_DIA_MM = 4.40               # 90-deg countersink for M2 FHCS (head Ø3.8..4.0, H=1.20 mm)

# ==============================================================================
# 4. BATCH 2 KEEP-OUT ZONES (FOR COLLISION AUDIT IN BATCH 1)
# ==============================================================================
FAIRING_OUTER_HZ_MM = 36.00         # Full-width square back Z in [-4.0, +68.0] all the way to X=-82.0
SKEG_Z_MIN_MM = 30.55               # Tail_Skeg mortise Z span (centered at Z=32.0)
SKEG_Z_MAX_MM = 33.45
REAR_M2_BOLT_XZ_MM: Tuple[float, float] = (-77.0, 32.0)
REAR_M2_BOSS_R_MM = 3.50

# 3.0 mm Acrylic window clear apertures (checked against stroke mechanism & screws)
CASE_ACRYLIC_WIN_X_MM: Tuple[float, float] = (-25.0, 22.0)   # Completely ahead of X=-28.0 dovetail rail
CASE_ACRYLIC_WIN_Z_MM: Tuple[float, float] = (5.5, 58.5)
FAIRING_ACRYLIC_WIN_X_MM: Tuple[float, float] = (-46.0, 22.0)
FAIRING_ACRYLIC_WIN_Z_MM: Tuple[float, float] = (5.0, 59.0)


def validate_params() -> Dict[str, float]:
    """Verify all geometric, axial, and fastening stack-ups are collision-free."""
    checks: Dict[str, float] = {
        "gear_to_case_inner_y": Y_CASE_INNER_MM - Y_GEAR_HALF_MM,
        "case_wall_y": Y_CASE_OUTER_MM - Y_CASE_INNER_MM,
        "case_rail_floor_thickness": RAIL_SLOT_FLOOR_Y_MM - Y_CASE_INNER_MM,
        "carrier_to_screw_y": Y_CARRIER_DOVETAIL_BOT_MM - (Y_SCREW_MM + 1.50),
        "m2_tip_to_screw_y": (Y_CF_CAP_TOP_MM - 6.00) - (Y_SCREW_MM + 1.50),
        "m2_nut_wall_above_m3_y": M2_NUT_TRAP_Y0_MM - (Y_SCREW_MM + 1.50),
        "cf_axial_endplay_y": (Y_CARRIER_JOURNAL_TOP_MM - Y_CARRIER_THRUST_TOP_MM) - (Y_CF_HUB_TOP_MM - Y_CF_BOT_MM),
        "cap_to_ab_y": Y_AB_BOT_MM - Y_CF_CAP_TOP_MM,
        "cf_to_ab_y": Y_AB_BOT_MM - Y_CF_BEAM_TOP_MM,
        "ab_to_be_y": Y_BE_BOT_MM - Y_AB_TOP_MM,
        "pin_to_fairing_inner_y": Y_FAIRING_INNER_MM - Y_PIN_TIP_MM,
        "fairing_wall_y": Y_FAIRING_OUTER_MM - Y_FAIRING_INNER_MM,
        "gear_bulkhead_to_gear_x": CASE_GEAR_BULKHEAD_X0_MM - GEAR_X_MIN_MM,  # negative if check order wrong -> fix below
    }
    # Correct directional X clearances:
    checks["gear_to_bulkhead_x"] = GEAR_X_MIN_MM - CASE_GEAR_BULKHEAD_X1_MM
    checks.pop("gear_bulkhead_to_gear_x")
    checks["lug_to_bulkhead_at_xc_max_x"] = CASE_GEAR_BULKHEAD_X0_MM - (XC_MAX_MM + CARRIER_LUG_X1_REL_MM)
    checks["lug_to_case_rear_at_xc_min_x"] = (XC_MIN_MM + CARRIER_LUG_X0_REL_MM) - CASE_REAR_BULKHEAD_INNER_X_MM
    checks["screw_tip_to_bulkhead_x"] = CASE_GEAR_BULKHEAD_X0_MM - LEADSCREW_TIP_X_MM
    checks["screw_tip_past_nut_front_at_xc_max_x"] = LEADSCREW_TIP_X_MM - (XC_MAX_MM + M3_NUT_CENTER_X_REL_MM + M3_NUT_THICK_MM / 2.0)
    checks["carrier_to_rail_front_x"] = RAIL_X_MAX_MM - (XC_MAX_MM + CARRIER_DOVETAIL_X1_REL_MM)
    checks["carrier_to_rail_rear_x"] = (XC_MIN_MM + CARRIER_DOVETAIL_X0_REL_MM) - RAIL_X_MIN_MM
    checks["lug_to_y0_parting"] = CARRIER_LUG_Y0_MM
    checks["screw_to_skeg_z"] = SKEG_Z_MIN_MM - (Z_C_TOP_MM + LEADSCREW_HEAD_POCKET_DIA_MM / 2.0)
    checks["case_rail_to_acrylic_win_x"] = CASE_ACRYLIC_WIN_X_MM[0] - RAIL_X_MAX_MM

    # Self-locking check for M3 leadscrew
    lead_angle_deg = math.degrees(math.atan(LEADSCREW_PITCH_MM / (math.pi * LEADSCREW_PITCH_DIA_MM)))
    friction_angle_deg = math.degrees(math.atan(0.15))  # conservative stainless-on-stainless dry mu=0.15
    checks["leadscrew_self_lock_ratio"] = friction_angle_deg / lead_angle_deg

    for name, val in checks.items():
        if val <= 0.0:
            raise AssertionError(f"Parametric check failed: {name} = {val:.4f} <= 0")
    return checks


if __name__ == "__main__":
    res = validate_params()
    print("=== v6_0_params.py SELF-CHECK PASSED ===")
    for k, v in res.items():
        unit = "x" if "ratio" in k else "mm"
        print(f"  {k:40s}: {v:7.3f} {unit}")
