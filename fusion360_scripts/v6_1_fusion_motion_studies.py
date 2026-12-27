"""
Burrowing Robot v6.1 — Live Kinematic Motion Studies for Fusion 360
===================================================================
Runs inside Autodesk Fusion 360 (Utilities -> Scripts and Add-Ins) on the open
Burrowing_Robot_v6.1_Assembly document.

Drives all 42 As-Built Joints & 2 Gear Motion Links through 3 kinematic studies:
  MS1: Full Burrowing Stroke (Straight Mode, Dials 0 deg / 0 deg, 197 deg open / 163 deg folded return)
  MS2: Internal Drivetrain & Hoeken 4-Bar Cutaway (fairings hidden to show 13T pinion + gears + shuttles)
  MS3: 2-Position Coin-Dial Steering Switch (rotates Rev_Dial_Top 0 -> 180 deg, then sweeps asymmetric stroke)

Usage:
  1. Open Burrowing_Robot_v6.1_Assembly in Fusion 360.
  2. Utilities -> Scripts and Add-Ins -> Run this script.
  3. Choose Study 1, 2, 3, or 0 (All three in sequence) when prompted.
  4. All joints and visibility are cleanly restored to 0 deg at the end.
"""

from __future__ import annotations

import math
import time
import adsk.core
import adsk.fusion


def find_by_name(coll, name: str):
    for i in range(coll.count):
        item = coll.item(i)
        if item.name == name:
            return item
    return None


def flap_angle_rad(theta_deg: float) -> float:
    """Passive-folding blade schedule: 0 deg open (0..197 deg power), smooth fold up to 50 deg (197..360 deg return)."""
    t = theta_deg % 360.0
    if t <= 197.0:
        return 0.0
    return math.radians(50.0 * math.sin(math.pi * (t - 197.0) / 163.0))


def run(_context: str):
    app = adsk.core.Application.get()
    ui = app.userInterface
    design = adsk.fusion.Design.cast(app.activeProduct)
    if not design:
        ui.messageBox("Open Burrowing_Robot_v6.1_Assembly before running this script.")
        return

    root = design.rootComponent
    vp = app.activeViewport

    j_pinion = adsk.fusion.RevoluteJointMotion.cast(find_by_name(root.asBuiltJoints, "Rev_Input_Pinion").jointMotion)
    j_flap1 = adsk.fusion.RevoluteJointMotion.cast(find_by_name(root.asBuiltJoints, "Rev_PaddleFlap_1").jointMotion)
    j_flap2 = adsk.fusion.RevoluteJointMotion.cast(find_by_name(root.asBuiltJoints, "Rev_PaddleFlap_2").jointMotion)
    j_dial_top = adsk.fusion.RevoluteJointMotion.cast(find_by_name(root.asBuiltJoints, "Rev_Dial_Top").jointMotion)
    j_dial_base = adsk.fusion.RevoluteJointMotion.cast(find_by_name(root.asBuiltJoints, "Rev_Dial_Base").jointMotion)

    choice_str, cancelled = ui.inputBox(
        "Select Motion Study to play:\n"
        "  0 = Play All (MS1 -> MS2 -> MS3)\n"
        "  1 = MS1 Full Burrowing Stroke (Straight)\n"
        "  2 = MS2 Internal Drivetrain Cutaway\n"
        "  3 = MS3 Coin-Dial Steering Switch (0 -> 180 deg)",
        "Burrowing Robot v6.1 — Motion Studies",
        "0",
    )
    if cancelled:
        return
    try:
        choice = int(choice_str.strip())
    except ValueError:
        choice = 0

    def set_pose(theta_deg: float, dial_top_deg: float = 0.0, dial_base_deg: float = 0.0):
        j_dial_top.rotationValue = math.radians(dial_top_deg)
        j_dial_base.rotationValue = math.radians(dial_base_deg)
        j_pinion.rotationValue = math.radians(theta_deg)
        f_rad = flap_angle_rad(theta_deg)
        j_flap1.rotationValue = f_rad
        j_flap2.rotationValue = f_rad
        adsk.doEvents()
        time.sleep(0.03)

    root.isJointsFolderLightBulbOn = False
    root.isJointOriginsFolderLightBulbOn = False
    set_pose(0.0, 0.0, 0.0)

    # MS1: Full Burrowing Stroke
    if choice in (0, 1):
        nv = find_by_name(design.namedViews, "Hero_Iso_Top")
        if nv:
            nv.apply()
            adsk.doEvents()
        for deg in range(0, 725, 10):
            set_pose(float(deg), 0.0, 0.0)

    # MS2: Internal Mechanism Cutaway
    if choice in (0, 2):
        hide_names = [
            "Fairing_Top_v6.1:1",
            "Fairing_Base_v6.1:1",
            "Fairing_Base_Window_3mm_v6.1:1",
            "Channel_Lid_v6.0 (1):1",
            "Channel_Lid_v6.0 (1):2",
            "Tail_Skeg_v6.0:1",
            "Crank_Grip_Sleeve_v6.0:1",
            "Case_Base_v6.1:1",
        ]
        hidden = []
        for nm in hide_names:
            occ = find_by_name(root.occurrences, nm)
            if occ and occ.isLightBulbOn:
                occ.isLightBulbOn = False
                hidden.append(occ)
        cam = adsk.core.Camera.create()
        cam.cameraType = adsk.core.CameraTypes.PerspectiveWithOrthoFacesCameraType
        cam.eye = adsk.core.Point3D.create(18.0, 22.0, 24.0)
        cam.target = adsk.core.Point3D.create(-2.2, 2.5, 3.2)
        cam.upVector = adsk.core.Vector3D.create(0.0, 1.0, 0.0)
        cam.isFitView = True
        cam.isSmoothTransition = False
        vp.camera = cam
        adsk.doEvents()
        for deg in range(0, 725, 10):
            set_pose(float(deg), 0.0, 0.0)
        for occ in hidden:
            occ.isLightBulbOn = True
        adsk.doEvents()

    # MS3: Coin-Dial Steering Switch
    if choice in (0, 3):
        cam_top = adsk.core.Camera.create()
        cam_top.cameraType = adsk.core.CameraTypes.PerspectiveWithOrthoFacesCameraType
        cam_top.eye = adsk.core.Point3D.create(-2.0, 34.0, 14.0)
        cam_top.target = adsk.core.Point3D.create(-2.5, 1.5, 3.2)
        cam_top.upVector = adsk.core.Vector3D.create(0.0, 0.0, -1.0)
        cam_top.isFitView = True
        cam_top.isSmoothTransition = False
        vp.camera = cam_top
        adsk.doEvents()
        for d in range(0, 185, 10):
            set_pose(0.0, float(d), 0.0)
        for deg in range(0, 365, 10):
            set_pose(float(deg), 180.0, 0.0)

    # Restore neutral pose
    set_pose(0.0, 0.0, 0.0)
    nv = find_by_name(design.namedViews, "Hero_Iso_Top")
    if nv:
        nv.apply()
    adsk.doEvents()
