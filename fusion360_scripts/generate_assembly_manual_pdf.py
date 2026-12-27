#!/usr/bin/env python3
"""
Generates a comprehensive, illustrated 8-page A4 PDF Assembly & Operation Manual
for Burrowing Robot v6.1:
  v6.1_Bambu_Print/Burrowing_Robot_v6.1_Assembly_Manual.pdf

Uses exact STL meshes from v6.1_Bambu_Print/parts/, the user's saved Bambu
Studio .3mf plate files, and Fusion 360 / MuJoCo verification renders.
"""

from __future__ import annotations

import struct
from pathlib import Path
from typing import List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from PIL import Image


# ---------------------------------------------------------------------------
# Paths & Palette
# ---------------------------------------------------------------------------
BASE_DIR = Path(__file__).resolve().parent
PARTS_DIR = BASE_DIR / "parts"
ART_DIR = Path(
    r"C:\Users\HMAmm\.gemini\antigravity\brain\234508e5-932a-4459-bbfe-9cb793231cf8"
)
OUT_PDF = BASE_DIR / "Burrowing_Robot_v6.1_Assembly_Manual.pdf"

NAVY = "#1B2A4A"
BLUE = "#2563EB"
TEAL = "#0D9488"
AMBER = "#D97706"
CORAL = "#DC2626"
SLATE = "#475569"
LIGHT_BG = "#F8FAFC"
CARD_BORDER = "#CBD5E1"
GREEN = "#16A34A"


# ---------------------------------------------------------------------------
# STL & 3D Rendering Helpers
# ---------------------------------------------------------------------------
def load_stl(path: Path) -> np.ndarray:
    data = path.read_bytes()
    if len(data) >= 84:
        n_tris = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n_tris == len(data):
            dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
            arr = np.frombuffer(data[84:], dtype=dt, count=n_tris)
            return np.asarray(arr["v"], dtype=np.float64).copy()
    return np.zeros((0, 3, 3), dtype=np.float64)


def hex_to_rgb(h: str) -> Tuple[float, float, float]:
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4))


def shade_tris(tris: np.ndarray, base_rgb: Tuple[float, float, float], light_dir=(0.4, -0.5, 0.77)) -> np.ndarray:
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    n = np.cross(v1 - v0, v2 - v0)
    lens = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.where(lens > 1e-12, n / np.maximum(lens, 1e-12), 0.0)
    ld = np.array(light_dir, dtype=np.float64)
    ld /= np.linalg.norm(ld)
    inten = 0.42 + 0.58 * np.clip(np.dot(n, ld), 0.0, 1.0)
    return np.clip(np.outer(inten, np.array(base_rgb)), 0.0, 1.0)


def plot_stl_3d(ax, stl_name: str, color_hex: str, elev: float = 25, azim: float = -55, max_tris: int = 2500):
    tris = load_stl(PARTS_DIR / stl_name)
    if len(tris) > max_tris:
        step = max(1, len(tris) // max_tris)
        tris = tris[::step]
    rgb = shade_tris(tris, hex_to_rgb(color_hex))
    poly = Poly3DCollection(tris, facecolors=rgb, edgecolors=(0.1, 0.15, 0.25, 0.12), linewidths=0.2)
    ax.add_collection3d(poly)
    pts = tris.reshape(-1, 3)
    mn = pts.min(axis=0)
    mx = pts.max(axis=0)
    spans = np.maximum(mx - mn, 1.0)
    pad = 0.08 * spans.max()
    ax.set_xlim(mn[0] - pad, mx[0] + pad)
    ax.set_ylim(mn[1] - pad, mx[1] + pad)
    ax.set_zlim(mn[2] - pad, mx[2] + pad)
    ax.set_box_aspect(spans)
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()


# ---------------------------------------------------------------------------
# Page Layout Helpers
# ---------------------------------------------------------------------------
TOTAL_PAGES = 8


def add_header(fig, page_num: int, subtitle: str):
    ax_h = fig.add_axes([0.0, 0.925, 1.0, 0.075])
    ax_h.set_xlim(0, 1)
    ax_h.set_ylim(0, 1)
    ax_h.axis("off")
    ax_h.add_patch(Rectangle((0, 0), 1, 1, facecolor=NAVY, edgecolor="none"))
    ax_h.text(0.04, 0.64, "BURROWING ROBOT v6.1 — ASSEMBLY & OPERATION MANUAL",
              color="white", fontsize=12.5, fontweight="bold", va="center")
    ax_h.text(0.04, 0.24, subtitle, color="#93C5FD", fontsize=8.8, va="center")
    ax_h.text(0.96, 0.48, f"Page {page_num} / {TOTAL_PAGES}",
              color="#CBD5E1", fontsize=8.8, ha="right", va="center")


def add_footer(fig):
    fig.text(
        0.04, 0.015,
        "Burrowing Robot v6.1  |  Bambu Lab P2S (0.4 mm nozzle, 0.16 mm layers)  |  External 2-Position Coin-Dial + Sandproof PE Accordion Seal",
        fontsize=7.2, color=SLATE,
    )


def draw_card(fig, rect, title: str, accent: str = BLUE):
    ax = fig.add_axes(rect)
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    box = FancyBboxPatch(
        (0.0, 0.0), 1.0, 1.0,
        boxstyle="round,pad=0.0,rounding_size=0.02",
        facecolor=LIGHT_BG, edgecolor=CARD_BORDER, linewidth=1.0,
    )
    ax.add_patch(box)
    ax.add_patch(Rectangle((0.0, 0.90), 1.0, 0.10, facecolor=accent, edgecolor="none", alpha=0.12))
    ax.text(0.025, 0.95, title, color=NAVY, fontsize=9.6, fontweight="bold", va="center")
    return ax


def add_image_panel(fig, rect, img_name: str, caption: str = "", border_color: str = CARD_BORDER):
    ax = fig.add_axes(rect)
    p = ART_DIR / img_name
    if p.exists():
        im = Image.open(p)
        ax.imshow(im)
    else:
        ax.text(0.5, 0.5, f"Missing: {img_name}", ha="center", va="center", fontsize=8)
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_color(border_color)
        sp.set_linewidth(1.0)
    if caption:
        ax.set_title(caption, fontsize=8.0, fontweight="bold", color=NAVY, pad=4)
    return ax


def draw_bullet_lines(ax, x: float, y_start: float, dy: float, lines: List[Tuple[str, bool]], fs: float = 7.9):
    y = y_start
    for txt, bold in lines:
        ax.text(x, y, txt, fontsize=fs, fontweight="bold" if bold else "normal",
                color=NAVY if bold else "#1E293B", va="top")
        y -= dy


# ---------------------------------------------------------------------------
# PAGE 1: Print Plates, Laser-Cut Acrylic & Hardware BOM
# ---------------------------------------------------------------------------
def make_page_1(pdf: PdfPages):
    fig = plt.figure(figsize=(8.27, 11.69), dpi=150)
    fig.patch.set_facecolor("white")
    add_header(fig, 1, "Your Saved Bambu Studio Plates, Laser-Cut Clear Acrylic & Hardware Checklist")
    add_footer(fig)

    # Card 1: Saved 3MF Plates
    c1 = draw_card(fig, [0.04, 0.62, 0.92, 0.28], "1. Your 3 Saved Print Plates (0.4 mm Nozzle, 0.16 mm Layers — Supports ON on All 3)", BLUE)
    rows = [
        ("Saved .3mf File", "Parts", "Infill / Pattern", "Supports / Brim", "Printer & Notes"),
        ("Burrowing_Robot_v6.1_Bambu_Plate2_Fairings.3mf", "2", "15-25% Gyroid", "ON (Tree) / None", "Bambu P2S: Fairing_Base + Top"),
        ("Burrowing_Robot_v6.1_Bambu_PrintPlate - 100% infill.3mf", "6", "70-100% Zig-Zag", "ON (Tree) / Auto", "Bambu P2S or UltiMaker S5: Drive"),
        ("Burrowing_Robot_v6.1_Bambu_PrintPlate - MECHANICAL PARTS.3mf", "34*", "15% Gyroid", "ON (Tree) / Auto", "Bambu P2S: Case, Links, Dials*"),
    ]
    y = 0.80
    cx = [0.015, 0.47, 0.54, 0.68, 0.80]
    for ri, row in enumerate(rows):
        bg = NAVY if ri == 0 else ("#EFF6FF" if ri % 2 == 1 else "white")
        fg = "white" if ri == 0 else "#1E293B"
        ax_r = Rectangle((0.012, y - 0.08), 0.976, 0.11, facecolor=bg, edgecolor="#E2E8F0", lw=0.6)
        c1.add_patch(ax_r)
        for ci, val in enumerate(row):
            c1.text(cx[ci], y - 0.025, val, fontsize=6.9, color=fg,
                    fontweight="bold" if ri == 0 else "normal", va="center")
        y -= 0.125

    c1.text(0.02, 0.23, "*Important Note on MECHANICAL PARTS.3mf:", fontsize=8.0, fontweight="bold", color=CORAL)
    c1.text(0.02, 0.14, "• Channel_Lid_v6.1 (2x) is still on that plate — you can delete/skip those two strips in Bambu Studio if laser-cutting them from 2 mm acrylic.", fontsize=7.5, color="#1E293B")
    c1.text(0.02, 0.06, "• Includes 4x spare Cotter_Pin_v6.1 (10 total; 6 used) and 1x spare Paddle_Flap_v6.1 (2 standard + 1 Paddle_Flap_Trim_v6.1).", fontsize=7.5, color="#1E293B")

    # Card 2: Laser-Cut Clear Acrylic Parts & DXFs
    c2 = draw_card(fig, [0.04, 0.37, 0.45, 0.225], "2. Laser-Cut Clear Acrylic DXFs (Do NOT 3D Print)", TEAL)
    draw_bullet_lines(c2, 0.03, 0.84, 0.135, [
        ("• 3 mm Sheet: 3mm_Acrylic_Sheet_v6.1.dxf", True),
        ("  1x Fairing_Base_Window (83.7 x 54.85 mm, U-notch).", False),
        ("• 2 mm Sheet: 2mm_Acrylic_Sheet_v6.1.dxf", True),
        ("  1x Case_Top_Window + 2x Channel_Lid (79.1 x 77.4).", False),
        ("• Units: AutoCAD AC1014 mm (1:1 scale, $INSUNITS=4)", True),
        ("  Individual DXFs also in laser_cut_dxf/.", False),
    ], fs=7.4)

    # Card 3: Non-Printed Hardware & Tools
    c3 = draw_card(fig, [0.51, 0.37, 0.45, 0.225], "3. Fasteners, Seals & Tools Required", AMBER)
    draw_bullet_lines(c3, 0.03, 0.84, 0.115, [
        ("• 2x M3 x 6 mm screws + 2x M3 hex nuts (Dial Locks)", True),
        ("• 2x M3 screws + 2x M3 hex nuts (Fairing backup bosses)", True),
        ("• 4x M3 screws + 4x M3 hex nuts (Case_Base/Top corners)", True),
        ("• 2x small O-rings (Dial Ø12 mm groove) + grease", False),
        ("• 2x O-rings / rubber bands (Paddle return springs)", False),
        ("• 2x thin PE (polyethylene) strips (~75 x 25 mm) for seals", False),
        ("• Tools: M3 hex key, coin/flathead, tape, CA/acrylic glue", False),
    ], fs=7.4)

    # Card 4: Master Assembly Order Roadmap
    c4 = draw_card(fig, [0.04, 0.05, 0.92, 0.295], "4. Master Build Sequence (Follow Pages 3 -> 8)", GREEN)
    steps = [
        ("STEP 1 (Page 3)", "Gearbox & Hoeken Linkage", "Seat gears in Case_Base, close Case_Top (4x M3), fit AB + CF + BE_Base."),
        ("STEP 2 (Page 4)", "Folding Paddles", "Lock BE_Base T-heads into Paddle_Base (Lock_Pin), hinge Flaps + springs."),
        ("STEP 3 (Page 5)", "Coin-Dials & Nut Traps", "Tape 2x M3 nuts inside Fairings, fit greased Eccentric_Dial_C into CF + Case."),
        ("STEP 4 (Page 6)", "PE Seals, Windows & Hull", "Fit PE accordion + BE_Seal_Collar, glue acrylic windows/lids, snap hull + Skeg."),
        ("STEP 5 (Page 7)", "Dial Steering & Test", "Set dials (Pos 1 = Straight, Pos 2 = Turn), attach Crank, verify smooth motion."),
    ]
    ys = 0.78
    for badge, ttl, desc in steps:
        c4.add_patch(FancyBboxPatch((0.02, ys - 0.10), 0.16, 0.12, boxstyle="round,pad=0.0,rounding_size=0.02",
                                    facecolor=NAVY, edgecolor="none"))
        c4.text(0.10, ys - 0.04, badge, color="white", fontsize=7.4, fontweight="bold", ha="center", va="center")
        c4.text(0.20, ys - 0.04, ttl, color=NAVY, fontsize=8.3, fontweight="bold", va="center")
        c4.text(0.46, ys - 0.04, desc, color="#1E293B", fontsize=7.5, va="center")
        ys -= 0.155

    pdf.savefig(fig)
    plt.close(fig)


# ---------------------------------------------------------------------------
# PAGE 2: Visual Part Identification (Exact STL 3D Renders)
# ---------------------------------------------------------------------------
def make_page_2(pdf: PdfPages):
    fig = plt.figure(figsize=(8.27, 11.69), dpi=150)
    fig.patch.set_facecolor("white")
    add_header(fig, 2, "Visual Part Identification Guide (Exact v6.1 STL Meshes)")
    add_footer(fig)

    parts_grid = [
        ("Case_Base_v6.1.stl", "Case_Base (1x)", BLUE, 28, -55),
        ("Case_Top_v6.1.stl", "Case_Top (1x)", BLUE, 28, -55),
        ("Input_Pinion_13T_v6.1.stl", "Input_Pinion_13T (1x)", CORAL, 25, -50),
        ("Gear_1_1_v6.1.stl", "Gear_1_1 / 1_2 (1x ea)", CORAL, 25, -50),
        ("Crank_Ext_100mm_v6.1.stl", "Crank_Ext_100mm (1x)", CORAL, 22, -45),
        ("Crank_Grip_Sleeve_v6.1.stl", "Crank_Grip_Sleeve (1x)", CORAL, 22, -45),
        ("Hand_Crank_v6.1.stl", "Hand_Crank (1x)", CORAL, 25, -55),
        ("Eccentric_Dial_C_v6.1.stl", "Eccentric_Dial_C (2x)", TEAL, 30, -55),
        ("BE_Base_v6.1.stl", "BE_Base (2x)", GREEN, 25, -55),
        ("AB_v6.1.stl", "AB Crank Arm (2x)", GREEN, 25, -55),
        ("CF_v6.1.stl", "CF Rocker Link (2x)", GREEN, 25, -55),
        ("BE_Seal_Collar_v6.1.stl", "BE_Seal_Collar (2x)", TEAL, 28, -50),
        ("Paddle_Base_v6.1.stl", "Paddle_Base (2x)", AMBER, 25, -55),
        ("Paddle_Flap_Trim_v6.1.stl", "Paddle_Flap & Trim", AMBER, 25, -55),
        ("Tail_Skeg_v6.1.stl", "Tail_Skeg (1x)", SLATE, 28, -55),
        ("Fairing_Base_v6.1.stl", "Fairing_Base & Top", NAVY, 25, -55),
    ]

    cols, rows = 4, 4
    w, h = 0.215, 0.195
    x0, y0 = 0.04, 0.70
    dx, dy = 0.235, 0.215

    for idx, (stl, label, col, el, az) in enumerate(parts_grid):
        r = idx // cols
        c = idx % cols
        rx = x0 + c * dx
        ry = y0 - r * dy
        card = draw_card(fig, [rx, ry, w, h], label, col)
        ax3 = fig.add_axes([rx + 0.01, ry + 0.01, w - 0.02, h - 0.035], projection="3d")
        ax3.set_facecolor(LIGHT_BG)
        plot_stl_3d(ax3, stl, col, elev=el, azim=az)

    pdf.savefig(fig)
    plt.close(fig)


# ---------------------------------------------------------------------------
# PAGE 3: Sub-Assembly A — Gearbox & Hoeken Linkage
# ---------------------------------------------------------------------------
def make_page_3(pdf: PdfPages):
    fig = plt.figure(figsize=(8.27, 11.69), dpi=150)
    fig.patch.set_facecolor("white")
    add_header(fig, 3, "Step 1: Gearbox Assembly (Case_Base + Case_Top) & Hoeken 4-Bar Linkage")
    add_footer(fig)

    # Top left: 3D Case_Base
    c1 = draw_card(fig, [0.04, 0.56, 0.45, 0.34], "1A. Gearbox Internals (Case_Base & Gears)", BLUE)
    ax1 = fig.add_axes([0.055, 0.67, 0.42, 0.19], projection="3d")
    ax1.set_facecolor(LIGHT_BG)
    plot_stl_3d(ax1, "Case_Base_v6.1.stl", BLUE, elev=28, azim=-60)
    draw_bullet_lines(c1, 0.03, 0.30, 0.068, [
        ("1. Clean any brim/support from Case_Base & Case_Top pockets.", False),
        ("2. Drop Input_Pinion_13T, Gear_1_1, and Gear_1_2 into Case_Base.", False),
        ("   Verify all 3 gears spin freely with zero binding.", False),
        ("3. Close Case_Top over Case_Base; secure 4x M3 corner bolts.", False),
    ], fs=7.5)

    # Top right: Fusion clean cup render
    c2 = draw_card(fig, [0.51, 0.56, 0.45, 0.34], "1B. Case Guide Cup (Double-Shear Support)", TEAL)
    add_image_panel(fig, [0.53, 0.66, 0.41, 0.20], "v6_1_fusion_case_cup_clean.png")
    draw_bullet_lines(c2, 0.03, 0.27, 0.068, [
        ("• Notice the circular Ø9.80 mm cup on Case_Base & Case_Top.", False),
        ("• Later, the Eccentric_Dial_C pin passes through CF and seats", False),
        ("  into this cup for rigid double-shear support.", False),
    ], fs=7.5)

    # Bottom: Hoeken 4-bar linkage steps
    c3 = draw_card(fig, [0.04, 0.06, 0.92, 0.47], "1C. Hoeken 4-Bar Linkage Assembly (Both Sides: Top & Base)", GREEN)
    ax_ab = fig.add_axes([0.06, 0.28, 0.26, 0.18], projection="3d")
    ax_ab.set_facecolor(LIGHT_BG)
    plot_stl_3d(ax_ab, "AB_v6.1.stl", GREEN, elev=25, azim=-50)
    ax_cf = fig.add_axes([0.37, 0.28, 0.26, 0.18], projection="3d")
    ax_cf.set_facecolor(LIGHT_BG)
    plot_stl_3d(ax_cf, "CF_v6.1.stl", TEAL, elev=25, azim=-50)
    ax_be = fig.add_axes([0.68, 0.28, 0.26, 0.18], projection="3d")
    ax_be.set_facecolor(LIGHT_BG)
    plot_stl_3d(ax_be, "BE_Base_v6.1.stl", AMBER, elev=25, azim=-50)

    draw_bullet_lines(c3, 0.03, 0.44, 0.072, [
        ("1. Press AB_v6.1 (2x) onto the protruding Gear_1_1 and Gear_1_2 D-shafts.", True),
        ("   Lock each AB onto its D-shaft with 1x Cotter_Pin_v6.1 in the shaft groove.", False),
        ("2. Slide BE_Base_v6.1 (2x) onto the AB crank pins (B-joint) and CF_v6.1 (2x) onto BE_Base's", True),
        ("   mid-span F-pin. Retain each CF F-pin with 1x Cotter_Pin_v6.1.", False),
        ("3. Leave the CF outer Ø5.50 mm bore open for now — Eccentric_Dial_C will lock it in Step 3.", False),
    ], fs=7.9)

    pdf.savefig(fig)
    plt.close(fig)


# ---------------------------------------------------------------------------
# PAGE 4: Sub-Assembly B — Folding Paddles
# ---------------------------------------------------------------------------
def make_page_4(pdf: PdfPages):
    fig = plt.figure(figsize=(8.27, 11.69), dpi=150)
    fig.patch.set_facecolor("white")
    add_header(fig, 4, "Step 2: Folding Paddles (BE_Base Keyhole T-Slot, Lock_Pin & Return Springs)")
    add_footer(fig)

    c1 = draw_card(fig, [0.04, 0.52, 0.45, 0.38], "2A. Slide Seal Collar First, Then Lock Paddle_Base", AMBER)
    ax1 = fig.add_axes([0.06, 0.68, 0.41, 0.18], projection="3d")
    ax1.set_facecolor(LIGHT_BG)
    plot_stl_3d(ax1, "Paddle_Base_v6.1.stl", AMBER, elev=25, azim=-55)
    draw_bullet_lines(c1, 0.03, 0.40, 0.068, [
        ("1. IMPORTANT: Slide closed BE_Seal_Collar_v6.1 over", True),
        ("   each BE_Base bar BEFORE locking Paddle_Base!", False),
        ("2. Seat BE_Base T-head into Paddle_Base keyhole T-slot,", False),
        ("   then lock axially with Lock_Pin_v6.1 (2x).", False),
    ], fs=7.5)

    c2 = draw_card(fig, [0.51, 0.52, 0.45, 0.38], "2B. Top vs. Bottom Paddle_Flap Orientation", CORAL)
    ax2 = fig.add_axes([0.53, 0.68, 0.41, 0.18], projection="3d")
    ax2.set_facecolor(LIGHT_BG)
    plot_stl_3d(ax2, "Paddle_Flap_Trim_v6.1.stl", CORAL, elev=25, azim=-55)
    draw_bullet_lines(c2, 0.03, 0.40, 0.068, [
        ("• Top Side: use Paddle_Flap_v6.1 (standard).", True),
        ("• Bottom Side: use Paddle_Flap_Trim_v6.1 (cleared corner).", True),
        ("• Slide Hinge_Pin_v6.1 (2x) through Paddle_Base clevis +", False),
        ("  Flap barrel; secure with Cotter_Pin_v6.1 (2x) at bottom.", False),
    ], fs=7.6)

    c3 = draw_card(fig, [0.04, 0.07, 0.92, 0.42], "2C. Return Spring & Hard-Stop Verification", GREEN)
    draw_bullet_lines(c3, 0.03, 0.82, 0.105, [
        ("1. Hook a small O-ring or rubber band between the Paddle_Flap mid-height notch and the", True),
        ("   Paddle_Base stop spine notch.", False),
        ("2. Power Stroke Check (0 deg): Pull the flap backward — it must seat solidly against the", True),
        ("   vertical open-thrust stop spine on Paddle_Base.", False),
        ("3. Recovery Stroke Check (-85 deg): Push the flap forward — it must fold smoothly to", True),
        ("   streamline against the fairing and snap back when released.", False),
    ], fs=8.0)

    pdf.savefig(fig)
    plt.close(fig)


# ---------------------------------------------------------------------------
# PAGE 5: Sub-Assembly C — v6.1 External Coin-Dial & Captive M3 Nut
# ---------------------------------------------------------------------------
def make_page_5(pdf: PdfPages):
    fig = plt.figure(figsize=(8.27, 11.69), dpi=150)
    fig.patch.set_facecolor("white")
    add_header(fig, 5, "Step 3: v6.1 External Coin-Dials & Internal Captive M3 Hex Nut Traps")
    add_footer(fig)

    c1 = draw_card(fig, [0.04, 0.54, 0.45, 0.36], "3A. Tape M3 Hex Nut Inside Fairing", CORAL)
    add_image_panel(fig, [0.06, 0.66, 0.41, 0.20], "v6_1_fusion_inner_hex_nut.png")
    draw_bullet_lines(c1, 0.03, 0.29, 0.068, [
        ("1. Press 1x M3 hex nut into the internal hex pocket behind", False),
        ("   each dial lock hole (inside Fairing_Top & Fairing_Base).", False),
        ("2. Place a small strip of tape over the nut on the inside", True),
        ("   so it stays captive whenever you loosen the lock screw!", False),
    ], fs=7.5)

    c2 = draw_card(fig, [0.51, 0.54, 0.45, 0.36], "3B. Fit O-Ring & Insert Eccentric_Dial_C", TEAL)
    add_image_panel(fig, [0.53, 0.66, 0.41, 0.20], "v6_1_fusion_top_dial.png")
    draw_bullet_lines(c2, 0.03, 0.29, 0.068, [
        ("1. Fit a small O-ring (+ light grease) into the Ø12 mm groove", False),
        ("   on Eccentric_Dial_C_v6.1 (2x).", False),
        ("2. Push the dial in from the OUTSIDE so its eccentric pin", False),
        ("   passes through CF's bore into Case_Base/Case_Top's cup.", False),
    ], fs=7.5)

    c3 = draw_card(fig, [0.04, 0.07, 0.92, 0.44], "3C. Fairing_Base Rounded Window Peninsula & Dial Locking", BLUE)
    add_image_panel(fig, [0.06, 0.14, 0.48, 0.31], "v6_1_fusion_base_window_dial.png")
    draw_bullet_lines(c3, 0.56, 0.80, 0.095, [
        ("• Align the dial's rim notch with the M3", True),
        ("  lock hole (Position 1 or Position 2).", False),
        ("• Thread an M3 x 6 mm screw from the", True),
        ("  outside into the taped M3 hex nut.", False),
        ("• The dial sits 0.50 mm flush below the", False),
        ("  fairing outer surface (sandproof!).", False),
        ("• Fairing_Base features a rounded", False),
        ("  peninsula + inner lip for the 3 mm", False),
        ("  acrylic window.", False),
    ], fs=7.7)

    pdf.savefig(fig)
    plt.close(fig)


# ---------------------------------------------------------------------------
# PAGE 6: Sub-Assembly D — PE Accordion Seal, Windows & Hull Closure
# ---------------------------------------------------------------------------
def make_page_6(pdf: PdfPages):
    fig = plt.figure(figsize=(8.27, 11.69), dpi=150)
    fig.patch.set_facecolor("white")
    add_header(fig, 6, "Step 4: Sandproof PE Accordion Seal, Acrylic Windows & Final Hull Closure")
    add_footer(fig)

    c1 = draw_card(fig, [0.04, 0.54, 0.45, 0.36], "4A. PE Accordion & Closed-Frame BE_Seal_Collar", TEAL)
    add_image_panel(fig, [0.06, 0.66, 0.41, 0.20], "v6_fusion_shuttle_closeup.png")
    draw_bullet_lines(c1, 0.03, 0.29, 0.068, [
        ("1. Ensure BE_Seal_Collar_v6.1 (closed top-bridged frame)", False),
        ("   was slid over BE_Base before locking Paddle_Base!", False),
        ("2. Fold PE strips into an accordion, pinch ends into collar", False),
        ("   slits, and seat inside the fairing C-channel trench.", False),
    ], fs=7.4)

    c2 = draw_card(fig, [0.51, 0.54, 0.45, 0.36], "4B. Glue Laser-Cut Acrylic Windows & Lids", BLUE)
    add_image_panel(fig, [0.53, 0.66, 0.41, 0.20], "v6_fusion_lid_installed.png")
    draw_bullet_lines(c2, 0.03, 0.29, 0.068, [
        ("1. Glue Channel_Lid_v6.1 (2x, 2 mm acrylic) over the PE", False),
        ("   C-channel trenches.", False),
        ("2. Glue Case_Top_Window_2mm & Fairing_Base_Window_3mm", False),
        ("   onto their inner seating lips (align U-notch to dial).", False),
    ], fs=7.5)

    c3 = draw_card(fig, [0.04, 0.07, 0.92, 0.44], "4C. Snap Fairings Shut, Fit Tail_Skeg & Crank Handle", GREEN)
    draw_bullet_lines(c3, 0.03, 0.84, 0.098, [
        ("1. Seat the assembled Gearbox + Linkage inside Fairing_Base_v6.1.", True),
        ("2. Align Fairing_Top_v6.1 over Fairing_Base and press firmly until all 6 cantilever", True),
        ("   snap-hooks click into their side windows.", False),
        ("3. Install the 2x backup M3 bolts + hex nuts at the rear (X=-77) and nose (X=+44) bosses.", True),
        ("4. Press Tail_Skeg_v6.1 firmly into the twin belly/dorsal mortise slots.", True),
        ("5. Slide Crank_Ext_100mm_v6.1 onto Input_Pinion_13T, fit Crank_Grip_Sleeve_v6.1,", True),
        ("   and attach Hand_Crank_v6.1 at the top.", False),
    ], fs=7.9)

    pdf.savefig(fig)
    plt.close(fig)


# ---------------------------------------------------------------------------
# PAGE 7: Operation Guide — Straight vs. Turning (Coin-Dial)
# ---------------------------------------------------------------------------
def make_page_7(pdf: PdfPages):
    fig = plt.figure(figsize=(8.27, 11.69), dpi=150)
    fig.patch.set_facecolor("white")
    add_header(fig, 7, "Step 5: Operation Guide — Straight Burrowing vs. Asymmetric Dial Turning")
    add_footer(fig)

    c1 = draw_card(fig, [0.04, 0.56, 0.92, 0.34], "How to Adjust Stroke Length from the Outside (No Disassembly Needed)", BLUE)
    draw_bullet_lines(c1, 0.03, 0.84, 0.10, [
        ("1. Loosen the M3 lock screw next to the dial by 2-3 turns (nut stays taped inside).", False),
        ("2. Use a coin or flathead screwdriver to rotate Eccentric_Dial_C 180 deg between the 2 ticks:", False),
        ("   • Position 1 (Intended Optimal): |AC| = 18.00 mm (MATLAB ratio 8) -> Full 42.3 mm stroke.", True),
        ("   • Position 2 (Longer Ground):    |AC| = 21.90 mm (MATLAB ratio 9.73) -> Short 33.2 mm stroke.", True),
        ("3. Re-tighten the M3 lock screw into the dial rim notch before burrowing.", False),
    ], fs=7.8)

    rows = [
        ("Mode", "Port / Left Dial", "Starboard / Right Dial", "MuJoCo Verified Behavior (+120 RPM, 60 mm burial)"),
        ("STRAIGHT", "Pos 1 (Optimal 8)", "Pos 1 (Optimal 8)", "+62.5 mm/s forward, only 1.07% lateral drift (2.68 mm over 4 s)"),
        ("TURN LEFT (CCW)", "Pos 2 (Longer 9.73)", "Pos 1 (Optimal 8)", "+69.31 deg net yaw over 10 s (+103.2 deg/m Left Turn)"),
        ("TURN RIGHT (CW)", "Pos 1 (Optimal 8)", "Pos 2 (Longer 9.73)", "-62.25 deg net yaw over 10 s (-80.1 deg/m Right Turn)"),
    ]
    y = 0.34
    cx = [0.02, 0.20, 0.38, 0.56]
    for ri, row in enumerate(rows):
        bg = NAVY if ri == 0 else ("#F1F5F9" if ri % 2 == 1 else "white")
        fg = "white" if ri == 0 else "#1E293B"
        c1.add_patch(Rectangle((0.015, y - 0.055), 0.97, 0.075, facecolor=bg, edgecolor="#CBD5E1", lw=0.5))
        for ci, val in enumerate(row):
            c1.text(cx[ci], y - 0.018, val, fontsize=7.0, color=fg,
                    fontweight="bold" if (ri == 0 or ci == 0) else "normal", va="center")
        y -= 0.08

    c2 = draw_card(fig, [0.04, 0.06, 0.92, 0.47], "MuJoCo 3D Granular Sim Verification: Straight vs. Left vs. Right Turn", TEAL)
    add_image_panel(fig, [0.06, 0.08, 0.88, 0.39], "v6_1_turning_comparison.png")

    pdf.savefig(fig)
    plt.close(fig)


# ---------------------------------------------------------------------------
# PAGE 8: Pre-Burrow Checklist & Troubleshooting
# ---------------------------------------------------------------------------
def make_page_8(pdf: PdfPages):
    fig = plt.figure(figsize=(8.27, 11.69), dpi=150)
    fig.patch.set_facecolor("white")
    add_header(fig, 8, "Pre-Burrow Inspection Checklist & Troubleshooting")
    add_footer(fig)

    c1 = draw_card(fig, [0.04, 0.48, 0.92, 0.42], "Pre-Burrow Final Checklist", GREEN)
    checks = [
        ("[ ]  Crank Direction:", "Spin Hand_Crank CLOCKWISE (+120 RPM) for forward burrowing."),
        ("[ ]  Dial Lock Screws:", "Both M3 dial lock screws are snugged into their rim notches."),
        ("[ ]  Paddle Action:", "Both Paddle_Flap blades fold smoothly (-85 deg) and snap back to 0 deg."),
        ("[ ]  PE Accordion Seal:", "BE_Base cycles freely without snagging the PE sheet or Channel_Lid."),
        ("[ ]  Acrylic Windows:", "2 mm & 3 mm clear windows are sealed flush with zero sand gaps."),
        ("[ ]  Tail_Skeg Seated:", "Tail_Skeg_v6.1 is pressed fully home into the twin mortise slots."),
    ]
    y = 0.82
    for ttl, desc in checks:
        c1.text(0.03, y, ttl, fontsize=8.4, fontweight="bold", color=NAVY, va="center")
        c1.text(0.28, y, desc, fontsize=8.1, color="#1E293B", va="center")
        y -= 0.125

    c2 = draw_card(fig, [0.04, 0.08, 0.92, 0.37], "Quick Troubleshooting", AMBER)
    draw_bullet_lines(c2, 0.03, 0.82, 0.125, [
        ("• Crank feels stiff or binds:", True),
        ("  Check that both Eccentric_Dial_C pins are seated in the Case guide cups and", False),
        ("  no brim/elephant-foot remains on Gear_1_1, Gear_1_2, or Input_Pinion_13T.", False),
        ("• Dial won't rotate between Position 1 and 2:", True),
        ("  Loosen the M3 lock screw further (do not remove completely so the taped nut stays put).", False),
        ("• Robot drifts sideways when set to Straight:", True),
        ("  Confirm both dials point to the exact same Position 1 index tick and Tail_Skeg is straight.", False),
    ], fs=7.9)

    pdf.savefig(fig)
    plt.close(fig)


def main():
    with PdfPages(OUT_PDF) as pdf:
        make_page_1(pdf)
        make_page_2(pdf)
        make_page_3(pdf)
        make_page_4(pdf)
        make_page_5(pdf)
        make_page_6(pdf)
        make_page_7(pdf)
        make_page_8(pdf)
    print(f"[OK] Generated {OUT_PDF} ({OUT_PDF.stat().st_size / 1024:.1f} KB, {TOTAL_PAGES} pages)")


if __name__ == "__main__":
    main()
