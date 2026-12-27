#!/usr/bin/env python3
"""
Burrowing Robot v6.1 — Bambu Lab P2S (256 x 256 mm) Print Plate Builder
=======================================================================
Packs the 42 3D-printed PLA parts from v6.1_Bambu_Print/parts/ onto
Bambu Lab P2S (256 x 256 x 256 mm) .3mf build plates without modifying
any source STL meshes.

Outputs in v6.1_Bambu_Print/:
  - Burrowing_Robot_v6.1_Bambu_Plate1_Mechanics.3mf  (38 parts: drive, sealed joints, paddles, dial controls)
  - Burrowing_Robot_v6.1_Bambu_Plate2_Fairings.3mf   (2 parts: Fairing_Base_v6.1, Fairing_Top_v6.1)
  - Burrowing_Robot_v6.1_Bambu_PrintPlate.3mf        (combined 40-part single plate, if it fits on 256x256 mm)

Non-printed items intentionally excluded from PLA plates:
  - Fairing_Base_Window_3mm_v6.1.stl  (laser-cut 3 mm clear acrylic)
  - Channel_Lid_v6.1.stl              (2x, laser-cut 2 mm clear acrylic)
  - Crank_Ext_50mm_v6.1.stl           (legacy short crank extension superseded by Crank_Ext_100mm_v6.1.stl)
"""

from __future__ import annotations

import collections
import os
import struct
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
ROOT_DIR = Path(__file__).resolve().parent
PARTS_DIR = ROOT_DIR / "parts"
THUMB_DIR = ROOT_DIR / "plate_previews"

ARTIFACT_DIR = Path(
    r"C:\Users\HMAmm\.gemini\antigravity\brain\234508e5-932a-4459-bbfe-9cb793231cf8"
)

BED_SIZE_MM = 256.0
PLA_DENSITY_G_CM3 = 1.24

# Orientation transforms (map STL coordinates -> print bed coordinates, +Z up)
R_ID = np.eye(3, dtype=np.float64)
R_Y_UP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=np.float64)      # +Y -> +Z (Y_min at Z=0)
R_NEG_Y_UP = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=np.float64)  # -Y -> +Z (Y_max at Z=0)
R_ROT90_Z = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], dtype=np.float64)


@dataclass(frozen=True)
class PartSpec:
    stl_name: str
    qty: int
    rot: np.ndarray
    rot90_z: bool = False
    category: str = "mechanics"
    note: str = ""


# Exact 42-part 3D-printed BOM for Burrowing Robot v6.1:
# - Assembly truth (39 occurrences minus 2 acrylic windows = 37) + standard spares:
#   +1 Paddle_Flap_v6.1 spare, +4 Cotter_Pin_v6.1 spares = 42 printed parts.
PLATE1_MECHANICS_BOM: List[PartSpec] = [
    PartSpec("Case_Base_v6.1.stl", 1, R_NEG_Y_UP, False, "gearbox", "Outer plate down, pockets & M3 nut pockets up"),
    PartSpec("Case_Top_v6.1.stl", 1, R_Y_UP, False, "gearbox", "Outer wall down, gearbox pockets & boss up"),
    PartSpec("Eccentric_Dial_C_v6.1.stl", 2, R_ID, False, "steering", "Coin slot down on bed, eccentric pin pointing up"),
    PartSpec("BE_Seal_Collar_v6.1.stl", 2, R_ID, False, "seals", "20x4.4 mm base rail flat on bed, cheeks up"),
    PartSpec("Crank_Grip_Sleeve_v6.1.stl", 1, R_Y_UP, False, "drive", "40x40 mm wide flange down on bed, sleeve up"),
    PartSpec("Crank_Ext_100mm_v6.1.stl", 1, R_Y_UP, False, "drive", "15x15 mm socket flange down, 106 mm shaft up"),
    PartSpec("Hand_Crank_v6.1.stl", 1, R_Y_UP, True, "drive", "Flat crank arm down on bed"),
    PartSpec("Gear_1_1_v6.1.stl", 1, R_Y_UP, False, "gears", "Short hub down on bed"),
    PartSpec("Gear_1_2_v6.1.stl", 1, R_NEG_Y_UP, False, "gears", "Short hub down on bed"),
    PartSpec("Input_Pinion_13T_v6.1.stl", 1, R_Y_UP, False, "gears", "Pinion gear base down, shaft up"),
    PartSpec("Paddle_Base_v6.1.stl", 2, R_Y_UP, False, "paddles", "Flat side down on bed"),
    PartSpec("Paddle_Flap_v6.1.stl", 2, R_Y_UP, False, "paddles", "1x top paddle flap + 1x spare"),
    PartSpec("Paddle_Flap_Trim_v6.1.stl", 1, R_Y_UP, False, "paddles", "1x bottom cleared paddle flap"),
    PartSpec("Tail_Skeg_v6.1.stl", 1, R_ID, False, "stabilizer", "54x21x2.5 mm fin flat on bed"),
    PartSpec("BE_Base_v6.1.stl", 2, R_Y_UP, False, "linkage", "Main coupler bar flat on bed"),
    PartSpec("AB_v6.1.stl", 2, R_Y_UP, False, "linkage", "Crank arm flat on bed"),
    PartSpec("CF_v6.1.stl", 2, R_Y_UP, False, "linkage", "Rocker link flat on bed"),
    PartSpec("Hinge_Pin_v6.1.stl", 2, R_ID, False, "hardware", "46.5x8.6 mm flat profile on bed"),
    PartSpec("Lock_Pin_v6.1.stl", 2, R_ID, False, "hardware", "13.55x6.4 mm flat profile on bed"),
    PartSpec("Cotter_Pin_v6.1.stl", 10, R_Y_UP, False, "hardware", "6x assembly + 4x spares flat on bed"),
]

PLATE2_FAIRINGS_BOM: List[PartSpec] = [
    PartSpec("Fairing_Base_v6.1.stl", 1, R_Y_UP, True, "fairing", "Outer belly flat on bed, rounded window peninsula up"),
    PartSpec("Fairing_Top_v6.1.stl", 1, R_NEG_Y_UP, True, "fairing", "Outer roof flat on bed, internal ribs up"),
]


# ---------------------------------------------------------------------------
# STL Loading & Watertightness Verification
# ---------------------------------------------------------------------------
def load_stl(path: Path) -> np.ndarray:
    """Load binary or ASCII STL into shape (N, 3, 3) float64 triangles."""
    data = path.read_bytes()
    if len(data) >= 84:
        n_tris = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n_tris == len(data):
            dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
            arr = np.frombuffer(data[84:], dtype=dt, count=n_tris)
            return np.asarray(arr["v"], dtype=np.float64).copy()

    # ASCII STL fallback
    tris = []
    cur: List[List[float]] = []
    for line in data.decode("utf-8", errors="ignore").splitlines():
        s = line.strip().split()
        if len(s) == 4 and s[0].lower() == "vertex":
            cur.append([float(s[1]), float(s[2]), float(s[3])])
            if len(cur) == 3:
                tris.append(cur)
                cur = []
    return np.asarray(tris, dtype=np.float64)


def mesh_stats(tris: np.ndarray, quant: float = 1e-4) -> Dict[str, float]:
    """Compute volume (cm^3), bounding extents, open edges, and non-manifold edges."""
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    vol_mm3 = float(np.sum(np.einsum("ij,ij->i", v0, np.cross(v1, v2))) / 6.0)
    mn = tris.min(axis=(0, 1))
    mx = tris.max(axis=(0, 1))
    ext = mx - mn

    # Edge manifold check via quantized vertex tuples
    qverts = np.round(tris / quant).astype(np.int64)
    edge_counts: Dict[Tuple[Tuple[int, int, int], Tuple[int, int, int]], int] = collections.Counter()
    for tri in qverts:
        p0, p1, p2 = tuple(tri[0]), tuple(tri[1]), tuple(tri[2])
        for a, b in ((p0, p1), (p1, p2), (p2, p0)):
            key = (a, b) if a <= b else (b, a)
            edge_counts[key] += 1

    open_edges = sum(1 for c in edge_counts.values() if c == 1)
    nonmanifold_edges = sum(1 for c in edge_counts.values() if c > 2)
    return {
        "tris": int(len(tris)),
        "vol_cm3": abs(vol_mm3) / 1000.0,
        "ext_x": float(ext[0]),
        "ext_y": float(ext[1]),
        "ext_z": float(ext[2]),
        "open_edges": int(open_edges),
        "nonmanifold_edges": int(nonmanifold_edges),
    }


def transform_tris(tris: np.ndarray, rot: np.ndarray, rot90_z: bool = False) -> np.ndarray:
    """Apply orientation rotation, optional 90 deg Z turn, and ground at (0, 0, 0)."""
    r = (R_ROT90_Z @ rot) if rot90_z else rot
    pts = tris.reshape(-1, 3) @ r.T
    out = pts.reshape(-1, 3, 3)
    mn = out.min(axis=(0, 1))
    out[:, :, 0] -= mn[0]
    out[:, :, 1] -= mn[1]
    out[:, :, 2] -= mn[2]
    return out


# ---------------------------------------------------------------------------
# 2D MaxRects Shelf/Free-Rectangle Packer (Best Short Side Fit + 90 deg)
# ---------------------------------------------------------------------------
def _rects_intersect(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float]) -> bool:
    ax, ay, aw, ad = a
    bx, by, bw, bd = b
    return not (ax + aw <= bx + 1e-9 or bx + bw <= ax + 1e-9 or ay + ad <= by + 1e-9 or by + bd <= ay + 1e-9)


def pack_items_2d(
    items: List[Tuple[str, np.ndarray]],
    margin: float = 5.0,
    gap: float = 4.5,
    bed: float = BED_SIZE_MM,
) -> Optional[List[Tuple[str, np.ndarray]]]:
    """Pack named (N, 3, 3) meshes on [margin, bed - margin]^2 with >= gap clearance."""
    usable = bed - 2.0 * margin
    free_rects: List[Tuple[float, float, float, float]] = [(margin, margin, usable, usable)]

    # Largest area / max-side first
    enriched = []
    for name, tris in items:
        mn = tris.min(axis=(0, 1))
        mx = tris.max(axis=(0, 1))
        w, d = float(mx[0] - mn[0]), float(mx[1] - mn[1])
        enriched.append((max(w, d), w * d, name, tris, w, d))
    enriched.sort(key=lambda x: (-x[0], -x[1]))

    placed: List[Tuple[str, np.ndarray]] = []
    for _, _, name, base_tris, w, d in enriched:
        best_score = None
        best_choice = None  # (rx, ry, rw, rd, use_rot90)

        for use_rot90 in (False, True):
            pw, pd = (d, w) if use_rot90 else (w, d)
            rw_need, rd_need = pw + gap, pd + gap
            for fx, fy, fw, fd in free_rects:
                # Allow touching far usable edge without trailing gap
                if pw <= fw + 1e-9 and pd <= fd + 1e-9 and fx + pw <= bed - margin + 1e-9 and fy + pd <= bed - margin + 1e-9:
                    leftover_horiz = abs(fw - pw)
                    leftover_vert = abs(fd - pd)
                    short_side = min(leftover_horiz, leftover_vert)
                    long_side = max(leftover_horiz, leftover_vert)
                    # Prefer lower Y, lower X, then tight short-side fit
                    score = (short_side, long_side, fy, fx)
                    if best_score is None or score < best_score:
                        best_score = score
                        best_choice = (fx, fy, rw_need, rd_need, use_rot90, pw, pd)

        if best_choice is None:
            return None

        px, py, rw_need, rd_need, use_rot90, pw, pd = best_choice
        t = transform_tris(base_tris, R_ROT90_Z if use_rot90 else R_ID, False)
        t[:, :, 0] += px
        t[:, :, 1] += py
        placed.append((name, t))

        # Inflated occupied rect to guarantee >= gap clearance on all four sides
        occ = (px - gap, py - gap, pw + 2.0 * gap, pd + 2.0 * gap)
        new_free: List[Tuple[float, float, float, float]] = []
        for fx, fy, fw, fd in free_rects:
            rect = (fx, fy, fw, fd)
            if not _rects_intersect(rect, occ):
                new_free.append(rect)
                continue
            ox, oy, ow, od = occ
            if ox > fx + 1e-9:
                new_free.append((fx, fy, ox - fx, fd))
            if ox + ow < fx + fw - 1e-9:
                new_free.append((ox + ow, fy, (fx + fw) - (ox + ow), fd))
            if oy > fy + 1e-9:
                new_free.append((fx, fy, fw, oy - fy))
            if oy + od < fy + fd - 1e-9:
                new_free.append((fx, oy + od, fw, (fy + fd) - (oy + od)))

        # Prune rectangles strictly contained within another free rectangle
        pruned: List[Tuple[float, float, float, float]] = []
        for i, r1 in enumerate(new_free):
            if r1[2] <= 1.0 or r1[3] <= 1.0:
                continue
            contained = False
            for j, r2 in enumerate(new_free):
                if i == j:
                    continue
                if (
                    r1[0] >= r2[0] - 1e-9
                    and r1[1] >= r2[1] - 1e-9
                    and r1[0] + r1[2] <= r2[0] + r2[2] + 1e-9
                    and r1[1] + r1[3] <= r2[1] + r2[3] + 1e-9
                ):
                    contained = True
                    break
            if not contained:
                pruned.append(r1)
        free_rects = pruned

    return placed


# ---------------------------------------------------------------------------
# Post-Pack Geometric Verification
# ---------------------------------------------------------------------------
def verify_plate(
    placed: List[Tuple[str, np.ndarray]],
    vol_map_cm3: Dict[str, float],
    bed: float = BED_SIZE_MM,
) -> Dict[str, float]:
    """Assert bed containment, Z=0 seating, and zero pairwise XY overlaps."""
    assert len(placed) > 0, "Empty plate!"
    boxes = []
    max_abs_zmin = 0.0
    x_min_all, y_min_all = bed, bed
    x_max_all, y_max_all, z_max_all = 0.0, 0.0, 0.0
    total_vol_cm3 = 0.0

    for name, tris in placed:
        mn = tris.min(axis=(0, 1))
        mx = tris.max(axis=(0, 1))
        max_abs_zmin = max(max_abs_zmin, abs(float(mn[2])))
        assert abs(mn[2]) <= 1e-6, f"{name}: Z_min={mn[2]:.6f} != 0"
        assert mn[0] >= -1e-6 and mn[1] >= -1e-6, f"{name}: min XY out of bed ({mn[0]:.2f}, {mn[1]:.2f})"
        assert mx[0] <= bed + 1e-6 and mx[1] <= bed + 1e-6, f"{name}: max XY > {bed} ({mx[0]:.2f}, {mx[1]:.2f})"
        assert mx[2] <= bed + 1e-6, f"{name}: height Z_max={mx[2]:.2f} > {bed}"
        x_min_all = min(x_min_all, float(mn[0]))
        y_min_all = min(y_min_all, float(mn[1]))
        x_max_all = max(x_max_all, float(mx[0]))
        y_max_all = max(y_max_all, float(mx[1]))
        z_max_all = max(z_max_all, float(mx[2]))
        boxes.append((name, float(mn[0]), float(mn[1]), float(mx[0]), float(mx[1])))

        base_key = name.rsplit("_", 1)[0] if name.rsplit("_", 1)[-1].isdigit() else name
        total_vol_cm3 += vol_map_cm3[base_key]

    overlaps = 0
    min_gap = 1e9
    for i in range(len(boxes)):
        n1, x1a, y1a, x1b, y1b = boxes[i]
        for j in range(i + 1, len(boxes)):
            n2, x2a, y2a, x2b, y2b = boxes[j]
            dx = max(x2a - x1b, x1a - x2b, 0.0)
            dy = max(y2a - y1b, y1a - y2b, 0.0)
            ov_x = min(x1b, x2b) - max(x1a, x2a)
            ov_y = min(y1b, y2b) - max(y1a, y2a)
            if ov_x > 1e-6 and ov_y > 1e-6:
                overlaps += 1
                raise AssertionError(f"XY overlap between {n1} and {n2}: {ov_x:.2f} x {ov_y:.2f} mm")
            gap_ij = max(dx, dy) if (dx > 0 and dy > 0) else max(dx, dy)
            min_gap = min(min_gap, float(np.hypot(dx, dy)))

    return {
        "count": len(placed),
        "max_abs_zmin": max_abs_zmin,
        "overlaps": overlaps,
        "min_gap_mm": min_gap if len(boxes) > 1 else 0.0,
        "span_x_mm": x_max_all - x_min_all,
        "span_y_mm": y_max_all - y_min_all,
        "max_z_mm": z_max_all,
        "vol_cm3": total_vol_cm3,
        "mass_g": total_vol_cm3 * PLA_DENSITY_G_CM3,
    }


# ---------------------------------------------------------------------------
# 3MF Packaging + 2-Panel Inspection Thumbnail
# ---------------------------------------------------------------------------
def _dedup_mesh(tris: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Deduplicate triangle vertices (quantized to 1e-5 mm) into (V, T) arrays."""
    flat = tris.reshape(-1, 3)
    q = np.round(flat * 1e5).astype(np.int64)
    _, uniq_idx, inv = np.unique(q, axis=0, return_index=True, return_inverse=True)
    # Preserve order of uniq_idx for determinism
    order = np.argsort(uniq_idx)
    remap = np.empty_like(order)
    remap[order] = np.arange(len(order))
    verts = flat[uniq_idx[order]]
    faces = remap[inv].reshape(-1, 3)
    return verts, faces


def write_3mf(
    placed: List[Tuple[str, np.ndarray]],
    out_3mf: Path,
    title: str,
    thumb_png: Path,
) -> None:
    """Write a complete Bambu Studio / 3MF Core compatible .3mf file."""
    ns = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    ET.register_namespace("", ns)
    model_el = ET.Element(
        f"{{{ns}}}model",
        {
            "unit": "millimeter",
            "xml:lang": "en-US",
        },
    )
    meta_title = ET.SubElement(model_el, f"{{{ns}}}metadata", {"name": "Title"})
    meta_title.text = title
    meta_app = ET.SubElement(model_el, f"{{{ns}}}metadata", {"name": "Application"})
    meta_app.text = "BurrowingRobot-v6.1-PlateBuilder"

    resources_el = ET.SubElement(model_el, f"{{{ns}}}resources")
    build_el = ET.SubElement(model_el, f"{{{ns}}}build")

    for idx, (name, tris) in enumerate(placed, start=1):
        verts, faces = _dedup_mesh(tris)
        obj_el = ET.SubElement(
            resources_el,
            f"{{{ns}}}object",
            {"id": str(idx), "name": name, "type": "model"},
        )
        mesh_el = ET.SubElement(obj_el, f"{{{ns}}}mesh")
        verts_el = ET.SubElement(mesh_el, f"{{{ns}}}vertices")
        for vx, vy, vz in verts:
            ET.SubElement(
                verts_el,
                f"{{{ns}}}vertex",
                {"x": f"{vx:.4f}", "y": f"{vy:.4f}", "z": f"{vz:.4f}"},
            )
        tris_el = ET.SubElement(mesh_el, f"{{{ns}}}triangles")
        for v1, v2, v3 in faces:
            ET.SubElement(
                tris_el,
                f"{{{ns}}}triangle",
                {"v1": str(int(v1)), "v2": str(int(v2)), "v3": str(int(v3))},
            )
        ET.SubElement(build_el, f"{{{ns}}}item", {"objectid": str(idx)})

    model_xml = ET.tostring(model_el, encoding="utf-8", xml_declaration=True)

    content_types = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
        '  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
        '  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
        '  <Default Extension="png" ContentType="image/png"/>\n'
        "</Types>\n"
    ).encode("utf-8")

    root_rels = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        '  <Relationship Target="/3D/3dmodel.model" Id="rel-1" '
        'Type="http://schemas.microsoft.com/3dmanufacturing/2015/02/3dmodel"/>\n'
        '  <Relationship Target="/Metadata/plate_1.png" Id="rel-2" '
        'Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/thumbnail"/>\n'
        "</Relationships>\n"
    ).encode("utf-8")

    thumb_bytes = thumb_png.read_bytes()
    with zipfile.ZipFile(out_3mf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", content_types)
        zf.writestr("_rels/.rels", root_rels)
        zf.writestr("3D/3dmodel.model", model_xml)
        zf.writestr("Metadata/plate_1.png", thumb_bytes)


def render_plate_thumbnail(
    placed: List[Tuple[str, np.ndarray]],
    out_png: Path,
    title: str,
    stats: Dict[str, float],
) -> None:
    """Render 2D top-down packing map + 3D isometric bed view for visual inspection."""
    fig = plt.figure(figsize=(15, 7.2), dpi=150, facecolor="white")
    ax2d = fig.add_subplot(1, 2, 1)
    ax3d = fig.add_subplot(1, 2, 2, projection="3d")

    palette = plt.cm.tab20(np.linspace(0, 1, 20))

    # --- Left Panel: 2D Top-Down XY Bed Map ---
    ax2d.add_patch(Rectangle((0, 0), BED_SIZE_MM, BED_SIZE_MM, facecolor="#f4f6f9", edgecolor="#2c3e50", lw=2.0))
    for g in range(32, 256, 32):
        ax2d.axvline(g, color="#d0d7de", lw=0.6, zorder=1)
        ax2d.axhline(g, color="#d0d7de", lw=0.6, zorder=1)

    for idx, (name, tris) in enumerate(placed):
        col = palette[idx % len(palette)]
        mn = tris.min(axis=(0, 1))
        mx = tris.max(axis=(0, 1))
        w, d = mx[0] - mn[0], mx[1] - mn[1]
        ax2d.add_patch(
            Rectangle((mn[0], mn[1]), w, d, facecolor=(col[0], col[1], col[2], 0.18), edgecolor=col, lw=1.0, zorder=2)
        )
        # Subsample vertices in XY for fast silhouette scatter/plot
        pts_xy = tris[:, :, :2].reshape(-1, 2)
        if len(pts_xy) > 2400:
            step = max(1, len(pts_xy) // 2400)
            pts_xy = pts_xy[::step]
        ax2d.scatter(pts_xy[:, 0], pts_xy[:, 1], s=0.35, color=col, alpha=0.85, zorder=3)

        short = name.replace("_v6.1", "").replace("Crank_Grip_Sleeve", "GripSlv").replace("Crank_Ext_100mm", "Ext100")
        short = short.replace("Input_Pinion_13T", "Pinion13T").replace("Paddle_Flap_Trim", "FlapTrim")
        short = short.replace("Eccentric_Dial_C", "DialC").replace("BE_Seal_Collar", "SealClr")
        short = short.replace("Fairing_", "Fair_").replace("Channel_Lid", "ChanLid").replace("Cotter_Pin", "Cot")
        cx, cy = 0.5 * (mn[0] + mx[0]), 0.5 * (mn[1] + mx[1])
        fs = 6.0 if min(w, d) < 16 else 7.2
        ax2d.text(
            cx, cy, f"{idx+1}:{short}",
            ha="center", va="center", fontsize=fs, fontweight="bold",
            color="#111111", zorder=4,
            bbox=dict(boxstyle="round,pad=0.12", facecolor="white", edgecolor="none", alpha=0.65),
        )

    ax2d.set_xlim(-6, BED_SIZE_MM + 6)
    ax2d.set_ylim(-6, BED_SIZE_MM + 6)
    ax2d.set_aspect("equal")
    ax2d.set_xlabel("Bed X (mm)", fontsize=10)
    ax2d.set_ylabel("Bed Y (mm)", fontsize=10)
    ax2d.set_title(
        f"Top-Down 256x256 mm Layout | {stats['count']} parts | Min Gap {stats['min_gap_mm']:.1f} mm",
        fontsize=11, fontweight="bold",
    )

    # --- Right Panel: 3D Isometric View ---
    xx, yy = np.meshgrid([0, BED_SIZE_MM], [0, BED_SIZE_MM])
    ax3d.plot_surface(xx, yy, np.zeros_like(xx), color="#e9eef5", alpha=0.65, shade=False)
    ax3d.plot([0, BED_SIZE_MM, BED_SIZE_MM, 0, 0], [0, 0, BED_SIZE_MM, BED_SIZE_MM, 0], [0, 0, 0, 0, 0], color="#2c3e50", lw=1.4)

    for idx, (name, tris) in enumerate(placed):
        col = palette[idx % len(palette)]
        render_tris = tris
        if len(render_tris) > 2500:
            step = max(1, len(render_tris) // 2500)
            render_tris = render_tris[::step]
        poly = Poly3DCollection(render_tris, facecolors=col, edgecolors=(0.15, 0.15, 0.15, 0.18), linewidths=0.15, alpha=0.95)
        ax3d.add_collection3d(poly)

    ax3d.set_xlim(0, BED_SIZE_MM)
    ax3d.set_ylim(0, BED_SIZE_MM)
    ax3d.set_zlim(0, max(120.0, stats["max_z_mm"] + 15.0))
    ax3d.set_box_aspect((1.0, 1.0, max(120.0, stats["max_z_mm"] + 15.0) / BED_SIZE_MM))
    ax3d.view_init(elev=30, azim=-55)
    ax3d.set_xlabel("X (mm)", fontsize=9)
    ax3d.set_ylabel("Y (mm)", fontsize=9)
    ax3d.set_zlabel("Z (mm)", fontsize=9)
    ax3d.set_title(
        f"3D Bed Seating (Max |Z_min|={stats['max_abs_zmin']:.4f} mm, Max H={stats['max_z_mm']:.1f} mm)",
        fontsize=11, fontweight="bold",
    )

    fig.suptitle(
        f"{title}\nVolume: {stats['vol_cm3']:.1f} cm3  |  Est. PLA Mass (@1.24 g/cm3): {stats['mass_g']:.1f} g",
        fontsize=11, fontweight="bold", y=0.985,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.92])
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Main Build Entrypoint
# ---------------------------------------------------------------------------
def build_items_from_bom(bom: List[PartSpec], stats_cache: Dict[str, dict]) -> List[Tuple[str, np.ndarray]]:
    """Expand BOM quantities into oriented base meshes ready for 2D packing."""
    items: List[Tuple[str, np.ndarray]] = []
    for spec in bom:
        stl_path = PARTS_DIR / spec.stl_name
        assert stl_path.exists(), f"Missing STL: {stl_path}"
        raw = load_stl(stl_path)
        st = mesh_stats(raw)
        assert st["open_edges"] == 0, f"{spec.stl_name} has {st['open_edges']} open edges!"
        assert st["nonmanifold_edges"] == 0, f"{spec.stl_name} has {st['nonmanifold_edges']} non-manifold edges!"
        assert st["vol_cm3"] > 0.0, f"{spec.stl_name} has zero volume!"

        base_name = spec.stl_name[:-4]
        stats_cache[base_name] = st
        oriented = transform_tris(raw, spec.rot, spec.rot90_z)
        if spec.qty == 1:
            items.append((base_name, oriented))
        else:
            for k in range(1, spec.qty + 1):
                items.append((f"{base_name}_{k}", oriented.copy()))
    return items


def build_and_save_plate(
    name: str,
    items: List[Tuple[str, np.ndarray]],
    out_3mf: Path,
    out_thumb: Path,
    artifact_thumb: Path,
    vol_map_cm3: Dict[str, float],
    margin_gap_trials: List[Tuple[float, float]],
) -> Optional[Dict[str, float]]:
    """Try packing with fallback margin/gap trials; verify and write .3mf + PNG."""
    placed = None
    used_mg = None
    for margin, gap in margin_gap_trials:
        placed = pack_items_2d(items, margin=margin, gap=gap, bed=BED_SIZE_MM)
        if placed is not None:
            used_mg = (margin, gap)
            break

    if placed is None:
        print(f"[SKIP] {name}: {len(items)} parts did not fit on {BED_SIZE_MM:.0f}x{BED_SIZE_MM:.0f} mm bed.")
        return None

    stats = verify_plate(placed, vol_map_cm3, bed=BED_SIZE_MM)
    render_plate_thumbnail(placed, out_thumb, f"{name} (margin={used_mg[0]:.1f} mm, gap>={used_mg[1]:.1f} mm)", stats)
    write_3mf(placed, out_3mf, name, out_thumb)

    if ARTIFACT_DIR.exists():
        artifact_thumb.write_bytes(out_thumb.read_bytes())

    size_kb = out_3mf.stat().st_size / 1024.0
    print(
        f"[OK] {out_3mf.name} ({size_kb:.1f} KB): {stats['count']} parts | "
        f"Footprint {stats['span_x_mm']:.1f} x {stats['span_y_mm']:.1f} x {stats['max_z_mm']:.1f} mm | "
        f"Min Gap {stats['min_gap_mm']:.2f} mm | Max |Z_min|={stats['max_abs_zmin']:.4f} mm | "
        f"Overlaps={stats['overlaps']} | Vol={stats['vol_cm3']:.2f} cm3 | PLA={stats['mass_g']:.1f} g"
    )
    return stats


def main() -> None:
    THUMB_DIR.mkdir(parents=True, exist_ok=True)
    stats_cache: Dict[str, dict] = {}

    mech_items = build_items_from_bom(PLATE1_MECHANICS_BOM, stats_cache)
    fair_items = build_items_from_bom(PLATE2_FAIRINGS_BOM, stats_cache)
    vol_map_cm3 = {k: v["vol_cm3"] for k, v in stats_cache.items()}

    print("=== Source STL Verification Summary (Printed BOM) ===")
    for k in sorted(stats_cache):
        s = stats_cache[k]
        print(
            f"  {k:28s} | tris={s['tris']:4d} | vol={s['vol_cm3']:6.2f} cm3 | "
            f"open={s['open_edges']} | nonm={s['nonmanifold_edges']}"
        )

    print("\n=== Building Bambu Lab P2S (256 x 256 mm) Plates ===")
    st1 = build_and_save_plate(
        "Burrowing Robot v6.1 - Plate 1: Mechanics & Dial Controls",
        mech_items,
        ROOT_DIR / "Burrowing_Robot_v6.1_Bambu_Plate1_Mechanics.3mf",
        THUMB_DIR / "v6_1_plate_1_mechanics.png",
        ARTIFACT_DIR / "v6_1_plate_1_mechanics.png",
        vol_map_cm3,
        [(5.0, 4.0), (5.0, 3.0), (4.0, 2.5)],
    )
    assert st1 is not None, "Plate 1 Mechanics failed to pack!"

    st2 = build_and_save_plate(
        "Burrowing Robot v6.1 - Plate 2: Sandproof Fairings",
        fair_items,
        ROOT_DIR / "Burrowing_Robot_v6.1_Bambu_Plate2_Fairings.3mf",
        THUMB_DIR / "v6_1_plate_2_fairings.png",
        ARTIFACT_DIR / "v6_1_plate_2_fairings.png",
        vol_map_cm3,
        [(8.0, 8.0), (6.0, 6.0)],
    )
    assert st2 is not None, "Plate 2 Fairings failed to pack!"

    # Also test whether all 42 parts fit cleanly onto one combined P2S plate
    all_items = [(n, t.copy()) for n, t in mech_items] + [(n, t.copy()) for n, t in fair_items]
    st_comb = build_and_save_plate(
        "Burrowing Robot v6.1 - Combined Full Build Plate (40 Parts)",
        all_items,
        ROOT_DIR / "Burrowing_Robot_v6.1_Bambu_PrintPlate.3mf",
        THUMB_DIR / "v6_1_plate_combined.png",
        ARTIFACT_DIR / "v6_1_plate_combined.png",
        vol_map_cm3,
        [(3.0, 2.5), (3.0, 2.0), (2.5, 1.5)],
    )

    upgrade_bom = [
        PartSpec("BE_Seal_Collar_v6.1.stl", 2, R_ID, False, "seals", "Closed top-bridged box frame"),
        PartSpec("Paddle_Base_v6.1.stl", 2, R_Y_UP, False, "paddles", "Reinforced socket, spine, gusset & ears"),
    ]
    upgrade_items = build_items_from_bom(upgrade_bom, stats_cache)
    build_and_save_plate(
        "Burrowing Robot v6.1 - Strengthened 4-Part Upgrade (2x Collar + 2x Paddle_Base)",
        upgrade_items,
        ROOT_DIR / "Burrowing_Robot_v6.1_Strengthened_Upgrade_4Parts.3mf",
        THUMB_DIR / "v6_1_plate_upgrade_4parts.png",
        ARTIFACT_DIR / "v6_1_plate_upgrade_4parts.png",
        vol_map_cm3,
        [(10.0, 10.0), (6.0, 6.0)],
    )

    upgrade5_bom = [
        PartSpec("BE_Seal_Collar_v6.1.stl", 2, R_ID, False, "seals", "Closed top-bridged box frame"),
        PartSpec("Paddle_Base_v6.1.stl", 2, R_Y_UP, False, "paddles", "Reinforced socket, spine, gusset & ears"),
        PartSpec("Crank_Ext_50mm_v6.1.stl", 1, R_Y_UP, False, "drive", "v5.1 50 mm hand crank extension"),
    ]
    upgrade5_items = build_items_from_bom(upgrade5_bom, stats_cache)
    vol_map_cm3 = {k: v["vol_cm3"] for k, v in stats_cache.items()}
    build_and_save_plate(
        "Burrowing Robot v6.1 - Upgrade + v5.1 Crank_Ext_50mm (5 Parts)",
        upgrade5_items,
        ROOT_DIR / "Burrowing_Robot_v6.1_Upgrade_And_CrankExt50mm_5Parts.3mf",
        THUMB_DIR / "v6_1_plate_upgrade_5parts.png",
        ARTIFACT_DIR / "v6_1_plate_upgrade_5parts.png",
        vol_map_cm3,
        [(10.0, 10.0), (6.0, 6.0)],
    )

    total_vol = st1["vol_cm3"] + st2["vol_cm3"]
    total_mass = st1["mass_g"] + st2["mass_g"]
    print(f"\nTotal 2-plate summary: {st1['count'] + st2['count']} parts | {total_vol:.2f} cm3 | {total_mass:.1f} g PLA")
    if st_comb is None:
        print("Combined single plate: does NOT fit all 42 parts cleanly inside 256x256 mm (use Plate 1 + Plate 2).")


if __name__ == "__main__":
    main()
