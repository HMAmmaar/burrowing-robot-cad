#!/usr/bin/env python3
"""
Burrowing Robot v6.1 — Laser-Cut Clear Acrylic DXF Generator (2 mm & 3 mm)
==========================================================================
Generates ready-to-cut millimeter-scale AutoCAD AC1014 (.dxf) files for the
v6.1 laser-cut clear acrylic parts:

2 mm Clear Acrylic (v6.1_Bambu_Print/laser_cut_dxf/2mm_Acrylic_Sheet_v6.1.dxf):
  - 1x Case_Top_Window_2mm (from v6.0_Bambu_Print/laser_cut_dxf/Case_Top_Window_2mm_v6.0.dxf,
     including rounded perimeter bulge arcs and 3x R=4.025 mm shaft holes)
  - 2x Channel_Lid_v6.1 (79.10 x 5.50 mm each, closed 20-vertex LWPOLYLINE)

3 mm Clear Acrylic (v6.1_Bambu_Print/laser_cut_dxf/3mm_Acrylic_Sheet_v6.1.dxf):
  - 1x Fairing_Base_Window_3mm_v6.1 (83.70 x 54.85 mm, extracted directly from
     v6.1_Bambu_Print/parts/Fairing_Base_Window_3mm_v6.1.stl including the R=4.25 mm U-notch)

Also saves individual DXFs and a verification preview PNG read back from the
written DXF files.
"""

from __future__ import annotations

import collections
import math
import struct
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


ROOT_DIR = Path(__file__).resolve().parent
WORKSPACE_DIR = ROOT_DIR.parent
PARTS_DIR = ROOT_DIR / "parts"
V60_DXF_DIR = WORKSPACE_DIR / "v6.0_Bambu_Print" / "laser_cut_dxf"
OUT_DIR = ROOT_DIR / "laser_cut_dxf"
ART_DIR = Path(
    r"C:\Users\HMAmm\.gemini\antigravity\brain\234508e5-932a-4459-bbfe-9cb793231cf8"
)


# ---------------------------------------------------------------------------
# Minimal AC1014 DXF Boilerplate Parser & Writer (units = mm, $INSUNITS = 4)
# ---------------------------------------------------------------------------
def _extract_dxf_boilerplate(ref_dxf: Path) -> Tuple[str, str]:
    """Return exact prefix (up to ENTITIES) and suffix (ENDSEC + OBJECTS + EOF)."""
    lines = ref_dxf.read_text(encoding="utf-8", errors="ignore").splitlines()
    ent_start = None
    ent_end = None
    i = 0
    while i < len(lines) - 1:
        code = lines[i].strip()
        val = lines[i + 1].strip()
        if code == "2" and val == "ENTITIES":
            ent_start = i + 2
        elif ent_start is not None and code == "0" and val == "ENDSEC":
            ent_end = i
            break
        i += 2
    assert ent_start is not None and ent_end is not None, f"Invalid DXF structure in {ref_dxf}"
    prefix = "\n".join(lines[:ent_start]) + "\n"
    suffix = "\n".join(lines[ent_end:]) + "\n"
    return prefix, suffix


def _read_pairs(path: Path) -> List[Tuple[int, str]]:
    lines = path.read_text(encoding="utf-8", errors="ignore").splitlines()
    return [(int(lines[i].strip()), lines[i + 1].strip()) for i in range(0, len(lines) - 1, 2)]


def parse_dxf_entities(path: Path) -> dict:
    """Parse LWPOLYLINE, LINE, and CIRCLE entities from a DXF file."""
    pairs = _read_pairs(path)
    polylines: List[dict] = []
    circles: List[Tuple[float, float, float]] = []
    lines_seg: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []

    in_entities = False
    i = 0
    while i < len(pairs):
        code, val = pairs[i]
        if code == 2 and val == "ENTITIES":
            in_entities = True
            i += 1
            continue
        if in_entities and code == 0 and val == "ENDSEC":
            break
        if in_entities and code == 0:
            etype = val
            i += 1
            if etype == "LWPOLYLINE":
                verts: List[Tuple[float, float, float]] = []
                closed = False
                cur_x: Optional[float] = None
                cur_y: Optional[float] = None
                cur_b: float = 0.0
                while i < len(pairs) and pairs[i][0] != 0:
                    c, v = pairs[i]
                    if c == 70:
                        closed = (int(v) & 1) == 1
                    elif c == 10:
                        if cur_x is not None and cur_y is not None:
                            verts.append((cur_x, cur_y, cur_b))
                        cur_x = float(v)
                        cur_y = None
                        cur_b = 0.0
                    elif c == 20:
                        cur_y = float(v)
                    elif c == 42:
                        cur_b = float(v)
                    i += 1
                if cur_x is not None and cur_y is not None:
                    verts.append((cur_x, cur_y, cur_b))
                polylines.append({"verts": verts, "closed": closed})
                continue
            elif etype == "CIRCLE":
                cx = cy = r = 0.0
                while i < len(pairs) and pairs[i][0] != 0:
                    c, v = pairs[i]
                    if c == 10:
                        cx = float(v)
                    elif c == 20:
                        cy = float(v)
                    elif c == 40:
                        r = float(v)
                    i += 1
                circles.append((cx, cy, r))
                continue
            elif etype == "LINE":
                x0 = y0 = x1 = y1 = 0.0
                while i < len(pairs) and pairs[i][0] != 0:
                    c, v = pairs[i]
                    if c == 10:
                        x0 = float(v)
                    elif c == 20:
                        y0 = float(v)
                    elif c == 11:
                        x1 = float(v)
                    elif c == 21:
                        y1 = float(v)
                    i += 1
                lines_seg.append(((round(x0, 5), round(y0, 5)), (round(x1, 5), round(y1, 5))))
                continue
        i += 1

    return {"polylines": polylines, "circles": circles, "lines": lines_seg}


def chain_lines_to_loop(lines_seg: List[Tuple[Tuple[float, float], Tuple[float, float]]]) -> List[Tuple[float, float, float]]:
    """Chain closed LINE segments into a single ordered closed LWPOLYLINE."""
    adj = collections.defaultdict(list)
    for a, b in lines_seg:
        adj[a].append(b)
        adj[b].append(a)
    start = lines_seg[0][0]
    nxt = adj[start][0]
    loop = [(start[0], start[1], 0.0)]
    prev, cur = start, nxt
    while cur != start:
        loop.append((cur[0], cur[1], 0.0))
        cands = [p for p in adj[cur] if p != prev]
        assert cands, f"Open segment at {cur}"
        prev, cur = cur, cands[0]
    assert len(loop) == len(lines_seg), f"Expected {len(lines_seg)} chained vertices, got {len(loop)}"
    return loop


def extract_stl_flat_loop(stl_path: Path, flat_axis: int, flat_val: float = 0.0) -> List[Tuple[float, float, float]]:
    """Extract the exact single closed outer boundary loop from a flat STL face."""
    data = stl_path.read_bytes()
    n_tris = struct.unpack("<I", data[80:84])[0]
    dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    tris = np.frombuffer(data[84:84 + 50 * n_tris], dtype=dt)["v"].astype(np.float64)
    mask = np.all(np.abs(tris[:, :, flat_axis] - flat_val) < 0.05, axis=1)
    ft = tris[mask]
    axes = [a for a in (0, 1, 2) if a != flat_axis]

    ecount = collections.Counter()
    edges = {}
    for tri in ft:
        pts = [(round(float(p[axes[0]]), 5), round(float(p[axes[1]]), 5)) for p in tri]
        for k in range(3):
            a, b = pts[k], pts[(k + 1) % 3]
            if a == b:
                continue
            ek = (a, b) if a < b else (b, a)
            ecount[ek] += 1
            edges[ek] = (a, b)

    bdry = [edges[k] for k, c in ecount.items() if c == 1]
    adj = collections.defaultdict(list)
    for a, b in bdry:
        adj[a].append(b)
        adj[b].append(a)

    visited = set()
    loops = []
    for a, b in bdry:
        ek = (a, b) if a < b else (b, a)
        if ek in visited:
            continue
        loop = [a]
        prev, cur = a, b
        visited.add(ek)
        while cur != a:
            loop.append(cur)
            nxts = [p for p in adj[cur] if p != prev]
            assert nxts, f"Broken boundary at {cur}"
            nxt = nxts[0]
            visited.add((cur, nxt) if cur < nxt else (nxt, cur))
            prev, cur = cur, nxt
        loops.append(loop)

    assert len(loops) == 1, f"Expected 1 closed loop in {stl_path.name}, got {len(loops)}"
    return [(x, y, 0.0) for (x, y) in loops[0]]


# ---------------------------------------------------------------------------
# Geometry Evaluation (including DXF Bulge Arcs) & Entity Writer
# ---------------------------------------------------------------------------
def eval_polyline_points(verts: List[Tuple[float, float, float]], closed: bool, arc_steps: int = 24) -> np.ndarray:
    """Sample LWPOLYLINE (with bulge arcs) into an accurate 2D point sequence."""
    pts: List[Tuple[float, float]] = []
    n = len(verts)
    count = n if closed else n - 1
    for i in range(count):
        x0, y0, b = verts[i]
        x1, y1, _ = verts[(i + 1) % n]
        pts.append((x0, y0))
        if abs(b) > 1e-8:
            dx, dy = x1 - x0, y1 - y0
            chord = math.hypot(dx, dy)
            if chord > 1e-8:
                theta = 4.0 * math.atan(b)
                r = chord / (2.0 * math.sin(abs(theta) / 2.0))
                h = r * math.cos(abs(theta) / 2.0)
                mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
                ux, uy = dx / chord, dy / chord
                nx, ny = -uy, ux
                sgn = 1.0 if b > 0 else -1.0
                if abs(theta) > math.pi:
                    sgn = -sgn
                cx = mx + sgn * h * nx
                cy = my + sgn * h * ny
                a0 = math.atan2(y0 - cy, x0 - cx)
                for s in range(1, arc_steps):
                    ang = a0 + theta * (s / arc_steps)
                    pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    if closed:
        pts.append((verts[0][0], verts[0][1]))
    else:
        pts.append((verts[-1][0], verts[-1][1]))
    return np.asarray(pts, dtype=np.float64)


def shape_bounds(polylines: List[dict], circles: List[Tuple[float, float, float]]) -> Tuple[float, float, float, float]:
    xs, ys = [], []
    for pl in polylines:
        arr = eval_polyline_points(pl["verts"], pl["closed"])
        xs.extend([arr[:, 0].min(), arr[:, 0].max()])
        ys.extend([arr[:, 1].min(), arr[:, 1].max()])
    for cx, cy, r in circles:
        xs.extend([cx - r, cx + r])
        ys.extend([cy - r, cy + r])
    return float(min(xs)), float(min(ys)), float(max(xs)), float(max(ys))


def shift_shape(
    polylines: List[dict],
    circles: List[Tuple[float, float, float]],
    dx: float,
    dy: float,
) -> Tuple[List[dict], List[Tuple[float, float, float]]]:
    new_pls = []
    for pl in polylines:
        new_pls.append({
            "verts": [(x + dx, y + dy, b) for (x, y, b) in pl["verts"]],
            "closed": pl["closed"],
        })
    new_circs = [(cx + dx, cy + dy, r) for (cx, cy, r) in circles]
    return new_pls, new_circs


def write_ac1014_dxf(
    out_path: Path,
    prefix: str,
    suffix: str,
    polylines: List[dict],
    circles: List[Tuple[float, float, float]],
) -> None:
    """Write a clean AC1014 millimeter DXF using unique hex handles."""
    chunks: List[str] = [prefix]
    handle = 0x100

    for pl in polylines:
        verts = pl["verts"]
        chunks.extend([
            "0", "LWPOLYLINE",
            "5", f"{handle:X}",
            "100", "AcDbEntity",
            "8", "0",
            "100", "AcDbPolyline",
            "90", str(len(verts)),
            "70", "1" if pl["closed"] else "0",
            "43", "0.0",
        ])
        handle += 1
        for x, y, b in verts:
            chunks.extend(["10", f"{x:.6f}", "20", f"{y:.6f}"])
            if abs(b) > 1e-10:
                chunks.extend(["42", f"{b:.12f}"])

    for cx, cy, r in circles:
        chunks.extend([
            "0", "CIRCLE",
            "5", f"{handle:X}",
            "100", "AcDbEntity",
            "8", "0",
            "100", "AcDbCircle",
            "10", f"{cx:.6f}",
            "20", f"{cy:.6f}",
            "30", "0",
            "40", f"{r:.6f}",
            "210", "0",
            "220", "0",
            "230", "1",
        ])
        handle += 1

    body = "\n".join(chunks[1:]) + "\n"
    out_path.write_text(prefix + body + suffix, encoding="utf-8")


# ---------------------------------------------------------------------------
# Verification & Visual Preview Plot
# ---------------------------------------------------------------------------
def verify_and_plot_dxf(ax, dxf_path: Path, title: str, color: str) -> Tuple[float, float]:
    parsed = parse_dxf_entities(dxf_path)
    pls, circs = parsed["polylines"], parsed["circles"]
    assert len(pls) >= 1, f"{dxf_path.name}: no LWPOLYLINE found"
    for pl in pls:
        assert pl["closed"], f"{dxf_path.name}: found open LWPOLYLINE!"

    x0, y0, x1, y1 = shape_bounds(pls, circs)
    assert x0 >= -1e-4 and y0 >= -1e-4, f"{dxf_path.name}: negative coords ({x0:.3f}, {y0:.3f})"

    # Check pairwise polyline non-overlap (disjoint AABBs among outer loops)
    boxes = []
    for pl in pls:
        pts = eval_polyline_points(pl["verts"], pl["closed"])
        ax.plot(pts[:, 0], pts[:, 1], color=color, lw=1.6)
        boxes.append((pts[:, 0].min(), pts[:, 1].min(), pts[:, 0].max(), pts[:, 1].max()))

    for i in range(len(boxes)):
        for j in range(i + 1, len(boxes)):
            ovx = min(boxes[i][2], boxes[j][2]) - max(boxes[i][0], boxes[j][0])
            ovy = min(boxes[i][3], boxes[j][3]) - max(boxes[i][1], boxes[j][1])
            assert not (ovx > 1e-4 and ovy > 1e-4), f"{dxf_path.name}: overlapping contours!"

    ang = np.linspace(0, 2.0 * math.pi, 65)
    for cx, cy, r in circs:
        ax.plot(cx + r * np.cos(ang), cy + r * np.sin(ang), color="#DC2626", lw=1.4)

    w, h = x1 - x0, y1 - y0
    ax.add_patch(Rectangle((x0, y0), w, h, facecolor="none", edgecolor="#94A3B8", ls="--", lw=0.8))
    ax.set_xlim(-6, x1 + 8)
    ax.set_ylim(-8, y1 + 8)
    ax.set_aspect("equal")
    ax.grid(True, color="#E2E8F0", lw=0.6)
    ax.set_xlabel("X (mm)", fontsize=9)
    ax.set_ylabel("Y (mm)", fontsize=9)
    ax.set_title(f"{title}\nSheet Extents: {w:.2f} x {h:.2f} mm | {len(pls)} loops, {len(circs)} holes",
                 fontsize=10, fontweight="bold", color="#1B2A4A")
    return w, h


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    ref_dxf = V60_DXF_DIR / "Case_Top_Window_2mm_v6.0.dxf"
    prefix, suffix = _extract_dxf_boilerplate(ref_dxf)

    # Verify $INSUNITS = 4 (mm) in header
    assert "$INSUNITS\n70\n4" in prefix.replace("\r\n", "\n"), "Expected millimeter units ($INSUNITS=4)"

    # 1. Parse Case_Top_Window_2mm (from v6.0 DXF — unchanged gearbox window)
    ct_raw = parse_dxf_entities(ref_dxf)
    assert len(ct_raw["polylines"]) == 1 and len(ct_raw["circles"]) == 3
    ct_b = shape_bounds(ct_raw["polylines"], ct_raw["circles"])
    ct_pls, ct_circs = shift_shape(ct_raw["polylines"], ct_raw["circles"], -ct_b[0], -ct_b[1])
    ct_w, ct_h = ct_b[2] - ct_b[0], ct_b[3] - ct_b[1]

    # 2. Parse Channel_Lid_2mm (1x from v6.0 DXF LINES -> single closed LWPOLYLINE)
    cl_raw = parse_dxf_entities(V60_DXF_DIR / "Channel_Lid_2mm_v6.0.dxf")
    cl_loop = chain_lines_to_loop(cl_raw["lines"])
    cl_pls0 = [{"verts": cl_loop, "closed": True}]
    cl_b = shape_bounds(cl_pls0, [])
    cl_pls, _ = shift_shape(cl_pls0, [], -cl_b[0], -cl_b[1])
    cl_w, cl_h = cl_b[2] - cl_b[0], cl_b[3] - cl_b[1]

    # 3. Extract Fairing_Base_Window_3mm_v6.1 directly from v6.1 STL (flat Y=0.0 face)
    fb_loop = extract_stl_flat_loop(PARTS_DIR / "Fairing_Base_Window_3mm_v6.1.stl", flat_axis=1, flat_val=0.0)
    fb_pls0 = [{"verts": fb_loop, "closed": True}]
    fb_b = shape_bounds(fb_pls0, [])
    fb_pls, _ = shift_shape(fb_pls0, [], -fb_b[0], -fb_b[1])
    fb_w, fb_h = fb_b[2] - fb_b[0], fb_b[3] - fb_b[1]

    # Individual DXFs
    write_ac1014_dxf(OUT_DIR / "Case_Top_Window_2mm_v6.1.dxf", prefix, suffix, ct_pls, ct_circs)
    write_ac1014_dxf(OUT_DIR / "Channel_Lid_2mm_v6.1.dxf", prefix, suffix, cl_pls, [])
    write_ac1014_dxf(OUT_DIR / "Fairing_Base_Window_3mm_v6.1.dxf", prefix, suffix, fb_pls, [])

    # Combined 2 mm Acrylic Sheet: Case_Top_Window (bottom) + 2x Channel_Lid (stacked above with 8 mm gap)
    gap = 8.0
    lid1_pls, _ = shift_shape(cl_pls, [], 0.0, ct_h + gap)
    lid2_pls, _ = shift_shape(cl_pls, [], 0.0, ct_h + gap + cl_h + gap)
    sheet2_dxf = OUT_DIR / "2mm_Acrylic_Sheet_v6.1.dxf"
    write_ac1014_dxf(sheet2_dxf, prefix, suffix, ct_pls + lid1_pls + lid2_pls, ct_circs)

    # Combined 3 mm Acrylic Sheet: 1x Fairing_Base_Window_3mm_v6.1
    sheet3_dxf = OUT_DIR / "3mm_Acrylic_Sheet_v6.1.dxf"
    write_ac1014_dxf(sheet3_dxf, prefix, suffix, fb_pls, [])

    # Read back, assert, and render verification PNG
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 6.0), dpi=150, facecolor="white")
    s2w, s2h = verify_and_plot_dxf(
        axes[0], sheet2_dxf,
        "2mm_Acrylic_Sheet_v6.1.dxf (2 mm Clear Acrylic)\n1x Case_Top_Window + 2x Channel_Lid",
        "#2563EB",
    )
    axes[0].text(ct_w * 0.5, ct_h * 0.5, f"Case_Top_Window\n{ct_w:.2f} x {ct_h:.2f} mm\n(3x Ø8.05 mm)",
                 ha="center", va="center", fontsize=8, fontweight="bold", color="#1B2A4A")
    axes[0].text(cl_w * 0.5, ct_h + gap + cl_h * 0.5, f"Channel_Lid_1 ({cl_w:.1f} x {cl_h:.1f})",
                 ha="center", va="center", fontsize=7.5, fontweight="bold", color="#1B2A4A")
    axes[0].text(cl_w * 0.5, ct_h + gap + cl_h + gap + cl_h * 0.5, f"Channel_Lid_2 ({cl_w:.1f} x {cl_h:.1f})",
                 ha="center", va="center", fontsize=7.5, fontweight="bold", color="#1B2A4A")

    s3w, s3h = verify_and_plot_dxf(
        axes[1], sheet3_dxf,
        "3mm_Acrylic_Sheet_v6.1.dxf (3 mm Clear Acrylic)\n1x Fairing_Base_Window_3mm_v6.1",
        "#0D9488",
    )
    axes[1].text(fb_w * 0.5, fb_h * 0.45,
                 f"Fairing_Base_Window_3mm_v6.1\n{fb_w:.2f} x {fb_h:.2f} mm\n(R=4.25 mm Dial U-Notch)",
                 ha="center", va="center", fontsize=8, fontweight="bold", color="#1B2A4A")

    fig.suptitle("Burrowing Robot v6.1 — Laser-Cut Clear Acrylic DXF Sheets (Units: mm, 1:1 Scale)",
                 fontsize=12.5, fontweight="bold", color="#1B2A4A")
    fig.tight_layout(rect=[0, 0, 1, 0.93])
    out_png = OUT_DIR / "v6_1_laser_cut_preview.png"
    fig.savefig(out_png, dpi=150)
    plt.close(fig)

    if ART_DIR.exists():
        (ART_DIR / "v6_1_laser_cut_preview.png").write_bytes(out_png.read_bytes())

    print("=== Generated v6.1 Laser-Cut Clear Acrylic DXFs (AC1014, $INSUNITS=4 mm) ===")
    print(f"  Case_Top_Window_2mm_v6.1.dxf      : {ct_w:.2f} x {ct_h:.2f} mm (+ 3x R=4.025 mm holes)")
    print(f"  Channel_Lid_2mm_v6.1.dxf          : {cl_w:.2f} x {cl_h:.2f} mm (20-vertex closed loop)")
    print(f"  Fairing_Base_Window_3mm_v6.1.dxf  : {fb_w:.2f} x {fb_h:.2f} mm (66-vertex closed loop w/ R=4.25 mm notch)")
    print(f"  2mm_Acrylic_Sheet_v6.1.dxf        : {s2w:.2f} x {s2h:.2f} mm (1x Case_Top_Window + 2x Channel_Lid)")
    print(f"  3mm_Acrylic_Sheet_v6.1.dxf        : {s3w:.2f} x {s3h:.2f} mm (1x Fairing_Base_Window_3mm_v6.1)")


if __name__ == "__main__":
    main()
