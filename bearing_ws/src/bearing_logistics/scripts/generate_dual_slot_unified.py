#!/usr/bin/env python3
"""Generate ONE-PIECE unified SLOT_A + SLOT_B low-profile tray docking frame.

Matched EXACTLY to BEARING_TABLE_MAT_1to1_A4_6PAGES.pdf & real_cell_template.yaml:
  - SLOT_A center: (+45.0, +95.0) mm  -> local (0.0, -70.0) mm
  - SLOT_B center: (+45.0, +235.0) mm -> local (0.0, +70.0) mm  (pitch = 140.000 mm EXACT!)
  - Frame center:  (+45.0, +165.0) mm
  - Left edge (-X): world x = -20.0 mm (FLUSH with table L-cutout edge WALL x=-20!)
  - Outer envelope: 130.0 x 238.0 x 6.0 mm (fits 256x256 Bambu bed: 63mm X / 9mm Y margin!)
  - Hollow center window: 119.0 x 40.0 mm (eliminates solid slab -> saves filament & print time!)
  - Exact +0.40 mm/side snug seating for SO-101 repeatability (~0.25 mm real after PLA shrinkage)
  - Open bottom (Z = 0.0 mm): tray rests straight on printed mat (zero Z-height change!)
  - 0.5 x 45° bottom inner elephant's-foot relief + 0.6 x 45° top catch funnel (±4.3 mm capture)

Exact watertight genus-3 solid (Euler V - E + F = -4), built analytically from 3 stacked
Y-bands sharing identical seam vertices (zero boolean artifacts, continuous perimeter speed!).

Outputs:
  - meshes/print_bambu/06_table_dual_slot_unified_v1_mm.stl
  - meshes/print_bambu/06_table_dual_slot_unified_v1.3mf
"""

from __future__ import annotations

from collections import Counter
import json
from math import pi
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

PKG_ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = PKG_ROOT / "meshes" / "print_bambu"

# Outer unified envelope (mm, centered at world (+45, +165))
FRAME_W = 130.0      # world X in [-20.0, +110.0] (left edge flush with WALL x=-20!)
FRAME_D = 238.0      # world Y in [+46.0, +284.0] (21mm clear from ArUco ID=0)
FRAME_R = 5.0
TOTAL_H = 6.0        # ultra low profile for minimum print time (21 layers @ 0.28mm)

# Slot centers relative to frame center (+45, +165)
SLOT_PITCH_Y = 140.0
SLOT_A_CY = -SLOT_PITCH_Y / 2.0  # -70.0 mm
SLOT_B_CY = +SLOT_PITCH_Y / 2.0  # +70.0 mm
BAND_Y_SPLIT = 22.25             # horizontal seam dividing solid bridges cleanly

# Mating dimensions matching generate_suction_tray.py (01_suction_tray_v2)
TRAY_OUTER_W, TRAY_OUTER_D, TRAY_OUTER_R = 125.0, 90.0, 5.0
TRAY_PLUG_W, TRAY_PLUG_D, TRAY_PLUG_R = 118.4, 83.4, 3.5
CLEARANCE_SIDE = 0.40
ELEPHANT_RELIEF = 0.50
FUNNEL_H = 0.60                  # Z = 5.4 .. 6.0 mm -> mouth 127.0 x 92.0 mm (±4.3mm capture)

# Hollow middle window (saves weight & print time)
MID_WIN_W, MID_WIN_D, MID_WIN_R = 119.0, 40.0, 4.0

# Hole Z stations (bottom -> top)
SLOT_STATIONS: list[tuple[float, float, float, float]] = [
    (0.0, TRAY_PLUG_W + 2 * (CLEARANCE_SIDE + ELEPHANT_RELIEF), TRAY_PLUG_D + 2 * (CLEARANCE_SIDE + ELEPHANT_RELIEF), TRAY_PLUG_R + CLEARANCE_SIDE + ELEPHANT_RELIEF),
    (ELEPHANT_RELIEF, TRAY_PLUG_W + 2 * CLEARANCE_SIDE, TRAY_PLUG_D + 2 * CLEARANCE_SIDE, TRAY_PLUG_R + CLEARANCE_SIDE),
    (2.0, TRAY_PLUG_W + 2 * CLEARANCE_SIDE, TRAY_PLUG_D + 2 * CLEARANCE_SIDE, TRAY_PLUG_R + CLEARANCE_SIDE),
    (5.3, TRAY_OUTER_W + 2 * CLEARANCE_SIDE, TRAY_OUTER_D + 2 * CLEARANCE_SIDE, TRAY_OUTER_R + CLEARANCE_SIDE),
    (TOTAL_H - FUNNEL_H, TRAY_OUTER_W + 2 * CLEARANCE_SIDE, TRAY_OUTER_D + 2 * CLEARANCE_SIDE, TRAY_OUTER_R + CLEARANCE_SIDE),
    (TOTAL_H, TRAY_OUTER_W + 2 * (CLEARANCE_SIDE + FUNNEL_H), TRAY_OUTER_D + 2 * (CLEARANCE_SIDE + FUNNEL_H), TRAY_OUTER_R + CLEARANCE_SIDE + FUNNEL_H),
]


def _band_loop_ccw(x0: float, x1: float, y0: float, y1: float, r_bot: float, r_top: float,
                   n_arc: int = 8, n_edge: int = 8) -> np.ndarray:
    """Exact CCW perimeter of a band rectangle with optional bottom/top corner rounding.
    Strictly 4*n_edge + 4*n_arc = constant vertex count so inner & outer loops match 1:1!
    If r_bot==0 (shared seam edge) or r_top==0, produces collinear edge segments."""
    pts: list[tuple[float, float]] = []

    def add_seg(p0, p1, k):
        for t in np.linspace(0.0, 1.0, k, endpoint=False):
            pts.append((p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])))

    def add_corner(cx, cy, r, a0, a1, p_sharp, k):
        if r > 0.0:
            for a in np.linspace(a0, a1, k, endpoint=False):
                pts.append((cx + r * np.cos(a), cy + r * np.sin(a)))
        else:
            # Split sharp corner evenly on incoming & outgoing straight segments?
            # Simpler: put k/2 points leading to corner, then corner, then k/2 points away?
            # Better: caller places sharp vertices directly using r=0 corner at (p_sharp)
            raise RuntimeError("Use _rounded_rect_loop for rounded outer/inner loops")

    raise NotImplementedError


def _sample_ccw_rect(w: float, d: float, r: float, cy: float, n_side: int = 8, n_arc: int = 8) -> np.ndarray:
    """Uniform CCW loop centered at (0, cy) starting at right-midpoint (+w/2, cy).
    Total vertices = 4 * (n_arc + n_side) = 64."""
    hx, hy = w / 2.0, d / 2.0
    pts: list[tuple[float, float]] = []
    # Trace from right-mid (+hx, 0) -> TR arc -> top -> TL arc -> left -> BL arc -> bot -> BR arc -> right-mid
    def line(x0, y0, x1, y1, k):
        for t in np.linspace(0.0, 1.0, k, endpoint=False):
            pts.append((x0 + t * (x1 - x0), cy + y0 + t * (y1 - y0)))
    def arc(cx, cy_c, a0, a1, k):
        for a in np.linspace(a0, a1, k, endpoint=False):
            pts.append((cx + r * np.cos(a), cy + cy_c + r * np.sin(a)))

    half_s = n_side // 2
    line(hx, 0.0, hx, hy - r, half_s)
    arc(hx - r, hy - r, 0.0, pi / 2.0, n_arc)
    line(hx - r, hy, -hx + r, hy, n_side)
    arc(-hx + r, hy - r, pi / 2.0, pi, n_arc)
    line(-hx, hy - r, -hx, -hy + r, n_side)
    arc(-hx + r, -hy + r, pi, 1.5 * pi, n_arc)
    line(-hx + r, -hy, hx - r, -hy, n_side)
    arc(hx - r, -hy + r, 1.5 * pi, 2.0 * pi, n_arc)
    line(hx, -hy + r, hx, 0.0, half_s)
    return np.asarray(pts, dtype=np.float64)


def _sample_band_outer_ccw(y0: float, y1: float, round_bot: bool, round_top: bool,
                           n_side: int = 8, n_arc: int = 8) -> np.ndarray:
    """Uniform CCW band outer boundary matching _sample_ccw_rect vertex count & ordering!
    Starts at right-midpoint (+FRAME_W/2, (y0+y1)/2). Exact shared seam edges at y0 / y1."""
    hx = FRAME_W / 2.0
    ym = 0.5 * (y0 + y1)
    rb = FRAME_R if round_bot else 0.0
    rt = FRAME_R if round_top else 0.0
    pts: list[tuple[float, float]] = []

    def line(x_a, y_a, x_b, y_b, k):
        for t in np.linspace(0.0, 1.0, k, endpoint=False):
            pts.append((x_a + t * (x_b - x_a), y_a + t * (y_b - y_a)))

    def arc(cx, cy_c, r, a0, a1, k):
        for a in np.linspace(a0, a1, k, endpoint=False):
            pts.append((cx + r * np.cos(a), cy_c + r * np.sin(a)))

    half_s = n_side // 2
    # Right-upper
    line(hx, ym, hx, y1 - rt, half_s)
    # TR corner
    if rt > 0:
        arc(hx - rt, y1 - rt, rt, 0.0, pi / 2.0, n_arc)
    else:
        line(hx, y1, hx - 12.0, y1, n_arc)  # exact split on shared flat seam
    # Top edge (note: if unrounded, still matches exact matching seam samples from neighbor!)
    top_x_r = hx - (rt if rt > 0 else 12.0)
    top_x_l = -hx + (rt if rt > 0 else 12.0)
    line(top_x_r, y1, top_x_l, y1, n_side)
    # TL corner
    if rt > 0:
        arc(-hx + rt, y1 - rt, rt, pi / 2.0, pi, n_arc)
    else:
        line(-hx + 12.0, y1, -hx, y1, n_arc)
    # Left edge
    line(-hx, y1 - rt, -hx, y0 + rb, n_side)
    # BL corner
    if rb > 0:
        arc(-hx + rb, y0 + rb, rb, pi, 1.5 * pi, n_arc)
    else:
        line(-hx, y0, -hx + 12.0, y0, n_arc)
    # Bottom edge
    bot_x_l = -hx + (rb if rb > 0 else 12.0)
    bot_x_r = hx - (rb if rb > 0 else 12.0)
    line(bot_x_l, y0, bot_x_r, y0, n_side)
    # BR corner
    if rb > 0:
        arc(hx - rb, y0 + rb, rb, 1.5 * pi, 2.0 * pi, n_arc)
    else:
        line(hx - 12.0, y0, hx, y0, n_arc)
    # Right-lower
    line(hx, y0 + rb, hx, ym, half_s)
    return np.asarray(pts, dtype=np.float64)


def _quad_strip(r0: np.ndarray, r1: np.ndarray, z0: float, z1: float, flip: bool = False) -> list:
    n = len(r0)
    tris = []
    for i in range(n):
        j = (i + 1) % n
        a = (r0[i, 0], r0[i, 1], z0)
        b = (r0[j, 0], r0[j, 1], z0)
        c = (r1[j, 0], r1[j, 1], z1)
        d = (r1[i, 0], r1[i, 1], z1)
        if flip:
            tris.extend([(a, c, b), (a, d, c)])
        else:
            tris.extend([(a, b, c), (a, c, d)])
    return tris


def _ring_cap(outer: np.ndarray, inner: np.ndarray, z: float, up: bool = True) -> list:
    n = len(outer)
    tris = []
    for i in range(n):
        j = (i + 1) % n
        a = (outer[i, 0], outer[i, 1], z)
        b = (outer[j, 0], outer[j, 1], z)
        c = (inner[j, 0], inner[j, 1], z)
        d = (inner[i, 0], inner[i, 1], z)
        if up:
            tris.extend([(a, b, c), (a, c, d)])
        else:
            tris.extend([(a, c, b), (a, d, c)])
    return tris


def _outer_side_wall_only(y0: float, y1: float, round_bot: bool, round_top: bool,
                          outer_loop: np.ndarray, z0: float, z1: float) -> list:
    """Emit vertical outer side faces, skipping internal shared horizontal seams at y0/y1!"""
    n = len(outer_loop)
    tris = []
    for i in range(n):
        j = (i + 1) % n
        p0, p1 = outer_loop[i], outer_loop[j]
        # Skip flat seam edges shared between adjacent bands
        if (not round_bot) and abs(p0[1] - y0) < 1e-6 and abs(p1[1] - y0) < 1e-6:
            continue
        if (not round_top) and abs(p0[1] - y1) < 1e-6 and abs(p1[1] - y1) < 1e-6:
            continue
        a = (p0[0], p0[1], z0)
        b = (p1[0], p1[1], z0)
        c = (p1[0], p1[1], z1)
        d = (p0[0], p0[1], z1)
        tris.extend([(a, b, c), (a, c, d)])
    return tris


def build_dual_slot_unified_mm(n_side: int = 12, n_arc: int = 10) -> np.ndarray:
    tris = []
    hy = FRAME_D / 2.0  # 119.0

    # Band 1: SLOT_A (y in [-119.0, -22.25]), hole centered at (0, -70.0)
    b1_outer = _sample_band_outer_ccw(-hy, -BAND_Y_SPLIT, True, False, n_side, n_arc)
    b1_in_bot = _sample_ccw_rect(SLOT_STATIONS[0][1], SLOT_STATIONS[0][2], SLOT_STATIONS[0][3], SLOT_A_CY, n_side, n_arc)
    b1_in_top = _sample_ccw_rect(SLOT_STATIONS[-1][1], SLOT_STATIONS[-1][2], SLOT_STATIONS[-1][3], SLOT_A_CY, n_side, n_arc)
    tris.extend(_outer_side_wall_only(-hy, -BAND_Y_SPLIT, True, False, b1_outer, 0.0, TOTAL_H))
    tris.extend(_ring_cap(b1_outer, b1_in_bot, 0.0, up=False))
    tris.extend(_ring_cap(b1_outer, b1_in_top, TOTAL_H, up=True))
    for k in range(len(SLOT_STATIONS) - 1):
        z0, w0, d0, r0 = SLOT_STATIONS[k]
        z1, w1, d1, r1 = SLOT_STATIONS[k + 1]
        l0 = _sample_ccw_rect(w0, d0, r0, SLOT_A_CY, n_side, n_arc)
        l1 = _sample_ccw_rect(w1, d1, r1, SLOT_A_CY, n_side, n_arc)
        tris.extend(_quad_strip(l0, l1, z0, z1, flip=True))

    # Band 2: MIDDLE_WINDOW (y in [-22.25, +22.25]), straight hollow cutout 119 x 40 mm
    b2_outer = _sample_band_outer_ccw(-BAND_Y_SPLIT, +BAND_Y_SPLIT, False, False, n_side, n_arc)
    b2_in = _sample_ccw_rect(MID_WIN_W, MID_WIN_D, MID_WIN_R, 0.0, n_side, n_arc)
    tris.extend(_outer_side_wall_only(-BAND_Y_SPLIT, +BAND_Y_SPLIT, False, False, b2_outer, 0.0, TOTAL_H))
    tris.extend(_ring_cap(b2_outer, b2_in, 0.0, up=False))
    tris.extend(_ring_cap(b2_outer, b2_in, TOTAL_H, up=True))
    tris.extend(_quad_strip(b2_in, b2_in, 0.0, TOTAL_H, flip=True))

    # Band 3: SLOT_B (y in [+22.25, +119.0]), hole centered at (0, +70.0)
    b3_outer = _sample_band_outer_ccw(+BAND_Y_SPLIT, +hy, False, True, n_side, n_arc)
    b3_in_bot = _sample_ccw_rect(SLOT_STATIONS[0][1], SLOT_STATIONS[0][2], SLOT_STATIONS[0][3], SLOT_B_CY, n_side, n_arc)
    b3_in_top = _sample_ccw_rect(SLOT_STATIONS[-1][1], SLOT_STATIONS[-1][2], SLOT_STATIONS[-1][3], SLOT_B_CY, n_side, n_arc)
    tris.extend(_outer_side_wall_only(+BAND_Y_SPLIT, +hy, False, True, b3_outer, 0.0, TOTAL_H))
    tris.extend(_ring_cap(b3_outer, b3_in_bot, 0.0, up=False))
    tris.extend(_ring_cap(b3_outer, b3_in_top, TOTAL_H, up=True))
    for k in range(len(SLOT_STATIONS) - 1):
        z0, w0, d0, r0 = SLOT_STATIONS[k]
        z1, w1, d1, r1 = SLOT_STATIONS[k + 1]
        l0 = _sample_ccw_rect(w0, d0, r0, SLOT_B_CY, n_side, n_arc)
        l1 = _sample_ccw_rect(w1, d1, r1, SLOT_B_CY, n_side, n_arc)
        tris.extend(_quad_strip(l0, l1, z0, z1, flip=True))

    return np.asarray(tris, dtype=np.float64)


def check_mesh_mm(faces: np.ndarray, name: str, expected_euler: int = -4) -> dict[str, object]:
    a, b, c = faces.transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    norms = np.linalg.norm(normals, axis=1)
    if not np.isfinite(faces).all() or np.any(norms <= 1e-12):
        raise ValueError(f"{name}: degenerate or non-finite triangle (min_norm={norms.min()})")
    vol_cm3 = float((a * normals).sum() / 6.0) / 1000.0
    if vol_cm3 <= 0:
        raise ValueError(f"{name}: non-positive volume {vol_cm3}")

    verts, idx = np.unique(np.round(faces, 4).reshape(-1, 3), axis=0, return_inverse=True)
    tris = idx.reshape(-1, 3)
    edges = Counter((int(p), int(q)) for tri in tris for p, q in zip(tri, tri[[1, 2, 0]]))
    bad = [e for e, cnt in edges.items() if cnt != 1 or edges[(e[1], e[0])] != 1]
    if bad:
        raise ValueError(f"{name}: {len(bad)} non-manifold/open edges (sample={bad[:5]})")
    euler = len(verts) - (len(edges) // 2) + len(faces)
    if euler != expected_euler:
        raise ValueError(f"{name}: Euler={euler} (expected {expected_euler})")

    mins, maxs = verts.min(axis=0), verts.max(axis=0)
    nz = (normals / norms[:, None])[:, 2]
    sloped_down = nz[(nz < -1e-4) & (nz > -0.99)]
    max_overhang = float(np.degrees(np.arcsin(np.abs(sloped_down).max()))) if len(sloped_down) else 0.0
    areas = 0.5 * norms
    bot_area = float(areas[(nz < -0.99) & (a[:, 2] < 0.01)].sum())

    return {
        "name": name,
        "tris": int(len(faces)),
        "verts": int(len(verts)),
        "euler": int(euler),
        "genus": int((2 - euler) // 2),
        "size_mm": [round(float(x), 2) for x in (maxs - mins)],
        "min_z_mm": round(float(mins[2]), 4),
        "vol_cm3": round(vol_cm3, 2),
        "est_pla_fast_g": round(vol_cm3 * 1.24 * 0.72, 1),
        "bot_tape_area_mm2": round(bot_area, 0),
        "max_downward_overhang_deg": round(max_overhang, 2),
    }


def write_binary_stl_mm(path: Path, faces_mm: np.ndarray, header: str) -> None:
    tris = np.float32(faces_mm)
    a, b, c = tris.transpose(1, 0, 2)
    nrms = np.cross(b - a, c - a)
    nrms = nrms / np.linalg.norm(nrms, axis=1)[:, None]
    with path.open("wb") as fp:
        fp.write(struct.pack("<80sI", header.encode("ascii")[:80], len(tris)))
        for nrm, tri in zip(nrms, tris):
            fp.write(struct.pack("<12fH", *nrm, *tri.flatten(), 0))


def write_3mf(path: Path, name: str, faces_mm: np.ndarray, tx: float = 128.0, ty: float = 128.0) -> None:
    model = ET.Element(
        "model",
        unit="millimeter",
        xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02",
    )
    resources = ET.SubElement(model, "resources")
    build = ET.SubElement(model, "build")
    verts, idx = np.unique(np.round(faces_mm, 4).reshape(-1, 3), axis=0, return_inverse=True)
    obj = ET.SubElement(resources, "object", id="1", type="model", name=name)
    mesh = ET.SubElement(obj, "mesh")
    pts_el = ET.SubElement(mesh, "vertices")
    for x, y, z in verts:
        ET.SubElement(pts_el, "vertex", x=f"{x:.4f}", y=f"{y:.4f}", z=f"{z:.4f}")
    tris_el = ET.SubElement(mesh, "triangles")
    for i, j, k in idx.reshape(-1, 3):
        ET.SubElement(tris_el, "triangle", v1=str(int(i)), v2=str(int(j)), v3=str(int(k)))
    ET.SubElement(build, "item", objectid="1", transform=f"1 0 0 0 1 0 0 0 1 {tx:.4f} {ty:.4f} 0.0000")

    with ZipFile(path, "w", compression=ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", """<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>""")
        zf.writestr("_rels/.rels", """<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
<Relationship Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" Target="/3D/3dmodel.model"/>
</Relationships>""")
        zf.writestr("3D/3dmodel.model", ET.tostring(model, encoding="utf-8", xml_declaration=True))


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    faces = build_dual_slot_unified_mm(n_side=12, n_arc=10)
    info = check_mesh_mm(faces, "06_table_dual_slot_unified_v1", expected_euler=-4)

    # Verify bed bounds centered at (128, 128) on 256x256 mm bed
    pts = faces.reshape(-1, 3) + np.array([128.0, 128.0, 0.0])
    mn, mx = pts.min(0), pts.max(0)
    assert mn[0] >= 5 and mn[1] >= 5 and mx[0] <= 251 and mx[1] <= 251, f"Bed margin fail: {mn}..{mx}"

    write_binary_stl_mm(OUT_DIR / "06_table_dual_slot_unified_v1_mm.stl", faces, "06_table_dual_slot_unified_v1 (Bambu mm)")
    write_3mf(OUT_DIR / "06_table_dual_slot_unified_v1.3mf", "06_table_dual_slot_unified_v1", faces, tx=128.0, ty=128.0)

    print(json.dumps({"mesh": info, "bed_min_mm": [round(float(x), 1) for x in mn[:2]], "bed_max_mm": [round(float(x), 1) for x in mx[:2]]}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
