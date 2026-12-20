#!/usr/bin/env python3
"""Generate Part B Stackable Vacuum-Suction 6-Pocket Bearing Tray v2 (STL mm/m + 3MF).

Changes from v1 based on stacking & suction alignment feedback:
  1. Suction pad aligned flush with pocket bearing-entry plane:
     Central Ø25.2 -> Ø24.0 mm flat airtight pad sits at Z = 18.0 mm (same Z as pocket rims),
     replacing v1's tall 30 mm tower.
  2. Self-centering, zero-support stackable base & rim (prints flat with no supports):
     - Bottom guide plug (Z = 0.0..2.0 mm): 118.4 x 83.4 mm (R=3.5 mm), bottom 0.6 x 45° lead-in
     - Self-centering 45° flare (Z = 2.0..5.3 mm): widens smoothly to 125.0 x 90.0 mm (R=5.0 mm)
     - Main outer stacking wall (Z = 5.3..22.5 mm): 125.0 x 90.0 mm outer,
       120.4 x 85.4 mm inner cavity (wall 2.3 mm), top 1.0 x 45° chamfered mating funnel
     - Stacking pitch = 20.0 mm: Tray N+1 drops cleanly 2.5 mm into Tray N and rests on
       Tray N's 45° top rim funnel with ZERO weight/contact on bearings (2.0 mm clear gap above
       flush 608ZZ bearings at Z = 18.0 mm) and self-releases vertically on suction lift.
  3. 6-pocket layout (3x2): X = -35.0, 0.0, +35.0 | Y = -27.0, +27.0 mm
     - Pocket bore Ø23.0 mm (+1.0 mm for 608ZZ Ø22.0), wall 1.8 mm (outer Ø26.6 mm)
     - Seat Z = 11.0 mm, rim Z = 18.0 mm (608ZZ 7.0 mm sits flush at Z = 18.0 mm)
     - ±X SO-101 jaw relief U-slot: 12.0 mm wide, floor Z = 7.5 mm, inner stop X = ±8.5 mm
     - Bottom through-bore Ø13.0 mm for lightweighting & manual push-out
  4. Waffle Pi Z=200 mm deck compatibility:
     125.0 x 90.0 mm outer body fits existing 128 x 93 mm deck (waffle_pi_tray_deck_m3_v2.stl),
     engaging Z = 5.3..12.0 mm (6.7 mm vertical side engagement).
"""

from __future__ import annotations

import argparse
from collections import Counter
import json
from math import asin, cos, pi, sin, sqrt
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import cv2
import numpy as np

# Outer & stacking dimensions (meters)
OUTER_W_M = 0.1250
OUTER_D_M = 0.0900
OUTER_R_CORNER_M = 0.0050

# Bottom nesting plug (drops inside the tray below)
PLUG_W_M = 0.1184          # +1.0 mm/side clearance inside INNER_CAV_W_M (120.4 mm)
PLUG_D_M = 0.0834          # +1.0 mm/side clearance inside INNER_CAV_D_M (85.4 mm)
PLUG_R_CORNER_M = 0.0035
PLUG_CHAMFER_M = 0.0006    # Bottom 0.6 x 45° lead-in chamfer at Z=0
PLUG_TOP_Z_M = 0.0020      # End of straight vertical guide plug

# 45° flare from plug (118.4 x 83.4) to full outer body (125.0 x 90.0):
# Δ_side = (125.0 - 118.4) / 2 = 3.3 mm -> exact 45° rise over 3.3 mm Z!
FLARE_TOP_Z_M = PLUG_TOP_Z_M + (OUTER_W_M - PLUG_W_M) / 2.0  # 0.0053 m (5.3 mm)
FLOOR_TOP_Z_M = 0.0055     # Interior cavity floor (5.5 mm solid bottom deck)

# Top perimeter stacking wall
INNER_CAV_W_M = 0.1204     # 2.3 mm wall thickness around perimeter
INNER_CAV_D_M = 0.0854
INNER_R_CORNER_M = 0.0040
RIM_TOP_Z_M = 0.0225       # Outer rim top (4.5 mm above pocket/suction plane)
RIM_FUNNEL_M = 0.0010      # 1.0 x 45° chamfer on inner top edge (self-centering funnel)

# 6-pocket grid (3 x 2)
COL_PITCH_M = 0.0350       # X = -35.0, 0.0, +35.0 mm
ROW_PITCH_M = 0.0540       # Y = -27.0, +27.0 mm

INNER_R_M = 0.0115         # Ø23.0 mm pocket bore
WALL_M = 0.0018            # 1.8 mm wall -> outer Ø26.6 mm (R = 13.3 mm)
POCKET_OUTER_R_M = INNER_R_M + WALL_M
THROUGH_R_M = 0.0065       # Ø13.0 mm bottom bore
POCKET_TOP_Z_M = 0.0180    # Bearing entry rim Z = 18.0 mm
SEAT_Z_M = 0.0110          # 7.0 mm pocket depth -> 608ZZ sits flush at Z = 18.0 mm
POCKET_BEVEL_M = 0.0010    # 1.0 x 45° bearing lead-in chamfer

SLOT_W_M = 0.0120          # SO-101 ±X jaw relief width
SLOT_H_M = 0.0105          # Groove floor Z = 7.5 mm (2.0 mm above floor deck)
GROOVE_Z_M = POCKET_TOP_Z_M - SLOT_H_M
SLOT_X_M = 0.0085          # Retains bearing seat inside ±8.5 mm

# Central vacuum suction pad — FLUSH with pocket entry plane (Z = 18.0 mm)
BOSS_R_M = 0.0126          # Ø25.2 mm cylinder base
BOSS_TOP_Z_M = POCKET_TOP_Z_M  # Exact flush alignment: Z = 18.0 mm
BOSS_BEVEL_M = 0.0006      # 0.6 x 45° edge chamfer -> Ø24.0 mm flat airtight top face

# Analytical stacking pitch (Tray N+1 flare Z = 2.0 + Δ matches Tray N inner rim chamfer)
# At X_plug = 59.2 mm, flare reaches Tray N inner edge X = 60.2 mm (Δ = 1.0 mm) at Z_local = 3.0 mm.
# Tray N inner lip transitions to chamfer bottom at Z = RIM_TOP_Z_M - RIM_FUNNEL_M = 21.5 mm.
# Resting offset: Tray N+1 local Z=0 sits at Tray N Z = 21.5 - 3.0 = 18.5 mm?
# Wait: compute exact contact with upper outer edge of Tray N's chamfer (X = 61.2 mm at Z = 22.5 mm):
#   Tray N+1 flare reaches X = 61.2 mm (Δ = 2.0 mm) at Z_local = 4.0 mm.
#   Contact line runs along the full 1.0 mm 45° chamfer face!
#   Wait: Tray N+1 Z=0 sits at Z_stack = 21.5 - 3.0 = 18.5 mm — ONLY 0.5 mm above Z=18.0 mm!
#   To ensure a generous 2.0 mm gap above bearings (Z_stack = 20.0 mm), raise RIM_TOP_Z_M slightly
#   OR compute exact Z_stack from mating geometry below.
RIM_TOP_Z_M = 0.0240       # Raises inner funnel seat so Z_stack = 20.0 mm -> 2.0 mm bearing gap!
BEARING_608ZZ_H_M = 0.0070


def compute_stack_pitch_m() -> dict[str, float]:
    """Analytically compute exact 45° mating stack pitch and clearances (meters)."""
    # Tray N inner funnel spans:
    #   r_inner_bot = INNER_CAV_W_M / 2 = 0.0602 at z = RIM_TOP_Z_M - RIM_FUNNEL_M = 0.0230
    #   r_inner_top = INNER_CAV_W_M / 2 + RIM_FUNNEL_M = 0.0612 at z = RIM_TOP_Z_M = 0.0240
    # Tray N+1 outer 45° flare spans:
    #   r_plug = PLUG_W_M / 2 = 0.0592 at z_local = PLUG_TOP_Z_M = 0.0020
    #   r_outer = OUTER_W_M / 2 = 0.0625 at z_local = FLARE_TOP_Z_M = 0.0053
    # Parallel 45° faces make full-face contact when:
    #   (r_inner_bot - z_bot) == (r_plug - z_plug + z_stack)
    z_bot = RIM_TOP_Z_M - RIM_FUNNEL_M
    z_stack = (INNER_CAV_W_M / 2.0 - z_bot) - (PLUG_W_M / 2.0 - PLUG_TOP_Z_M)
    # Wait: both slope outward at +1 mm/mm: r_N(z) = r_inner_bot + (z - z_bot)
    # r_{N+1}(z_loc) = r_plug + (z_loc - PLUG_TOP_Z_M)
    # Face contact happens when r_N(z_loc + z_stack) == r_{N+1}(z_loc):
    #   r_inner_bot + z_loc + z_stack - z_bot == r_plug + z_loc - PLUG_TOP_Z_M
    #   z_stack = z_bot - PLUG_TOP_Z_M - (r_inner_bot - r_plug)
    z_stack = z_bot - PLUG_TOP_Z_M - (INNER_CAV_W_M / 2.0 - PLUG_W_M / 2.0)
    bearing_top_z = SEAT_Z_M + BEARING_608ZZ_H_M
    return {
        "stack_pitch_mm": round(z_stack * 1000.0, 3),
        "bearing_clearance_mm": round((z_stack - bearing_top_z) * 1000.0, 3),
        "suction_clearance_mm": round((z_stack - BOSS_TOP_Z_M) * 1000.0, 3),
        "plug_engagement_mm": round((RIM_TOP_Z_M - z_stack) * 1000.0, 3),
        "two_stack_total_h_mm": round((z_stack + RIM_TOP_Z_M) * 1000.0, 3),
    }


def pocket_centers_m() -> list[tuple[float, float]]:
    return [
        ((i % 3 - 1) * COL_PITCH_M, (i // 3 - 0.5) * ROW_PITCH_M)
        for i in range(6)
    ]


def _rounded_rect(w: float, d: float, r: float, n_arc: int = 12) -> list[tuple[float, float]]:
    """CCW rounded rectangle centered at (0, 0) with unique vertices."""
    hx, hy = w / 2.0, d / 2.0
    pts: list[tuple[float, float]] = []
    for i, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
        for a in np.linspace(i * pi / 2.0, (i + 1) * pi / 2.0, n_arc + 1):
            p = (sx * (hx - r) + r * cos(a), sy * (hy - r) + r * sin(a))
            if not pts or abs(p[0] - pts[-1][0]) > 1e-9 or abs(p[1] - pts[-1][1]) > 1e-9:
                pts.append(p)
    if abs(pts[-1][0] - pts[0][0]) <= 1e-9 and abs(pts[-1][1] - pts[0][1]) <= 1e-9:
        pts.pop()
    return pts


def _ring(cx: float, cy: float, r: float, n: int = 96) -> list[tuple[float, float]]:
    return [(cx + r * cos(i * 2.0 * pi / n), cy + r * sin(i * 2.0 * pi / n)) for i in range(n)]


def _plane(
    boundary: list[tuple[float, float]],
    holes: list[list[tuple[float, float]]],
    z: float,
    down: bool = False,
):
    def key(pt: tuple[float, float]) -> tuple[int, int]:
        return (round(pt[0] * 1e6), round(pt[1] * 1e6))

    vertices = {key(p): (p[0], p[1], z) for loop in [boundary, *holes] for p in loop}
    outer, *inner = [np.int32([key(p) for p in loop]) for loop in [boundary, *holes]]
    sub = cv2.Subdiv2D((-1000000, -1000000, 2100000, 2100000))
    for pt_key in vertices:
        sub.insert(pt_key)
    for tri in sub.getTriangleList().reshape(-1, 3, 2):
        mean = (float(tri[:, 0].mean()), float(tri[:, 1].mean()))
        if cv2.pointPolygonTest(outer, mean, False) < 0:
            continue
        if any(cv2.pointPolygonTest(c, mean, False) >= 0 for c in inner):
            continue
        face = tuple(vertices[(round(v[0]), round(v[1]))] for v in tri)
        yield face[::-1] if down else face


def build_suction_tray_v2_faces() -> np.ndarray:
    """Build watertight triangle soup (N, 3, 3) in meters."""
    pts = pocket_centers_m()

    # Strict geometric clearance checks
    assert 0 < PLUG_CHAMFER_M < PLUG_TOP_Z_M < FLARE_TOP_Z_M <= FLOOR_TOP_Z_M < GROOVE_Z_M < SEAT_Z_M < POCKET_TOP_Z_M - POCKET_BEVEL_M
    assert POCKET_TOP_Z_M < RIM_TOP_Z_M - RIM_FUNNEL_M
    assert THROUGH_R_M < SLOT_X_M and (SLOT_X_M**2 + (SLOT_W_M / 2.0) ** 2) < INNER_R_M**2
    min_center_dist = min(sqrt(x * x + y * y) for x, y in pts)
    assert min_center_dist > BOSS_R_M + POCKET_OUTER_R_M + 0.0010, "Suction pad too close to middle pockets"
    assert max(abs(x) for x, _ in pts) + POCKET_OUTER_R_M < INNER_CAV_W_M / 2.0 - 0.0020, "Pocket X hits rim wall"
    assert max(abs(y) for _, y in pts) + POCKET_OUTER_R_M < INNER_CAV_D_M / 2.0 - 0.0020, "Pocket Y hits rim wall"
    # Verify bottom nesting plug contains all through-bores cleanly
    assert max(abs(x) for x, _ in pts) + THROUGH_R_M < (PLUG_W_M - 2 * PLUG_CHAMFER_M) / 2.0 - 0.0030
    assert max(abs(y) for _, y in pts) + THROUGH_R_M < (PLUG_D_M - 2 * PLUG_CHAMFER_M) / 2.0 - 0.0030

    stack_info = compute_stack_pitch_m()
    assert stack_info["bearing_clearance_mm"] >= 1.5, f"Insufficient stacking bearing gap: {stack_info}"
    assert stack_info["plug_engagement_mm"] >= 3.0, f"Insufficient stacking engagement: {stack_info}"

    faces: list[tuple[tuple[float, float, float], ...]] = []

    def quad(a, b, c, d):
        faces.extend([(a, b, c), (a, c, d)])

    def strip(low, high, closed: bool = True):
        for i in range(0 if closed else 1, len(low)):
            quad(low[i - 1], low[i], high[i], high[i - 1])

    def at(loop, z: float):
        return [(p[0], p[1], z) for p in loop]

    # 1. Outer shell profile (bottom lead-in plug -> 45° flare -> straight outer wall)
    plug_bot = _rounded_rect(PLUG_W_M - 2 * PLUG_CHAMFER_M, PLUG_D_M - 2 * PLUG_CHAMFER_M, PLUG_R_CORNER_M - PLUG_CHAMFER_M)
    plug_mid = _rounded_rect(PLUG_W_M, PLUG_D_M, PLUG_R_CORNER_M)
    outer = _rounded_rect(OUTER_W_M, OUTER_D_M, OUTER_R_CORNER_M)

    strip(at(plug_bot, 0.0), at(plug_mid, PLUG_CHAMFER_M))
    strip(at(plug_mid, PLUG_CHAMFER_M), at(plug_mid, PLUG_TOP_Z_M))
    strip(at(plug_mid, PLUG_TOP_Z_M), at(outer, FLARE_TOP_Z_M))
    strip(at(outer, FLARE_TOP_Z_M), at(outer, RIM_TOP_Z_M))

    # 2. Inner perimeter stacking cavity (top chamfer funnel + straight wall down to FLOOR_TOP_Z_M)
    inner_top = _rounded_rect(INNER_CAV_W_M + 2 * RIM_FUNNEL_M, INNER_CAV_D_M + 2 * RIM_FUNNEL_M, INNER_R_CORNER_M + RIM_FUNNEL_M)
    inner_wall = _rounded_rect(INNER_CAV_W_M, INNER_CAV_D_M, INNER_R_CORNER_M)

    # Top flat rim face (between outer and inner_top at Z = RIM_TOP_Z_M)
    faces.extend(_plane(outer, [inner_top], RIM_TOP_Z_M, down=False))
    # Inner chamfer & wall face inward (low Z -> high Z with reversed CW loop)
    strip(at(inner_wall[::-1], RIM_TOP_Z_M - RIM_FUNNEL_M), at(inner_top[::-1], RIM_TOP_Z_M))
    strip(at(inner_wall[::-1], FLOOR_TOP_Z_M), at(inner_wall[::-1], RIM_TOP_Z_M - RIM_FUNNEL_M))

    # 3. Six bearing pockets with ±X SO-101 jaw reliefs & 45° lead-in chamfers
    under_holes: list[list[tuple[float, float]]] = []
    floor_islands: list[list[tuple[float, float]]] = []

    for cx, cy in pts:
        bore = _ring(cx, cy, THROUGH_R_M, n=72)
        under_holes.append(bore)
        strip(at(bore[::-1], 0.0), at(bore[::-1], SEAT_Z_M))

        foot: list[tuple[float, float]] = []
        seat: list[tuple[float, float]] = []
        for sign in (1, -1):
            def xy(u: float, v: float, _cx=cx, _cy=cy, _s=sign) -> tuple[float, float]:
                return (_cx + _s * u, _cy + _s * v)

            def arc(radius: float, opening: bool = False):
                alpha = asin(SLOT_W_M / (2.0 * radius))
                a0, a1, n = (-alpha, alpha, 25) if opening else (alpha, pi - alpha, 49)
                return [xy(radius * cos(t), radius * sin(t)) for t in np.linspace(a0, a1, n)]

            outside = arc(POCKET_OUTER_R_M)
            inside = arc(INNER_R_M)
            bevel = arc(INNER_R_M + POCKET_BEVEL_M)
            mouth = arc(POCKET_OUTER_R_M, opening=True)

            foot.extend(mouth[:-1] + outside[:-1])
            side = [xy(SLOT_X_M, y0) for y0 in np.linspace(-SLOT_W_M / 2.0, SLOT_W_M / 2.0, 25)]
            seat.extend([*side, *inside])

            stops = [xy(sqrt(INNER_R_M**2 - (SLOT_W_M / 2.0) ** 2), v) for v in (-SLOT_W_M / 2.0, SLOT_W_M / 2.0)]
            lip = [stops[0], *mouth, stops[1], *side[::-1]]
            center_g = (*xy((SLOT_X_M + INNER_R_M) / 2.0, 0.0), GROOVE_Z_M)
            for i in range(len(lip)):
                faces.append((center_g, (*lip[i - 1], GROOVE_Z_M), (*lip[i], GROOVE_Z_M)))

            wall_loop = [mouth[0], stops[0], *side, stops[1], mouth[-1]]
            strip(at(wall_loop, GROOVE_Z_M), at(wall_loop, SEAT_Z_M), closed=False)
            strip(at(outside, GROOVE_Z_M), at(outside, SEAT_Z_M), closed=False)

            lo = outside + inside[::-1]
            hi = outside + bevel[::-1]
            strip(at(lo, SEAT_Z_M), at(lo, POCKET_TOP_Z_M - POCKET_BEVEL_M))
            strip(at(lo, POCKET_TOP_Z_M - POCKET_BEVEL_M), at(hi, POCKET_TOP_Z_M))
            strip(at(outside, POCKET_TOP_Z_M), at(bevel, POCKET_TOP_Z_M), closed=False)

        strip(at(foot, FLOOR_TOP_Z_M), at(foot, GROOVE_Z_M))
        floor_islands.append(foot)
        faces.extend(_plane(seat, [bore], SEAT_Z_M))

    # 4. Central Suction Pad FLUSH with pocket rims (Z = 18.0 mm)
    boss_base = _ring(0.0, 0.0, BOSS_R_M, n=96)
    boss_top = _ring(0.0, 0.0, BOSS_R_M - BOSS_BEVEL_M, n=96)
    floor_islands.append(boss_base)

    strip(at(boss_base, FLOOR_TOP_Z_M), at(boss_base, BOSS_TOP_Z_M - BOSS_BEVEL_M))
    strip(at(boss_base, BOSS_TOP_Z_M - BOSS_BEVEL_M), at(boss_top, BOSS_TOP_Z_M))
    top_ring_3d = at(boss_top, BOSS_TOP_Z_M)
    top_center = (0.0, 0.0, BOSS_TOP_Z_M)
    for i in range(len(top_ring_3d)):
        faces.append((top_center, top_ring_3d[i - 1], top_ring_3d[i]))

    # 5. Underside flat face (Z=0, -Z normal) & cavity floor (Z=FLOOR_TOP_Z_M, +Z normal)
    faces.extend(_plane(plug_bot, under_holes, 0.0, down=True))
    faces.extend(_plane(inner_wall, floor_islands, FLOOR_TOP_Z_M, down=False))

    return np.round(np.asarray(faces, dtype=np.float64), 9)


def check_watertight_shell(faces: np.ndarray) -> dict[str, float | int]:
    a, b, c = faces.transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    norms = np.linalg.norm(normals, axis=1)
    volume_m3 = float((a * normals).sum() / 6.0)
    if not np.isfinite(faces).all() or volume_m3 <= 0 or np.any(norms == 0):
        raise ValueError("Degenerate triangle or non-positive volume")

    vertices, idx = np.unique(faces.reshape(-1, 3), axis=0, return_inverse=True)
    tris = idx.reshape(-1, 3)
    edges = Counter((int(p), int(q)) for tri in tris for p, q in zip(tri, tri[[1, 2, 0]]))
    bad = [e for e, cnt in edges.items() if cnt != 1 or edges[(e[1], e[0])] != 1]
    if bad:
        raise ValueError(f"Non-manifold or open edges detected: {len(bad)}")

    euler = len(vertices) - (len(edges) // 2) + len(faces)
    expected_euler = 2 - 2 * len(pocket_centers_m())  # 6 through-holes -> χ = -10
    if euler != expected_euler:
        raise ValueError(f"Unexpected Euler characteristic {euler} (expected {expected_euler})")

    neighbors: list[list[int]] = [[] for _ in range(len(vertices))]
    for u, v in edges:
        neighbors[u].append(v)
    seen = {0}
    stack = [0]
    while stack:
        u = stack.pop()
        for v in neighbors[u]:
            if v not in seen:
                seen.add(v)
                stack.append(v)
    if len(seen) != len(vertices):
        raise ValueError("Disconnected mesh shells detected")

    mins = vertices.min(axis=0)
    maxs = vertices.max(axis=0)
    return {
        "triangles": int(len(faces)),
        "vertices": int(len(vertices)),
        "euler": int(euler),
        "volume_cm3": round(volume_m3 * 1e6, 3),
        "pla_solid_g": round(volume_m3 * 1e6 * 1.24, 2),
        "pla_20pct_est_g": round(volume_m3 * 1e6 * 1.24 * 0.52, 2),
        "size_x_mm": round(float((maxs[0] - mins[0]) * 1000.0), 3),
        "size_y_mm": round(float((maxs[1] - mins[1]) * 1000.0), 3),
        "size_z_mm": round(float((maxs[2] - mins[2]) * 1000.0), 3),
    }


def _write_binary_stl(path: Path, faces: np.ndarray, header_text: str) -> None:
    tris = np.float32(faces)
    a, b, c = tris.transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    normals = normals / np.linalg.norm(normals, axis=1)[:, None]
    with path.open("wb") as fp:
        fp.write(struct.pack("<80sI", header_text.encode("ascii")[:80], len(tris)))
        for nrm, tri in zip(normals, tris):
            fp.write(struct.pack("<12fH", *nrm, *tri.flatten(), 0))


def _write_3mf(path: Path, faces_mm: np.ndarray, name: str) -> None:
    vertices, idx = np.unique(np.round(faces_mm, 6).reshape(-1, 3), axis=0, return_inverse=True)
    model = ET.Element(
        "model",
        unit="millimeter",
        xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02",
    )
    obj = ET.SubElement(
        ET.SubElement(model, "resources"),
        "object",
        id="1",
        type="model",
        name=name,
    )
    mesh = ET.SubElement(obj, "mesh")
    pts_el = ET.SubElement(mesh, "vertices")
    for x, y, z in vertices:
        ET.SubElement(pts_el, "vertex", x=f"{x:.6f}", y=f"{y:.6f}", z=f"{z:.6f}")
    tris_el = ET.SubElement(mesh, "triangles")
    for i, j, k in idx.reshape(-1, 3):
        ET.SubElement(tris_el, "triangle", v1=str(int(i)), v2=str(int(j)), v3=str(int(k)))
    ET.SubElement(ET.SubElement(model, "build"), "item", objectid="1")

    with ZipFile(path, "w", compression=ZIP_DEFLATED) as zf:
        zf.writestr(
            "[Content_Types].xml",
            """<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>""",
        )
        zf.writestr(
            "_rels/.rels",
            """<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
<Relationship Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" Target="/3D/3dmodel.model"/>
</Relationships>""",
        )
        zf.writestr("3D/3dmodel.model", ET.tostring(model, encoding="utf-8", xml_declaration=True))


def export_all(out_dir: Path) -> dict[str, float | int]:
    out_dir.mkdir(parents=True, exist_ok=True)
    faces_m = build_suction_tray_v2_faces()
    stats = check_watertight_shell(faces_m)

    check_watertight_shell(np.float32(faces_m).astype(np.float64))
    check_watertight_shell(np.float32(faces_m * 1000.0).astype(np.float64) / 1000.0)

    _write_binary_stl(out_dir / "suction_tray_v2_mm.stl", faces_m * 1000.0, "Part B Stackable Suction Tray v2 (units=mm)")
    _write_binary_stl(out_dir / "suction_tray_v2_m.stl", faces_m, "Part B Stackable Suction Tray v2 (units=m)")
    _write_3mf(out_dir / "suction_tray_v2.3mf", faces_m * 1000.0, "suction_tray_v2")
    stats.update(compute_stack_pitch_m())
    return stats


def main() -> int:
    default_out = Path(__file__).resolve().parents[1] / "meshes" / "tray"
    parser = argparse.ArgumentParser(description="Generate Part B Stackable Suction Bearing Tray v2 STL/3MF.")
    parser.add_argument("--out", type=Path, default=default_out, help="Output directory")
    args = parser.parse_args()
    stats = export_all(args.out)
    print(json.dumps({"out_dir": str(args.out), **stats}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
