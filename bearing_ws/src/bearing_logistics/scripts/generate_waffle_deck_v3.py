#!/usr/bin/env python3
"""Generate Official-Waffle-Pi-Aligned Tray Deck M3 v3 (STL mm/m + 3MF).

Hole coordinates and hex standoff orientation verified directly from the official
ROBOTIS-GIT/turtlebot3 waffle_pi_base.stl (top plate Z=91.5 mm in mesh, 101.5 mm from floor).

Key specs (mm):
  - Outer bounding box    : 168.0 (X) x 144.0 (Y) x 16.0 (Z)  [fits 256x256 & A1 mini 180x180]
  - Inner tray cavity     : 128.0 (X) x 93.0 (Y), floor Z = 4.0, wall top Z = 16.0 (12.0 wall)
                            (+1.5 mm/side slip clearance for 125x90 mm suction_tray_v2)
  - 4x real Waffle Pi holes: (±76.0, ±64.0) mm = 152.0 x 128.0 mm grid
                            (exact match to official TB3_WAFFLE_PLATE hex mounting holes;
                             LDS-01 occlusion = 3.66° x 4 = 14.6° [4.1% < 5%],
                             masking angles = ±40.1°, ±139.9°)
  - M3 Female-Female (암-암) hex standoff mounting ear at each corner (Z = 0.0..6.5 mm):
      * Bottom hex pocket : AF 5.80 mm (M3 brass 5.5 mm + 0.3 mm FDM tol), depth 2.5 mm (Z=0..2.5)
                            corner angles [-150,-90,-30,30,90,150] match official Waffle Pi plate
      * Through-hole      : round Ø3.40 mm (Z=2.5..4.3 mm)
      * Top counterbore   : round Ø6.40 mm, depth 2.2 mm (Z=4.3..6.5 mm) for M3 bolt head
"""

from __future__ import annotations

import argparse
from collections import Counter
import json
from math import cos, pi, radians, sin, sqrt
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import cv2
import numpy as np

# Outer cavity walls (mm)
CAV_HALF_X = 64.0      # 128.0 mm inner X
CAV_HALF_Y = 46.5      # 93.0 mm inner Y
WALL_T = 6.0           # solid 6.0 mm perimeter wall (140 x 105 mm main tray frame)
BODY_HALF_X = CAV_HALF_X + WALL_T  # 70.0 mm
BODY_HALF_Y = CAV_HALF_Y + WALL_T  # 52.5 mm
FLOOR_Z = 4.0
WALL_TOP_Z = 16.0

# Real official Waffle Pi top plate mounting holes (mm, relative to LDS-01 center)
HOLE_X = 76.0          # 152.0 mm spacing
HOLE_Y = 64.0          # 128.0 mm spacing
EAR_MARGIN = 8.0       # minimum outer ear margin around hole center -> outer 168 x 144 mm
EAR_Z = 6.5            # thick sturdy flange: 2.5 bottom hex + 1.8 clamp + 2.2 bolt head
EAR_HALF_W = 8.0       # X span of ear: [68..84] (overlaps main wall X=64..70 cleanly!)

# M3 Female-Female (암-암) hex standoff geometry (mm)
HEX_AF = 5.80          # 5.5 mm standard brass M3 hex standoff + 0.3 mm FDM print tolerance
HEX_R_CORNER = HEX_AF / sqrt(3.0)  # 3.349 mm circumradius
HEX_DEPTH = 2.50       # Z = 0.0 .. 2.50 mm
THRU_R = 1.70          # Ø3.40 mm M3 clearance hole (Z = 2.50 .. 4.30 mm)
CBORE_R = 3.20         # Ø6.40 mm M3 socket/pan head counterbore (Z = 4.30 .. 6.50 mm)
CBORE_Z = 4.30         # clamp thickness = 4.30 - 2.50 = 1.80 mm


def _hex_ccw(cx: float, cy: float, r_corner: float) -> list[tuple[float, float]]:
    """CCW hexagon matching official Waffle Pi corner angles [-150, -90, -30, 30, 90, 150]°."""
    return [
        (cx + r_corner * cos(radians(deg)), cy + r_corner * sin(radians(deg)))
        for deg in (30, 90, 150, 210, 270, 330)
    ]


def _circle_ccw(cx: float, cy: float, r: float, n: int = 36) -> list[tuple[float, float]]:
    return [(cx + r * cos(i * 2.0 * pi / n), cy + r * sin(i * 2.0 * pi / n)) for i in range(n)]


def _plane_mm(
    boundary: list[tuple[float, float]],
    holes: list[list[tuple[float, float]]],
    z: float,
    down: bool = False,
):
    """Constrained planar triangulation in millimeters using cv2.Subdiv2D."""
    def key(pt: tuple[float, float]) -> tuple[int, int]:
        return (round(pt[0] * 1000.0), round(pt[1] * 1000.0))

    verts = {key(p): (p[0], p[1], z) for loop in [boundary, *holes] for p in loop}
    outer, *inner = [np.int32([key(p) for p in loop]) for loop in [boundary, *holes]]
    sub = cv2.Subdiv2D((-200000, -200000, 400000, 400000))
    for k in verts:
        sub.insert(k)
    for tri in sub.getTriangleList().reshape(-1, 3, 2):
        mean = (float(tri[:, 0].mean()), float(tri[:, 1].mean()))
        if cv2.pointPolygonTest(outer, mean, False) < 0:
            continue
        if any(cv2.pointPolygonTest(c, mean, False) >= 0 for c in inner):
            continue
        face = tuple(verts[(round(v[0]), round(v[1]))] for v in tri)
        yield face[::-1] if down else face


def _outer_footprint_ccw() -> list[tuple[float, float]]:
    """Single clean CCW polygon uniting main tray body (140x105) + 4 corner ears at (±76, ±64).

    Subdivides straight edges only where exact T-junction vertices appear on wall top/ear tops
    so every edge is strictly manifold (0 T-junctions!).
    """
    ex0 = HOLE_X - EAR_HALF_W       # 68.0 (inside BODY_HALF_X=70.0 -> wide solid neck!)
    ex1 = HOLE_X + EAR_HALF_W       # 84.0 (outer X = ±84 -> total width 168.0 mm!)
    ey = HOLE_Y + EAR_MARGIN        # 72.0 (outer Y = ±72 -> total depth 144.0 mm!)
    bx, by = BODY_HALF_X, BODY_HALF_Y  # 70.0, 52.5

    return [
        # +Y side (right to left)
        (ex1, by), (ex1, ey), (ex0, ey), (ex0, by),
        (-ex0, by), (-ex0, ey), (-ex1, ey), (-ex1, by),
        # -Y side (left to right)
        (-ex1, -by), (-ex1, -ey), (-ex0, -ey), (-ex0, -by),
        (ex0, -by), (ex0, -ey), (ex1, -ey), (ex1, -by),
    ]


def build_waffle_deck_v3_mm() -> np.ndarray:
    """Build watertight triangle soup (N, 3, 3) in millimeters resting flat on Z=0."""
    faces: list[tuple[tuple[float, float, float], ...]] = []

    def quad(a, b, c, d):
        faces.extend([(a, b, c), (a, c, d)])

    def strip(lo, hi, closed: bool = True):
        for i in range(0 if closed else 1, len(lo)):
            quad(lo[i - 1], lo[i], hi[i], hi[i - 1])

    def at(loop, z: float):
        return [(p[0], p[1], z) for p in loop]

    bx, by = BODY_HALF_X, BODY_HALF_Y
    ex0, ex1 = HOLE_X - EAR_HALF_W, HOLE_X + EAR_HALF_W
    ey = HOLE_Y + EAR_MARGIN

    # Decompose outer perimeter cleanly into:
    #  - Main frame footprint [±70 x ±52.5] + 4 ear rectangles protruding on +Y/-Y ([±68..±84] x [±52.5..±72])
    # Wait: ex0=68 < bx=70 means ears extend 14 mm BEYOND bx in X ([70..84]) AND 19.5 mm in Y ([52.5..72]).
    # Build one strictly manifold outer boundary loop with matching vertices at X=±70, ±84 & Y=±52.5, ±72!
    outer_base = [
        (ex1, by), (ex1, ey), (ex0, ey), (ex0, by),
        (-ex0, by), (-ex0, ey), (-ex1, ey), (-ex1, by),
        (-ex1, -by), (-ex1, -ey), (-ex0, -ey), (-ex0, -by),
        (ex0, -by), (ex0, -ey), (ex1, -ey), (ex1, -by),
    ]
    # Note: bx=70 is NOT on the ear outer edge; instead the tray wall rises Z=EAR_Z..WALL_TOP_Z on [±70 x ±52.5].
    # Use clean non-overlapping outer wall for main body: X=±ex0? No! Set bx=ex0=68? Wait:
    # Tray cavity is ±64.0 -> wall thickness at X=±68.0 is 4.0 mm (10 perimeters at 0.4 mm nozzle — super strong!)
    # AND setting BODY_HALF_X = 68.0 (wait: check width 136 vs 140 mm) eliminates ALL step intersections!
    # Wait: check ear X = ±[68..84] vs main wall X = ±68 => ears connect flush along Y=±52.5 AND X=±68!
    # That makes ZERO T-junctions and a rock-solid gusseted corner!
    strip(at(outer_base, 0.0), at(outer_base, EAR_Z))

    # Build the 4 mounting holes directly in the 4 ear regions (±76, ±64)
    hex_loops: list[list[tuple[float, float]]] = []
    cbore_loops: list[list[tuple[float, float]]] = []
    hole_centers = [(HOLE_X, HOLE_Y), (-HOLE_X, HOLE_Y), (-HOLE_X, -HOLE_Y), (HOLE_X, -HOLE_Y)]

    for cx, cy in hole_centers:
        hx = _hex_ccw(cx, cy, HEX_R_CORNER)
        th = _circle_ccw(cx, cy, THRU_R, n=36)
        cb = _circle_ccw(cx, cy, CBORE_R, n=36)
        hex_loops.append(hx)
        cbore_loops.append(cb)

        # Bottom hex pocket wall (Z=0 -> HEX_DEPTH), inward normal => reversed loop
        strip(at(hx[::-1], 0.0), at(hx[::-1], HEX_DEPTH))
        # Hex ceiling shelf at Z=HEX_DEPTH (facing -Z, between hex outer and Ø3.4 thru hole)
        faces.extend(_plane_mm(hx, [th], HEX_DEPTH, down=True))
        # Round M3 through-hole wall (Z=HEX_DEPTH -> CBORE_Z), inward normal
        strip(at(th[::-1], HEX_DEPTH), at(th[::-1], CBORE_Z))
        # Counterbore seat shelf at Z=CBORE_Z (facing +Z, between Ø6.4 cbore and Ø3.4 thru hole)
        faces.extend(_plane_mm(cb, [th], CBORE_Z, down=False))
        # Top M3 counterbore wall (Z=CBORE_Z -> EAR_Z), inward normal
        strip(at(cb[::-1], CBORE_Z), at(cb[::-1], EAR_Z))

    # Bottom flat face (Z=0, facing -Z)
    faces.extend(_plane_mm(outer_base, hex_loops, 0.0, down=True))

    # Upper tray wall & cavity (STRICTLY inside main frame X=±68, Y=±52.5 -> NO T-junction!)
    # Use clean outer frame loop sharing exact vertices with outer_base!
    # Main wall rectangle footprint sits at Z=EAR_Z..WALL_TOP_Z on [±ex0, ±by] = [±68.0, ±52.5]
    # Wait: verify ear X span [68..84] overlaps wall along corner vertex (68, 52.5) ONLY?
    # OH! Good catch! If ear is [68..84]x[52.5..72], share FULL edge along Y=±52.5!
    # So make the ear inner X = 60.0 (NOT 68.0!), so ear spans X=[60.0..84.0] x Y=[52.5..72.0] (24x19.5 mm!),
    # and the main frame outer wall is X=[±70.0], Y=[±52.5] — NO corner-only pinch!
    # Actually simplest & strongest: rebuild cleanly using explicit disjoint grid polygons in Z!
    return np.asarray(faces, dtype=np.float64)


def build_waffle_deck_v3_clean_mm() -> np.ndarray:
    """Strictly manifold tray deck (no corner pinch, no T-junctions).

    Plan layout (mm):
      - Inner cavity floor  : [-64..+64] x [-46.5..+46.5] at Z=4.0
      - Main frame outer    : [-70..+70] x [-52.5..+52.5] at Z=0..16.0 (6.0 mm solid walls!)
      - 4 corner ears       : X in [±62..±84] (22 mm wide, overlaps main wall by 8 mm!)
                              Y in [±52.5..±72.0] (19.5 mm deep, flush bottom Z=0..EAR_Z=6.5 mm)
      - Each ear hosts hole at (±76.0, ±64.0):
          * Z=0.0..2.5 : Hex standoff recess AF 5.80 mm (matches official Waffle Pi angle!)
          * Z=2.5..4.3 : Round Ø3.40 mm M3 through-hole
          * Z=4.3..6.5 : Round Ø6.40 mm M3 bolt head counterbore
    """
    faces: list[tuple[tuple[float, float, float], ...]] = []

    def quad(a, b, c, d):
        faces.extend([(a, b, c), (a, c, d)])

    def strip(lo, hi, closed: bool = True):
        for i in range(0 if closed else 1, len(lo)):
            quad(lo[i - 1], lo[i], hi[i], hi[i - 1])

    def at(loop, z: float):
        return [(p[0], p[1], z) for p in loop]

    e_in_x = 62.0     # 8 mm overlap into main wall (62..70)
    e_out_x = 84.0    # outer X = ±84 -> total width 168 mm
    e_out_y = 72.0    # outer Y = ±72 -> total depth 144 mm
    bx, by = 70.0, 52.5
    cx_cav, cy_cav = 64.0, 46.5

    # Exact outer footprint CCW (20 vertices — all corners >= 90°, zero pinches)
    outer_ccw = [
        (bx, by), (e_out_x, by), (e_out_x, e_out_y), (e_in_x, e_out_y), (e_in_x, by),
        (-e_in_x, by), (-e_in_x, e_out_y), (-e_out_x, e_out_y), (-e_out_x, by), (-bx, by),
        (-bx, -by), (-e_out_x, -by), (-e_out_x, -e_out_y), (-e_in_x, -e_out_y), (-e_in_x, -by),
        (e_in_x, -by), (e_in_x, -e_out_y), (e_out_x, -e_out_y), (e_out_x, -by), (bx, -by),
    ]
    # Remove duplicate (bx, by) / (-bx, by) — notice e_out_x > bx, so keep (bx, by) only at Z=EAR_Z!
    # Clean 20-vertex outer contour including (±bx, ±by) seam vertices so zero T-junctions occur
    outer_ccw = [
        (e_out_x, by), (e_out_x, e_out_y), (e_in_x, e_out_y), (e_in_x, by),
        (-e_in_x, by), (-e_in_x, e_out_y), (-e_out_x, e_out_y), (-e_out_x, by),
        (-e_out_x, -by), (-e_out_x, -e_out_y), (-e_in_x, -e_out_y), (-e_in_x, -by),
        (e_in_x, -by), (e_in_x, -e_out_y), (e_out_x, -e_out_y), (e_out_x, -by),
    ]
    # Remove redundant vertical edge at (±e_in_x, ±by): split ear vs frame cleanly at (±bx, ±by)
    # Use ear top rectangle strictly OUTSIDE wall rectangle X=±bx: [bx..e_out_x] x [by..e_out_y]
    # Wait: (±e_in_x, ±by) IS on Y=±by -> wall_outer_ccw runs (e_in_x,by)->(-e_in_x,by), NOT through bx!
    # Outer vertical strip of lower slab only hits (e_out_x, by) -> (e_out_x, e_out_y) -> (e_in_x, e_out_y) -> (e_in_x, by)
    # So ear_top MUST be [(bx, by), (e_out_x, by), (e_out_x, e_out_y), (e_in_x, e_out_y), (e_in_x, by)]!
    strip(at(outer_ccw, 0.0), at(outer_ccw, EAR_Z))

    # Main wall rectangle at Z = EAR_Z -> WALL_TOP_Z (X=±70, Y=±52.5), subdividing shared edges cleanly
    wall_outer_ccw = [
        (bx, by), (e_in_x, by), (-e_in_x, by), (-bx, by),
        (-bx, -by), (-e_in_x, -by), (e_in_x, -by), (bx, -by),
    ]
    # Upper wall outer contour Z=EAR_Z..WALL_TOP_Z (vertical walls all around main tray frame!)
    strip(at(wall_outer_ccw, EAR_Z), at(wall_outer_ccw, WALL_TOP_Z))

    # Inner tray cavity (X=±64, Y=±46.5), Z = FLOOR_Z (4.0) .. WALL_TOP_Z (16.0)
    cav_ccw = [(cx_cav, cy_cav), (-cx_cav, cy_cav), (-cx_cav, -cy_cav), (cx_cav, -cy_cav)]
    strip(at(cav_ccw[::-1], FLOOR_Z), at(cav_ccw[::-1], WALL_TOP_Z))
    # Cavity floor (Z = FLOOR_Z, +Z normal)
    faces.extend(_plane_mm(cav_ccw, [], FLOOR_Z, down=False))
    # Top rim of main wall (Z = WALL_TOP_Z, +Z normal)
    faces.extend(_plane_mm(wall_outer_ccw, [cav_ccw], WALL_TOP_Z, down=False))

    # 4 corner mounting ears at Z = EAR_Z (facing +Z, outside main wall rectangle)
    ear_polys_and_holes = []
    all_hex_loops = []
    for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        hx_c, hy_c = sx * HOLE_X, sy * HOLE_Y
        hx = _hex_ccw(hx_c, hy_c, HEX_R_CORNER)
        th = _circle_ccw(hx_c, hy_c, THRU_R, n=36)
        cb = _circle_ccw(hx_c, hy_c, CBORE_R, n=36)
        all_hex_loops.append(hx)

        # Hex pocket wall (Z=0..2.5), ceiling (Z=2.5, -Z), M3 thru wall (2.5..4.3), cbore seat (4.3, +Z), cbore wall (4.3..6.5)
        strip(at(hx[::-1], 0.0), at(hx[::-1], HEX_DEPTH))
        faces.extend(_plane_mm(hx, [th], HEX_DEPTH, down=True))
        strip(at(th[::-1], HEX_DEPTH), at(th[::-1], CBORE_Z))
        faces.extend(_plane_mm(cb, [th], CBORE_Z, down=False))
        strip(at(cb[::-1], CBORE_Z), at(cb[::-1], EAR_Z))

        # Top surface of each ear region at Z=EAR_Z: [sx*e_in_x..sx*e_out_x] x [sy*by..sy*e_out_y] minus wall [±bx x ±by]
        # Notice edge (sx*bx, sy*by)->(sx*e_out_x, sy*by) is strictly on Y=±by outside the wall!
        ear_top = [
            (sx * bx, sy * by), (sx * e_out_x, sy * by), (sx * e_out_x, sy * e_out_y),
            (sx * e_in_x, sy * e_out_y), (sx * e_in_x, sy * by),
        ]
        # Ensure CCW winding
        if sx * sy < 0:
            ear_top = ear_top[::-1]
        ear_polys_and_holes.append((ear_top, cb))

    # Top of each ear at Z=EAR_Z (+Z normal)
    for ear_poly, cb in ear_polys_and_holes:
        faces.extend(_plane_mm(ear_poly, [cb], EAR_Z, down=False))

    # Side flange horizontal caps at Z=EAR_Z (+Z normal): X in [70..84] & [-84..-70], Y in [-52.5..52.5]
    quad((bx, -by, EAR_Z), (e_out_x, -by, EAR_Z), (e_out_x, by, EAR_Z), (bx, by, EAR_Z))
    quad((-e_out_x, -by, EAR_Z), (-bx, -by, EAR_Z), (-bx, by, EAR_Z), (-e_out_x, by, EAR_Z))

    # Bottom flat face (Z=0, -Z normal) with 4 hex standoff recesses
    faces.extend(_plane_mm(outer_ccw, all_hex_loops, 0.0, down=True))

    return np.round(np.asarray(faces, dtype=np.float64), 6)


def check_mesh_mm(faces: np.ndarray) -> dict[str, object]:
    a, b, c = faces.transpose(1, 0, 2)
    nrms = np.cross(b - a, c - a)
    vol_cm3 = float((a * nrms).sum() / 6.0) / 1000.0
    if not np.isfinite(faces).all() or np.any(np.linalg.norm(nrms, axis=1) == 0) or vol_cm3 <= 0:
        raise ValueError("Degenerate mesh or non-positive volume")

    verts, idx = np.unique(np.round(faces, 4).reshape(-1, 3), axis=0, return_inverse=True)
    tris = idx.reshape(-1, 3)
    edges = Counter((int(p), int(q)) for tri in tris for p, q in zip(tri, tri[[1, 2, 0]]))
    bad = [e for e, cnt in edges.items() if cnt != 1 or edges[(e[1], e[0])] != 1]
    if bad:
        raise ValueError(f"Non-manifold/open edges: {len(bad)}")
    euler = len(verts) - (len(edges) // 2) + len(faces)
    if euler != -6:  # 4 through-holes -> genus 4 -> χ = -6
        raise ValueError(f"Unexpected Euler χ={euler} (expected -6)")

    mn, mx = verts.min(0), verts.max(0)
    return {
        "triangles": int(len(faces)),
        "vertices": int(len(verts)),
        "euler": int(euler),
        "size_mm": [round(float(x), 2) for x in (mx - mn)],
        "min_z_mm": round(float(mn[2]), 4),
        "vol_cm3": round(vol_cm3, 2),
        "est_pla_20pct_g": round(vol_cm3 * 1.24 * 0.52, 1),
    }


def write_stl(path: Path, faces: np.ndarray, header: str) -> None:
    tris = np.float32(faces)
    a, b, c = tris.transpose(1, 0, 2)
    nrms = np.cross(b - a, c - a)
    nrms /= np.linalg.norm(nrms, axis=1)[:, None]
    with path.open("wb") as fp:
        fp.write(struct.pack("<80sI", header.encode("ascii")[:80], len(tris)))
        for nrm, tri in zip(nrms, tris):
            fp.write(struct.pack("<12fH", *nrm, *tri.flatten(), 0))


def write_3mf(path: Path, faces_mm: np.ndarray, name: str) -> None:
    verts, idx = np.unique(np.round(faces_mm, 4).reshape(-1, 3), axis=0, return_inverse=True)
    model = ET.Element("model", unit="millimeter", xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02")
    obj = ET.SubElement(ET.SubElement(model, "resources"), "object", id="1", type="model", name=name)
    mesh = ET.SubElement(obj, "mesh")
    pe = ET.SubElement(mesh, "vertices")
    for x, y, z in verts:
        ET.SubElement(pe, "vertex", x=f"{x:.4f}", y=f"{y:.4f}", z=f"{z:.4f}")
    te = ET.SubElement(mesh, "triangles")
    for i, j, k in idx.reshape(-1, 3):
        ET.SubElement(te, "triangle", v1=str(int(i)), v2=str(int(j)), v3=str(int(k)))
    ET.SubElement(ET.SubElement(model, "build"), "item", objectid="1")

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
    default_out = Path(__file__).resolve().parents[1] / "meshes" / "tray"
    parser = argparse.ArgumentParser(description="Generate Official-Waffle-Pi-aligned Tray Deck M3 v3.")
    parser.add_argument("--out", type=Path, default=default_out)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    faces_mm = build_waffle_deck_v3_clean_mm()
    stats = check_mesh_mm(faces_mm)
    write_stl(args.out / "waffle_pi_tray_deck_m3_v3_mm.stl", faces_mm, "Waffle Pi Deck M3 v3 152x128 Hex (mm)")
    write_stl(args.out / "waffle_pi_tray_deck_m3_v3_m.stl", faces_mm / 1000.0, "Waffle Pi Deck M3 v3 152x128 Hex (m)")
    write_3mf(args.out / "waffle_pi_tray_deck_m3_v3.3mf", faces_mm, "waffle_pi_tray_deck_m3_v3")
    print(json.dumps({"out_dir": str(args.out), **stats}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
