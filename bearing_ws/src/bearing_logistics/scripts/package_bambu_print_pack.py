#!/usr/bin/env python3
"""Package all Part B 3D-printable parts into a Bambu Studio-ready mm STL/3MF folder.

Outputs to bearing_ws/src/bearing_logistics/meshes/print_bambu/:
  - 01_suction_tray_v2.{3mf,_mm.stl}          (125 x 90 x 24 mm, stackable suction tray)
  - 02_waffle_pi_tray_deck_m3_v3.{3mf,_mm.stl}(168 x 144 x 16 mm, real ±76x±64 + M3 hex)
  - 03a_dock_guide_left_v1.{3mf,_mm.stl}      (65 x 38 x 24 mm, compact funnel wedge)
  - 03b_dock_guide_right_v1.{3mf,_mm.stl}     (65 x 38 x 24 mm, mirrored pair)
  - 04_dummy_608.{3mf,_mm.stl}                (OD 22 x ID 8 x H 7 mm with 0.5 mm chamfers)
  - 00_first_test_plate_256x256.3mf           (1-click combined Bambu P1S/X1C/A1 plate)
"""

from __future__ import annotations

from collections import Counter
import json
from math import cos, pi, sin
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from generate_suction_tray import build_suction_tray_v2_faces
from generate_waffle_deck_v3 import build_waffle_deck_v3_clean_mm

PKG_ROOT = Path(__file__).resolve().parents[1]
DESC_MESH_DIR = PKG_ROOT.parent / "bearing_description" / "meshes"
OUT_DIR = PKG_ROOT / "meshes" / "print_bambu"


def _read_binary_stl(path: Path) -> np.ndarray:
    raw = path.read_bytes()
    n = struct.unpack("<I", raw[80:84])[0]
    if len(raw) != 84 + n * 50:
        raise ValueError(f"Unexpected STL byte size in {path}")
    arr = np.frombuffer(raw[84:], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return arr["v"].reshape(-1, 3, 3).astype(np.float64)


def _check_mesh_mm(faces: np.ndarray, name: str, expected_euler: int | None = None) -> dict[str, object]:
    a, b, c = faces.transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    norms = np.linalg.norm(normals, axis=1)
    vol_cm3 = float((a * normals).sum() / 6.0) / 1000.0
    if not np.isfinite(faces).all() or np.any(norms == 0):
        raise ValueError(f"{name}: degenerate or non-finite triangle")
    if vol_cm3 <= 0:
        raise ValueError(f"{name}: non-positive signed volume ({vol_cm3:.3f} cm3)")

    verts, idx = np.unique(np.round(faces, 4).reshape(-1, 3), axis=0, return_inverse=True)
    tris = idx.reshape(-1, 3)
    edges = Counter((int(p), int(q)) for tri in tris for p, q in zip(tri, tri[[1, 2, 0]]))
    bad = [e for e, cnt in edges.items() if cnt != 1 or edges[(e[1], e[0])] != 1]
    if bad:
        raise ValueError(f"{name}: {len(bad)} non-manifold/open edges")
    euler = len(verts) - (len(edges) // 2) + len(faces)
    if expected_euler is not None and euler != expected_euler:
        raise ValueError(f"{name}: Euler={euler} (expected {expected_euler})")

    mins = verts.min(axis=0)
    maxs = verts.max(axis=0)
    return {
        "name": name,
        "tris": int(len(faces)),
        "verts": int(len(verts)),
        "euler": int(euler),
        "size_mm": [round(float(x), 2) for x in (maxs - mins)],
        "min_z_mm": round(float(mins[2]), 4),
        "vol_cm3": round(vol_cm3, 2),
        "est_pla_20pct_g": round(vol_cm3 * 1.24 * 0.52, 1),
    }


def _place_on_bed(faces: np.ndarray, center_xy: tuple[float, float] = (0.0, 0.0)) -> np.ndarray:
    pts = faces.reshape(-1, 3)
    mins = pts.min(axis=0)
    maxs = pts.max(axis=0)
    cx = (mins[0] + maxs[0]) / 2.0
    cy = (mins[1] + maxs[1]) / 2.0
    shift = np.array([center_xy[0] - cx, center_xy[1] - cy, -mins[2]], dtype=np.float64)
    return faces + shift


def _write_binary_stl_mm(path: Path, faces_mm: np.ndarray, header: str) -> None:
    tris = np.float32(faces_mm)
    a, b, c = tris.transpose(1, 0, 2)
    nrms = np.cross(b - a, c - a)
    nrms = nrms / np.linalg.norm(nrms, axis=1)[:, None]
    with path.open("wb") as fp:
        fp.write(struct.pack("<80sI", header.encode("ascii")[:80], len(tris)))
        for nrm, tri in zip(nrms, tris):
            fp.write(struct.pack("<12fH", *nrm, *tri.flatten(), 0))


def _write_3mf_objects(path: Path, objects: list[tuple[str, np.ndarray, tuple[float, float, float]]]) -> None:
    """Write standard OPC-compliant 3MF (2006/relationships, unit=millimeter)."""
    model = ET.Element(
        "model",
        unit="millimeter",
        xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02",
    )
    resources = ET.SubElement(model, "resources")
    build = ET.SubElement(model, "build")

    for obj_id, (name, faces_mm, (tx, ty, tz)) in enumerate(objects, start=1):
        verts, idx = np.unique(np.round(faces_mm, 4).reshape(-1, 3), axis=0, return_inverse=True)
        obj = ET.SubElement(resources, "object", id=str(obj_id), type="model", name=name)
        mesh = ET.SubElement(obj, "mesh")
        pts_el = ET.SubElement(mesh, "vertices")
        for x, y, z in verts:
            ET.SubElement(pts_el, "vertex", x=f"{x:.4f}", y=f"{y:.4f}", z=f"{z:.4f}")
        tris_el = ET.SubElement(mesh, "triangles")
        for i, j, k in idx.reshape(-1, 3):
            ET.SubElement(tris_el, "triangle", v1=str(int(i)), v2=str(int(j)), v3=str(int(k)))
        transform = f"1 0 0 0 1 0 0 0 1 {tx:.4f} {ty:.4f} {tz:.4f}"
        ET.SubElement(build, "item", objectid=str(obj_id), transform=transform)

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


def _extrude_polygon_mm(poly_ccw: list[tuple[float, float]], z0: float, z1: float) -> np.ndarray:
    """Extrude a simple convex CCW 2D polygon into a watertight solid triangle mesh."""
    faces: list[tuple[tuple[float, float, float], ...]] = []
    n = len(poly_ccw)
    for i in range(n):
        x0, y0 = poly_ccw[i - 1]
        x1, y1 = poly_ccw[i]
        a, b, c, d = (x0, y0, z0), (x1, y1, z0), (x1, y1, z1), (x0, y0, z1)
        faces.extend([(a, b, c), (a, c, d)])
    # Fan triangulation around centroid (valid for convex polygons)
    cx = sum(p[0] for p in poly_ccw) / n
    cy = sum(p[1] for p in poly_ccw) / n
    for i in range(n):
        p0, p1 = poly_ccw[i - 1], poly_ccw[i]
        faces.append(((cx, cy, z0), (p1[0], p1[1], z0), (p0[0], p0[1], z0)))
        faces.append(((cx, cy, z1), (p0[0], p0[1], z1), (p1[0], p1[1], z1)))
    return np.asarray(faces, dtype=np.float64)


def build_dock_corner_guide_mm(mirror_y: bool = False) -> np.ndarray:
    """Compact 65 x 38 x 24 mm docking funnel guide wedge (tape/M4 mountable, zero support)."""
    poly = [
        (-32.5, -19.0),   # entry corner (outer)
        (32.5, -19.0),    # rear corner (outer)
        (32.5, 19.0),     # rear inner stop face
        (6.0, 19.0),      # inner guide wall (26.5 mm straight contact)
        (-32.5, -5.0),    # smooth ~32° entry funnel
    ]
    if mirror_y:
        poly = [(x, -y) for x, y in reversed(poly)]
    return _place_on_bed(_extrude_polygon_mm(poly, 0.0, 24.0))


def build_dummy_608_mm() -> np.ndarray:
    """Exact 608ZZ envelope dummy bearing: OD 22.0 x ID 8.0 x H 7.0 mm with 0.5 mm chamfers."""
    n = 64
    r_out, r_in, h, ch = 11.0, 4.0, 7.0, 0.5

    def ring(r: float, z: float) -> list[tuple[float, float, float]]:
        return [(r * cos(i * 2.0 * pi / n), r * sin(i * 2.0 * pi / n), z) for i in range(n)]

    faces: list[tuple[tuple[float, float, float], ...]] = []

    def strip(lo, hi):
        for i in range(n):
            faces.extend([(lo[i - 1], lo[i], hi[i]), (lo[i - 1], hi[i], hi[i - 1])])

    # Outer profile (CCW) bottom chamfer -> straight -> top chamfer
    o0, o1, o2, o3 = ring(r_out - ch, 0.0), ring(r_out, ch), ring(r_out, h - ch), ring(r_out - ch, h)
    strip(o0, o1)
    strip(o1, o2)
    strip(o2, o3)

    # Inner bore profile (CW for inward normal) bottom chamfer -> straight -> top chamfer
    i0, i1, i2, i3 = ring(r_in + ch, 0.0)[::-1], ring(r_in, ch)[::-1], ring(r_in, h - ch)[::-1], ring(r_in + ch, h)[::-1]
    strip(i0, i1)
    strip(i1, i2)
    strip(i2, i3)

    # Annular bottom (Z=0, -Z) and top (Z=h, +Z) caps
    for i in range(n):
        j = (i - 1) % n
        # Bottom (-Z normal)
        a0, a1 = o0[j], o0[i]
        b0, b1 = ring(r_in + ch, 0.0)[j], ring(r_in + ch, 0.0)[i]
        faces.extend([(a1, a0, b0), (a1, b0, b1)])
        # Top (+Z normal)
        c0, c1 = o3[j], o3[i]
        d0, d1 = ring(r_in + ch, h)[j], ring(r_in + ch, h)[i]
        faces.extend([(c0, c1, d1), (c0, d1, d0)])

    return np.asarray(faces, dtype=np.float64)


def _check_plate_bounds(items: list[tuple[str, np.ndarray, tuple[float, float, float]]], bed: float = 256.0) -> None:
    boxes = []
    for name, faces, (tx, ty, tz) in items:
        pts = faces.reshape(-1, 3) + np.array([tx, ty, tz])
        mn, mx = pts.min(axis=0), pts.max(axis=0)
        if mn[0] < 5.0 or mn[1] < 5.0 or mx[0] > bed - 5.0 or mx[1] > bed - 5.0:
            raise ValueError(f"Plate margin exceeded by {name}: {mn[:2]}..{mx[:2]}")
        if abs(mn[2]) > 1e-3:
            raise ValueError(f"{name} not resting on bed Z=0 (min_z={mn[2]})")
        boxes.append((name, mn, mx))
    # Pairwise non-overlap check (min 4 mm gap)
    for i in range(len(boxes)):
        n1, mn1, mx1 = boxes[i]
        for j in range(i + 1, len(boxes)):
            n2, mn2, mx2 = boxes[j]
            ox = min(mx1[0], mx2[0]) - max(mn1[0], mn2[0])
            oy = min(mx1[1], mx2[1]) - max(mn1[1], mn2[1])
            if ox > -4.0 and oy > -4.0:
                raise ValueError(f"Plate overlap/tight gap between {n1} and {n2}: ox={ox:.1f}, oy={oy:.1f}")


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    # 1. Stackable Suction Tray v2 (m -> mm)
    tray = _place_on_bed(build_suction_tray_v2_faces() * 1000.0)
    # 2. Waffle Pi Tray Deck M3 v3 (152x128 official holes + bottom AF5.8 hex + top M3 cbore)
    deck = _place_on_bed(build_waffle_deck_v3_clean_mm())
    # 3. Compact L-funnel docking corner guides (Left & Right pair)
    guide_l = build_dock_corner_guide_mm(mirror_y=False)
    guide_r = build_dock_corner_guide_mm(mirror_y=True)
    # 4. Dummy 608 bearing (exact 608ZZ envelope)
    dummy = build_dummy_608_mm()

    parts = [
        ("01_suction_tray_v2", tray, -10),
        ("02_waffle_pi_tray_deck_m3_v3", deck, -6),
        ("03a_dock_guide_left_v1", guide_l, 2),
        ("03b_dock_guide_right_v1", guide_r, 2),
        ("04_dummy_608", dummy, 0),
    ]

    report = []
    for base, faces, exp_euler in parts:
        info = _check_mesh_mm(faces, base, expected_euler=exp_euler)
        _write_binary_stl_mm(OUT_DIR / f"{base}_mm.stl", faces, f"{base} (Bambu mm)")
        _write_3mf_objects(OUT_DIR / f"{base}.3mf", [(base, faces, (0.0, 0.0, 0.0))])
        report.append(info)

    # Combined 1-click 256x256 test plate (1x tray, 1x deck v3, L+R dock guides, 6x dummy 608)
    plate_items: list[tuple[str, np.ndarray, tuple[float, float, float]]] = [
        ("02_waffle_pi_tray_deck_m3_v3", deck, (92.0, 175.0, 0.0)),
        ("01_suction_tray_v2", tray, (72.5, 53.0, 0.0)),
        ("03a_dock_guide_left_v1", guide_l, (215.5, 224.0, 0.0)),
        ("03b_dock_guide_right_v1", guide_r, (215.5, 174.0, 0.0)),
    ]
    for idx, (px, py) in enumerate([(165.0, 26.0), (197.0, 26.0), (229.0, 26.0), (165.0, 58.0), (197.0, 58.0), (229.0, 58.0)], 1):
        plate_items.append((f"04_dummy_608_{idx}", dummy, (px, py, 0.0)))

    _check_plate_bounds(plate_items, bed=256.0)
    _write_3mf_objects(OUT_DIR / "00_first_test_plate_256x256.3mf", plate_items)

    print(json.dumps({"out_dir": str(OUT_DIR), "parts": report, "plate_items": len(plate_items)}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
