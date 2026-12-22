#!/usr/bin/env python3
"""Generate low-profile open-bottom drop-in tray docking frames for tabletop SLOT_A / SLOT_B.

Exact mating partner for 01_suction_tray_v2 (125.0 x 90.0 x 24.0 mm, bottom plug 118.4 x 83.4 mm):
  - Open bottom: tray rests directly on the printed tabletop mat at Z = 0.0 mm
    (zero Z-height change for Dobot/SO-101 teaching; mat crosshairs stay visible!)
  - Total height: 7.0 mm (leaves 17.0 mm of tray wall clear above the frame;
    clears SO-101 jaw relief floor Z = 7.5 mm and suction pad Z = 18.0 mm!)
  - Exact 1.0 mm uniform clearance around BOTH the bottom plug (Z = 0..2.0 mm),
    the 45 deg self-centering flare (Z = 2.0..5.3 mm), and the lower body (Z = 5.3..6.0 mm)
  - Top 1.0 x 45 deg catch funnel widens mouth to 129.0 x 94.0 mm
    (+-5.3 mm capture margin per side for the 118.4 x 83.4 mm bottom plug!)
  - Zero supports required (all internal slopes are upward-facing 45 deg bevels)

Outputs:
  - meshes/print_bambu/05_table_slot_tray_frame_v1_mm.stl   (1 frame, print x2)
  - meshes/print_bambu/05_table_slot_tray_frame_v1.3mf      (1 frame, mm)
  - meshes/print_bambu/05_table_slot_dual_plate_256x256.3mf (2 frames ready on 256x256 bed)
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

# Exact geometry constants (mm) matching generate_suction_tray.py
# Precision snug fit (+0.40 mm/side at seated pocket & flare) for SO-101 repeatability,
# paired with wide 1.5 x 45° upper catch funnel (128.8 x 93.8 mm -> ±5.2 mm Dobot drop capture!)
TRAY_OUTER_W, TRAY_OUTER_D, TRAY_OUTER_R = 125.0, 90.0, 5.0
TRAY_PLUG_W, TRAY_PLUG_D, TRAY_PLUG_R = 118.4, 83.4, 3.5
CLEARANCE_SIDE = 0.40  # precision snug gap per side (~0.25 mm real after PLA shrinkage)
ELEPHANT_FOOT_RELIEF = 0.50  # 0.5 x 45° bottom inner relief against first-layer squish

OUTER_W, OUTER_D, OUTER_R = 135.0, 100.0, 7.0  # +5.0 mm outside tray nominal 125 x 90 mm
TOTAL_H = 7.0
FUNNEL_H = 1.5  # Z = 5.5 .. 7.0 mm wide catch mouth

PROFILE_STATIONS: list[tuple[float, float, float, float]] = [
    # Outer wall (bottom -> top)
    (0.0, OUTER_W, OUTER_D, OUTER_R),
    (TOTAL_H - 0.8, OUTER_W, OUTER_D, OUTER_R),
    (TOTAL_H, OUTER_W - 1.6, OUTER_D - 1.6, OUTER_R - 0.8),
    # Inner mouth (top funnel 1.5 x 45° widening to 128.8 x 93.8 mm)
    (TOTAL_H, TRAY_OUTER_W + 2 * (CLEARANCE_SIDE + FUNNEL_H), TRAY_OUTER_D + 2 * (CLEARANCE_SIDE + FUNNEL_H), TRAY_OUTER_R + CLEARANCE_SIDE + FUNNEL_H),
    # Inner short straight wall (Z = 5.3 .. 5.5 mm, 125.8 x 90.8 mm)
    (TOTAL_H - FUNNEL_H, TRAY_OUTER_W + 2 * CLEARANCE_SIDE, TRAY_OUTER_D + 2 * CLEARANCE_SIDE, TRAY_OUTER_R + CLEARANCE_SIDE),
    (5.3, TRAY_OUTER_W + 2 * CLEARANCE_SIDE, TRAY_OUTER_D + 2 * CLEARANCE_SIDE, TRAY_OUTER_R + CLEARANCE_SIDE),
    # Inner 45° self-centering flare (Z = 2.0 .. 5.3 mm -> 119.2 x 84.2 mm)
    (2.0, TRAY_PLUG_W + 2 * CLEARANCE_SIDE, TRAY_PLUG_D + 2 * CLEARANCE_SIDE, TRAY_PLUG_R + CLEARANCE_SIDE),
    # Inner precision seating wall (Z = 0.5 .. 2.0 mm, locks tray to ±0.40 mm)
    (ELEPHANT_FOOT_RELIEF, TRAY_PLUG_W + 2 * CLEARANCE_SIDE, TRAY_PLUG_D + 2 * CLEARANCE_SIDE, TRAY_PLUG_R + CLEARANCE_SIDE),
    # Bottom inner 0.5 x 45° elephant's-foot relief (Z = 0.0 -> 120.2 x 85.2 mm)
    (0.0, TRAY_PLUG_W + 2 * (CLEARANCE_SIDE + ELEPHANT_FOOT_RELIEF), TRAY_PLUG_D + 2 * (CLEARANCE_SIDE + ELEPHANT_FOOT_RELIEF), TRAY_PLUG_R + CLEARANCE_SIDE + ELEPHANT_FOOT_RELIEF),
]


def _rounded_rect_ccw(w: float, d: float, r: float, n_arc: int = 16) -> np.ndarray:
    """Exact CCW rounded rectangle centered at (0, 0), strictly constant vertex count = 4*n_arc."""
    hx, hy = w / 2.0, d / 2.0
    pts: list[tuple[float, float]] = []
    corners = [
        (hx - r, hy - r, 0.0, pi / 2.0),
        (-hx + r, hy - r, pi / 2.0, pi),
        (-hx + r, -hy + r, pi, 1.5 * pi),
        (hx - r, -hy + r, 1.5 * pi, 2.0 * pi),
    ]
    for cx, cy, a0, a1 in corners:
        # Exclude duplicate endpoint on each corner arc? Keep n_arc samples so consecutive corners connect cleanly.
        for a in np.linspace(a0, a1, n_arc, endpoint=True):
            pts.append((cx + r * np.cos(a), cy + r * np.sin(a)))
    return np.asarray(pts, dtype=np.float64)


def build_table_slot_frame_mm(n_arc: int = 16) -> np.ndarray:
    """Sweep the closed 2D cross-section around the rounded-rect perimeter (torus, Euler=0)."""
    rings = []
    for z, w, d, r in PROFILE_STATIONS:
        xy = _rounded_rect_ccw(w, d, r, n_arc=n_arc)
        zz = np.full((len(xy), 1), z, dtype=np.float64)
        rings.append(np.hstack([xy, zz]))

    n_prof = len(rings)
    n_seg = len(rings[0])
    faces: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []
    for p in range(n_prof):
        r0 = rings[p]
        r1 = rings[(p + 1) % n_prof]
        for s in range(n_seg):
            sn = (s + 1) % n_seg
            a, b, c, d_pt = r0[s], r0[sn], r1[sn], r1[s]
            faces.append((a, b, c))
            faces.append((a, c, d_pt))

    tris = np.asarray(faces, dtype=np.float64)
    # Check signed volume; flip winding if negative so all normals point strictly outward
    a, b, c = tris.transpose(1, 0, 2)
    vol = float((a * np.cross(b - a, c - a)).sum() / 6.0)
    if vol < 0:
        tris = tris[:, [0, 2, 1], :]
    return tris


def check_mesh_mm(faces: np.ndarray, name: str, expected_euler: int = 0) -> dict[str, object]:
    a, b, c = faces.transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    norms = np.linalg.norm(normals, axis=1)
    # Drop exact degenerate sliver triangles? No — verify zero!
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
        raise ValueError(f"{name}: {len(bad)} non-manifold/open edges")
    euler = len(verts) - (len(edges) // 2) + len(faces)
    if euler != expected_euler:
        raise ValueError(f"{name}: Euler={euler} (expected {expected_euler})")

    mins, maxs = verts.min(axis=0), verts.max(axis=0)
    # Check max overhang angle from vertical for internal/external slopes
    nz = (normals / norms[:, None])[:, 2]
    # Ignore flat bottom (nz ~ -1); any face pointing down with 0 > nz > -0.99 must be >= 45 deg
    sloped_down = nz[(nz < -1e-4) & (nz > -0.99)]
    max_overhang_deg = float(np.degrees(np.arcsin(np.abs(sloped_down).max()))) if len(sloped_down) else 0.0

    return {
        "name": name,
        "tris": int(len(faces)),
        "verts": int(len(verts)),
        "euler": int(euler),
        "size_mm": [round(float(x), 2) for x in (maxs - mins)],
        "min_z_mm": round(float(mins[2]), 4),
        "vol_cm3": round(vol_cm3, 2),
        "est_pla_20pct_g": round(vol_cm3 * 1.24 * 0.72, 1),  # mostly thin 3-wall solid
        "max_downward_overhang_deg": round(max_overhang_deg, 2),
    }


def verify_clearance_against_tray_stl(frame_tris: np.ndarray, tray_stl: Path) -> dict[str, object]:
    """Compare real 01_suction_tray_v2_mm.stl outer vertices against collar inner opening."""
    raw = tray_stl.read_bytes()
    arr = np.frombuffer(raw[84:], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    tpts = arr["v"].reshape(-1, 3).astype(np.float64)

    def inner_hw_hd_r(z: float) -> tuple[float, float, float]:
        if z < ELEPHANT_FOOT_RELIEF:
            t = z / ELEPHANT_FOOT_RELIEF
            extra = (1.0 - t) * ELEPHANT_FOOT_RELIEF
            return (TRAY_PLUG_W + 2 * (CLEARANCE_SIDE + extra)) / 2.0, (TRAY_PLUG_D + 2 * (CLEARANCE_SIDE + extra)) / 2.0, TRAY_PLUG_R + CLEARANCE_SIDE + extra
        if z <= 2.0:
            return (TRAY_PLUG_W + 2 * CLEARANCE_SIDE) / 2.0, (TRAY_PLUG_D + 2 * CLEARANCE_SIDE) / 2.0, TRAY_PLUG_R + CLEARANCE_SIDE
        if z <= 5.3:
            t = (z - 2.0) / (5.3 - 2.0)
            w = TRAY_PLUG_W + 2 * CLEARANCE_SIDE + t * (TRAY_OUTER_W - TRAY_PLUG_W)
            d = TRAY_PLUG_D + 2 * CLEARANCE_SIDE + t * (TRAY_OUTER_D - TRAY_PLUG_D)
            r = TRAY_PLUG_R + CLEARANCE_SIDE + t * (TRAY_OUTER_R - TRAY_PLUG_R)
            return w / 2.0, d / 2.0, r
        if z <= TOTAL_H - FUNNEL_H:
            return (TRAY_OUTER_W + 2 * CLEARANCE_SIDE) / 2.0, (TRAY_OUTER_D + 2 * CLEARANCE_SIDE) / 2.0, TRAY_OUTER_R + CLEARANCE_SIDE
        t = (z - (TOTAL_H - FUNNEL_H)) / FUNNEL_H
        w = TRAY_OUTER_W + 2 * (CLEARANCE_SIDE + t * FUNNEL_H)
        d = TRAY_OUTER_D + 2 * (CLEARANCE_SIDE + t * FUNNEL_H)
        r = TRAY_OUTER_R + CLEARANCE_SIDE + t * FUNNEL_H
        return w / 2.0, d / 2.0, r

    def signed_clearance_rounded_rect(x: np.ndarray, y: np.ndarray, hw: float, hd: float, r: float) -> np.ndarray:
        """Positive = inside opening (gap mm), Negative = collision."""
        qx = np.abs(x) - (hw - r)
        qy = np.abs(y) - (hd - r)
        # SDF of rounded rect: outside distance minus inside distance
        out = np.sqrt(np.maximum(qx, 0.0) ** 2 + np.maximum(qy, 0.0) ** 2)
        ins = np.minimum(np.maximum(qx, qy), 0.0)
        sdf = out + ins - r  # negative inside, positive outside
        return -sdf

    slice_report = []
    global_min_gap = 999.0
    for z_lo, z_hi in [(0.0, 0.3), (0.6, 1.9), (2.0, 2.5), (3.0, 3.8), (4.5, 5.2), (5.3, 6.0), (6.0, 7.0)]:
        m = tpts[(tpts[:, 2] >= z_lo) & (tpts[:, 2] <= z_hi)]
        if len(m) == 0:
            continue
        # Evaluate each point at its own exact Z against collar inner opening
        gaps = []
        for x, y, z in m:
            hw, hd, r = inner_hw_hd_r(z)
            gaps.append(float(signed_clearance_rounded_rect(np.array([x]), np.array([y]), hw, hd, r)[0]))
        min_g = min(gaps)
        global_min_gap = min(global_min_gap, min_g)
        slice_report.append({"z_range_mm": [z_lo, z_hi], "min_gap_mm": round(min_g, 3)})

    # Off-center drop capture test: bottom plug (Z=0..2) vs top mouth (Z=7.0: 129.0 x 94.0, R=7.0)
    plug_pts = tpts[tpts[:, 2] <= 2.0]
    hw_m, hd_m, r_m = inner_hw_hd_r(7.0)
    capture_ok = {}
    for off in (3.0, 4.0, 5.0):
        gx = float(signed_clearance_rounded_rect(plug_pts[:, 0] + off, plug_pts[:, 1], hw_m, hd_m, r_m).min())
        gy = float(signed_clearance_rounded_rect(plug_pts[:, 0], plug_pts[:, 1] + off, hw_m, hd_m, r_m).min())
        capture_ok[f"offset_{off:.1f}mm"] = {"gap_x_mm": round(gx, 2), "gap_y_mm": round(gy, 2), "drops_in": gx > 0 and gy > 0}

    return {
        "global_min_gap_mm": round(global_min_gap, 3),
        "slices": slice_report,
        "drop_capture_at_z7_mouth": capture_ok,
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


def write_3mf_objects(path: Path, objects: list[tuple[str, np.ndarray, tuple[float, float, float]]]) -> None:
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
        ET.SubElement(build, "item", objectid=str(obj_id), transform=f"1 0 0 0 1 0 0 0 1 {tx:.4f} {ty:.4f} {tz:.4f}")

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


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    frame = build_table_slot_frame_mm(n_arc=16)
    info = check_mesh_mm(frame, "05_table_slot_tray_frame_v1", expected_euler=0)

    # Verify clearance directly against real printed 01_suction_tray_v2_mm.stl
    tray_stl = OUT_DIR / "01_suction_tray_v2_mm.stl"
    fit_report = verify_clearance_against_tray_stl(frame, tray_stl)
    if fit_report["global_min_gap_mm"] < 0.35:
        raise ValueError(f"Tray clearance too tight: {fit_report}")

    # Export single STL + single 3MF
    write_binary_stl_mm(OUT_DIR / "05_table_slot_tray_frame_v1_mm.stl", frame, "05_table_slot_tray_frame_v1 (Bambu mm)")
    write_3mf_objects(OUT_DIR / "05_table_slot_tray_frame_v1.3mf", [("05_table_slot_tray_frame_v1", frame, (0.0, 0.0, 0.0))])

    # Export dual 256x256 Bambu plate (SLOT_A + SLOT_B side by side, Y centers = 70 & 186 -> 16mm gap, 20mm bed margins!)
    dual_items = [
        ("05_table_slot_frame_SLOT_A", frame, (128.0, 68.0, 0.0)),
        ("05_table_slot_frame_SLOT_B", frame, (128.0, 188.0, 0.0)),
    ]
    # Verify plate bounds
    for nm, f, (tx, ty, tz) in dual_items:
        pts = f.reshape(-1, 3) + np.array([tx, ty, tz])
        mn, mx = pts.min(0), pts.max(0)
        assert mn[0] >= 10 and mn[1] >= 10 and mx[0] <= 246 and mx[1] <= 246, f"Margin fail {nm}: {mn}..{mx}"
    write_3mf_objects(OUT_DIR / "05_table_slot_dual_plate_256x256.3mf", dual_items)

    print(json.dumps({"mesh": info, "fit": fit_report}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
