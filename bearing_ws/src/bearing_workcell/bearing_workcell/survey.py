"""Offline only. Compare a measured layout and inspection errors with the team datum."""
import argparse
import csv
from math import atan2, degrees
from pathlib import Path

import numpy as np

from .hardware import handoff_check
from .kinematics import solve
from .settings import BENCH, CFG, OFFSETS
from .tray import T, pockets


def pattern(reference_mm, observed_mm):
    """Fit a 2D similarity per height. Values are diagnostics and never drive robot motion."""
    x, y = [np.asarray(points, float) for points in (reference_mm, observed_mm)]
    if (x.ndim != 2 or x.shape != y.shape or x.shape[1] != 2 or len(x) < 4
            or not np.isfinite([x,y]).all()):
        raise ValueError('Need >=4 finite xy pairs')
    centre = x.mean(0)
    a, b = x-centre, y-y.mean(0)
    if np.linalg.matrix_rank(a) < 2 or np.linalg.matrix_rank(b) < 2:
        raise ValueError('Distribute points across both axes')
    u, singular, vt = np.linalg.svd(a.T@b)
    rot = u@vt
    if np.linalg.det(rot) < 0:
        raise ValueError('Check swapped axes, mirror image or mismatched point IDs')
    scale = singular.sum()/(a*a).sum()
    delta = y-x
    residual = np.linalg.norm(b-scale*a@rot, axis=1)
    return dict(bias_mm=delta.mean(0).round(3).tolist(),
                yaw_deg=round(degrees(atan2(rot[0,1], rot[0,0])), 4),
                scale_pct=round((scale-1)*100, 4),
                raw_max_mm=round(np.linalg.norm(delta, axis=1).max(), 3),
                fit_max_mm=round(residual.max(), 3))


def check_layout():
    h = BENCH['handoff']
    part = BENCH['bearings']['608ZZ']
    nominal_mass = h['dry_mass_kg'] + CFG['system']['tray_capacity']*part[3]
    print(f'608ZZ × 6, 추정 하중 {nominal_mass*1000:.1f} g · 툴과 부착물 별도')
    for label in ('slot_a_origin','slot_b_origin','tb3_dock_deck'):
        point = OFFSETS[label]
        radius, yaw = handoff_check(point, nominal_mass)
        print(f'{label} · Magician 수평 반경 {radius*1000:.1f} mm, 상대각 {yaw:.2f}°')
        if label.startswith('slot'):
            for dx,dy in pockets():
                for z in (h['pre_place_m'], T['floor_m']+part[2]/2+h['drop_clearance_m']):
                    solve(point[0]+dx, point[1]+dy, point[2]+z, h['hold_rad'])
            print('6포켓 상부와 하강점 IK 통과 · 경로 충돌 검증 별도')
    x,y,z = OFFSETS['conveyor_pick_zone']
    dz = OFFSETS['camera_d435i'][2] - z - part[2]
    lateral = np.linalg.norm(np.array([x,y])-OFFSETS['camera_d435i'][:2])
    print(f'픽 지점 광축 거리 {lateral*1000:.1f} mm, 높이 오차 10 mm의 XY 영향 약 {10*lateral/dz:.2f} mm')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('measurements', nargs='?', type=Path)
    args = parser.parse_args()
    check_layout()
    if args.measurements:
        groups = {}
        with args.measurements.open(encoding='utf-8-sig', newline='') as stream:
            for row in csv.DictReader(stream):
                group = (row['source'], float(row['plane_z_mm']))
                groups.setdefault(group, []).append([float(row[key]) for key in
                    ['ref_x_mm','ref_y_mm','observed_x_mm','observed_y_mm']])
        if not groups:
            parser.error('No field observations')
        for key, points in groups.items():
            p = np.array(points)
            print(key, pattern(p[:,:2], p[:,2:]))


if __name__ == '__main__':
    main()
