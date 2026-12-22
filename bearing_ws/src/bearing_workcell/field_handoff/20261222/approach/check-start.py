"""Offline screening of a first empty-gripper approach from a recorded pose."""
import csv
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

from a1 import locate
from offsets import match, project
from bearing_workcell.kinematics import BENCH, JOINTS, OFFSETS, _frames, forward, solve
from bearing_workcell.hardware import SERVO


def main(site, survey, output):
    def read(name, folder=site):
        return json.loads((folder / (name + ".json")).read_text())

    start = read("ik-approach-start-clear", survey)
    cal = read("current")
    live = read("motors-live")
    zero = read("ik-zero", survey)
    base = read("survey-base", survey)
    assert start["calibration"] == zero["calibration"] == cal
    assert start["robot_targets_valid"] is False and zero["robot_targets_valid"] is False
    # Measured direction evidence from the manual direction readings.
    signs = np.ones(5)
    axes = JOINTS[:5]
    step = math.tau / 4096
    zero_q = np.array([zero["current_ticks"][k] for k in axes])
    rec = np.array([start["current_ticks"][k] for k in axes])
    now = np.array([live[k]["tick"] for k in axes])
    OFFSETS["so101_base"] = (np.array(base["base_xyz_mm"]) / 1000).tolist()
    yaw = BENCH["base_yaw_rad"] = math.radians(base["yaw_deg"])
    cos, sin = math.cos(yaw), math.sin(yaw)
    t = np.array([[cos, -sin, 0], [sin, cos, 0], [0, 0, 1]])
    b = np.array(OFFSETS["so101_base"])
    bounds = _frames()[1]
    tick_bounds = np.array([[cal[k]["range_min"], cal[k]["range_max"]] for k in axes])
    radial_window = np.asarray(SERVO["radial_window_m"]) * 1000

    path = site / "frame.jpg"
    frame = cv2.imread(str(path), 0)
    pick, a1 = locate(frame)
    delta = match(frame, (603, 489), (52, 52), threshold=0.94)
    xy_mm = project(pick - delta, 67)
    print("PICK pixel", pick.round(2).tolist(), "A1 pixel", a1.round(2).tolist())
    print("Estimated pick XY mm", xy_mm.round(2).tolist(), "base mm", base["base_xyz_mm"])
    print("Max difference from recorded START, ticks", max(abs(rec - now)))
    print("Recorded and live gripper width ticks",start["current_ticks"]["gripper"], live["gripper"]["tick"])

    reports = []
    for name, start_ticks in (("recorded_start", rec), ("live_start", now)):
        q0 = (start_ticks - zero_q) * step * signs
        p0 = forward(q0)[0]
        print(name, "estimated TCP XYZ mm", ((t @ p0 + b) * 1000).round(2).tolist(),
              "radial mm", round(np.linalg.norm(p0[:2]) * 1000, 2))
        for clearance in (10, 15, 20, 25):
            try:
                q1 = np.array(solve(*np.r_[xy_mm, 60 + clearance] / 1000)[:5])
            except ValueError as exc:
                print(name, "clearance", clearance, exc)
                continue
            samples = max(2, int(np.ceil(max(abs(q1-q0))/step))+1)
            poses = np.linspace(q0, q1, samples)
            positions = np.array([forward(q)[0] for q in poses])
            world = (positions @ t.T + b) * 1000
            radial = np.linalg.norm(positions[:, :2], axis=1) * 1000
            tick = np.rint(zero_q + poses / step * signs)
            tick_margin = int(np.minimum(tick - tick_bounds[:, 0], tick_bounds[:, 1] - tick).min())
            bad_angle = int(np.count_nonzero(np.any((poses < bounds[0]) | (poses > bounds[1]), axis=1)))
            bad_radial = int(np.count_nonzero((radial < radial_window[0]) | (radial > radial_window[1])))
            result = [name, clearance, samples, round(float(world[:, 2].min()), 2),
                      round(float(radial.min()), 2), round(float(radial.max()), 2),
                      bad_radial, tick_margin, bad_angle, False]
            reports.append(result)
            print("candidate", result)
    with output.open("x", newline="") as fp:
        writer = csv.writer(fp, lineterminator="\n")
        writer.writerow(["reference", "goal_height_above_board_mm", "samples", "minimum_tcp_height_mm",
                         "minimum_radial_mm", "maximum_radial_mm", "radial_limit_violations",
                         "minimum_joint_margin_ticks", "model_joint_limit_violations",
                         "verified_for_motion"])
        writer.writerows(reports)
    print("No encoder targets saved. Link, gripper, and tray clearances are not certified by this screen.")


if __name__=="__main__":
    site = Path(__file__).resolve().parent
    main(site, site.parent / "measurements", Path(sys.argv[1]))
