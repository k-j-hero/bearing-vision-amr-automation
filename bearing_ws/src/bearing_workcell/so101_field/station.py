"""Local camera and calibration tools. No serial bus or motor commands."""

import json
import sys
import time
from argparse import ArgumentParser
from pathlib import Path

import cv2 as cv
import numpy as np

from alignment import LocalMap, digest, field_files
from live_vision import Camera, Tracker, acquire
from offsets import measure
from so101 import AXES, CAL, POCKETS, PORT, load, require


def write(path, obj):
    with path.open("x", encoding="utf8") as fp:
        json.dump(obj, fp, ensure_ascii=False, indent=2)


def initialize(d, *, a1_only=False, jetson_local=False):
    d.mkdir(parents=True, exist_ok=False)
    root = Path(__file__).resolve().parent
    cams = sorted(str(p) for p in Path("/dev/v4l/by-id").glob("*index0"))
    cfg = load(root / "cell.template.json")
    if len(cams) == 1:
        cfg["camera"] = cams[0]
    if a1_only or jetson_local:
        cfg["camera"] = next((p for p in cams if "Innomaker-U20CAM-720P_SN0001" in p), None)
        cfg["relay"].pop("type")  # Direct Jetson GPIO, no SSH to itself.
    if a1_only:
        cfg["a1_only"] = True
        regions = cfg["regions"]
        regions["pockets"] = {"A1": regions["pockets"]["A1"]}
        del regions["B"]
    write(d / "cell.json", cfg)
    spec = {"radius_px": None, "max_delta_tick": None, "observations": []}
    maps = {"shared_pick": spec}
    for p in cfg["regions"]["pockets"]:
        maps[p] = {"pick": "shared_pick", "place": spec}
        profile = load(root / "profile.contact.template.json")
        profile["pocket"] = p
        write(d / (p + ".review.json"), profile)
    write(d / "maps.json", maps)
    print("카메라 후보", cams)
    print("미검토 양식 작성", d)


def camera_ref(d, name, *, validate=None):
    path = d / (name + ".png")
    require(not path.exists(), "기존 기준 사진이 있습니다.")
    cam_path = load(d / "cell.json")["camera"]
    with Camera(cam_path) as cam:
        seq = cam.latest()[0]
        frames = []
        for _ in range(5):
            seq, _stamp, img = cam.next(seq)
            frames.append(img)
    require(
        max(float(np.mean(cv.absdiff(f, frames[0]))) for f in frames) < 6,
        "촬영 중 화면 변화가 큽니다.",
    )
    if validate is not None:
        validate(frames[-1])
    ok, encoded = cv.imencode(".png", frames[-1])
    require(ok, "기준 영상 저장 오류")
    with path.open("xb") as f:
        f.write(encoded.tobytes())
    print(path)


def labels(d):
    return ["A1"] if load(d / "cell.json").get("a1_only") is True else POCKETS


def review_hashes(d):
    routes = {p: digest(d / (p + ".json")) for p in labels(d)}
    for p in routes:
        require(
            load(d / (p + ".review.json"))["route_sha256"] == routes[p],
            "경로와 확인 자료가 다릅니다. station.py route-hashes 로 검토 " + p,
        )
    print(json.dumps({name: digest(d / name) for name in field_files(a1_only=len(routes) == 1)}, indent=2))


def fit_file(path):
    # A dataset is one baseline plus pairs of observed relative displacements
    # and stopped, torque-off arm readings. No fabricated encoder targets.
    d = load(path)

    def ticks(name):
        r = load(path.parent / name)
        require(
            r["format"] == "measurement-only"
            and r["calibration"] == CAL
            and r["board"] == PORT
            and r["pocket"] == d["pocket"],
            "다른 보정 또는 포켓",
        )
        return np.array([r["current_ticks"][n] for n in AXES[:5]], dtype=int)

    origin = ticks(d["origin"])
    rows = [[0, 0, 0, 0, 0, 0, 0]]
    for du, dv, file in d["samples"]:
        rows.append([du, dv, *(ticks(file) - origin).tolist()])
    spec = {
        "radius_px": d["radius_px"],
        "max_delta_tick": d["max_delta_tick"],
        "observations": rows,
    }
    LocalMap(spec)
    print(json.dumps(spec, indent=2))


def main():
    ap = ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in [
        "init",
        "empty",
        "full",
        "watch",
        "offset",
        "route-hashes",
        "hashes",
        "fit",
        "check-images",
    ]:
        s = sub.add_parser(name)
        s.add_argument("path", type=Path)
        if name == "init":
            s.add_argument("--jetson-local", action="store_true")
        if name == "offset":
            s.add_argument("label", choices=POCKETS)
    a = ap.parse_args()
    d = a.path
    if a.cmd == "init":
        return initialize(d, jetson_local=a.jetson_local)
    if a.cmd in ("empty", "full"):
        return camera_ref(d, a.cmd)
    if a.cmd == "fit":
        return fit_file(d)
    if a.cmd == "hashes":
        return review_hashes(d)
    if a.cmd == "route-hashes":
        print(json.dumps({p: digest(d / (p + ".json")) for p in labels(d)}, indent=2))
        return
    cfg = load(d / "cell.json")
    if a.cmd == "watch":
        with Camera(cfg["camera"]) as cam:
            seq = -1
            while True:
                seq, _stamp, img = cam.next(seq)
                try:
                    print(seq, measure(img), flush=True)
                except ValueError as e:
                    print(seq, e, flush=True)
                time.sleep(0.15)
    t = Tracker(cv.imread(str(d / "empty.png"), 0), cv.imread(str(d / "full.png"), 0), cfg)
    if a.cmd == "check-images":
        print("기준 영상 구분 검사 통과")
        return
    with Camera(cfg["camera"]) as cam:
        v = acquire(cam, t, a.label, "before", lambda: None, 10.0)
        print("팔 기준 픽셀 차이", {"pick": v[:2].tolist(), "tray": v[2:4].tolist()})


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, Exception) as e:
        print("중단", str(e) or type(e).__name__, file=sys.stderr)
        sys.exit(2)
