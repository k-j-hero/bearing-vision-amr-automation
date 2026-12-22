"""Compare two torque-off recordings of a deliberately isolated joint."""
import argparse
import json
from pathlib import Path

AXES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")


def read(path):
    return json.loads(path.read_text())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("reference", type=Path)
    parser.add_argument("moved", type=Path)
    parser.add_argument("axis", choices=AXES[:-1])
    args = parser.parse_args()
    ref, moved = (read(p) for p in (args.reference, args.moved))
    for item in (ref, moved):
        if item.get("format") != "measurement-only" or item.get("robot_targets_valid") is not False:
            raise ValueError("토크 OFF 관절 기록이 필요합니다")
    for key in ("board", "calibration", "pocket"):
        if ref[key] != moved[key]:
            raise ValueError(f"두 기록의 {key} 불일치")
    delta = {a: moved["current_ticks"][a] - ref["current_ticks"][a] for a in AXES}
    print("엔코더 변화", delta)
    others = {a: count for a, count in delta.items() if a != args.axis and abs(count) > 6}
    value = delta[args.axis]
    if not 10 <= abs(value) <= 250:
        raise ValueError("관측할 축의 회전량이 너무 작거나 큽니다")
    if sum(abs(n) for n in others.values()) >= abs(value) / 2:
        raise ValueError(f"다른 축의 변화도 커서 방향을 판단하기 어렵습니다 {others}")
    if others:
        print("함께 움직인 축", others)
    # The person at the device must identify which physical joint changed direction.
    # A dominant encoder delta alone does not identify the positive axis.
    print(args.axis, "관측한 방향의 부호", "+" if value > 0 else "-")


if __name__ == "__main__":
    main()
