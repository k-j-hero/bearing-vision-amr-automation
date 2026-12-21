"""Read the team's frozen network and motor limits without a ROS dependency."""

from ipaddress import IPv4Address
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent
CONFIG = ROOT.parents[1] / "bearing_interfaces" / "config" / "config.yaml"
DOC = yaml.safe_load(CONFIG.read_text(encoding="utf8"))
JETSON_IP = str(IPv4Address(DOC["network"]["hil_jetson_ip"]))
DRIVE_SCALE = {
    "velocity_limit": DOC["safety_limits"]["so101_max_vel_scale"],
    "acceleration_limit": DOC["safety_limits"]["so101_max_acc_scale"],
}
if not all(type(n) in (float, int) and 0 < n <= 1 for n in DRIVE_SCALE.values()):
    raise ValueError("공용 SO-101 속도 또는 가속도 비율 오류")
DEV_DIR = ROOT.parents[3] / DOC["system"]["log_dir"] / "so101_field"
if not DEV_DIR.resolve().is_relative_to((ROOT.parents[3] / "logs/dev").resolve()):
    raise ValueError("단독 시험은 logs/dev 아래에서만 기록합니다")
