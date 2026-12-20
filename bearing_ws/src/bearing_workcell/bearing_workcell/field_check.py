"""Read-only inventory for the two alternative Part A hosts. Never opens the arm."""
import argparse
from importlib import import_module
import json
import os
from pathlib import Path
import platform
import sys

from .settings import CFG, NET, VISION


def inventory(host, serial=None, axes=None):
    checks, detail = {}, {}

    def probe(name, read):
        try:
            value = read()
            checks[name] = bool(value)
            detail[name] = value
        except Exception as exc:
            checks[name] = False
            detail[name] = type(exc).__name__ + ': ' + str(exc)

    def cameras():
        rs = import_module('pyrealsense2')
        devices = list(rs.context().query_devices())
        names = [d.get_info(rs.camera_info.name) for d in devices]
        detail['camera_models'] = names
        matches = [d for name, d in zip(names, devices) if 'D435I' in name.upper()
                   and (not serial or d.get_info(rs.camera_info.serial_number) == serial)]
        return len(matches) == 1

    def profile():
        from .field_arm import load_axes
        return bool(axes and load_axes(axes))

    port = Path(CFG['hardware_ports']['so101_serial'])
    probe('host', lambda: (Path('/etc/nv_tegra_release').exists() if host == 'jetson'
                           else platform.machine() in ('x86_64', 'amd64')))
    probe('ros', lambda: os.getenv('ROS_DISTRO') == 'humble' and
          os.getenv('RMW_IMPLEMENTATION') == 'rmw_cyclonedds_cpp' and
          os.getenv('ROS_DOMAIN_ID') == str(NET['ros_domain_id']))
    for name in ('bearing_interfaces.action', 'bearing_workcell_interfaces.srv',
                 'serial', 'cv2', 'pyrealsense2', 'torch', 'ultralytics'):
        probe(name, lambda: getattr(import_module(name), '__version__', 'loaded'))
    probe('cuda', lambda: import_module('torch').cuda.is_available())
    probe('d435i', cameras)
    probe('so101_port', lambda: port.is_char_device() and os.access(port, os.R_OK | os.W_OK))
    probe('axes', profile)
    probe('real_config', lambda: CFG['system']['mode'] == 'real' and
          VISION['camera_model'] == 'realsense_d435i' and not VISION['wrist_camera_enabled'])
    return dict(host=host, python=platform.python_version(), mode=CFG['system']['mode'],
                local_only=os.getenv('ROS_LOCALHOST_ONLY'), motion_enabled=False,
                checks=checks, detail=detail, missing=[k for k, v in checks.items() if not v])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', choices=['jetson', 'laptop'], required=True)
    parser.add_argument('--serial')
    parser.add_argument('--axes', type=Path)
    args = parser.parse_args()
    report = inventory(**vars(args))
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 2 if report['missing'] else 0


if __name__ == '__main__':
    sys.exit(main())
