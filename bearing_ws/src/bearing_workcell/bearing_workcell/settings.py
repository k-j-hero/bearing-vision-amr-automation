"""Read the installed contract and local fixture dimensions separately."""
from math import hypot, isfinite
from pathlib import Path
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import yaml


SHARE = Path(get_package_share_directory('bearing_workcell'))
INTERFACES = Path(get_package_share_directory('bearing_interfaces'))
CFG = yaml.safe_load((INTERFACES / 'config/config.yaml').read_text())
BENCH = yaml.safe_load((SHARE / 'config/bench.yaml').read_text())
OFFSETS = CFG['workspace_offsets_m']
VISION = CFG['vision']
# Override only the local simulated cell. field_host.activate() replaces both
# dictionaries in place from a site survey before field modules are loaded.
if CFG['system']['mode'] in ('sim', 'mock'):
    OFFSETS['conveyor_pick_zone'][2] = VISION['conveyor_surface_z_m'] = BENCH['belt_surface_z_m']
NET = CFG['network']
UNIT = NET['conveyor_modbus_unit_id']
PORT = NET['conveyor_modbus_port']
LOCAL = 'localhost'
ARM = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
BELT_FRAME = 'belt_camera_optical_frame'
TRAJECTORY = '/so101/joint_trajectory_controller/joint_trajectory'
STATES = '/so101/joint_states'


def is_belt_frame(info):
    return getattr(getattr(info, 'header', None), 'frame_id', None) == BELT_FRAME


def local_only():
    if os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Local bench requires ROS_LOCALHOST_ONLY=1')
    if os.getenv('ROS_DOMAIN_ID') != str(NET['ros_domain_id']):
        raise RuntimeError('Source .vscode/part-a.bash first')


def timeout(name):
    return CFG['timeouts_ms'][name] / 1000.0


def resolution(compressed):
    key = 'hil_image_' if compressed else 'image_'
    return VISION[key + 'width'], VISION[key + 'height']


def model():
    path = SHARE / 'models/so101/so101_new_calib.urdf'
    if not path.is_file():
        raise FileNotFoundError('Check models/so101 and rebuild bearing_workcell')
    return ET.parse(path).getroot()


def belt_travel_m():
    """Simulated feed between two inset points on the flat upper run."""
    flat, margin = BENCH['roller_spacing_m'], BENCH['belt_end_margin_m']
    if not 0 < 2*margin < flat < BENCH['belt_length_m'] <= BENCH['body_length_m']:
        raise ValueError('Inconsistent flat run, end margin or conveyor length')
    return flat - 2*margin


def bearing_position(fraction, part='608ZZ'):
    x, y, z = OFFSETS['conveyor_pick_zone']
    travel = belt_travel_m()
    return (x, y - (1 - fraction) * travel,
            OFFSETS['table_height_abs'] + z + BENCH['bearings'][part][2] / 2)


def sim_entry_window():
    """Half-widths of the opt-in simulated loose feed, never a field tolerance."""
    if (os.getenv('BEARING_SIM_RANDOM_ENTRY') != '1' or
            CFG['system']['mode'] not in ('sim', 'mock')):
        return 0., 0.
    x, y = BENCH['spawn_half_range_m']
    if not (0 <= x <= .015 and 0 <= y <= .008):
        raise ValueError('Invalid simulated entry envelope')
    return x, y


def entry_error_m(dx, dy, dz=0.):
    """Distance to the entry rectangle. Z and part-to-gripper checks remain tight."""
    if not all(isfinite(v) for v in (dx, dy, dz)):
        return float('inf')
    x, y = sim_entry_window()
    return hypot(max(0., abs(dx)-x), max(0., abs(dy)-y), dz)
