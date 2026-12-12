"""Read the installed contract and local fixture dimensions separately."""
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
NET = CFG['network']
UNIT = NET['conveyor_modbus_unit_id']
PORT = NET['conveyor_modbus_port']
LOCAL = 'localhost'
ARM = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
TRAJECTORY = '/so101/joint_trajectory_controller/joint_trajectory'
STATES = '/so101/joint_states'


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


def bearing_position(fraction, part='608ZZ'):
    x, y, z = OFFSETS['conveyor_pick_zone']
    travel = BENCH['belt_length_m'] - 2 * BENCH['belt_end_margin_m']
    return (x, y - (1 - fraction) * travel,
            OFFSETS['table_height_abs'] + z + BENCH['bearings'][part][2] / 2)
