"""Optional second fixed RGB view for the independent Part A simulation."""
from copy import deepcopy
from math import atan2, cos, hypot, sin
import xml.etree.ElementTree as ET

import numpy as np

from .geometry import shape, vec
from .settings import BELT_FRAME, BENCH, OFFSETS


def mount_pose():
    lens = np.array(BENCH['belt_camera']['lens_m'])
    target = np.array(OFFSETS['conveyor_pick_zone'])
    target[2] += BENCH['bearings']['608ZZ'][2]
    x, y, z = target - lens
    pitch, yaw = atan2(-z, hypot(x, y)), atan2(y,x)
    return lens, pitch, yaw


def add_belt_camera(link):
    config = BENCH['belt_camera']
    lens, pitch, yaw = mount_pose()
    table = OFFSETS['table_height_abs']
    position = lens + [0, 0, table]
    rotation = (0., pitch, yaw)
    # Gazebo cameras look along +X, with +Z up. Keep the desk reference sensor.
    sensor = deepcopy(link.find("sensor[@name='color']"))
    sensor.set('name', 'belt_color')
    sensor.find('pose').text = vec((*position, *rotation))
    width, height = config['image_px']
    sensor.find('camera/image/width').text = str(width)
    sensor.find('camera/image/height').text = str(height)
    plugin = sensor.find('plugin')
    plugin.set('name', 'belt_rgb')
    plugin.find('ros/namespace').text = '/belt_inspection'
    # Humble's compressed transport names its format parameter after the sensor.
    fmt = plugin.find("ros/parameter[@name='.color.image_raw.format']")
    if fmt is not None:
        fmt.set('name', '.belt_color.image_raw.format')
    plugin.find('frame_name').text = BELT_FRAME
    ET.SubElement(plugin, 'camera_name').text = 'belt_color'
    link.append(sensor)
    x, y, z = position
    post_y = config['foot_y_m']
    grey, black = '0.36 0.40 0.46', '0.16 0.17 0.2'
    shape(link, 'belt_camera_foot', (x, post_y, table + .004), (.045, .050, .008), grey)
    shape(link, 'belt_camera_post', (x, post_y, table + .20), (.018, .018, .40), grey)
    shape(link, 'belt_camera_bracket', (x, (post_y + y) / 2, table + .392), (.018, .074, .016), grey)
    shape(link, 'belt_camera_mount', (x, y, z + .020), (.014, .014, .04), black)
    forward = np.array([cos(yaw) * cos(pitch), sin(yaw) * cos(pitch), -sin(pitch)])
    left = np.array([-sin(yaw), cos(yaw), 0])
    center = position - forward * .013 - left * .029
    shape(link, 'belt_camera_body', tuple(center), (.025, .090, .025), '0.04 0.67 0.88', rpy=rotation)
