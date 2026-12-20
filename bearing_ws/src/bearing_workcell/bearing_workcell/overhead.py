"""Part A optical frame, simulated mast and fiducial. Board centre is the origin."""
from math import cos, pi, sin

import cv2
import numpy as np

from .belt_view import mount_pose
from .geometry import shape
from .settings import BENCH, OFFSETS


# Black layer above the white backing in this Gazebo fixture only.
MARKER_THICKNESS_M = .0001


def marker_dictionary():
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def project(point, info):
    x, y, z = point
    cx, cy, cz = OFFSETS['camera_d435i']
    yaw = BENCH['camera_yaw_rad']
    # Gazebo's centred raster has pixel indices 0..width-1, 0..height-1.
    u = sin(yaw)*(x-cx) - cos(yaw)*(y-cy)
    v = -cos(yaw)*(x-cx) - sin(yaw)*(y-cy)
    return np.array([(info.width-1)/2 + info.k[0]*u/(cz-z),
                     (info.height-1)/2 + info.k[4]*v/(cz-z)])


def add_overhead(link):
    x, y, z = OFFSETS['camera_d435i']
    table = OFFSETS['table_height_abs']
    mast_y = BENCH['mast_y_m']
    grey, dark = '0.36 0.41 0.46', '0.03 0.04 0.05'
    shape(link, 'camera_foot', (x, mast_y, table+0.004), (0.065, 0.042, 0.008), grey)
    shape(link, 'camera_mast', (x, mast_y, table+(z+0.055)/2),
          (0.02, 0.02, z+0.055), grey)
    shape(link, 'camera_beam', (x, (y+mast_y)/2, table+z+0.045),
          (0.02, mast_y-y, 0.02), grey)
    shape(link, 'mount', (x, y, table+z+0.027), (0.018, 0.025, 0.018), dark)
    # Housing is illustrative. The measurement datum is the RGB lens.
    shape(link, 'd435i', (x, y+0.029, table+z+0.012), (0.025, 0.090, 0.024), '0.7 0.73 0.76')
    shape(link, 'd435i_face', (x, y+0.029, table+z), (0.023, 0.088, 0.002), dark, False)
    for i, offset in enumerate((0, 0.014, 0.038, 0.064)):
        shape(link, f'lens_{i}', (x, y+offset, table+z-0.001), (0.004, 0.001), grey, False)

    side = BENCH['marker_side_m']
    generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    marker = generate(marker_dictionary(), BENCH['marker_id'], 6)
    shape(link, 'paper', (0, 0, table+0.00005), (side*1.35, side*1.35, 0.0001), '1 1 1', False)
    shape(link, 'aruco', (0, 0, table+BENCH['marker_surface_z_m']-MARKER_THICKNESS_M/2),
          (side, side, MARKER_THICKNESS_M), '0 0 0', False)
    for r, c in np.argwhere(marker):
        shape(link, f'bit_{r}_{c}', ((r-2.5)*side/6, (c-2.5)*side/6, table+0.00025),
              (side/6, side/6, 0.0001), '1 1 1', False)


def camera_frames(table, *, belt_camera=False):
    """Fixed URDF transforms. Gazebo cameras look along +X, optical frames along +Z."""
    optical = (-pi/2, 0., -pi/2)
    yield table, 'camera_d435i_link', OFFSETS['camera_d435i'], (0., pi/2, BENCH['camera_yaw_rad'])
    yield 'camera_d435i_link', 'camera_d435i_optical_frame', (0., 0., 0.), optical
    if belt_camera:
        lens, pitch, camera_yaw = mount_pose()
        yield table, 'belt_camera_link', lens, (0., pitch, camera_yaw)
        yield 'belt_camera_link', 'belt_camera_optical_frame', (0., 0., 0.), optical
