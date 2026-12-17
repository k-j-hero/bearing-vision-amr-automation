"""Geometry of archived bench captures made before live marker calibration."""
import numpy as np

from bearing_workcell.overhead import project
from bearing_workcell.settings import BENCH, OFFSETS


class ArchivedTopView:
    def __init__(self, info):
        self.info = info
        self.xyz = np.asarray(OFFSETS['camera_d435i'])
        yaw = BENCH['camera_yaw_rad']
        self.basis = np.array([[np.sin(yaw), -np.cos(yaw)], [-np.cos(yaw), -np.sin(yaw)]])

    def project(self, point):
        return project(point, self.info)

    def scale_at(self, point):
        return self.info.k[0] / (self.xyz[2] - point[2])

    def intersect(self, pixel, height_m):
        origin = self.project((0., 0., height_m))
        ray = (np.asarray(pixel) - origin) / np.array([self.info.k[0], self.info.k[4]])
        return np.r_[self.basis @ ray * (self.xyz[2] - height_m), height_m]
