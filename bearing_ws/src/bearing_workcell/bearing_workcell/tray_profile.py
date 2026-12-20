"""Printed tray datums in metres, independent of the open Gazebo insert."""
from dataclasses import dataclass

from .settings import BENCH, CFG
from .team_tray import GROOVE, SEAT, STEM_H, TOP

TEAM_PRINT = 'team_print'
SUCTION_V2 = 'suction_tray_v2'
# Bind the screen to the reviewed metre STL, irrespective of Git's executable flag.
V2_STL = 'suction_tray_v2_m.stl'
V2_SHA256 = '2682aaef2910c6e41677e93907e7511e1579cd08e0444167919a8f17e08acc23'


@dataclass(frozen=True)
class PrintProfile:
    name: str
    pitch_m: tuple[float, float]
    seat_m: float
    top_m: float  # pocket lip, not the outer stacking wall
    height_m: float
    groove_m: float
    wall_half_m: tuple[float, float] | None = None
    pad_radius_m: float = 0.
    open_limit_rad: float | None = None
    wall_corner_m: float = 0.

    def pockets(self):
        if CFG['system']['tray_capacity'] != 6:
            raise ValueError('Expected two rows of three pockets')
        dx, dy = self.pitch_m
        return [((i % 3 - 1) * dx, (i // 3 - .5) * dy) for i in range(6)]


# Part B suction_tray_v2_m.stl, in the same order as sim_full_cell_node.
# The opening cap applies only at the tray, never to feeder or parking poses.
V2 = PrintProfile(SUCTION_V2, (.035, .054), .011, .018, .024, .0075,
                  (.0602, .0427), .0126, .105, .004)


def profile_for(mapping):
    """Legacy unlabelled surveys always refer to the original T-handle print."""
    if not isinstance(mapping, dict):
        raise ValueError('Expected a tray survey')
    name = mapping.get('tray_profile', TEAM_PRINT)
    if name == SUCTION_V2:
        return V2
    if name == TEAM_PRINT:
        return PrintProfile(TEAM_PRINT, (BENCH['pocket_pitch_m'],) * 2, SEAT, TOP, TOP+STEM_H, GROOVE)
    raise ValueError('Unknown tray_profile')
