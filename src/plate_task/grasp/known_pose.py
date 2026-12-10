from __future__ import annotations

import numpy as np

from ..core.config import Manipulation, Plate
from ..core.frames import WORLD_UP, Mat, make_T
from .base import Grasp


def away_along(axis: np.ndarray, T_map_O: Mat, T_map_base: Mat) -> np.ndarray:
    away = T_map_O[:2, 3] - T_map_base[:2, 3]
    return axis if float(axis[:2] @ away) >= 0.0 else -axis


def tilted_grasp(T_map_O: Mat, T_map_base: Mat, plate: Plate, tilt_rad: float, tcp_height_m: float,
                 closing_sign: float) -> Mat:
    along = away_along(T_map_O[:3, 0], T_map_O, T_map_base)
    approach = np.cos(tilt_rad) * -WORLD_UP + np.sin(tilt_rad) * along
    closing = closing_sign * T_map_O[:3, 1]
    R = np.column_stack([np.cross(closing, approach), closing, approach])
    return make_T(R, T_map_O[:3, 3] + tcp_height_m * WORLD_UP)


class KnownPoseGrasper:
    name = "known_pose"

    def __init__(self, plate: Plate, manip: Manipulation) -> None:
        self.plate, self.manip = plate, manip

    def candidates(self, T_map_O: Mat, T_map_base: Mat) -> list[Grasp]:
        m = self.manip
        return [Grasp(tilted_grasp(T_map_O, T_map_base, self.plate, m.grasp_tilt_rad, m.tcp_height_m, sign),
                      self.plate.width_m, f"tilt{np.degrees(m.grasp_tilt_rad):.0f}_close{sign:+.0f}")
                for sign in (1.0, -1.0)]
