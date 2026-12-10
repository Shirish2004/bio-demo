from __future__ import annotations

import numpy as np

from ..core.config import PlaceTarget
from ..core.frames import Mat, inv_T, planar_T


def gripper_target(T_map_O_star: Mat, T_G_O: Mat) -> Mat:
    return T_map_O_star @ inv_T(T_G_O)


def place_candidates(target: PlaceTarget, base_height_m: float) -> list[Mat]:
    return [planar_T(target.x_m, target.y_m, target.yaw_rad + flip, base_height_m) for flip in (0.0, np.pi)]




def held_stop_shift(T_map_station: Mat, target: PlaceTarget, base_height_m: float, T_G_O: Mat) -> float:
    axis = T_map_station[:2, 0]
    shifts = [float((gripper_target(T, T_G_O)[:2, 3] - T[:2, 3]) @ axis) for T in place_candidates(target, base_height_m)]
    return min(shifts)


def approach_points_away(T_map_G: Mat, T_map_base: Mat, vertical_tolerance_rad: float) -> bool:
    horizontal = T_map_G[:2, 2]
    if float(np.linalg.norm(horizontal)) <= np.sin(vertical_tolerance_rad):
        return True
    away = T_map_G[:2, 3] - T_map_base[:2, 3]
    return float(horizontal @ away) > 0.0
