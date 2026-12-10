from __future__ import annotations

from typing import Protocol

import numpy as np

from ..core.config import NavGates, SceneConfig, Station, Tag
from ..core.frames import Mat, inv_T, planar_T, wrap_angle, yaw_of
from ..core.types import GateCheck, StageResult, gate_max


class Navigator(Protocol):
    name: str

    def run(self, T_map_goal: Mat) -> StageResult[Mat]: ...


def station_pose(tag: Tag, station: Station) -> Mat:
    n = np.asarray(tag.normal[:2], dtype=float)
    n /= np.linalg.norm(n)
    left = np.array([-n[1], n[0]])
    xy = np.asarray(tag.position_m[:2]) + station.forward_m * n + station.left_m * left
    return planar_T(float(xy[0]), float(xy[1]), wrap_angle(float(np.arctan2(n[1], n[0])) + station.yaw_rad))


def station_goal(scene: SceneConfig, name: str) -> Mat:
    tag_id = {"slab": scene.tags.slab_id, "hood": scene.tags.hood_id}[name]
    return station_pose(scene.tags.map[tag_id], getattr(scene.stations, name))


def arrival_gates(T_map_goal: Mat, T_map_base: Mat, gates: NavGates) -> list[GateCheck]:
    err_xy = float(np.linalg.norm(T_map_goal[:2, 3] - T_map_base[:2, 3]))
    err_yaw = abs(wrap_angle(yaw_of(T_map_goal) - yaw_of(T_map_base)))
    return [gate_max("nav.position_error", err_xy, gates.station_position_tolerance_m, "m"),
            gate_max("nav.yaw_error", err_yaw, gates.station_yaw_tolerance_rad, "rad")]


def map_to_odom(T_map_base: Mat, T_odom_base: Mat) -> Mat:
    return T_map_base @ inv_T(T_odom_base)
