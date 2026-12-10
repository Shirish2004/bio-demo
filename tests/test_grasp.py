from pathlib import Path

import numpy as np
import pytest

from plate_task.core import frames as F
from plate_task.core.config import load_config
from plate_task.grasp.known_pose import KnownPoseGrasper
from plate_task.nav.navigator import station_goal

CFG = load_config(Path(__file__).resolve().parents[1])
T_MAP_O = F.planar_T(0.0, -0.296, 0.0, CFG.scene.slab.height_m)


def grasps():
    return KnownPoseGrasper(CFG.scene.plate, CFG.robot.manipulation).candidates(
        T_MAP_O, station_goal(CFG.scene, "slab"))


def test_grasp_closes_across_the_short_side():
    for g in grasps():
        assert F.is_rigid(g.T_map_G)
        assert abs(g.T_map_G[:3, 1] @ T_MAP_O[:3, 1]) == pytest.approx(1.0)
        assert g.width_m == pytest.approx(CFG.scene.plate.width_m)
        assert CFG.scene.plate.width_m < CFG.robot.gripper.open_width_m


def test_grasp_points_straight_down_and_closes_across_the_short_side():
    for g in grasps():
        approach, closing = g.T_map_G[:3, 2], g.T_map_G[:3, 1]
        assert approach == pytest.approx([0.0, 0.0, -1.0], abs=1e-9)
        assert abs(closing @ T_MAP_O[:3, 1]) == pytest.approx(1.0)
        assert g.T_map_G[2, 3] == pytest.approx(T_MAP_O[2, 3] + CFG.robot.manipulation.tcp_height_m)
