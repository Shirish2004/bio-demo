from pathlib import Path

import numpy as np
import pytest

from plate_task.core import frames as F
from plate_task.core.config import load_config
from plate_task.place.transform import approach_points_away, gripper_target, place_candidates

CFG = load_config(Path(__file__).resolve().parents[1])


def test_gripper_target_puts_the_held_plate_on_the_target():
    rng = np.random.default_rng(3)
    for _ in range(10):
        T_G_O = F.make_T(F.R_from_rpy(*rng.uniform(-1, 1, 3)), rng.uniform(-0.1, 0.1, 3))
        T_map_O_star = F.planar_T(*rng.uniform(-2, 2, 2), rng.uniform(-np.pi, np.pi), 0.62)
        np.testing.assert_allclose(gripper_target(T_map_O_star, T_G_O) @ T_G_O, T_map_O_star, atol=1e-12)


def test_place_candidates_are_level_on_the_hood_floor_in_both_yaws():
    cands = place_candidates(CFG.scene.hood.place_target, CFG.scene.hood.base_height_m)
    assert len(cands) == 2
    for T in cands:
        assert F.tilt_of(T) == pytest.approx(0.0)
        assert T[2, 3] == pytest.approx(CFG.scene.hood.base_height_m)
    assert F.rotation_error(*cands) == pytest.approx(np.pi)


def test_approach_direction_check():
    T_base = F.planar_T(2.0, -1.0, 0.0)
    out = F.make_T(F.Ry(np.pi / 2 + 0.5), [2.6, -1.0, 0.7])
    back = F.make_T(F.Ry(-np.pi / 2 - 0.5), [2.6, -1.0, 0.7])
    tol = CFG.gates.place.vertical_approach_tolerance_rad
    assert approach_points_away(out, T_base, tol) and not approach_points_away(back, T_base, tol)


def test_vertical_approach_never_points_at_the_robot():
    import numpy as np
    from plate_task.core.frames import make_T
    from plate_task.place.transform import approach_points_away
    R_down = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    tol = CFG.gates.place.vertical_approach_tolerance_rad
    assert approach_points_away(make_T(R_down, [2.8, -1.0, 0.7]), np.eye(4), tol)
    # Measured at the hood: the held plate's tilt left the approach 0.05 deg off vertical, towards the robot.
    R_tilted = F.Ry(np.radians(0.05)) @ R_down
    assert approach_points_away(make_T(R_tilted, [2.8, -1.0, 0.7]), F.planar_T(3.5, -1.0, 0.0), tol)


def test_held_stop_shift_backs_off_by_the_grasp_offset_and_is_zero_when_centred():
    from plate_task.place.transform import held_stop_shift
    from plate_task.core.config import PlaceTarget
    T_station = F.planar_T(2.0, -1.0, 0.0)
    target = PlaceTarget(x_m=2.74, y_m=-1.083, yaw_rad=0.0)
    down = F.make_T(F.Ry(np.pi), [0, 0, 0])
    offset = down @ F.translation_T([0.035, 0.0, -0.01])
    T_G_O = np.linalg.inv(offset)
    assert held_stop_shift(T_station, target, 0.9, F.inv_T(down) @ F.translation_T([0, 0, 0.0])) == pytest.approx(0.0, abs=1e-9)
    assert held_stop_shift(T_station, target, 0.9, T_G_O) == pytest.approx(-0.035, abs=1e-9)
