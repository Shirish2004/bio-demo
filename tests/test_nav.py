from pathlib import Path

import numpy as np
import pytest
import yaml

from plate_task.core import frames as F
from plate_task.core.config import Station, Tag, load_config
from plate_task.core.types import StageResult, Status
from plate_task.nav.navigator import arrival_gates, map_to_odom, station_goal, station_pose

ROOT = Path(__file__).resolve().parents[1]
CFG = load_config(ROOT)
PIPER_REACH_M = 0.6
PLATE_START_X_M = 0.0


def test_station_pose_axes():
    tag = Tag(0.2, (1.0, 2.0, 1.2), (0.0, 1.0, 0.0), "")
    T = station_pose(tag, Station(forward_m=0.5, left_m=0.2, yaw_rad=0.0, staging_m=0.3, via_m=()))
    np.testing.assert_allclose(T[:3, 3], [0.8, 2.5, 0.0], atol=1e-12)
    assert F.yaw_of(T) == pytest.approx(np.pi / 2)


def read_map(cfg):
    meta = yaml.safe_load(cfg.path(cfg.scene.occupancy_map.yaml).read_text())
    raw = (cfg.path(cfg.scene.occupancy_map.yaml).parent / meta["image"]).read_bytes()
    fields = raw.split(maxsplit=4)
    width, height = int(fields[1]), int(fields[2])
    img = np.frombuffer(fields[4][-width * height:], dtype=np.uint8).reshape(height, width)
    occupied = img < (1.0 - meta["occupied_thresh"]) * 255
    rows, cols = np.nonzero(occupied)
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    return np.column_stack([ox + cols * res, oy + (height - 1 - rows) * res]), res


def footprint_clearance(T_map_base, cells, res, base):
    local = F.transform_points(F.inv_T(T_map_base), np.column_stack([cells + res / 2, np.zeros(len(cells))]))
    hx = base.footprint_half_length_m + base.footprint_padding_m
    hy = base.footprint_half_width_m + base.footprint_padding_m
    dx = np.maximum(np.abs(local[:, 0]) - hx - res / 2, 0.0)
    dy = np.maximum(np.abs(local[:, 1]) - hy - res / 2, 0.0)
    return float(np.min(np.hypot(dx, dy)))


@pytest.mark.parametrize("name", ["slab", "hood"])
def test_station_keeps_clearance_on_the_map(name):
    cells, res = read_map(CFG)
    clearance = footprint_clearance(station_goal(CFG.scene, name), cells, res, CFG.robot.base)
    assert clearance >= CFG.gates.nav.station_clearance_m - res


def test_hood_station_faces_the_hood_with_arm_in_reach():
    T_map_base = station_goal(CFG.scene, "hood")
    assert F.yaw_of(T_map_base) == pytest.approx(0.0, abs=1e-9)
    arm = F.transform_points(T_map_base, [[CFG.robot.base.arm_mount_ahead_m, 0.0, 0.0]])[0]
    target = CFG.scene.hood.place_target
    assert arm[1] == pytest.approx(target.y_m, abs=1e-3)
    assert target.x_m - arm[0] < PIPER_REACH_M


def test_slab_station_faces_the_slab_with_arm_in_reach():
    T_map_base = station_goal(CFG.scene, "slab")
    assert abs(F.yaw_of(T_map_base)) == pytest.approx(np.pi, abs=1e-9)
    arm = F.transform_points(T_map_base, [[CFG.robot.base.arm_mount_ahead_m, 0.0, 0.0]])[0]
    assert arm[0] > CFG.scene.slab.x_range_m[1]
    assert arm[0] - PLATE_START_X_M < PIPER_REACH_M


def test_arrival_gates():
    goal = F.planar_T(1.0, 2.0, 0.5)
    g = CFG.gates.nav
    ok = StageResult.from_gates(arrival_gates(goal, F.planar_T(1.02, 2.0, 0.52), g))
    assert ok.status is Status.OK
    far = arrival_gates(goal, F.planar_T(1.0 + 2 * g.station_position_tolerance_m, 2.0, 0.5), g)
    assert [c.passed for c in far] == [False, True]
    turned = arrival_gates(goal, F.planar_T(1.0, 2.0, 0.5 - 2 * g.station_yaw_tolerance_rad - 2 * np.pi), g)
    assert [c.passed for c in turned] == [True, False]


def test_map_to_odom_closes_the_chain():
    T_map_base = F.planar_T(0.54, -0.68, 0.1, 0.18)
    T_odom_base = F.planar_T(0.3, 0.1, -0.4, 0.18)
    T_map_odom = map_to_odom(T_map_base, T_odom_base)
    np.testing.assert_allclose(T_map_odom @ T_odom_base, T_map_base, atol=1e-12)


def simulate_approach(T_map_goal, T_map_start, cfg=CFG):
    from plate_task.nav.approach import approach_command, arrived, final_turn_command
    p, dt = cfg.robot.base.approach, 1.0 / cfg.robot.base.approach.rate_hz
    x, y, th = T_map_start[0, 3], T_map_start[1, 3], F.yaw_of(T_map_start)
    travelled, steps = 0.0, int(cfg.gates.approach.timeout_s / dt)
    for _ in range(steps):
        T = F.planar_T(x, y, th)
        if arrived(T_map_goal, T, cfg.gates.approach):
            cmd = final_turn_command(T_map_goal, T, p, cfg.gates.approach)
            if cmd is None:
                return T, travelled
        else:
            cmd = approach_command(T_map_goal, T, p)
        x, y, th = x + cmd.v_mps * np.cos(th) * dt, y + cmd.v_mps * np.sin(th) * dt, th + cmd.w_rps * dt
        travelled += abs(cmd.v_mps) * dt
    return None, travelled


@pytest.mark.parametrize("lateral, heading", [(0.0, 0.0), (0.05, 0.0), (-0.05, 0.05), (0.03, -0.05),
                                               (0.0064, -0.048), (-0.04, -0.08), (0.10, 0.0), (-0.115, 0.05), (0.20, 0.0), (-0.177, 0.003)])
def test_straight_approach_converges_from_nav2_staging_errors(lateral, heading):
    from plate_task.nav.approach import approach_gates, staging_pose
    station = CFG.scene.stations.slab
    T_goal = station_goal(CFG.scene, "slab")
    T_start = staging_pose(T_goal, station.staging_m) @ F.planar_T(0.0, lateral, heading)
    T_end, travelled = simulate_approach(T_goal, T_start)
    assert T_end is not None
    checks = approach_gates(T_goal, T_end, CFG.gates.approach)
    assert all(c.passed for c in checks), [c for c in checks if not c.passed]
    assert travelled <= station.staging_m + CFG.gates.approach.max_travel_margin_m


def test_approach_backs_up_after_overshoot():
    from plate_task.nav.approach import approach_command
    T_goal = F.planar_T(0.0, 0.0, 0.0)
    assert approach_command(T_goal, F.planar_T(0.05, 0.0, 0.0), CFG.robot.base.approach).v_mps < 0
    assert approach_command(T_goal, F.planar_T(-0.05, 0.0, 0.0), CFG.robot.base.approach).v_mps > 0


def test_departure_backs_straight_out_to_staging():
    from plate_task.nav.approach import approach_gates, parked_at, staging_pose
    station = CFG.scene.stations.slab
    T_station = station_goal(CFG.scene, "slab")
    T_parked = T_station @ F.planar_T(-0.008, 0.006, -0.03)
    assert parked_at(T_station, T_parked, station.staging_m, CFG.gates.approach)
    T_staging = staging_pose(T_station, station.staging_m)
    T_end, travelled = simulate_approach(T_staging, T_parked)
    assert T_end is not None
    assert all(c.passed for c in approach_gates(T_staging, T_end, CFG.gates.approach))
    assert not parked_at(T_station, T_end, station.staging_m, CFG.gates.approach)
    assert not parked_at(T_station, F.planar_T(2.0, -1.0, 0.0), station.staging_m, CFG.gates.approach)
    passing_by = F.planar_T(0.758, -0.357, -0.80)
    assert not parked_at(T_station, passing_by, station.staging_m, CFG.gates.approach)


@pytest.mark.parametrize("dx, dy, heading", [(0.0, 0.2, 0.0), (-0.09, -0.18, 0.003), (0.15, 0.0, 1.0), (0.0, 0.0, 0.5),
                                              (-0.62, -0.38, 0.3), (0.45, 0.79, 3.1)])
def test_realign_reaches_the_staging_pose(dx, dy, heading):
    from plate_task.nav.approach import TURN_TO_TARGET, goal_errors, realign_step
    p, g = CFG.robot.base.approach, CFG.gates.approach
    T_goal = F.planar_T(1.096, -0.296, np.pi)
    T = T_goal @ F.planar_T(dx, dy, heading)
    x, y, th = T[0, 3], T[1, 3], F.yaw_of(T)
    dt, phase = 1.0 / p.rate_hz, TURN_TO_TARGET
    for _ in range(int(g.timeout_s / dt)):
        cmd, phase = realign_step(T_goal, F.planar_T(x, y, th), p, g, phase)
        if cmd is None:
            break
        x, y, th = x + cmd.v_mps * np.cos(th) * dt, y + cmd.v_mps * np.sin(th) * dt, th + cmd.w_rps * dt
    else:
        pytest.fail("realign did not converge")
    along, lateral, yaw = goal_errors(T_goal, F.planar_T(x, y, th))
    assert np.hypot(along, lateral) <= g.lateral_tolerance_m and abs(yaw) <= g.yaw_tolerance_rad


ROBOT_START_XY = (0.54, -0.676)  # spawn pose; it starts facing +x, so the first segment needs no turn


def check_segment(A, B, cells, res, base):
    heading = float(np.arctan2(*(B - A)[::-1]))
    for s in np.linspace(0.0, 1.0, 40):
        p = A + s * (B - A)
        assert footprint_clearance(F.planar_T(p[0], p[1], heading), cells, res, base) > 0.0, (A, B, s)


@pytest.mark.parametrize("a, b", [("start", "slab"), ("slab", "hood"), ("hood", "slab")])
def test_waypoint_routes_are_collision_free(a, b):
    from plate_task.nav.approach import staging_pose
    cells, res = read_map(CFG)
    base = CFG.robot.base

    def staging(name):
        if name == "start":
            return F.planar_T(*ROBOT_START_XY, 0.0)
        return staging_pose(station_goal(CFG.scene, name), getattr(CFG.scene.stations, name).staging_m)

    points = [staging(a)[:2, 3]] + [np.array(v) for v in getattr(CFG.scene.stations, b).via_m] + [staging(b)[:2, 3]]
    for A, B in zip(points, points[1:]):
        check_segment(A, B, cells, res, base)
    corner = np.hypot(base.footprint_half_length_m + base.footprint_padding_m,
                      base.footprint_half_width_m + base.footprint_padding_m)
    for p in points[1:]:
        nearest = float(np.min(np.linalg.norm(cells + res / 2 - p, axis=1)))
        assert nearest > corner + res, (p, nearest)


def test_axis_lead_pose_lies_on_goal_axis_on_robot_side():
    from plate_task.nav.approach import axis_lead_pose, goal_errors
    planar_T = F.planar_T
    gates = load_config().gates.approach
    T_goal = planar_T(1.126, -0.296, np.pi)
    T_base = planar_T(0.95, -0.676, 1.1)
    lead = axis_lead_pose(T_goal, T_base, 0.25, gates)
    along, lateral, heading = goal_errors(T_goal, lead)
    assert np.isclose(along, 0.25) and np.isclose(lateral, 0.0) and np.isclose(heading, 0.0)
    assert np.isclose(lead[0, 3], 0.876)
    assert axis_lead_pose(T_goal, planar_T(1.4, -0.296 + 0.005, np.pi), 0.25, gates) is None
