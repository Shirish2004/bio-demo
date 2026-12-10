import json
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("rclpy")
cv2 = pytest.importorskip("cv2")

from plate_task.core import frames as F  # noqa: E402
from plate_task.core.config import load_config  # noqa: E402
from plate_task.nav.approach import goal_errors  # noqa: E402
from plate_task.nav.navigator import station_goal  # noqa: E402
from plate_task.ros import recorder as R  # noqa: E402
from plate_task.ros import straight_approach as SA  # noqa: E402
from plate_task.ros.sim_truth import parse_clearance  # noqa: E402

CFG = load_config()
# Measured in Isaac: in-place turns reach a third of the commanded rate and move
# base_link sideways, as if the base turned about a point ahead of it: ~1 mm per
# degree empty, ~9 cm per radian holding the plate (negative: towards -y for +yaw).
TURN_EFFICIENCY = 1.0 / 3.0
SCRUB_M_PER_RAD = -np.degrees(1.0) * 0.001
SCRUB_HOLDING_M_PER_RAD = -0.08


class SkidSteerSim:
    def __init__(self, T_start: np.ndarray, scrub_m_per_rad: float = SCRUB_M_PER_RAD) -> None:
        self.scrub = scrub_m_per_rad
        self.x, self.y, self.yaw = T_start[0, 3], T_start[1, 3], F.yaw_of(T_start)
        self.t, self.v, self.w = 0.0, 0.0, 0.0

    def step(self, dt: float) -> None:
        dyaw = self.w * TURN_EFFICIENCY * dt
        self.yaw += dyaw
        self.x += self.v * np.cos(self.yaw) * dt - self.scrub * dyaw * np.sin(self.yaw)
        self.y += self.v * np.sin(self.yaw) * dt + self.scrub * dyaw * np.cos(self.yaw)
        self.t += dt

    def T(self) -> np.ndarray:
        return F.planar_T(self.x, self.y, self.yaw)


def approach_with(sim: SkidSteerSim, monkeypatch) -> SA.StraightApproach:
    a = SA.StraightApproach.__new__(SA.StraightApproach)
    a.rt = SimpleNamespace(now_s=lambda: sim.t)
    a.cfg = CFG
    a._pose = sim.T
    a._send = lambda cmd: (setattr(sim, "v", cmd.v_mps), setattr(sim, "w", cmd.w_rps))
    monkeypatch.setattr(SA.time, "sleep", sim.step)
    return a


def test_realign_reaches_slab_staging_despite_turn_scrub(monkeypatch):
    station = CFG.scene.stations.slab
    T_staging = station_goal(CFG.scene, "slab") @ F.translation_T([-station.staging_m, 0.0, 0.0])
    x, y = station.via_m[0]
    sim = SkidSteerSim(F.planar_T(x, y, 1.1))
    result = approach_with(sim, monkeypatch).realign(T_staging)
    assert result.ok, result.reason
    assert result.diagnostics["passes"] <= CFG.gates.approach.max_realign_passes
    along, lateral, _ = goal_errors(T_staging, sim.T())
    assert np.hypot(along, lateral) <= CFG.gates.approach.lateral_tolerance_m


def test_realign_needs_one_pass_when_already_on_the_axis(monkeypatch):
    T_goal = F.planar_T(1.0, 0.0, np.pi)
    sim = SkidSteerSim(F.planar_T(1.3, 0.0, np.pi))
    result = approach_with(sim, monkeypatch).realign(T_goal)
    assert result.ok and result.diagnostics["passes"] == 1


def test_realign_finishes_a_short_offset_without_spinning_when_turns_orbit(monkeypatch):
    # Measured at the hood staging with the plate held: 117 mm short, 9.6 deg off, ~8 cm/rad orbit.
    T_goal = F.planar_T(1.579, -1.083, 0.0)
    sim = SkidSteerSim(F.planar_T(1.462, -1.083, np.radians(-9.6)), scrub_m_per_rad=SCRUB_HOLDING_M_PER_RAD)
    result = approach_with(sim, monkeypatch).realign(T_goal)
    assert result.ok, result.reason
    assert result.diagnostics["duration_s"] < CFG.gates.approach.timeout_s / 4


def test_realign_finishes_near_the_goal_without_chattering(monkeypatch):
    # Measured at the hood staging after the route: 55 mm past, 86 mm lateral, -32 deg.
    T_goal = F.planar_T(1.629, -1.083, 0.0)
    sim = SkidSteerSim(F.planar_T(1.684, -0.997, np.radians(-32.4)), scrub_m_per_rad=SCRUB_HOLDING_M_PER_RAD)
    result = approach_with(sim, monkeypatch).realign(T_goal)
    assert result.ok, result.reason
    assert result.diagnostics["duration_s"] < CFG.gates.approach.timeout_s / 2


def test_sim_paced_writer_repeats_frames_to_sim_time(tmp_path):
    w = R.SimPacedWriter(tmp_path / "v.mp4")
    frame = np.zeros((48, 64, 3), np.uint8)
    for t in (0.0, 1.0, 2.0):
        w.add(frame, t)
    summary = w.close()
    assert summary["received"] == 3
    assert summary["written"] == pytest.approx(2.0 * R.FPS + 1, abs=1)
    assert summary["first_stamp_s"] == 0.0 and summary["last_stamp_s"] == 2.0
    assert (tmp_path / "v.mp4").stat().st_size > 0


def test_room_camera_model_projects_its_aim_point_to_the_image_centre():
    rc = CFG.scene.authoring.room_camera
    K, T_cam_map = R.room_camera_model(rc)
    aim = np.asarray(rc.position_m) + np.asarray(rc.look_dir)
    p = T_cam_map[:3, :3] @ aim + T_cam_map[:3, 3]
    uv = (K @ (p / p[2]))[:2]
    assert uv == pytest.approx([rc.width / 2.0, rc.height / 2.0], abs=1e-6)
    up = T_cam_map[:3, :3] @ (aim + [0.0, 0.0, 0.1]) + T_cam_map[:3, 3]
    assert (K @ (up / up[2]))[1] < rc.height / 2.0


def test_draw_axes_skips_points_behind_the_camera():
    img = np.zeros((480, 640, 3), np.uint8)
    K = np.array([[300.0, 0, 320], [0, 300.0, 240], [0, 0, 1]])
    assert R.draw_axes(img, F.translation_T([0.0, 0.0, 0.5]), K, 0.05, 1)
    assert img.any()
    assert not R.draw_axes(np.zeros_like(img), F.translation_T([0.0, 0.0, -0.5]), K, 0.05, 1)


def test_parse_clearance_reads_the_prefixed_json_line():
    out = "noise\nCLEARANCE " + json.dumps({"clearance_m": 0.042, "nearest": ["/a"], "footprint_half_m": [0.3, 0.3, 0.1]})
    c = parse_clearance(out)
    assert c is not None and c.clearance_m == 0.042 and c.nearest == ["/a"]
    assert parse_clearance("nothing here") is None


def test_with_fixed_joint_prepends_a_constant_lift_column():
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from plate_task.ros.moveit_backend import with_fixed_joint
    t = RobotTrajectory()
    t.joint_trajectory.joint_names = ["joint1", "joint2"]
    t.joint_trajectory.points = [JointTrajectoryPoint(positions=[0.1, 0.2], velocities=[0.0, 0.1], accelerations=[]),
                                 JointTrajectoryPoint(positions=[0.2, 0.3], velocities=[0.1, 0.0], accelerations=[])]
    out = with_fixed_joint(t, "lift_joint", 0.15).joint_trajectory
    assert out.joint_names == ["lift_joint", "joint1", "joint2"]
    assert [list(p.positions)[0] for p in out.points] == [0.15, 0.15]
    assert [list(p.velocities)[0] for p in out.points] == [0.0, 0.0]
    assert all(len(p.accelerations) == 0 for p in out.points)


def test_route_poses_head_each_via_point_towards_the_next():
    from plate_task.ros.stations import route_poses
    T_staging = F.planar_T(1.086, -0.296, np.pi)
    poses = route_poses([[0.95, -0.676]], T_staging)
    assert len(poses) == 2 and poses[-1] is T_staging
    heading = np.arctan2(-0.296 + 0.676, 1.086 - 0.95)
    assert F.yaw_of(poses[0]) == pytest.approx(heading)
    assert route_poses([], T_staging) == [T_staging]


def test_render_costmap_draws_cost_footprint_and_path():
    from nav_msgs.msg import OccupancyGrid
    g = OccupancyGrid()
    g.info.resolution, g.info.width, g.info.height = 0.1, 40, 30
    g.info.origin.position.x, g.info.origin.position.y = -1.0, -1.0
    cells = np.zeros((30, 40), np.int8)
    cells[0, :] = 100
    cells[5, 5] = 50
    cells[29, 39] = -1
    g.data = cells.flatten().tolist()
    view = R.GridView(g, 2)
    footprint = np.array([[0.5, 0.3], [0.5, -0.3], [-0.5, -0.3], [-0.5, 0.3]])
    img = R.render_costmap(view, None, np.array([[0.0, 0.0], [1.0, 1.0]]), footprint)
    assert img.shape == (60, 80, 3)
    assert (img[-1, 0] == 0).all()
    assert (img[0, -1] == 128).all()
    assert (img == (255, 0, 255)).all(axis=-1).any()
    assert (img == (0, 160, 0)).all(axis=-1).any()
    np.testing.assert_array_equal(view.px(np.array([-1.0, -1.0])), [0, 60])
