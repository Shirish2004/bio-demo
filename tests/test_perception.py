import numpy as np
import pytest

from plate_task.core import frames as F
from plate_task.core.config import load_config
from plate_task.perception.plate_fit import plate_from_mask

CFG = load_config()
PLATE = CFG.scene.plate
K = np.array([[337.68, 0, 320.0], [0, 337.68, 240.0], [0, 0, 1.0]])


def render_top_down(T_map_O, T_map_cam, h=480, w=640, table_z=0.9, clear=False):
    v, u = np.mgrid[0:h, 0:w]
    rays_cam = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], -1)
    R, o = T_map_cam[:3, :3], T_map_cam[:3, 3]
    rays = rays_cam @ R.T
    top = T_map_O[2, 3] + PLATE.height_m
    s_top = (top - o[2]) / rays[..., 2]
    hit = o + s_top[..., None] * rays
    local = (hit - T_map_O[:3, 3]) @ T_map_O[:3, :3]
    on_plate = (np.abs(local[..., 0]) <= PLATE.length_m / 2) & (np.abs(local[..., 1]) <= PLATE.width_m / 2)
    s_table = (table_z - o[2]) / rays[..., 2]
    s = s_table if clear else np.where(on_plate, s_top, s_table)
    return on_plate.astype(np.uint8), s * rays_cam[..., 2]


@pytest.mark.parametrize("clear", [False, True])
@pytest.mark.parametrize("yaw", [0.0, 0.4, -1.2, 1.5708])
def test_plate_fit_recovers_pose_from_a_top_down_view(yaw, clear):
    T_map_O = F.planar_T(1.6, -0.3, yaw, z=0.9)
    T_map_cam = F.make_T(F.Rx(np.pi) @ F.Rz(0.3), [1.62, -0.28, 1.35])
    mask, depth = render_top_down(T_map_O, T_map_cam, clear=clear)
    fit = plate_from_mask(mask, depth, K, T_map_cam, PLATE, (0.1, 2.0), 0.004)
    assert fit is not None
    assert np.linalg.norm(fit.T_map_O[:3, 3] - T_map_O[:3, 3]) < 0.003
    assert fit.length_m == pytest.approx(PLATE.length_m, abs=0.004)
    assert fit.width_m == pytest.approx(PLATE.width_m, abs=0.004)
    dyaw = F.wrap_angle(2 * (F.yaw_of(fit.T_map_O) - yaw)) / 2
    assert abs(dyaw) < np.radians(1.0)


def test_plate_fit_needs_points():
    T_map_cam = F.make_T(F.Rx(np.pi), [0, 0, 1.0])
    assert plate_from_mask(np.zeros((480, 640), np.uint8), np.ones((480, 640)), K, T_map_cam, PLATE, (0.1, 2), 0.004) is None


def test_cgn_pose_maps_to_tcp_between_the_fingertips():
    from plate_task.grasp.contact_graspnet import ContactGraspNetGrasper, Proposal, tcp_from_cgn
    R = np.column_stack([[1, 0, 0], [0, -1, 0], [0, 0, -1]]).astype(float)
    T_cgn = F.make_T(R, [1.0, 0.0, 1.0])
    T = tcp_from_cgn(T_cgn, 0.1034)
    np.testing.assert_allclose(T[:3, 3], [1.0, 0.0, 1.0 - 0.1034])
    np.testing.assert_allclose(T[:3, 2], [0, 0, -1])
    np.testing.assert_allclose(T[:3, 1], [1, 0, 0])
    tilted = F.make_T(F.Ry(0.5) @ R, [1.0, 0.0, 1.0])
    c = np.zeros(3)
    g = ContactGraspNetGrasper([Proposal(T_cgn, 0.5, 0.05, c), Proposal(tilted, 0.9, 0.05, c),
                                Proposal(T_cgn, 0.4, 0.2, c)], 0.1034, 0.3, 0.094, 5)
    out = g.candidates(F.planar_T(1, 0, 0), F.planar_T(0, 0, 0))
    assert len(out) == 1 and g.rejected == {"tilt": 1, "width": 1}
    np.testing.assert_allclose(out[0].T_map_G[:3, 2], [0, 0, -1], atol=1e-9)


def test_complete_depth_puts_the_clear_plate_top_back():
    from plate_task.perception.plate_fit import complete_depth
    T_map_O = F.planar_T(1.6, -0.3, 0.3, z=0.9)
    T_map_cam = F.make_T(F.Rx(np.pi), [1.6, -0.3, 1.3])
    mask, depth_clear = render_top_down(T_map_O, T_map_cam, clear=True)
    _, depth_true = render_top_down(T_map_O, T_map_cam)
    done = complete_depth(depth_clear, mask, K, T_map_cam, 0.9 + PLATE.height_m)
    np.testing.assert_allclose(done, depth_true, atol=1e-6)


def test_graspnet_guided_grasps_straight_down_across_the_width_at_the_contact():
    from plate_task.grasp.contact_graspnet import GraspNetGuidedGrasper, Proposal
    T_map_O = F.planar_T(1.0, 0.5, 0.6, z=0.8)
    side_pinch = F.make_T(F.Ry(np.pi / 2), [0, 0, 0])
    on_plate = (T_map_O @ np.array([0.03, 0.02, 0.016, 1.0]))[:3]
    off_plate = (T_map_O @ np.array([0.2, 0.0, 0.0, 1.0]))[:3]
    near_end = (T_map_O @ np.array([0.063, 0.0, 0.016, 1.0]))[:3]
    g = GraspNetGuidedGrasper([Proposal(side_pinch, 0.3, 0.02, on_plate), Proposal(side_pinch, 0.9, 0.02, off_plate),
                               Proposal(side_pinch, 0.2, 0.02, near_end)], PLATE, 0.014, 0.01, 5)
    out = g.candidates(T_map_O, F.planar_T(0, 0, 0))
    assert g.rejected == {"off_plate": 1} and len(out) == 4
    first = np.linalg.inv(T_map_O) @ out[0].T_map_G
    np.testing.assert_allclose(first[:3, 3], [0.03, 0.0, 0.014], atol=1e-9)
    np.testing.assert_allclose(out[0].T_map_G[:3, 2], [0, 0, -1], atol=1e-9)
    np.testing.assert_allclose(abs(first[1, 1]), 1.0, atol=1e-9)
    assert (np.linalg.inv(T_map_O) @ out[2].T_map_G)[0, 3] == pytest.approx(PLATE.length_m / 2 - 0.01)
    assert out[0].width_m == PLATE.width_m and g.sources[0]["approach_tilt_deg"] == pytest.approx(90.0)
