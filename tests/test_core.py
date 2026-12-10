import copy
import io
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from plate_task.core import frames as F
from plate_task.core.config import (ConfigError, hood_clearances, load_config, plate_half_extents,
                                    tag_servo_budget)
from plate_task.core.logging import TrialLogger
from plate_task.core.types import StageResult, Status, gate_max, gate_min

ROOT = Path(__file__).resolve().parents[1]
rng = np.random.default_rng(7)


def random_T():
    q = rng.normal(size=4)
    return F.make_T(F.R_from_quat_xyzw(q), rng.uniform(-2, 2, 3))


def raw_configs():
    return {n: yaml.safe_load((ROOT / "configs" / f"{n}.yaml").read_text())
            for n in ("scene", "robot", "gates", "modes")}


def test_inverse_and_compose():
    for _ in range(20):
        T = random_T()
        assert F.is_rigid(T)
        np.testing.assert_allclose(F.compose(T, F.inv_T(T)), np.eye(4), atol=1e-12)


def test_place_transform_round_trip():
    for _ in range(20):
        T_map_O_star = random_T()
        T_G_O = random_T()
        T_map_G_star = T_map_O_star @ F.inv_T(T_G_O)
        np.testing.assert_allclose(T_map_G_star @ T_G_O, T_map_O_star, atol=1e-12)


def test_quaternion_round_trip():
    for _ in range(50):
        R = random_T()[:3, :3]
        np.testing.assert_allclose(F.R_from_quat_xyzw(F.quat_xyzw_from_R(R)), R, atol=1e-12)
    np.testing.assert_allclose(F.quat_xyzw_from_R(F.Rz(np.pi)), [0, 0, 1, 0], atol=1e-12)


def test_rpy_round_trip_and_fixed_axis_order():
    rpy = (0.3, -0.4, 1.2)
    R = F.R_from_rpy(*rpy)
    np.testing.assert_allclose(F.rpy_from_R(R), rpy, atol=1e-12)
    np.testing.assert_allclose(R, F.Rz(1.2) @ F.Ry(-0.4) @ F.Rx(0.3))


def test_tilt_yaw_and_errors():
    T = F.make_T(F.Rz(0.7) @ F.Rx(0.1), [1, 2, 3])
    assert F.tilt_of(T) == pytest.approx(0.1)
    assert F.yaw_of(F.planar_T(0, 0, 2.5)) == pytest.approx(2.5)
    assert F.wrap_angle(3 * np.pi / 2) == pytest.approx(-np.pi / 2)
    assert F.translation_error(T, F.translation_T([1, 2, 4])) == pytest.approx(1.0)
    assert F.rotation_error(F.planar_T(0, 0, 0.2), F.planar_T(0, 0, -0.1)) == pytest.approx(0.3)
    pts = F.transform_points(F.planar_T(1, 0, np.pi / 2), [[1, 0, 0]])
    np.testing.assert_allclose(pts, [[1, 1, 0]], atol=1e-12)


def test_gate_logic():
    assert gate_max("a", 0.01, 0.01, "m").passed
    assert not gate_max("a", 0.011, 0.01, "m").passed
    assert gate_min("n", 200, 200, "").passed
    ok = StageResult.from_gates([gate_max("a", 0.0, 1.0, "m")])
    assert ok.status is Status.OK and ok.ok
    bad = StageResult.from_gates([gate_max("a", 0.0, 1.0, "m"), gate_max("tilt", 0.2, 0.1, "rad")],
                                 on_fail=Status.RETRY)
    assert bad.status is Status.RETRY and "tilt" in bad.reason and "a=" not in bad.reason
    assert [g["passed"] for g in bad.diagnostics["gates"]] == [True, False]


def test_repository_config_is_valid():
    cfg = load_config(ROOT)
    assert cfg.scene.frames.tag_hood == f"tag_{cfg.scene.tags.hood_id}"
    assert cfg.modes.place_mode == "task"
    assert F.is_rigid(cfg.robot.wrist_camera.T_ee_cam(), tol=1e-4)
    assert F.is_rigid(cfg.robot.gripper.tcp_in_ee.T(), tol=1e-9)
    K = cfg.robot.wrist_camera.K()
    assert K[0, 0] == pytest.approx(12.8 / 24.26 * 640, rel=1e-4)


def test_tag_servo_budget_against_hood_clearance():
    cfg = load_config(ROOT)
    budget = tag_servo_budget(cfg)
    assert budget.passed
    assert budget.limit == pytest.approx(0.5 * min(hood_clearances(cfg.scene).values()))
    raw = raw_configs()
    raw["gates"]["tag_servo_budget"]["tag_servo_tolerance_m"] = budget.limit
    with pytest.raises(ConfigError, match="tag servo budget"):
        load_config(ROOT, raw)


def test_plate_half_extents_rotate():
    assert plate_half_extents(0.2, 0.1, 0.0) == pytest.approx((0.1, 0.05))
    assert plate_half_extents(0.2, 0.1, np.pi / 2) == pytest.approx((0.05, 0.1))


@pytest.mark.parametrize("mutate, message", [
    (lambda r: r["scene"]["slab"].pop("height_m"), "missing keys \\['height_m'\\]"),
    (lambda r: r["gates"]["scene"].update(extra=1), "unknown keys \\['extra'\\]"),
    (lambda r: r["robot"]["lift"].update(max_m="high"), "robot.lift.max_m: expected a number"),
    (lambda r: r["robot"]["lift"].update(max_m=True), "robot.lift.max_m: expected a number"),
    (lambda r: r["robot"]["wrist_camera"].update(width_px=640.0), "expected an integer"),
    (lambda r: r["scene"]["slab"].update(x_range_m=[0.1]), "expected 2 values"),
    (lambda r: r["modes"].update(place_mode="magic"), "place_mode"),
    (lambda r: r["scene"]["plate"].update(width_m=0.094), "does not fit the open gripper"),
    (lambda r: r["scene"]["tags"].update(hood_id=42), "hood_id 42 is not in tags.map"),
    (lambda r: r["scene"]["hood"].update(sash_open_m=0.6), "outside travel"),
    (lambda r: r["scene"]["hood"]["place_target"].update(x_m=2.5), "outside the chamber"),
])
def test_config_fails_fast(mutate, message):
    raw = copy.deepcopy(raw_configs())
    mutate(raw)
    with pytest.raises(ConfigError, match=message):
        load_config(ROOT, raw)


def test_missing_config_file(tmp_path):
    with pytest.raises(ConfigError, match="missing config file"):
        load_config(tmp_path)


def test_trial_logger(tmp_path):
    stream = io.StringIO()
    clock = iter([100.0, 101.5, 102.0]).__next__
    log = TrialLogger(tmp_path / "run", "run", stream=stream, clock=clock)
    log.event("nav", "goal sent", symbol="▶", goal=np.array([1.0, 2.0]))
    log.stage("grasp", StageResult.abort("no reachable candidate", diagnostics={"n": np.int64(3)}),
              started_at=100.0)
    log.trial(seed=4, mode="task", task_success=True, success=False, errors={"e_final_t": 0.02})
    lines = stream.getvalue().splitlines()
    assert lines[0].endswith("▶ nav: goal sent")
    assert lines[1].endswith("✗ grasp: no reachable candidate")
    assert len(lines[0].split()[0]) == len("12:04:31")
    records = [json.loads(x) for x in (tmp_path / "run" / "events.jsonl").read_text().splitlines()]
    assert records[0]["goal"] == [1.0, 2.0]
    assert records[1]["status"] == "abort" and records[1]["duration_s"] == pytest.approx(1.5)
    assert records[1]["diagnostics"] == {"n": 3}
    assert records[2]["kind"] == "trial" and records[2]["success"] is False
