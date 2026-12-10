from pathlib import Path

import numpy as np
import pytest

from plate_task.core import frames as F
from plate_task.core.config import load_config
from plate_task.core.types import Status
from plate_task.grasp.known_pose import KnownPoseGrasper
from plate_task.motion.executor import Executor, place_errors
from plate_task.motion.planning_scene import scene_boxes
from plate_task.nav.navigator import station_goal

CFG = load_config(Path(__file__).resolve().parents[1])
T_MAP_O = F.planar_T(0.0, -0.296, 0.0, CFG.scene.slab.height_m)


class FakeBackend:
    def __init__(self, width=None, reachable=True, fraction=1.0):
        self.width, self.reachable, self.fraction = width, reachable, fraction
        self.calls, self.attached = [], {}
        self.lift, self.solved = CFG.robot.manipulation.home_joints["lift_joint"], None

    def ik_at_lift(self, T, lift_m):
        if not self.reachable:
            return None
        self.solved = (T, lift_m)
        return {"lift_joint": lift_m, "joint1": 0.0, "joint2": 2.0, "joint3": -1.1, "joint4": 0.0, "joint5": 0.8, "joint6": 0.0}

    def ik(self, T):
        return {"lift_joint": 0.12, "joint1": 0.0} if self.reachable else None

    def current_joints(self):
        return {"lift_joint": self.lift, "joint1": 0.1, "joint2": 0.2, "joint3": -0.3, "joint4": 0.0, "joint5": 0.4, "joint6": 0.0}

    def move_pose(self, T, keep_orientation):
        self.calls.append(("move_pose", keep_orientation))
        return True

    def move_lift(self, lift_m):
        self.calls.append(("move_lift", round(lift_m, 4)))
        self.lift = lift_m
        return True

    def move_joints(self, joints):
        self.calls.append(("move_joints", dict(joints)))
        self.lift = joints.get("lift_joint", self.lift)
        return True

    def cartesian(self, path):
        self.calls.append(("cartesian",))
        return self.fraction

    def gripper(self, width):
        self.calls.append(("gripper", round(width, 4)))
        self.commanded = width
        return True

    def gripper_width(self):
        return self.width

    def set_boxes(self, boxes):
        self.boxes = boxes
        return True

    def attach(self, name, T, size):
        self.attached[name] = (T, size)
        return True

    def detach(self, name):
        self.attached.pop(name, None)
        return True

    def current_ee(self):
        if self.solved is None:
            return None
        return self.solved[0]

    def allow_contact(self, name, links, allowed=True):
        self.calls.append(("allow_contact", name, tuple(links), allowed))
        self.allowed = (name, tuple(links))
        return True


def run_pick(backend):
    grasps = KnownPoseGrasper(CFG.scene.plate, CFG.robot.manipulation).candidates(
        T_MAP_O, station_goal(CFG.scene, "slab"))
    return Executor(backend, CFG).pick(grasps, T_MAP_O, station_goal(CFG.scene, "slab"))


def test_pick_holds_the_plate_and_carries_it_level():
    b = FakeBackend(width=CFG.scene.plate.width_m)
    result = run_pick(b)
    assert result.ok, result.reason
    assert "plate" in b.attached
    assert ("move_pose", True) in b.calls
    T_G_O = result.data.T_G_O
    assert F.tilt_of(result.data.grasp.T_map_G @ T_G_O) == pytest.approx(0.0, abs=1e-9)


def test_pick_retries_when_the_fingers_close_on_nothing():
    b = FakeBackend(width=CFG.robot.gripper.open_width_m - 2 * CFG.robot.gripper.finger_travel_m)
    result = run_pick(b)
    assert result.status is Status.RETRY and "grasp.width_error" in result.reason
    assert "plate" not in b.attached


def test_pick_retries_when_nothing_is_reachable_and_never_moves():
    b = FakeBackend(width=CFG.scene.plate.width_m, reachable=False)
    result = run_pick(b)
    assert result.status is Status.RETRY and result.reason == "no reachable grasp"
    assert b.calls == []


def test_pick_keeps_the_lift_still_while_the_arm_moves():
    b = FakeBackend(width=CFG.scene.plate.width_m)
    L = Executor(b, CFG).pick_lift_m()
    assert run_pick(b).ok
    assert b.solved[1] == L
    assert all(c[1]["lift_joint"] == L for c in b.calls if c[0] == "move_joints")
    assert not any(c[0] == "move_lift" for c in b.calls)
    i = [n for n, c in enumerate(b.calls) if c[0] == "cartesian"][1]
    assert b.calls[i - 1] == ("allow_contact", "plate", ("slab",), True)
    assert b.calls[i + 1] == ("allow_contact", "plate", ("slab",), False)


def test_pick_sets_the_lift_before_the_arm_moves():
    b = FakeBackend(width=CFG.scene.plate.width_m)
    b.lift = 0.0
    assert run_pick(b).ok
    moves = [c for c in b.calls if c[0] in ("move_lift", "move_joints", "move_pose", "cartesian")]
    assert moves[0] == ("move_lift", round(Executor(b, CFG).pick_lift_m(), 4))


def test_place_lowers_the_lift_to_the_hood_height_before_the_arm_moves():
    b = FakeBackend(width=CFG.scene.plate.width_m)
    ex = Executor(b, CFG)
    held = run_pick(b).data
    b.calls.clear()
    assert ex.place(held, station_goal(CFG.scene, "hood")).ok
    moves = [c for c in b.calls if c[0] in ("move_lift", "move_joints", "move_pose", "cartesian")]
    assert moves[0] == ("move_lift", round(CFG.robot.manipulation.hood_lift_m, 4))


class LiftBlocked(FakeBackend):
    def cartesian(self, path):
        self.calls.append(("cartesian",))
        return 0.43 if "plate" in self.attached else 1.0


def test_failed_lift_releases_and_detaches_the_plate():
    b = LiftBlocked(width=CFG.scene.plate.width_m)
    result = run_pick(b)
    assert result.status is Status.RETRY and "lift.cartesian_fraction" in result.reason
    assert "plate" not in b.attached
    assert ("gripper", round(CFG.robot.gripper.open_width_m, 4)) in b.calls[-3:]


def test_blocked_approach_fails_the_cartesian_gate():
    b = FakeBackend(width=CFG.scene.plate.width_m, fraction=0.5)
    result = run_pick(b)
    assert result.status is Status.RETRY and "approach.cartesian_fraction" in result.reason
    assert "plate" not in b.attached


class CarryBlocked(FakeBackend):
    def move_pose(self, T, keep_orientation):
        self.calls.append(("move_pose", keep_orientation))
        return "plate" not in self.attached or len([c for c in self.calls if c[0] == "move_pose"]) > 1


def test_failed_carry_sets_the_plate_down_before_opening():
    b = CarryBlocked(width=CFG.scene.plate.width_m)
    result = run_pick(b)
    assert result.status is Status.ABORT and "plate" not in b.attached
    open_w = round(CFG.robot.gripper.open_width_m, 4)
    opened = max(i for i, c in enumerate(b.calls) if c == ("gripper", open_w))
    lift_off = [i for i, c in enumerate(b.calls) if c[0] == "cartesian"][1]
    set_down = [i for i, c in enumerate(b.calls) if c[0] == "cartesian" and lift_off < i < opened]
    assert set_down, "gripper opened without lowering the plate back onto the slab"


def test_place_releases_on_target():
    b = FakeBackend(width=CFG.scene.plate.width_m)
    ex = Executor(b, CFG)
    held = run_pick(b).data
    result = ex.place(held, station_goal(CFG.scene, "hood"))
    assert result.ok, result.reason
    assert "plate" not in b.attached
    target = CFG.scene.hood.place_target
    np.testing.assert_allclose(result.data[:2, 3], [target.x_m, target.y_m])
    assert all(c.passed for c in place_errors(result.data, result.data, CFG))


def test_scene_boxes_are_in_base_frame_and_cover_the_hood():
    b = FakeBackend()
    boxes = scene_boxes(CFG.scene, CFG.scene.hood.sash_open_m)
    assert {bx.name for bx in boxes} >= {"slab", "hood_floor", "hood_sash"}
    Executor(b, CFG).set_scene(boxes, station_goal(CFG.scene, "hood"))
    floor = next(T for n, T, s in b.boxes if n == "hood_floor")
    assert floor[0, 3] > 0


def test_park_homes_the_arm_before_lowering_the_lift():
    b = FakeBackend()
    b.lift = CFG.robot.manipulation.hood_lift_m
    assert Executor(b, CFG).park()
    lift = CFG.robot.lift.joint
    (kind, joints), lowered = b.calls
    assert kind == "move_joints" and joints[lift] == pytest.approx(CFG.robot.manipulation.hood_lift_m)
    assert all(joints[j] == q for j, q in CFG.robot.manipulation.home_joints.items() if j != lift)
    assert lowered == ("move_lift", CFG.robot.manipulation.park_lift_m)
