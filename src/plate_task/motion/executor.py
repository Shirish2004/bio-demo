from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Protocol, Sequence

import numpy as np

from ..core.config import Config
from ..core.frames import WORLD_UP, Mat, inv_T, m_to_mm, rad_to_deg, tilt_of, translation_T
from ..core.types import GateCheck, StageResult, Status, gate_max, gate_min
from ..grasp.base import Grasp
from ..place.transform import approach_points_away, gripper_target, place_candidates
from .planning_scene import Box

PLATE_OBJECT = "plate"
SUPPORT_SURFACE = "slab"


class MotionBackend(Protocol):
    def ik(self, T_base_ee: Mat) -> dict[str, float] | None: ...
    def move_pose(self, T_base_ee: Mat, keep_orientation: bool) -> bool: ...
    def move_joints(self, joints: dict[str, float]) -> bool: ...
    def ik_at_lift(self, T_base_ee: Mat, lift_m: float) -> dict[str, float] | None: ...
    def move_lift(self, lift_m: float) -> bool: ...
    def cartesian(self, path_base_ee: Sequence[Mat]) -> float: ...
    def gripper(self, width_m: float) -> bool: ...
    def gripper_width(self) -> float | None: ...
    def set_boxes(self, boxes_base: Sequence[tuple[str, Mat, tuple[float, float, float]]]) -> bool: ...
    def attach(self, name: str, T_base_obj: Mat, size_m: tuple[float, float, float]) -> bool: ...
    def detach(self, name: str) -> bool: ...
    def current_ee(self) -> Mat | None: ...
    def allow_contact(self, object_name: str, links: Sequence[str], allowed: bool = True) -> bool: ...
    def current_joints(self) -> dict[str, float]: ...


@dataclass(frozen=True)
class Held:
    T_G_O: Mat
    grasp: Grasp
    width_m: float


class Executor:
    def __init__(self, backend: MotionBackend, cfg: Config) -> None:
        self.b, self.cfg = backend, cfg
        self.m, self.g = cfg.robot.manipulation, cfg.gates.manipulation
        self.T_ee_tcp = cfg.robot.gripper.tcp_in_ee.T()
        p = cfg.scene.plate
        self.plate_size = (p.length_m, p.width_m, p.height_m)

    def ee(self, T_base_G: Mat) -> Mat:
        return T_base_G @ inv_T(self.T_ee_tcp)

    def set_scene(self, boxes: Sequence[Box], T_map_base: Mat) -> bool:
        T_base_map = inv_T(T_map_base)
        ok = self.b.set_boxes([(b.name, T_base_map @ b.T_map_box, b.size_m) for b in boxes])
        return ok and self.b.allow_contact(SUPPORT_SURFACE, self.m.surface_contact_links)

    def _cartesian(self, path_base_G: Sequence[Mat], what: str) -> GateCheck:
        fraction = self.b.cartesian([self.ee(T) for T in path_base_G])
        return gate_min(f"{what}.cartesian_fraction", fraction, self.g.min_cartesian_fraction, "")

    def _tcp_error_mm(self, T_base_G_target: Mat) -> list[float] | None:
        T_base_ee = self.b.current_ee()
        if T_base_ee is None:
            return None
        return [round(v, 1) for v in m_to_mm(T_base_ee @ self.T_ee_tcp - T_base_G_target)[:3, 3]]

    def _held_width(self) -> tuple[float | None, GateCheck]:
        width = self.b.gripper_width()
        err = abs(width - self.cfg.scene.plate.width_m) if width is not None else float("inf")
        return width, gate_max("grasp.width_error", err, self.g.held_width_tolerance_m, "m")

    def release(self, T_base_back_off: Mat | None) -> None:
        self.b.gripper(self.cfg.robot.gripper.open_width_m)
        self.b.detach(PLATE_OBJECT)
        if T_base_back_off is not None:
            self._cartesian([T_base_back_off], "back_off")

    def set_down(self, T_base_G: Mat, T_base_pre: Mat) -> None:
        # Never open the gripper in the air: put the plate back where it was picked, then let go.
        self.b.allow_contact(PLATE_OBJECT, [SUPPORT_SURFACE])
        self.b.move_pose(self.ee(translation_T((self.m.lift_m + self.m.lift_back_m) * WORLD_UP) @ T_base_G),
                         keep_orientation=True)
        self._cartesian([T_base_G], "set_down")
        self.b.allow_contact(PLATE_OBJECT, [SUPPORT_SURFACE], allowed=False)
        self.release(T_base_pre)

    def pick_lift_m(self) -> float:
        return self.m.home_joints[self.cfg.robot.lift.joint]

    def _set_lift(self, lift_m: float) -> bool:
        lift = self.cfg.robot.lift
        current = self.b.current_joints().get(lift.joint)
        if current is not None and abs(current - lift_m) <= lift.pin_tolerance_m:
            return True
        return self.b.move_lift(lift_m)

    def _reach(self, T_base_G: Mat, lift_m: float) -> dict[str, float] | None:
        return self.b.ik_at_lift(self.ee(T_base_G), lift_m)

    def stow(self) -> bool:
        return self.b.move_joints(dict(self.m.stow_joints))

    def home(self) -> bool:
        return self.b.move_joints(dict(self.m.home_joints))

    def look(self) -> bool:
        return self.b.move_joints(dict(self.cfg.robot.perception.look_joints))

    def park(self) -> bool:
        lift = self.cfg.robot.lift.joint
        arm_home = {j: q for j, q in self.m.home_joints.items() if j != lift}
        return self.b.move_joints({**arm_home, lift: self.b.current_joints()[lift]}) and self.b.move_lift(self.m.park_lift_m)

    def carry(self, T_base_G_held: Mat) -> bool:
        T = T_base_G_held.copy()
        T[:3, 3] = self.m.carry_tcp_in_base_m
        return self.b.move_pose(self.ee(T), keep_orientation=True)

    def pick(self, grasps: Sequence[Grasp], T_map_O: Mat, T_map_base: Mat,
             on_select: Callable[[Grasp], None] | None = None) -> StageResult[Held]:
        T_base_map = inv_T(T_map_base)
        L = self.pick_lift_m()
        tried: list[dict[str, object]] = []
        q_pre: dict[str, float] | None = None
        for grasp in grasps:
            T_base_G = T_base_map @ grasp.T_map_G
            T_base_pre = translation_T(self.m.pre_grasp_m * WORLD_UP) @ T_base_G
            q_pre = self._reach(T_base_pre, L) if self._reach(T_base_G, L) is not None else None
            tried.append({"grasp": grasp.label, "reachable": q_pre is not None})
            if q_pre is not None:
                break
        if q_pre is None:
            return StageResult.retry("no reachable grasp", diagnostics={"candidates": tried})
        diag: dict[str, object] = {"candidates": tried, "grasp": grasp.label,
                                    "pre_ik": {k: round(q_pre[k], 4) for k in self.m.home_joints}}
        if on_select is not None:
            on_select(grasp)
        self.b.detach(PLATE_OBJECT)
        if not self.b.gripper(self.cfg.robot.gripper.open_width_m):
            return StageResult.abort("gripper did not open", diagnostics=diag)
        if not self._set_lift(L):
            return StageResult.retry("lift did not reach the pick height", diagnostics=diag)
        if not self.b.move_joints({k: q_pre[k] for k in self.m.home_joints}):
            return StageResult.retry("planning to pre-grasp failed", diagnostics=diag)
        diag["pre_tcp_error_mm"] = self._tcp_error_mm(T_base_pre)
        checks = [self._cartesian([T_base_G], "approach")]
        diag["grasp_tcp_error_mm"] = self._tcp_error_mm(T_base_G)
        if not checks[-1].passed:
            self._cartesian([T_base_pre], "back_off")
            return StageResult.from_gates(checks, on_fail=Status.RETRY, diagnostics=diag)
        self.b.gripper(grasp.width_m - self.m.squeeze_m)
        diag["closed_tcp_error_mm"] = self._tcp_error_mm(T_base_G)
        width, check = self._held_width()
        checks.append(check)
        diag["width_mm"] = None if width is None else m_to_mm(width)
        if not check.passed:
            self.b.gripper(self.cfg.robot.gripper.open_width_m)
            self._cartesian([T_base_pre], "back_off")
            return StageResult.from_gates(checks, on_fail=Status.RETRY, diagnostics=diag)
        T_G_O = inv_T(grasp.T_map_G) @ T_map_O
        self.b.attach(PLATE_OBJECT, T_base_G @ T_G_O @ translation_T([0.0, 0.0, self.plate_size[2] / 2.0]),
                      self.plate_size)
        T_base_up = translation_T((self.m.lift_m + self.m.lift_back_m) * WORLD_UP) @ T_base_G
        # The held plate still rests on the slab when the lift-off starts.
        self.b.allow_contact(PLATE_OBJECT, [SUPPORT_SURFACE])
        checks.append(self._cartesian([T_base_up], "lift"))
        self.b.allow_contact(PLATE_OBJECT, [SUPPORT_SURFACE], allowed=False)
        diag["lifted_tcp_error_mm"] = self._tcp_error_mm(T_base_up)
        if not checks[-1].passed:
            self.set_down(T_base_G, T_base_pre)
            return StageResult.from_gates(checks, on_fail=Status.RETRY, diagnostics=diag)
        if not self.carry(T_base_G):
            self.set_down(T_base_G, T_base_pre)
            return StageResult.abort("planning to carry pose failed", diagnostics=diag)
        width, check = self._held_width()
        checks.append(check)
        return StageResult.from_gates(checks, Held(T_G_O, grasp, width or 0.0), diagnostics=diag)

    def place(self, held: Held, T_map_base: Mat) -> StageResult[Mat]:
        T_base_map = inv_T(T_map_base)
        h, tried = self.cfg.scene.hood, []
        L = self.m.hood_lift_m
        for T_map_O_star in place_candidates(h.place_target, h.base_height_m + self.m.release_height_m):
            T_map_G = gripper_target(T_map_O_star, held.T_G_O)
            T_base_G = T_base_map @ T_map_G
            T_base_pre = translation_T(self.m.pre_place_m * WORLD_UP) @ T_base_G
            ok = (approach_points_away(T_map_G, T_map_base, self.cfg.gates.place.vertical_approach_tolerance_rad) and self._reach(T_base_G, L) is not None
                  and self._reach(T_base_pre, L) is not None
                  and self._reach(T_base_G @ translation_T([0.0, 0.0, -self.m.retreat_m]), L) is not None)
            tried.append({"yaw_deg": rad_to_deg(float(np.arctan2(T_map_O_star[1, 0], T_map_O_star[0, 0]))),
                          "reachable": ok})
            if ok:
                break
        else:
            return StageResult.retry("no reachable place pose", diagnostics={"candidates": tried})
        diag: dict[str, object] = {"candidates": tried, "T_map_O_star": T_map_O_star, "place_lift_m": L}
        if not self._set_lift(L):
            return StageResult.retry("lift did not reach the place height", diagnostics=diag)
        if not self.b.move_pose(self.ee(T_base_pre), keep_orientation=True):
            return StageResult.retry("planning to pre-place failed", diagnostics=diag)
        checks = [self._cartesian([T_base_G], "descent")]
        if not checks[-1].passed:
            return StageResult.from_gates(checks, on_fail=Status.ABORT, diagnostics=diag)
        T_base_ee = self.b.current_ee()
        if T_base_ee is not None:
            diag["e_exec_t_mm"] = m_to_mm(float(np.linalg.norm((T_base_ee @ self.T_ee_tcp)[:3, 3] - T_base_G[:3, 3])))
        self.b.gripper(self.cfg.robot.gripper.open_width_m)
        self.b.detach(PLATE_OBJECT)
        checks.append(self._cartesian([T_base_G @ translation_T([0.0, 0.0, -self.m.retreat_m])], "retreat"))
        return StageResult.from_gates(checks, T_map_O_star, diagnostics=diag)


def place_errors(T_map_O_star: Mat, T_map_O_final: Mat, cfg: Config) -> list[GateCheck]:
    err_xy = float(np.linalg.norm(T_map_O_star[:2, 3] - T_map_O_final[:2, 3]))
    return [gate_max("place.position_error", err_xy, cfg.gates.place.final_position_tolerance_m, "m"),
            gate_max("place.tilt", tilt_of(T_map_O_final), cfg.gates.place.final_tilt_tolerance_rad, "rad")]
