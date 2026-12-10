from __future__ import annotations

import time
from typing import Sequence

import numpy as np
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.srv import GetPositionIK
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ..core.config import Config
from ..core.frames import WORLD_UP, Mat, inv_T, m_to_mm, translation_T
from ..core.types import StageResult, Status, gate_max, gate_min
from ..grasp.known_pose import KnownPoseGrasper
from ..motion.executor import Held
from ..place.transform import approach_points_away, gripper_target, place_candidates
from .io import RosRuntime, pose_stamped
from .moveit_backend import SUCCESS, MoveItBackend, _duration

IK_TIMEOUT_NS = 100_000_000
JOINT_STATE_WAIT_S = 5.0
POLL_S = 0.05


class ScriptedArm:
    def __init__(self, rt: RosRuntime, cfg: Config, backend: MoveItBackend) -> None:
        self.rt, self.cfg, self.b = rt, cfg, backend
        self.m, self.s = cfg.robot.manipulation, cfg.robot.manipulation.scripted
        self.joint_names = list(self.m.home_joints)
        self.T_ee_tcp = cfg.robot.gripper.tcp_in_ee.T()
        self.arm = ActionClient(rt.node, FollowJointTrajectory, "/manipulator_controller/follow_joint_trajectory")
        self.ik_srv = rt.node.create_client(GetPositionIK, "/compute_ik")

    def ee(self, T_base_G: Mat) -> Mat:
        return T_base_G @ inv_T(self.T_ee_tcp)

    def current(self) -> dict[str, float] | None:
        start = self.rt.now_s()
        while True:
            joints = self.b.current_joints()
            if all(k in joints for k in self.joint_names):
                return {k: joints[k] for k in self.joint_names}
            if self.rt.now_s() - start > JOINT_STATE_WAIT_S:
                return None
            time.sleep(POLL_S)

    def ik(self, T_base_G: Mat, seed: dict[str, float]) -> dict[str, float] | None:
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name, r.avoid_collisions = self.cfg.robot.move_group.arm, self.cfg.scene.frames.ee_link, False
        r.pose_stamped = pose_stamped(self.ee(T_base_G), self.cfg.scene.frames.base_link,
                                      self.rt.node.get_clock().now().to_msg())
        r.robot_state.joint_state = JointState(name=list(seed), position=[float(v) for v in seed.values()])
        r.timeout.nanosec = IK_TIMEOUT_NS
        future = self.ik_srv.call_async(req)
        if not self.rt.wait(future, 5.0) or future.result() is None or future.result().error_code.val != SUCCESS:
            return None
        sol = dict(zip(future.result().solution.joint_state.name, future.result().solution.joint_state.position))
        return {k: sol[k] for k in self.joint_names} if all(k in sol for k in self.joint_names) else None

    def _segment_time(self, a: dict[str, float], b: dict[str, float]) -> float:
        lift = self.cfg.robot.lift.joint
        times = [abs(b[k] - a[k]) / (self.s.lift_speed_mps if k == lift else self.s.joint_speed_rps)
                 for k in self.joint_names]
        return max(max(times), self.s.min_segment_s)

    def send(self, waypoints: Sequence[dict[str, float]]) -> bool:
        start = self.current()
        if start is None or not waypoints:
            return False
        traj = JointTrajectory(joint_names=self.joint_names)
        t, prev = 0.0, start
        for q in waypoints:
            t += self._segment_time(prev, q)
            traj.points.append(JointTrajectoryPoint(positions=[float(q[k]) for k in self.joint_names],
                                                    time_from_start=_duration(t)))
            prev = q
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        handle = self.b._call(self.arm.send_goal_async(goal))
        if handle is None or not handle.accepted:
            return False
        result = self.b._call(handle.get_result_async(), t + self.cfg.gates.manipulation.motion_timeout_s)
        self.b._settle()
        return result is not None and result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    def line(self, T_from: Mat, T_to: Mat, seed: dict[str, float]) -> list[dict[str, float]] | None:
        n = max(int(np.ceil(np.linalg.norm(T_to[:3, 3] - T_from[:3, 3]) / self.s.cartesian_step_m)), 1)
        out = []
        for i in range(1, n + 1):
            T = T_to.copy()
            T[:3, 3] = T_from[:3, 3] + (T_to[:3, 3] - T_from[:3, 3]) * i / n
            q = self.ik(T, seed)
            if q is None:
                return None
            out.append(q)
            seed = q
        return out

    def move_to(self, joints: dict[str, float]) -> bool:
        return self.send([dict(joints)])

    def lift_first(self, lift_target: float) -> bool:
        current = self.current()
        if current is None:
            return False
        lifted = dict(current)
        lifted[self.cfg.robot.lift.joint] = lift_target
        return self.send([lifted])

    def width_check(self, gate_name: str):
        width = self.b.gripper_width()
        err = abs(width - self.cfg.scene.plate.width_m) if width is not None else float("inf")
        return width, gate_max(gate_name, err, self.cfg.gates.manipulation.held_width_tolerance_m, "m")

    def pick(self, T_map_O: Mat, T_map_base: Mat) -> StageResult[Held]:
        T_base_map = inv_T(T_map_base)
        seed = self.current()
        if seed is None:
            return StageResult.abort("no joint states")
        plan, tried = None, []
        for grasp in KnownPoseGrasper(self.cfg.scene.plate, self.m).candidates(T_map_O, T_map_base):
            T_G = T_base_map @ grasp.T_map_G
            T_pre = T_G @ translation_T([0.0, 0.0, -self.m.pre_grasp_m])
            q_pre = self.ik(T_pre, dict(self.m.stow_joints))
            approach = self.line(T_pre, T_G, q_pre) if q_pre else None
            T_up = translation_T(self.m.lift_m * WORLD_UP) @ T_G
            T_back = T_up @ translation_T([0.0, 0.0, -self.m.lift_back_m])
            lift = (self.line(T_G, T_up, approach[-1]) or []) + (self.line(T_up, T_back, approach[-1]) or []) \
                if approach else None
            ok = bool(q_pre and approach and lift and len(lift) >= 2)
            tried.append({"grasp": grasp.label, "ik_ok": ok})
            if ok:
                plan = (grasp, T_G, q_pre, approach, lift)
                break
        diag: dict[str, object] = {"candidates": tried}
        if plan is None:
            return StageResult.retry("no grasp with IK along the whole path", diagnostics=diag)
        grasp, T_G, q_pre, approach, lift = plan
        if not self.b.gripper(self.cfg.robot.gripper.open_width_m):
            return StageResult.abort("gripper did not open", diagnostics=diag)
        if not self.lift_first(q_pre[self.cfg.robot.lift.joint]):
            return StageResult.retry("raising the lift failed", diagnostics=diag)
        if not self.send([q_pre]) or not self.send(approach):
            return StageResult.retry("arm motion to the grasp failed", diagnostics=diag)
        self.b.gripper(grasp.width_m - self.m.squeeze_m)
        width, check = self.width_check("grasp.width_error")
        diag["width_mm"] = None if width is None else m_to_mm(width)
        if not check.passed:
            self.b.gripper(self.cfg.robot.gripper.open_width_m)
            self.send([q_pre])
            return StageResult.from_gates([check], on_fail=Status.RETRY, diagnostics=diag)
        T_map_G = T_map_base @ T_G
        held = Held(inv_T(T_map_G) @ T_map_O, grasp, width or 0.0)
        if not self.send(lift):
            return StageResult.abort("lift motion failed", diagnostics=diag)
        T_carry = T_G.copy()
        T_carry[:3, 3] = self.m.carry_tcp_in_base_m
        q_carry = self.ik(T_carry, lift[-1])
        if q_carry is None or not self.send([q_carry]):
            diag["carry"] = "carry pose unreachable: holding at the lifted pose"
        width, check = self.width_check("carry.width_error")
        return StageResult.from_gates([check], held, diagnostics=diag)

    def nominal_T_G_O(self) -> Mat:
        T_map_O = translation_T([0.0, 0.0, 0.0])
        T_map_base = translation_T([self.cfg.robot.base.arm_mount_ahead_m + self.m.carry_tcp_in_base_m[0], 0.0, 0.0])
        grasps = KnownPoseGrasper(self.cfg.scene.plate, self.m).candidates(T_map_O, T_map_base)
        return inv_T(grasps[-1].T_map_G) @ T_map_O

    def held_now(self, T_map_O: Mat | None) -> tuple[Held, str]:
        f = self.cfg.scene.frames
        T_map_ee = self.rt.lookup(f.map, f.ee_link, self.cfg.gates.nav.max_transform_age_s)
        width = self.b.gripper_width() or 0.0
        if T_map_ee is not None and T_map_O is not None:
            T_map_G = T_map_ee @ self.T_ee_tcp
            if np.linalg.norm(T_map_G[:3, 3] - T_map_O[:3, 3]) <= self.cfg.gates.manipulation.held_distance_m:
                return Held(inv_T(T_map_G) @ T_map_O, None, width), "measured"
        return Held(self.nominal_T_G_O(), None, width), "nominal"

    def place(self, held: Held, T_map_base: Mat) -> StageResult[Mat]:
        T_base_map = inv_T(T_map_base)
        h, tried, plan = self.cfg.scene.hood, [], None
        seed = self.current()
        if seed is None:
            return StageResult.abort("no joint states")
        for T_map_O_star in place_candidates(h.place_target, h.base_height_m + self.m.release_height_m):
            T_map_G = gripper_target(T_map_O_star, held.T_G_O)
            T_G = T_base_map @ T_map_G
            T_pre = translation_T(self.m.pre_place_m * WORLD_UP) @ T_G
            q_pre = self.ik(T_pre, seed) if approach_points_away(T_map_G, T_map_base, self.cfg.gates.place.vertical_approach_tolerance_rad) else None
            descent = self.line(T_pre, T_G, q_pre) if q_pre else None
            retreat = self.line(T_G, T_G @ translation_T([0.0, 0.0, -self.m.retreat_m]), descent[-1]) if descent else None
            ok = bool(q_pre and descent and retreat)
            tried.append({"yaw_deg": float(np.degrees(np.arctan2(T_map_O_star[1, 0], T_map_O_star[0, 0]))), "ik_ok": ok})
            if ok:
                plan = (T_map_O_star, T_G, q_pre, descent, retreat)
                break
        diag: dict[str, object] = {"candidates": tried}
        if plan is None:
            return StageResult.retry("no place pose with IK along the whole path", diagnostics=diag)
        T_map_O_star, T_G, q_pre, descent, retreat = plan
        lift = dict(seed)
        lift[self.cfg.robot.lift.joint] = q_pre[self.cfg.robot.lift.joint]
        if not self.send([lift, q_pre]) or not self.send(descent):
            return StageResult.retry("arm motion to the place pose failed", diagnostics=diag)
        T_base_ee = self.b.current_ee()
        if T_base_ee is not None:
            diag["e_exec_t_mm"] = m_to_mm(float(np.linalg.norm((T_base_ee @ self.T_ee_tcp)[:3, 3] - T_G[:3, 3])))
        self.b.gripper(self.cfg.robot.gripper.open_width_m)
        moved = self.send(retreat)
        stowed = self.move_to(self.m.stow_joints)
        checks = [gate_min("place.retreat_and_stow", float(moved and stowed), 1.0, "")]
        return StageResult.from_gates(checks, T_map_O_star, diagnostics=diag)
