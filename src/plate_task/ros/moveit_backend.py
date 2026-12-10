from __future__ import annotations

import time
from typing import Sequence

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, BoundingVolume, CollisionObject, Constraints,
                             JointConstraint, MotionPlanRequest, OrientationConstraint, PlanningScene,
                             PositionConstraint)
from moveit_msgs.msg import AllowedCollisionEntry, PlanningSceneComponents, RobotTrajectory
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPlanningScene, GetPositionIK
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ..core.config import Config
from ..core.frames import Mat
from .io import RosRuntime, pose_from_matrix

SUCCESS = 1
POSITION_TOLERANCE_M = 0.003
ORIENTATION_TOLERANCE_RAD = 0.02
CARRY_PATH_TOLERANCE_RAD = 0.15
IK_TIMEOUT_NS = 200_000_000
REQUEST_TIMEOUT_S = 10.0
SETTLE_POLL_S = 0.05


def _duration(seconds: float) -> Duration:
    return Duration(sec=int(seconds), nanosec=int((seconds % 1.0) * 1e9))


def with_fixed_joint(traj: RobotTrajectory, joint: str, position: float) -> RobotTrajectory:
    jt = traj.joint_trajectory
    if joint in jt.joint_names:
        return traj
    jt.joint_names = [joint, *jt.joint_names]
    for pt in jt.points:
        pt.positions = [position, *pt.positions]
        if len(pt.velocities):
            pt.velocities = [0.0, *pt.velocities]
        if len(pt.accelerations):
            pt.accelerations = [0.0, *pt.accelerations]
    return traj


class MoveItBackend:
    def __init__(self, rt: RosRuntime, cfg: Config) -> None:
        self.rt, self.cfg = rt, cfg
        self.m, self.timeout = cfg.robot.manipulation, cfg.gates.manipulation.motion_timeout_s
        self.base, self.ee_link = cfg.scene.frames.base_link, cfg.scene.frames.ee_link
        self.group = cfg.robot.move_group.arm
        n = rt.node
        self.move = ActionClient(n, MoveGroup, "/move_action")
        self.exec = ActionClient(n, ExecuteTrajectory, "/execute_trajectory")
        self.grip = ActionClient(n, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.cart = n.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.ik_srv = n.create_client(GetPositionIK, "/compute_ik")
        self.scene_srv = n.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_scene = n.create_client(GetPlanningScene, "/get_planning_scene")
        self.joints: dict[str, float] = {}
        self.velocities: dict[str, float] = {}
        n.create_subscription(JointState, "/joint_states", self._on_joints, 10)

    def _on_joints(self, msg: JointState) -> None:
        self.joints.update(zip(msg.name, msg.position))
        if msg.velocity:
            self.velocities.update(zip(msg.name, msg.velocity))

    def _settle(self) -> None:
        g = self.cfg.gates.manipulation
        arm = set(self.m.stow_joints)
        start = self.rt.now_s()
        while self.rt.now_s() - start < g.settle_timeout_s:
            speeds = [abs(v) for k, v in self.velocities.items() if k in arm]
            if speeds and max(speeds) < g.settle_velocity_rps:
                return
            time.sleep(SETTLE_POLL_S)

    def _call(self, future: object, timeout_s: float = REQUEST_TIMEOUT_S) -> object | None:
        return future.result() if self.rt.wait(future, timeout_s) else None

    def _action(self, client: ActionClient, goal: object) -> object | None:
        handle = self._call(client.send_goal_async(goal))
        if handle is None or not handle.accepted:
            return None
        return self._call(handle.get_result_async(), self.timeout)

    def _orientation(self, T: Mat, tolerance: float) -> OrientationConstraint:
        oc = OrientationConstraint()
        oc.header.frame_id, oc.link_name = self.base, self.ee_link
        oc.orientation = pose_from_matrix(T).orientation
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = tolerance
        oc.weight = 1.0
        return oc

    def _plan_and_execute(self, goal: Constraints, path: Constraints | None = None,
                          group: str | None = None) -> bool:
        req = MotionPlanRequest()
        req.group_name = group or self.group
        req.num_planning_attempts = 5
        req.allowed_planning_time = self.m.planning_time_s
        req.max_velocity_scaling_factor = self.m.velocity_scale
        req.max_acceleration_scaling_factor = self.m.acceleration_scale
        req.goal_constraints = [goal]
        if path is not None:
            req.path_constraints = path
        req.start_state.is_diff = True
        g = MoveGroup.Goal()
        g.request = req
        g.planning_options.plan_only = group is not None
        res = self._action(self.move, g)
        if res is None or res.result.error_code.val != SUCCESS:
            return False
        if group is not None:
            lift = self.cfg.robot.lift.joint
            if lift not in self.joints:
                return False
            ex = ExecuteTrajectory.Goal()
            ex.trajectory = with_fixed_joint(res.result.planned_trajectory, lift, float(self.joints[lift]))
            out = self._action(self.exec, ex)
            if out is None or out.result.error_code.val != SUCCESS:
                return False
        self._settle()
        return True

    def ik(self, T_base_ee: Mat) -> dict[str, float] | None:
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name, r.avoid_collisions = self.group, self.ee_link, True
        r.pose_stamped.header.frame_id = self.base
        r.pose_stamped.pose = pose_from_matrix(T_base_ee)
        r.timeout.nanosec = IK_TIMEOUT_NS
        r.robot_state.is_diff = True
        res = self._call(self.ik_srv.call_async(req))
        if res is None or res.error_code.val != SUCCESS:
            return None
        return dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))

    def ik_at_lift(self, T_base_ee: Mat, lift_m: float) -> dict[str, float] | None:
        lift = self.cfg.robot.lift.joint
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name, r.avoid_collisions = self.cfg.robot.move_group.arm_without_lift, self.ee_link, True
        r.pose_stamped.header.frame_id = self.base
        r.pose_stamped.pose = pose_from_matrix(T_base_ee)
        r.timeout.nanosec = IK_TIMEOUT_NS
        r.robot_state.is_diff = True
        r.robot_state.joint_state.name, r.robot_state.joint_state.position = [lift], [float(lift_m)]
        res = self._call(self.ik_srv.call_async(req))
        if res is None or res.error_code.val != SUCCESS:
            return None
        solution = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        solution[lift] = float(lift_m)
        return solution

    def move_lift(self, lift_m: float) -> bool:
        lift, mg = self.cfg.robot.lift, self.cfg.robot.move_group
        arm = [k for k in self.cfg.robot.manipulation.home_joints if k != lift.joint]
        if not all(k in self.joints for k in arm):
            return False
        goal = Constraints(joint_constraints=[JointConstraint(
            joint_name=lift.joint, position=float(lift_m), tolerance_above=mg.goal_lift_tolerance_m,
            tolerance_below=mg.goal_lift_tolerance_m, weight=1.0)])
        hold = Constraints(joint_constraints=[JointConstraint(
            joint_name=k, position=float(self.joints[k]), tolerance_above=mg.hold_tolerance_rad,
            tolerance_below=mg.hold_tolerance_rad, weight=1.0) for k in arm])
        return self._plan_and_execute(goal, hold)

    def move_pose(self, T_base_ee: Mat, keep_orientation: bool) -> bool:
        goal = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id, pc.link_name, pc.weight = self.base, self.ee_link, 1.0
        region = BoundingVolume()
        region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[POSITION_TOLERANCE_M])]
        centre = Pose()
        centre.position = pose_from_matrix(T_base_ee).position
        centre.orientation.w = 1.0
        region.primitive_poses = [centre]
        pc.constraint_region = region
        goal.position_constraints = [pc]
        goal.orientation_constraints = [self._orientation(T_base_ee, ORIENTATION_TOLERANCE_RAD)]
        path = Constraints()
        if keep_orientation:
            path.orientation_constraints = [self._orientation(T_base_ee, CARRY_PATH_TOLERANCE_RAD)]
        return self._plan_and_execute(goal, path, self.cfg.robot.move_group.arm_without_lift)

    def move_joints(self, joints: dict[str, float]) -> bool:
        goal = Constraints()
        mg, lift = self.cfg.robot.move_group, self.cfg.robot.lift.joint
        tol = {k: mg.goal_lift_tolerance_m if k == lift else mg.goal_joint_tolerance_rad for k in joints}
        goal.joint_constraints = [JointConstraint(joint_name=k, position=float(v), tolerance_above=tol[k],
                                                  tolerance_below=tol[k], weight=1.0) for k, v in joints.items()]
        return self._plan_and_execute(goal)

    def cartesian(self, path_base_ee: Sequence[Mat]) -> float:
        req = GetCartesianPath.Request()
        req.header.frame_id, req.link_name = self.base, self.ee_link
        req.group_name = self.cfg.robot.move_group.arm_without_lift
        req.waypoints = [pose_from_matrix(T) for T in path_base_ee]
        req.max_step = self.m.cartesian_step_m
        req.avoid_collisions = True
        req.start_state.is_diff = True
        req.max_velocity_scaling_factor = self.m.velocity_scale / 2.0
        req.max_acceleration_scaling_factor = self.m.acceleration_scale / 2.0
        lift = self.cfg.robot.lift.joint
        if lift not in self.joints:
            return 0.0
        res = self._call(self.cart.call_async(req))
        if res is None:
            return 0.0
        if res.fraction < self.cfg.gates.manipulation.min_cartesian_fraction:
            return float(res.fraction)
        g = ExecuteTrajectory.Goal()
        g.trajectory = with_fixed_joint(res.solution, lift, float(self.joints[lift]))
        out = self._action(self.exec, g)
        if out is None or out.result.error_code.val != SUCCESS:
            return 0.0
        self._settle()
        return float(res.fraction)

    def gripper(self, width_m: float) -> bool:
        gr = self.cfg.robot.gripper
        q = min(max((gr.open_width_m - width_m) / 2.0, 0.0), gr.finger_travel_m)
        g = FollowJointTrajectory.Goal()
        g.trajectory = JointTrajectory(joint_names=list(gr.joints))
        g.trajectory.points = [JointTrajectoryPoint(positions=[-q, q],
                                                    time_from_start=_duration(self.m.gripper_motion_s))]
        return self._action(self.grip, g) is not None

    def current_joints(self) -> dict[str, float]:
        return dict(self.joints)

    def gripper_width(self) -> float | None:
        gr = self.cfg.robot.gripper
        if not all(j in self.joints for j in gr.joints):
            return None
        return gr.open_width_m - sum(abs(self.joints[j]) for j in gr.joints)

    def allow_contact(self, object_name: str, links: Sequence[str], allowed: bool = True) -> bool:
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        res = self._call(self.get_scene.call_async(req))
        if res is None:
            return False
        acm = res.scene.allowed_collision_matrix
        names = list(acm.entry_names)
        rows = [list(e.enabled) for e in acm.entry_values]
        for name in [object_name, *links]:
            if name not in names:
                names.append(name)
                for row in rows:
                    row.append(False)
                rows.append([False] * len(names))
        i = names.index(object_name)
        for link in links:
            j = names.index(link)
            rows[i][j] = rows[j][i] = allowed
        acm.entry_names = names
        acm.entry_values = [AllowedCollisionEntry(enabled=row) for row in rows]
        s = PlanningScene()
        s.allowed_collision_matrix = acm
        return self._apply(s)

    def current_ee(self) -> Mat | None:
        return self.rt.lookup(self.base, self.ee_link, self.cfg.gates.nav.max_transform_age_s)

    def _apply(self, scene: PlanningScene) -> bool:
        scene.is_diff = True
        scene.robot_state.is_diff = True
        res = self._call(self.scene_srv.call_async(ApplyPlanningScene.Request(scene=scene)))
        return res is not None and res.success

    def _box(self, name: str, T: Mat, size: tuple[float, float, float]) -> CollisionObject:
        o = CollisionObject()
        o.header.frame_id, o.id, o.operation = self.base, name, CollisionObject.ADD
        o.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])]
        o.primitive_poses = [pose_from_matrix(T)]
        return o

    def set_boxes(self, boxes_base: Sequence[tuple[str, Mat, tuple[float, float, float]]]) -> bool:
        s = PlanningScene()
        s.world.collision_objects = [self._box(*b) for b in boxes_base]
        return self._apply(s)

    def attach(self, name: str, T_base_obj: Mat, size_m: tuple[float, float, float]) -> bool:
        a = AttachedCollisionObject()
        a.link_name, a.object, a.touch_links = self.ee_link, self._box(name, T_base_obj, size_m), list(self.m.finger_links)
        s = PlanningScene()
        s.robot_state.attached_collision_objects = [a]
        return self._apply(s)

    def detach(self, name: str) -> bool:
        a = AttachedCollisionObject()
        a.link_name = self.ee_link
        a.object = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        s = PlanningScene()
        s.robot_state.attached_collision_objects = [a]
        s.world.collision_objects = [CollisionObject(id=name, operation=CollisionObject.REMOVE)]
        return self._apply(s)
