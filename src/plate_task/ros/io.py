from __future__ import annotations

import threading
import time
from typing import Any

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Transform, TransformStamped
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from ..core.frames import Mat, R_from_quat_xyzw, make_T, quat_xyzw_from_R

POLL_S = 0.02


def matrix_from_transform(t: Transform) -> Mat:
    q, p = t.rotation, t.translation
    return make_T(R_from_quat_xyzw([q.x, q.y, q.z, q.w]), [p.x, p.y, p.z])


def matrix_from_pose(pose: Pose) -> Mat:
    q, p = pose.orientation, pose.position
    return make_T(R_from_quat_xyzw([q.x, q.y, q.z, q.w]), [p.x, p.y, p.z])


def pose_from_matrix(T: Mat) -> Pose:
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in T[:3, 3])
    q = quat_xyzw_from_R(T[:3, :3])
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(v) for v in q)
    return pose


def transform_from_matrix(T: Mat) -> Transform:
    pose = pose_from_matrix(T)
    t = Transform()
    t.translation.x, t.translation.y, t.translation.z = pose.position.x, pose.position.y, pose.position.z
    t.rotation = pose.orientation
    return t


def pose_stamped(T: Mat, frame: str, stamp: Any) -> PoseStamped:
    msg = PoseStamped()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    msg.pose = pose_from_matrix(T)
    return msg


def transform_stamped(T: Mat, parent: str, child: str, stamp: Any) -> TransformStamped:
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.header.stamp = stamp
    msg.child_frame_id = child
    msg.transform = transform_from_matrix(T)
    return msg


class RosRuntime:
    def __init__(self, name: str) -> None:
        if not rclpy.ok():
            rclpy.init()
        self.node = Node(name, parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.tf_buffer = Buffer()
        self._tf_listener = TransformListener(self.tf_buffer, self.node, spin_thread=False)
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def now_s(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def lookup(self, target: str, source: str, timeout_s: float) -> Mat | None:
        try:
            t = self.tf_buffer.lookup_transform(target, source, Time(), Duration(seconds=timeout_s))
        except TransformException:
            return None
        return matrix_from_transform(t.transform)

    def wait(self, future: Future, timeout_s: float) -> bool:
        start = self.now_s()
        while not future.done():
            if self.now_s() - start > timeout_s:
                return False
            time.sleep(POLL_S)
        return True

    def close(self) -> None:
        self._executor.shutdown()
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
