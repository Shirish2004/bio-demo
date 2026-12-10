from __future__ import annotations

from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

from ..core.config import Config
from ..core.frames import Mat
from ..core.types import StageResult, gate_max
from .io import RosRuntime, matrix_from_transform

POLL_S = 0.05


class GroundTruthPlate:
    def __init__(self, rt: RosRuntime, cfg: Config) -> None:
        self.cfg, self.T_map_prim, self.stamp = cfg, None, None
        rt.node.create_subscription(TFMessage, cfg.scene.authoring.ground_truth_tf_topic, self._on_tf, 10)
        self.rt = rt

    def _on_tf(self, msg: TFMessage) -> None:
        f = self.cfg.scene.frames
        for t in msg.transforms:
            if t.child_frame_id == f.plate and t.header.frame_id == f.map:
                self.T_map_prim, self.stamp = matrix_from_transform(t.transform), Time.from_msg(t.header.stamp)

    def T_map_O(self, timeout_s: float) -> Mat | None:
        start = self.rt.now_s()
        while self.T_map_prim is None and self.rt.now_s() - start < timeout_s:
            self.rt.node.get_clock().sleep_for(Duration(seconds=POLL_S))
        return None if self.T_map_prim is None else self.T_map_prim @ self.cfg.scene.plate.T_prim_O()


class HoodSash:
    def __init__(self, rt: RosRuntime, cfg: Config) -> None:
        self.rt, self.cfg, self.position = rt, cfg, None
        h = cfg.scene.hood
        self.pub = rt.node.create_publisher(JointState, h.joint_command_topic, 10)
        rt.node.create_subscription(JointState, h.joint_state_topic, self._on_state, 10)

    def _on_state(self, msg: JointState) -> None:
        if self.cfg.scene.hood.sash_joint in msg.name:
            self.position = msg.position[msg.name.index(self.cfg.scene.hood.sash_joint)]

    def command(self, target_m: float) -> None:
        self.pub.publish(JointState(name=[self.cfg.scene.hood.sash_joint], position=[float(target_m)]))

    def move(self, target_m: float) -> StageResult[float]:
        g = self.cfg.gates.manipulation
        cmd = JointState(name=[self.cfg.scene.hood.sash_joint], position=[float(target_m)])
        start = self.rt.now_s()
        while self.rt.now_s() - start < g.sash_timeout_s:
            self.pub.publish(cmd)
            if self.position is not None and abs(self.position - target_m) <= g.sash_tolerance_m:
                break
            self.rt.node.get_clock().sleep_for(Duration(seconds=POLL_S))
        err = float("inf") if self.position is None else abs(self.position - target_m)
        return StageResult.from_gates([gate_max("sash.position_error", err, g.sash_tolerance_m, "m")], self.position)
