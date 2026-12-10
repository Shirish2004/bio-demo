from __future__ import annotations

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

from ..core.config import Config
from ..core.frames import Mat, m_to_mm, rad_to_deg, yaw_of
from ..core.types import StageResult, Status
from ..nav.navigator import arrival_gates
from .io import RosRuntime, pose_stamped

ACTION = "navigate_to_pose"


class Nav2Navigator:
    name = "nav2"

    def __init__(self, rt: RosRuntime, cfg: Config) -> None:
        self.rt, self.cfg = rt, cfg
        self.client = ActionClient(rt.node, NavigateToPose, ACTION)

    def _base_pose(self) -> Mat | None:
        f = self.cfg.scene.frames
        return self.rt.lookup(f.map, f.base_link, self.cfg.gates.nav.max_transform_age_s)

    def run(self, T_map_goal: Mat) -> StageResult[Mat]:
        gates, frames = self.cfg.gates.nav, self.cfg.scene.frames
        goal_diag = {"goal_xy_m": T_map_goal[:2, 3].tolist(), "goal_yaw_deg": rad_to_deg(yaw_of(T_map_goal))}
        if not self.client.wait_for_server(timeout_sec=gates.timeout_s):
            return StageResult.abort(f"{ACTION} server not available", diagnostics=goal_diag)
        goal = NavigateToPose.Goal()
        goal.pose = pose_stamped(T_map_goal, frames.map, self.rt.node.get_clock().now().to_msg())
        start = self.rt.now_s()
        sent = self.client.send_goal_async(goal)
        if not self.rt.wait(sent, gates.timeout_s) or not sent.result().accepted:
            return StageResult.retry("goal not accepted", diagnostics=goal_diag)
        handle = sent.result()
        done = handle.get_result_async()
        if not self.rt.wait(done, gates.timeout_s):
            self.rt.wait(handle.cancel_goal_async(), gates.max_transform_age_s)
            return StageResult.retry(f"timeout after {gates.timeout_s:.0f} s sim time", diagnostics=goal_diag)
        diag = {**goal_diag, "duration_s": self.rt.now_s() - start, "nav2_status": done.result().status,
                "nav2_error": getattr(done.result().result, "error_msg", "")}
        if done.result().status != GoalStatus.STATUS_SUCCEEDED:
            return StageResult.retry(f"nav2 finished with status {done.result().status}", diagnostics=diag)
        T_map_base = self._base_pose()
        if T_map_base is None:
            return StageResult.abort(f"no {frames.map} -> {frames.base_link} transform", diagnostics=diag)
        position, yaw = arrival_gates(T_map_goal, T_map_base, gates)
        diag["final_xy_m"] = T_map_base[:2, 3].tolist()
        diag["position_error_mm"] = m_to_mm(position.value)
        diag["yaw_error_deg"] = rad_to_deg(yaw.value)
        # Nav2 hands over at the staging position; realign gates the heading.
        return StageResult.from_gates([position], T_map_base, on_fail=Status.RETRY, diagnostics=diag)
