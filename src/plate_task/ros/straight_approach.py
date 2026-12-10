from __future__ import annotations

import time

import numpy as np

from geometry_msgs.msg import Twist

from ..core.config import Config
from ..core.frames import Mat, m_to_mm, rad_to_deg, translation_error, translation_T
from ..core.types import StageResult, Status, gate_max
from ..nav.approach import (TURN_TO_TARGET, Command, axis_lead_pose, approach_command, approach_gates, arrived, final_turn_command,
                            goal_errors, realign_step)
from .io import RosRuntime


class StraightApproach:
    name = "approach"

    def __init__(self, rt: RosRuntime, cfg: Config) -> None:
        self.rt, self.cfg = rt, cfg
        self.pub = rt.node.create_publisher(Twist, cfg.robot.base.cmd_vel_topic, 10)

    def _send(self, cmd: Command) -> None:
        msg = Twist()
        msg.linear.x, msg.angular.z = cmd.v_mps, cmd.w_rps
        self.pub.publish(msg)

    def _pose(self) -> Mat | None:
        f = self.cfg.scene.frames
        return self.rt.lookup(f.map, f.base_link, self.cfg.gates.nav.max_transform_age_s)

    def realign(self, T_map_goal: Mat) -> StageResult[Mat]:
        gates, params = self.cfg.gates.approach, self.cfg.robot.base.approach
        start = self.rt.now_s()
        T = self._pose()
        if T is None:
            return StageResult.abort("lost base pose")
        _, lateral, heading = goal_errors(T_map_goal, T)
        if abs(heading) > params.track_max_heading_rad or abs(lateral) > params.track_max_lateral_m:
            lead = axis_lead_pose(T_map_goal, T, params.axis_lead_m, gates)
            for T_target in ([lead] if lead is not None else []) + [T_map_goal]:
                failure = self._realign_to(T_target, start)
                if failure is not None:
                    return failure
        passes = 0
        while passes < gates.max_realign_passes:
            T = self._pose()
            if T is None:
                return StageResult.abort("lost base pose")
            along, lateral, heading = goal_errors(T_map_goal, T)
            if (np.hypot(along, lateral) <= gates.lateral_tolerance_m
                    and abs(heading) <= gates.yaw_tolerance_rad):
                break
            passes += 1
            targets = [T_map_goal]
            if abs(lateral) > gates.lateral_tolerance_m:
                lead_m = min(max(params.axis_lead_m, params.lead_per_lateral * abs(lateral)), params.max_lead_m)
                targets.insert(0, T_map_goal @ translation_T([-lead_m, 0.0, 0.0]))
            for T_target in targets:
                result = self.run(T_target)
                if result.status is Status.ABORT:
                    return result
                if self.rt.now_s() - start > gates.timeout_s:
                    return StageResult.retry(f"timeout after {gates.timeout_s:.0f} s sim time")
        T_end = self._pose()
        if T_end is None:
            return StageResult.abort("lost base pose")
        along, lateral, heading = goal_errors(T_map_goal, T_end)
        checks = [gate_max("realign.position_error", float(np.hypot(along, lateral)), gates.lateral_tolerance_m, "m"),
                  gate_max("realign.yaw_error", abs(heading), gates.yaw_tolerance_rad, "rad")]
        return StageResult.from_gates(checks, T_end, on_fail=Status.RETRY,
                                      diagnostics={"position_mm": m_to_mm(float(np.hypot(along, lateral))),
                                                   "yaw_deg": rad_to_deg(heading),
                                                   "passes": passes,
                                                   "duration_s": self.rt.now_s() - start})

    def _realign_to(self, T_map_goal: Mat, start: float) -> StageResult[Mat] | None:
        gates, params = self.cfg.gates.approach, self.cfg.robot.base.approach
        period, phase = 1.0 / params.rate_hz, TURN_TO_TARGET
        T_turn_from = self._pose()
        try:
            while True:
                T = self._pose()
                if T is None:
                    return StageResult.abort("lost base pose")
                cmd, phase = realign_step(T_map_goal, T, params, gates, phase, T_turn_from)
                if cmd is None:
                    return None
                if self.rt.now_s() - start > gates.timeout_s:
                    return StageResult.retry(f"timeout after {gates.timeout_s:.0f} s sim time")
                self._send(cmd)
                time.sleep(period)
        finally:
            self._send(Command(0.0, 0.0))

    def run(self, T_map_goal: Mat) -> StageResult[Mat]:
        gates, params = self.cfg.gates.approach, self.cfg.robot.base.approach
        T_start = self._pose()
        if T_start is None:
            return StageResult.abort("no base pose")
        max_travel = abs(goal_errors(T_map_goal, T_start)[0]) + gates.max_travel_margin_m
        start, period = self.rt.now_s(), 1.0 / params.rate_hz
        try:
            while True:
                T = self._pose()
                if T is None:
                    return StageResult.abort("lost base pose")
                if translation_error(T, T_start) > max_travel:
                    return StageResult.abort(f"travelled more than {max_travel:.3f} m")
                if arrived(T_map_goal, T, gates):
                    break
                if self.rt.now_s() - start > gates.timeout_s:
                    return StageResult.retry(f"timeout after {gates.timeout_s:.0f} s sim time")
                self._send(approach_command(T_map_goal, T, params))
                time.sleep(period)
            heading_at_arrival = goal_errors(T_map_goal, T)[2]
            if abs(heading_at_arrival) > gates.max_final_turn_rad:
                return StageResult.retry(f"heading {heading_at_arrival:.3f} rad at arrival exceeds the "
                                         f"{gates.max_final_turn_rad:.3f} rad final-turn limit")
            while (turn := final_turn_command(T_map_goal, T, params, gates)) is not None:
                if self.rt.now_s() - start > gates.timeout_s:
                    return StageResult.retry(f"timeout after {gates.timeout_s:.0f} s sim time")
                self._send(turn)
                time.sleep(period)
                T = self._pose()
                if T is None:
                    return StageResult.abort("lost base pose")
        finally:
            self._send(Command(0.0, 0.0))
        T_end = self._pose()
        if T_end is None:
            return StageResult.abort("lost base pose")
        along, lateral, heading = goal_errors(T_map_goal, T_end)
        diag = {"along_mm": m_to_mm(along), "lateral_mm": m_to_mm(lateral), "yaw_deg": rad_to_deg(heading),
                "travel_m": translation_error(T_end, T_start), "duration_s": self.rt.now_s() - start}
        return StageResult.from_gates(approach_gates(T_map_goal, T_end, gates), T_end,
                                      on_fail=Status.RETRY, diagnostics=diag)
