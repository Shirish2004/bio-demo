from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..core.config import Approach, ApproachGates
from ..core.frames import Mat, inv_T, translation_T, wrap_angle, yaw_of
from ..core.types import GateCheck, gate_max


@dataclass(frozen=True)
class Command:
    v_mps: float
    w_rps: float


def staging_pose(T_map_station: Mat, staging_m: float) -> Mat:
    return T_map_station @ translation_T([-staging_m, 0.0, 0.0])


def parked_at(T_map_station: Mat, T_map_base: Mat, staging_m: float, gates: ApproachGates) -> bool:
    along, lateral, heading = goal_errors(T_map_station, T_map_base)
    margin = gates.max_travel_margin_m
    return (-staging_m + margin < along < margin and abs(lateral) < margin
            and abs(heading) <= gates.max_final_turn_rad)


def goal_errors(T_map_goal: Mat, T_map_base: Mat) -> tuple[float, float, float]:
    T_goal_base = inv_T(T_map_goal) @ T_map_base
    return float(T_goal_base[0, 3]), float(T_goal_base[1, 3]), yaw_of(T_goal_base)


def approach_command(T_map_goal: Mat, T_map_base: Mat, p: Approach) -> Command:
    along, lateral, heading = goal_errors(T_map_goal, T_map_base)
    speed = float(np.clip(p.gain_along * abs(along), p.min_speed_mps, p.max_speed_mps))
    v = -np.sign(along) * speed
    w = -p.gain_lateral * v * lateral - p.gain_heading * np.sin(heading)
    return Command(float(v), float(np.clip(w, -p.max_turn_rps, p.max_turn_rps)))


def final_turn_command(T_map_goal: Mat, T_map_base: Mat, p: Approach, gates: ApproachGates) -> Command | None:
    heading = goal_errors(T_map_goal, T_map_base)[2]
    if abs(heading) <= gates.yaw_tolerance_rad:
        return None
    rate = float(np.clip(p.final_turn_gain * abs(heading), p.min_turn_rps, p.max_turn_rps))
    return Command(0.0, -float(np.sign(heading)) * rate)


TURN_TO_TARGET, DRIVE, TURN_FINAL, DONE = "turn_to_target", "drive", "turn_final", "done"


def axis_lead_pose(T_map_goal: Mat, T_map_base: Mat, lead_m: float, gates: ApproachGates) -> Mat | None:
    along, lateral, _ = goal_errors(T_map_goal, T_map_base)
    if abs(lateral) <= gates.lateral_tolerance_m:
        return None
    return T_map_goal @ translation_T([float(np.sign(along) or 1.0) * lead_m, 0.0, 0.0])


def realign_step(T_map_goal: Mat, T_map_base: Mat, p: Approach, gates: ApproachGates,
                 phase: str, T_map_turn_from: Mat | None = None) -> tuple[Command | None, str]:
    delta = T_map_goal[:2, 3] - T_map_base[:2, 3]
    dist = float(np.hypot(*delta))
    yaw = yaw_of(T_map_base)
    bearing = wrap_angle(float(np.arctan2(delta[1], delta[0])) - yaw)
    reverse = abs(bearing) > np.pi / 2
    error = wrap_angle(bearing - np.pi) if reverse else bearing
    if phase in (TURN_TO_TARGET, DRIVE) and dist <= gates.lateral_tolerance_m:
        phase = TURN_FINAL
    if phase == TURN_TO_TARGET and T_map_turn_from is not None:
        # In-place turns move base_link on a circle, so the bearing is taken from where the turn began.
        d0 = T_map_goal[:2, 3] - T_map_turn_from[:2, 3]
        b0 = wrap_angle(float(np.arctan2(d0[1], d0[0])) - yaw)
        error = wrap_angle(b0 - np.pi) if abs(b0) > np.pi / 2 else b0
    if phase == TURN_TO_TARGET:
        if abs(error) > gates.yaw_tolerance_rad:
            rate = float(np.clip(p.final_turn_gain * abs(error), p.min_turn_rps, p.max_turn_rps))
            return Command(0.0, float(np.sign(error)) * rate), TURN_TO_TARGET
        phase = DRIVE
    if phase == DRIVE and dist * np.cos(error) <= gates.lateral_tolerance_m:
        # The target is abeam or behind: chasing it further circles a skid-steer base.
        phase = TURN_FINAL
    if phase == DRIVE:
        speed = float(np.clip(p.gain_along * dist, p.min_speed_mps, p.cruise_speed_mps))
        w = float(np.clip(p.final_turn_gain * error, -p.max_turn_rps, p.max_turn_rps))
        return Command(-speed if reverse else speed, w), DRIVE
    turn = final_turn_command(T_map_goal, T_map_base, p, gates)
    return (turn, TURN_FINAL) if turn is not None else (None, DONE)


def arrived(T_map_goal: Mat, T_map_base: Mat, gates: ApproachGates) -> bool:
    return abs(goal_errors(T_map_goal, T_map_base)[0]) <= gates.along_tolerance_m


def approach_gates(T_map_goal: Mat, T_map_base: Mat, gates: ApproachGates) -> list[GateCheck]:
    along, lateral, heading = goal_errors(T_map_goal, T_map_base)
    return [gate_max("approach.along_error", abs(along), gates.along_tolerance_m, "m"),
            gate_max("approach.lateral_error", abs(lateral), gates.lateral_tolerance_m, "m"),
            gate_max("approach.yaw_error", abs(heading), gates.yaw_tolerance_rad, "rad")]
