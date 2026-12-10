from __future__ import annotations

import argparse
import sys
import time

from rclpy.duration import Duration

from ..core.config import load_config
from ..core.frames import m_to_mm, rad_to_deg, tilt_of
from ..core.logging import FAIL, OK, START, TrialLogger
from ..core.types import StageResult
from ..motion.executor import place_errors
from .io import RosRuntime
from .moveit_backend import MoveItBackend
from .scene_io import GroundTruthPlate, HoodSash
from .scripted_arm import ScriptedArm
from .stations import go_to_station

SETTLE_S = 2.0


def main() -> int:
    parser = argparse.ArgumentParser(description="Scripted pick and place: drive to the markers, fixed arm sequences")
    parser.add_argument("--seed", type=int, default=0)
    args, _ = parser.parse_known_args()
    cfg = load_config()
    run_name = time.strftime("scripted-%Y%m%d-%H%M%S") + f"-s{args.seed}"
    log = TrialLogger(cfg.path(f"outputs/{run_name}"), run_name)
    rt = RosRuntime("bio_demo_scripted")
    backend = MoveItBackend(rt, cfg)
    arm, truth, sash = ScriptedArm(rt, cfg, backend), GroundTruthPlate(rt, cfg), HoodSash(rt, cfg)
    f, max_age, errors = cfg.scene.frames, cfg.gates.nav.max_transform_age_s, {}

    def stage(name: str, result: StageResult, started: float) -> bool:
        log.stage(name, result, started)
        return result.ok

    def finish(success: bool, task_success: bool) -> int:
        log.trial(args.seed, "task", task_success, success, errors)
        return 0 if success else 1

    try:
        log.event("trial", f"{run_name} started", symbol=START)
        if not arm.move_to(cfg.robot.manipulation.stow_joints):
            log.event("arm", "stow failed", symbol=FAIL)
            return finish(False, False)
        if not go_to_station(rt, cfg, "slab", log):
            return finish(False, False)
        T_base, T_O = rt.lookup(f.map, f.base_link, max_age), truth.T_map_O(max_age * 10)
        if T_base is None or T_O is None:
            log.event("pick", "no base or plate pose", symbol=FAIL)
            return finish(False, False)
        sash.command(cfg.scene.hood.sash_open_m)
        started = time.time()
        picked = arm.pick(T_O, T_base)
        if not stage("pick", picked, started):
            arm.move_to(cfg.robot.manipulation.stow_joints)
            return finish(False, False)
        T_O_now = truth.T_map_O(max_age * 10)
        errors["carry_tilt_deg"] = rad_to_deg(tilt_of(T_O_now))
        errors["plate_lift_mm"] = m_to_mm(float(T_O_now[2, 3] - T_O[2, 3]))
        started = time.time()
        if not stage("sash", sash.move(cfg.scene.hood.sash_open_m), started):
            return finish(False, False)
        if not go_to_station(rt, cfg, "hood", log):
            return finish(False, False)
        started = time.time()
        placed = arm.place(picked.data, rt.lookup(f.map, f.base_link, max_age))
        if not stage("place", placed, started):
            return finish(False, False)
        rt.node.get_clock().sleep_for(Duration(seconds=SETTLE_S))
        T_final = truth.T_map_O(max_age * 10)
        checks = place_errors(placed.data, T_final, cfg)
        errors.update({"e_final_t_mm": m_to_mm(checks[0].value), "tilt_deg": rad_to_deg(tilt_of(T_final))})
        if "e_exec_t_mm" in placed.diagnostics:
            errors["e_exec_t_mm"] = placed.diagnostics["e_exec_t_mm"]
        verify = StageResult.from_gates(checks, diagnostics=dict(errors))
        stage("verify", verify, time.time())
        h = cfg.scene.hood
        inside = (h.chamber_x_range_m[0] < T_final[0, 3] < h.chamber_x_range_m[1]
                  and h.chamber_y_range_m[0] < T_final[1, 3] < h.chamber_y_range_m[1])
        log.event("trial", f"plate inside hood: {inside}", symbol=OK if inside else FAIL)
        return finish(verify.ok and inside, inside)
    finally:
        rt.close()


if __name__ == "__main__":
    sys.exit(main())
