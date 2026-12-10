from __future__ import annotations

import argparse
import sys
import time

from rclpy.duration import Duration

from ..core.config import DETECTORS, GRASPERS, PLACE_MODES, load_config
from ..core.frames import inv_T, m_to_mm, rad_to_deg, tilt_of, translation_error, wrap_angle, yaw_of
from ..core.logging import FAIL, OK, START, TrialLogger
from ..core.types import StageResult, gate_max, gate_min
from ..grasp.base import Grasp
from ..grasp.contact_graspnet import ContactGraspNetGrasper, GraspNetGuidedGrasper, tcp_from_cgn
from ..grasp.known_pose import KnownPoseGrasper
from ..motion.executor import Executor, Held, place_errors
from ..motion.planning_scene import scene_boxes
from .io import RosRuntime
from .moveit_backend import MoveItBackend
from .recorder import RecorderProcess, RunOverlay
from .scene_io import GroundTruthPlate, HoodSash
from ..nav.navigator import station_goal
from ..place.transform import held_stop_shift
from .stations import go_to_station
from .wrist_perception import ContactGraspNetClient, Sam3PlateDetector, WristCamera

POLL_S = 0.05

STAGES = ("slab", "pick", "hood", "place")
SETTLE_S = 2.0


def main() -> int:
    parser = argparse.ArgumentParser(description="Pick the plate from the slab and place it in the hood")
    parser.add_argument("--mode", default=None, choices=PLACE_MODES)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--stages", default=",".join(STAGES),
                        help="comma-separated subset of slab,pick,hood,place; a later stage starts from the "
                             "state the earlier ones leave (checkpoint runs)")
    parser.add_argument("--no-record", action="store_true", help="skip the room/wrist MP4 recording")
    parser.add_argument("--grasper", default=None, choices=GRASPERS,
                        help="rim_grasp: pre-defined top-down grasp from the plate pose; contact_graspnet: "
                             "Contact-GraspNet proposals (default: modes.yaml)")
    parser.add_argument("--detector", default=None, choices=DETECTORS,
                        help="plate pose from ground_truth or sam3 (default: modes.yaml)")
    args, _ = parser.parse_known_args()
    stages = [s for s in args.stages.split(",") if s]
    if any(s not in STAGES for s in stages):
        print(f"unknown stage in {stages}; choose from {STAGES}")
        return 2
    cfg = load_config()
    mode = args.mode or cfg.modes.place_mode
    grasper = args.grasper or cfg.modes.grasper
    detector = args.detector or cfg.modes.detector
    if mode != "task":
        print(f"mode {mode} is not implemented yet; only task")
        return 2
    run_name = (time.strftime("trial-%Y%m%d-%H%M%S") + f"-{mode}-{grasper}-{detector}-s{args.seed}-"
                f"{'-'.join(stages)}")
    log = TrialLogger(cfg.path(f"outputs/{run_name}"), run_name)
    rt = RosRuntime("bio_demo_task")
    overlay = RunOverlay(rt.node, cfg.scene.frames.map)
    recorder = None if args.no_record else RecorderProcess(log.run_dir)
    backend = MoveItBackend(rt, cfg)
    ex = Executor(backend, cfg)
    truth, sash = GroundTruthPlate(rt, cfg), HoodSash(rt, cfg)
    wrist = WristCamera(rt, cfg) if detector == "sam3" or grasper == "contact_graspnet" else None
    f, max_age = cfg.scene.frames, cfg.gates.nav.max_transform_age_s
    boxes = scene_boxes(cfg.scene, cfg.scene.hood.sash_open_m)
    errors: dict[str, float] = {}
    held: Held | None = None

    def stage(name: str, result: StageResult, started: float) -> bool:
        log.stage(name, result, started)
        overlay.stage(f"{name}: {result.status.value}")
        return result.ok

    def finish(success: bool, task_success: bool) -> int:
        files = {}
        if recorder is not None:
            overlay.stage(f"done: {'success' if success else 'failed'}")
            rt.node.get_clock().sleep_for(Duration(seconds=SETTLE_S))
            summary = recorder.stop()
            if summary is not None:
                files = {k: summary[k]["file"] for k in ("room", "wrist", "costmap") if summary[k]["written"]}
                log.event("video", f"room {summary['room']['seconds']:.1f} s, wrist {summary['wrist']['seconds']:.1f} s, "
                          f"costmap {summary['costmap']['seconds']:.1f} s, overlay frames {summary['overlay_frames']}",
                          symbol=OK if files else FAIL)
        log.trial(args.seed, mode, task_success, success, errors, files=files)
        return 0 if success else 1

    def perceive(T_map_O_truth):
        started = time.time()
        overlay.stage("look: wrist camera over the slab")
        if not stage("look", StageResult.from_gates([gate_min("look.reached", float(ex.look()), 1.0, "")]), started):
            return False
        rt.node.get_clock().sleep_for(Duration(seconds=cfg.gates.perception.settle_s))
        snap = wrist.snapshot(rt.now_s(), cfg.gates.perception.service_timeout_s)
        if snap is None:
            log.event("detect", "no wrist RGB-D snapshot", symbol=FAIL)
            return False
        started = time.time()
        detected = Sam3PlateDetector(rt, cfg, log.run_dir).detect(snap)
        if detected.data is not None:
            T = detected.data[0].T_map_O
            errors["detect_t_mm"] = m_to_mm(translation_error(T, T_map_O_truth))
            errors["detect_yaw_deg"] = rad_to_deg(wrap_angle(2 * (yaw_of(T) - yaw_of(T_map_O_truth))) / 2)
            detected.diagnostics.update({k: errors[k] for k in ("detect_t_mm", "detect_yaw_deg")})
        if not stage("detect", detected, started):
            return False
        return (*detected.data, snap)

    selected_overlay: dict = {}

    def graspnet_grasps(seen, T_map_O, T_map_base):
        fit, mask, snap = seen
        started = time.time()
        client = ContactGraspNetClient(rt, cfg, log.run_dir)
        proposed = client.propose(snap, mask, fit.top_z_m)
        if not stage("grasp_proposals", proposed, started):
            return None
        c = cfg.robot.contact_graspnet
        overlay.grasps([tcp_from_cgn(p.T_map_cgn, c.gripper_depth_m) for p in proposed.data])
        if grasper == "graspnet_guided":
            g = GraspNetGuidedGrasper(proposed.data, cfg.scene.plate, cfg.robot.manipulation.tcp_height_m,
                                      c.finger_margin_m, c.top_k)
        else:
            g = ContactGraspNetGrasper(proposed.data, c.gripper_depth_m, c.max_approach_tilt_rad,
                                       cfg.robot.gripper.open_width_m, c.top_k)
        grasps = g.candidates(T_map_O, T_map_base)
        filtered = StageResult.from_gates(
            [gate_min("grasp.executable", len(grasps), 1, "")],
            diagnostics={"grasper": grasper, "proposals": len(proposed.data), "rejected": dict(g.rejected),
                         "sources": getattr(g, "sources", [])[:10],
                         "max_approach_tilt_rad": c.max_approach_tilt_rad})
        if not stage("grasp_filter", filtered, time.time()):
            return None
        selected_overlay.update(client=client, snap=snap, proposals=proposed.data)
        return grasps

    def hold_check(z_start_m: float, held: Held) -> StageResult:
        mg = cfg.gates.manipulation

        def measure() -> tuple[float, float]:
            T_map_O_now = truth.T_map_O(max_age * 10)
            T_map_ee = rt.lookup(f.map, f.ee_link, max_age)
            if T_map_O_now is None or T_map_ee is None:
                return float("-inf"), float("inf")
            T_map_G_now = T_map_ee @ cfg.robot.gripper.tcp_in_ee.T()
            return T_map_O_now[2, 3] - z_start_m, translation_error(T_map_G_now @ held.T_G_O, T_map_O_now)

        rise, _ = measure()
        t_end = rt.now_s() + mg.hold_dwell_s
        while rt.now_s() < t_end:
            time.sleep(POLL_S)
        rise_after, slip_after = measure()
        return StageResult.from_gates(
            [gate_min("hold.rise", rise, mg.hold_min_rise_m, "m"),
             gate_min("hold.rise_after_dwell", rise_after, mg.hold_min_rise_m, "m"),
             gate_max("hold.slip_after_dwell", slip_after, mg.hold_max_slip_m, "m")],
            diagnostics={"rise_mm": m_to_mm(rise), "rise_after_mm": m_to_mm(rise_after),
                         "slip_after_mm": m_to_mm(slip_after), "dwell_s": mg.hold_dwell_s})

    def held_from_truth() -> Held | None:
        T_map_ee = rt.lookup(f.map, f.ee_link, max_age)
        T_map_O = truth.T_map_O(max_age * 10)
        width = backend.gripper_width()
        if T_map_ee is None or T_map_O is None or width is None:
            return None
        T_map_G = T_map_ee @ cfg.robot.gripper.tcp_in_ee.T()
        return Held(inv_T(T_map_G) @ T_map_O, Grasp(T_map_G, cfg.scene.plate.width_m, "checkpoint"), width)

    try:
        log.event("trial", f"{run_name} started", symbol=START)
        if stages[0] in ("slab", "pick") and not ex.stow():
            log.event("arm", "stow failed", symbol=FAIL)
            return finish(False, False)
        for name in stages:
            overlay.stage(f"{name}: running")
            if name in ("slab", "hood"):
                if name == "hood":
                    started = time.time()
                    if not stage("sash", sash.move(cfg.scene.hood.sash_open_m), started):
                        return finish(False, False)
                shift = 0.0
                if name == "hood" and held is not None:
                    # The base stops where the gripper reaches the place pose as it would for a
                    # centred grasp: back by the held plate's offset along the approach.
                    h = cfg.scene.hood
                    shift = held_stop_shift(station_goal(cfg.scene, "hood"), h.place_target,
                                            h.base_height_m + cfg.robot.manipulation.release_height_m, held.T_G_O)
                    log.event("hood_stop", f"stop shift {m_to_mm(shift):.1f} mm for the held plate offset", symbol=START)
                if not go_to_station(rt, cfg, name, log, stop_shift_m=shift):
                    return finish(False, False)
                continue
            T_map_base = rt.lookup(f.map, f.base_link, max_age)
            if T_map_base is None:
                log.event(name, "no base pose", symbol=FAIL)
                return finish(False, False)
            ex.set_scene(boxes, T_map_base)
            started = time.time()
            if name == "pick":
                T_map_O = truth.T_map_O(max_age * 10)
                if T_map_O is None:
                    log.event("pick", "no plate pose", symbol=FAIL)
                    return finish(False, False)
                seen = perceive(T_map_O) if detector == "sam3" or grasper != "rim_grasp" else None
                if seen is False:
                    ex.stow()
                    return finish(False, False)
                if detector == "sam3":
                    T_map_O = seen[0].T_map_O
                overlay.plate(T_map_O)
                if grasper != "rim_grasp":
                    grasps = graspnet_grasps(seen, T_map_O, T_map_base)
                    if grasps is None:
                        ex.stow()
                        return finish(False, False)
                else:
                    grasps = KnownPoseGrasper(cfg.scene.plate, cfg.robot.manipulation).candidates(T_map_O, T_map_base)
                    overlay.grasps([g.T_map_G for g in grasps])
                overlay.selected(None)
                def on_select(g):
                    overlay.selected(g.T_map_G)
                    if selected_overlay:
                        o = selected_overlay
                        o["client"].save_overlay(o["snap"], o["proposals"], g.T_map_G)

                picked = ex.pick(grasps, T_map_O, T_map_base, on_select=on_select)
                if not stage("pick", picked, started):
                    ex.stow()
                    return finish(False, False)
                held = picked.data
                T_map_O_now = truth.T_map_O(max_age * 10)
                T_map_G_now = rt.lookup(f.map, f.ee_link, max_age) @ cfg.robot.gripper.tcp_in_ee.T()
                slip = translation_error(T_map_G_now @ held.T_G_O, T_map_O_now)
                errors["slip_mm"] = m_to_mm(slip)
                errors["carry_tilt_deg"] = rad_to_deg(tilt_of(T_map_O_now))
                carried = StageResult.from_gates([gate_max("carry.tilt", tilt_of(T_map_O_now),
                                                           cfg.gates.manipulation.carry_tilt_tolerance_rad, "rad")],
                                                 diagnostics=dict(errors))
                if not stage("carry", carried, time.time()):
                    return finish(False, False)
                if not stage("hold", hold_check(T_map_O[2, 3], held), time.time()):
                    return finish(False, False)
                continue
            if held is None:
                held = held_from_truth()
                if held is None:
                    log.event("place", "no held-plate state for checkpoint start", symbol=FAIL)
                    return finish(False, False)
                errors["checkpoint_width_mm"] = m_to_mm(held.width_m)
            placed = ex.place(held, T_map_base)
            if not stage("place", placed, started):
                return finish(False, False)
            started = time.time()
            parked = ex.park()
            log.event("park", f"arm home, lift to {cfg.robot.manipulation.park_lift_m:.2f} m"
                      if parked else "park failed", symbol=OK if parked else FAIL)
            rt.node.get_clock().sleep_for(Duration(seconds=SETTLE_S))
            T_map_O_final = truth.T_map_O(max_age * 10)
            checks = place_errors(placed.data, T_map_O_final, cfg)
            errors.update({"e_final_t_mm": m_to_mm(checks[0].value), "tilt_deg": rad_to_deg(tilt_of(T_map_O_final))})
            if "e_exec_t_mm" in placed.diagnostics:
                errors["e_exec_t_mm"] = placed.diagnostics["e_exec_t_mm"]
            verify = StageResult.from_gates(checks, diagnostics=dict(errors))
            stage("verify", verify, time.time())
            h = cfg.scene.hood
            inside = (h.chamber_x_range_m[0] < T_map_O_final[0, 3] < h.chamber_x_range_m[1]
                      and h.chamber_y_range_m[0] < T_map_O_final[1, 3] < h.chamber_y_range_m[1])
            log.event("trial", f"plate inside hood: {inside}", symbol=OK if inside else FAIL)
            return finish(verify.ok and inside, inside)
        return finish(True, False)
    finally:
        if recorder is not None:
            recorder.stop()
        rt.close()


if __name__ == "__main__":
    sys.exit(main())
