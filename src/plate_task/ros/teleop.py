from __future__ import annotations

import select
import sys
import termios
import threading
import time
import tty

from geometry_msgs.msg import Twist

from ..core.config import load_config
from ..core.frames import m_to_mm, rad_to_deg, tilt_of
from ..core.logging import FAIL, OK, START, TrialLogger
from ..core.types import StageResult
from ..motion.executor import Executor, Held, place_errors
from ..motion.planning_scene import scene_boxes
from .io import RosRuntime
from .moveit_backend import MoveItBackend
from .scene_io import GroundTruthPlate, HoodSash
from .scripted_arm import ScriptedArm

HELP = """
bio_demo teleop — drive to a floor marker, then let the arm work
  w / s   forward / back        a / d   turn left / right
  space   stop                  + / -   faster / slower
  p       pick the plate (park on the green marker, facing the slab)
  l       place in the hood (park on the blue marker, facing the hood)
  h       arm to home (all 0)   q       quit
"""
RATE_HZ = 20.0
KEY_HOLD_S = 0.25
SPEEDS = ((0.10, 0.4), (0.20, 0.6), (0.30, 0.8))
SETTLE_S = 2.0


class Teleop:
    def __init__(self) -> None:
        self.cfg = cfg = load_config()
        run_name = time.strftime("teleop-%Y%m%d-%H%M%S")
        self.log = TrialLogger(cfg.path(f"outputs/{run_name}"), run_name)
        self.rt = RosRuntime("bio_demo_teleop")
        self.pub = self.rt.node.create_publisher(Twist, cfg.robot.base.cmd_vel_topic, 10)
        self.backend = MoveItBackend(self.rt, cfg)
        self.ex = Executor(self.backend, cfg)
        self.arm_seq = ScriptedArm(self.rt, cfg, self.backend)
        self.truth, self.sash = GroundTruthPlate(self.rt, cfg), HoodSash(self.rt, cfg)
        self.boxes = scene_boxes(cfg.scene, cfg.scene.hood.sash_open_m)
        self.held: Held | None = None
        self.busy = threading.Event()
        self.speed = 0

    def base_pose(self):
        f = self.cfg.scene.frames
        return self.rt.lookup(f.map, f.base_link, self.cfg.gates.nav.max_transform_age_s)

    def drive(self, v: float, w: float) -> None:
        msg = Twist()
        msg.linear.x, msg.angular.z = v, w
        self.pub.publish(msg)

    def pick(self) -> None:
        self.sash.command(self.cfg.scene.hood.sash_open_m)
        T_base, T_O = self.base_pose(), self.truth.T_map_O(1.0)
        if T_base is None or T_O is None:
            missing = " and ".join(n for n, v in (("base pose (TF world->base_link)", T_base), ("plate pose", T_O)) if v is None)
            self.log.event("pick", f"no {missing}", symbol=FAIL)
            return
        started = time.time()
        self.log.event("pick", "planning grasp", symbol=START)
        result = self.arm_seq.pick(T_O, T_base)
        self.log.stage("pick", result, started)
        if result.ok:
            self.held = result.data
        else:
            self.arm_seq.move_to(self.cfg.robot.manipulation.stow_joints)

    def place(self) -> None:
        held = self.held
        if held is None:
            held, source = self.arm_seq.held_now(self.truth.T_map_O(1.0))
            self.log.event("place", f"no pick recorded: using the {source} gripper-to-plate transform", symbol=START)
        started = time.time()
        if not self.sash.move(self.cfg.scene.hood.sash_open_m).ok:
            self.log.event("place", "sash did not open", symbol=FAIL)
            return
        result = self.arm_seq.place(held, self.base_pose())
        self.log.stage("place", result, started)
        if not result.ok:
            return
        self.held = None
        time.sleep(SETTLE_S)
        T_final = self.truth.T_map_O(1.0)
        checks = place_errors(result.data, T_final, self.cfg)
        errors = {"e_final_t_mm": m_to_mm(checks[0].value), "tilt_deg": rad_to_deg(tilt_of(T_final))}
        if "e_exec_t_mm" in result.diagnostics:
            errors["e_exec_t_mm"] = result.diagnostics["e_exec_t_mm"]
        verify = StageResult.from_gates(checks, diagnostics=errors)
        self.log.stage("verify", verify, time.time())
        self.log.event("place", f"done {errors}", symbol=OK if verify.ok else FAIL)

    def home(self) -> None:
        started = time.time()
        ok = self.arm_seq.move_to(self.cfg.robot.manipulation.home_joints)
        self.log.stage("home", StageResult.success() if ok else StageResult.retry("planning home failed"), started)

    def arm(self, job) -> None:
        if self.busy.is_set():
            return
        self.busy.set()

        def run() -> None:
            try:
                job()
            finally:
                self.busy.clear()

        threading.Thread(target=run, daemon=True).start()

    def loop(self) -> None:
        print(HELP)
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        v = w = 0.0
        last_key = 0.0
        try:
            tty.setcbreak(fd)
            while True:
                if select.select([sys.stdin], [], [], 1.0 / RATE_HZ)[0]:
                    key = sys.stdin.read(1).lower()
                    lin, ang = SPEEDS[self.speed]
                    moves = {"w": (lin, 0.0), "s": (-lin, 0.0), "a": (0.0, ang), "d": (0.0, -ang), " ": (0.0, 0.0)}
                    if key == "q":
                        break
                    if key in moves and not self.busy.is_set():
                        v, w = moves[key]
                        last_key = time.time()
                    elif key in "+=":
                        self.speed = min(self.speed + 1, len(SPEEDS) - 1)
                        print(f"speed {SPEEDS[self.speed]}")
                    elif key == "-":
                        self.speed = max(self.speed - 1, 0)
                        print(f"speed {SPEEDS[self.speed]}")
                    elif key == "p":
                        self.arm(self.pick)
                    elif key == "l":
                        self.arm(self.place)
                    elif key == "h":
                        self.arm(self.home)
                if time.time() - last_key > KEY_HOLD_S or self.busy.is_set():
                    v = w = 0.0
                self.drive(v, w)
        finally:
            self.drive(0.0, 0.0)
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            self.rt.close()


def main() -> int:
    Teleop().loop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
