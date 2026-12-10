from __future__ import annotations

import sys
import time

from controller_manager_msgs.srv import ListControllers
from moveit_msgs.action import MoveGroup
from rclpy.action import ActionClient
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState

from ..core.config import load_config
from .io import RosRuntime

WAIT_S = 10.0
CONTROLLERS = ("joint_state_broadcaster", "manipulator_controller", "gripper_controller")


def main() -> int:
    cfg = load_config()
    rt = RosRuntime("bio_demo_preflight")
    seen: dict[str, int] = {}
    clocks: list[float] = []
    n = rt.node

    def count(key: str):
        return lambda _msg: seen.__setitem__(key, seen.get(key, 0) + 1)

    n.create_subscription(Clock, "/clock", lambda m: clocks.append(m.clock.sec + m.clock.nanosec * 1e-9), 10)
    n.create_subscription(JointState, "/joint_states", count("joint_states"), 10)
    cam = cfg.robot.wrist_camera
    n.create_subscription(Image, cam.rgb_topic, count("rgb"), 10)
    n.create_subscription(Image, cam.depth_topic, count("depth"), 10)
    time.sleep(WAIT_S)
    f = cfg.scene.frames
    results = {
        "clock advancing": len(clocks) > 1 and clocks[-1] > clocks[0],
        "joint_states": seen.get("joint_states", 0) > 0,
        "wrist rgb": seen.get("rgb", 0) > 0,
        "wrist depth": seen.get("depth", 0) > 0,
        f"tf {f.map}->{f.odom}": rt.lookup(f.map, f.odom, 2.0) is not None,
        f"tf {f.odom}->{f.base_link}": rt.lookup(f.odom, f.base_link, 2.0) is not None,
        "move_group": ActionClient(n, MoveGroup, "/move_action").wait_for_server(timeout_sec=WAIT_S),
    }
    cli = n.create_client(ListControllers, "/controller_manager/list_controllers")
    active = set()
    if cli.wait_for_service(timeout_sec=WAIT_S):
        fut = cli.call_async(ListControllers.Request())
        if rt.wait(fut, WAIT_S) and fut.result() is not None:
            active = {c.name for c in fut.result().controller if c.state == "active"}
    for c in CONTROLLERS:
        results[f"controller {c}"] = c in active
    rt.close()
    for k, ok in results.items():
        print(f"{'✓' if ok else '✗'} {k}")
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
