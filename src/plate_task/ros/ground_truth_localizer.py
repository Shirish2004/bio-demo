from __future__ import annotations

import sys

import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster, TransformException

from ..core.config import Config, load_config
from ..nav.navigator import map_to_odom
from .io import RosRuntime, matrix_from_transform, transform_stamped

LOG_THROTTLE_S = 5.0


class GroundTruthLocalizer:
    def __init__(self, rt: RosRuntime, cfg: Config) -> None:
        self.rt, self.frames = rt, cfg.scene.frames
        self.max_age = Duration(seconds=cfg.gates.nav.max_transform_age_s)
        self.broadcaster = TransformBroadcaster(rt.node)
        self.last_stamp: Time | None = None
        rt.node.create_subscription(TFMessage, cfg.scene.authoring.ground_truth_tf_topic, self.on_truth, 10)

    def on_truth(self, msg: TFMessage) -> None:
        truth = next((t for t in msg.transforms if t.child_frame_id == self.frames.base_link
                      and t.header.frame_id == self.frames.map), None)
        if truth is None:
            return
        log = self.rt.node.get_logger()
        stamp = Time.from_msg(truth.header.stamp)
        if self.last_stamp is not None and stamp < self.last_stamp:
            log.warning("simulation time jumped backwards: clearing the TF buffer")
            self.rt.tf_buffer.clear()
        self.last_stamp = stamp
        try:
            odom = self.rt.tf_buffer.lookup_transform(self.frames.odom, self.frames.base_link, Time())
        except TransformException as e:
            log.warning(f"no {self.frames.odom} -> {self.frames.base_link}: {e}", throttle_duration_sec=LOG_THROTTLE_S)
            return
        age = Time.from_msg(truth.header.stamp) - Time.from_msg(odom.header.stamp)
        if abs(age.nanoseconds) > self.max_age.nanoseconds:
            log.warning(f"odometry is {age.nanoseconds * 1e-9:.2f} s from ground truth",
                        throttle_duration_sec=LOG_THROTTLE_S)
            return
        T_map_odom = map_to_odom(matrix_from_transform(truth.transform), matrix_from_transform(odom.transform))
        self.broadcaster.sendTransform(transform_stamped(T_map_odom, self.frames.map, self.frames.odom,
                                                         truth.header.stamp))


def main() -> int:
    rt = RosRuntime("ground_truth_localizer")
    GroundTruthLocalizer(rt, load_config())
    try:
        while rclpy.ok():
            rt.node.get_clock().sleep_for(Duration(seconds=1.0))
    except KeyboardInterrupt:
        pass
    finally:
        rt.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
