from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from ..core.config import load_config
from ..core.frames import Mat, inv_T, transform_points
from .io import matrix_from_pose, matrix_from_transform, pose_from_matrix

# Overlay topics are latched so a late-starting recorder still receives them.
GRASPS_TOPIC = "/bio_demo/grasp_candidates"
SELECTED_TOPIC = "/bio_demo/grasp_selected"
PLATE_TOPIC = "/bio_demo/plate_detected"
STAGE_TOPIC = "/bio_demo/stage"
GLOBAL_COSTMAP_TOPIC = "/global_costmap/costmap"
LOCAL_COSTMAP_TOPIC = "/local_costmap/costmap"
PLAN_TOPIC = "/plan"
FPS = 15.0
ROOM_AXIS_M = 0.05
COSTMAP_HZ = 2.0
COSTMAP_SCALE = 3
LETHAL_COST = 99
LOCAL_ALPHA = 0.6
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
SENSOR = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


# Frames are paced by sim-time stamps: each frame repeats until the next one's stamp.
class SimPacedWriter:
    def __init__(self, path: Path) -> None:
        self.path, self.writer, self.next_t, self.last = path, None, None, None
        self.received = self.written = 0
        self.first_t = self.last_t = None

    def add(self, frame: np.ndarray, t: float) -> None:
        self.received += 1
        self.first_t = t if self.first_t is None else self.first_t
        self.last_t = t
        if self.writer is None:
            h, w = frame.shape[:2]
            self.writer = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*"avc1"), FPS, (w, h))
            self.next_t = t
        while self.last is not None and self.next_t < t:
            self.writer.write(self.last)
            self.written += 1
            self.next_t += 1.0 / FPS
        self.last = frame
        if self.next_t <= t:
            self.next_t = t

    def close(self) -> dict:
        if self.writer is not None:
            if self.last is not None:
                self.writer.write(self.last)
                self.written += 1
            self.writer.release()
        return {"file": self.path.name, "received": self.received, "written": self.written,
                "seconds": self.written / FPS, "first_stamp_s": self.first_t, "last_stamp_s": self.last_t}


def costmap_colors(cells: np.ndarray) -> np.ndarray:
    ramp = cv2.applyColorMap(np.clip(cells, 0, LETHAL_COST).astype(np.uint8) * 2, cv2.COLORMAP_JET)
    img = np.where((cells > 0)[..., None], ramp, np.uint8(255))
    img[cells < 0] = (128, 128, 128)
    img[cells >= LETHAL_COST] = (0, 0, 0)
    return img


class GridView:
    def __init__(self, msg: OccupancyGrid, scale: int) -> None:
        i = msg.info
        self.res, self.ox, self.oy, self.w, self.h, self.scale = (
            i.resolution, i.origin.position.x, i.origin.position.y, i.width, i.height, scale)
        self.cells = np.asarray(msg.data, dtype=np.int16).reshape(i.height, i.width)

    def px(self, xy: np.ndarray) -> np.ndarray:
        col = (xy[..., 0] - self.ox) / self.res
        row = self.h - (xy[..., 1] - self.oy) / self.res
        return (np.stack([col, row], axis=-1) * self.scale).astype(np.int32)


def render_costmap(glob: GridView, local: GridView | None, path_xy: np.ndarray,
                   footprint_xy: np.ndarray | None) -> np.ndarray:
    img = cv2.resize(costmap_colors(glob.cells[::-1]), (glob.w * glob.scale, glob.h * glob.scale),
                     interpolation=cv2.INTER_NEAREST)
    if local is not None:
        corners = glob.px(np.array([[local.ox, local.oy + local.h * local.res],
                                    [local.ox + local.w * local.res, local.oy]]))
        (c0, r0), (c1, r1) = np.clip(corners, 0, [img.shape[1], img.shape[0]])
        if c1 > c0 and r1 > r0:
            patch = cv2.resize(costmap_colors(local.cells[::-1]), (c1 - c0, r1 - r0), interpolation=cv2.INTER_NEAREST)
            img[r0:r1, c0:c1] = cv2.addWeighted(patch, LOCAL_ALPHA, img[r0:r1, c0:c1], 1 - LOCAL_ALPHA, 0)
    if len(path_xy) > 1:
        cv2.polylines(img, [glob.px(path_xy)], False, (0, 160, 0), 2)
    if footprint_xy is not None:
        cv2.polylines(img, [glob.px(footprint_xy)], True, (255, 0, 255), 2)
        nose = glob.px(footprint_xy[:2].mean(axis=0, keepdims=True))[0]
        cv2.circle(img, tuple(int(v) for v in nose), 4, (255, 0, 255), -1)
    return img


def draw_plate(img: np.ndarray, T_cam_O: Mat, K: np.ndarray, length_m: float, width_m: float, height_m: float,
               thickness: int) -> None:
    corners = np.array([[sx * length_m / 2, sy * width_m / 2, height_m] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    c = transform_points(T_cam_O, corners)
    if (c[:, 2] <= 0.01).any():
        return
    uv = (c[:, :2] / c[:, 2:3]) @ K[:2, :2].T + K[:2, 2]
    cv2.polylines(img, [uv.astype(np.int32)], True, (0, 0, 255), thickness)


def draw_axes(img: np.ndarray, T_cam_G: Mat, K: np.ndarray, length: float, thickness: int) -> bool:
    pts = np.array([[0, 0, 0], [length, 0, 0], [0, length, 0], [0, 0, length]], dtype=float)
    cam = (T_cam_G[:3, :3] @ pts.T).T + T_cam_G[:3, 3]
    if np.any(cam[:, 2] < 0.02):
        return False
    uv = (K @ (cam / cam[:, 2:3]).T).T[:, :2]
    h, w = img.shape[:2]
    if not (0 <= uv[0, 0] < w and 0 <= uv[0, 1] < h):
        return False
    o = tuple(int(round(v)) for v in uv[0])
    for i, color in ((1, (0, 0, 255)), (2, (0, 255, 0)), (3, (255, 0, 0))):  # x red, y green, z blue (BGR)
        cv2.line(img, o, tuple(int(round(v)) for v in uv[i]), color, thickness, cv2.LINE_AA)
    return True


def label(img: np.ndarray, text: str, row: int) -> None:
    y = 22 + 22 * row
    cv2.putText(img, text, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)


# USD cameras look along -z with +y up; the optical frame looks along +z with +y down.
def room_camera_model(rc) -> tuple[np.ndarray, Mat]:
    z = np.asarray(rc.look_dir, dtype=float)
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T_map_cam = np.eye(4)
    T_map_cam[:3, :3] = np.column_stack([x, y, z])
    T_map_cam[:3, 3] = rc.position_m
    f = rc.focal_length_mm / rc.horizontal_aperture_mm * rc.width
    K = np.array([[f, 0.0, rc.width / 2.0], [0.0, f, rc.height / 2.0], [0.0, 0.0, 1.0]])
    return K, inv_T(T_map_cam)


class Recorder(Node):
    def __init__(self, out: Path) -> None:
        super().__init__("bio_demo_recorder", parameter_overrides=[Parameter("use_sim_time", value=True)])
        cfg = load_config()
        self.cam = cfg.robot.wrist_camera
        self.map_frame = cfg.scene.frames.map
        self.bridge = CvBridge()
        self.tf = Buffer(cache_time=Duration(seconds=30))
        self._tfl = TransformListener(self.tf, self, spin_thread=False)
        self.K = np.array([[self.cam.fx_px, 0, self.cam.cx_px], [0, self.cam.fy_px, self.cam.cy_px], [0, 0, 1.0]])
        self.out = out
        self.room = SimPacedWriter(out / "room.mp4")
        self.wrist = SimPacedWriter(out / "wrist.mp4")
        self.costmap = SimPacedWriter(out / "costmap.mp4")
        self.base_frame = cfg.scene.frames.base_link
        b = cfg.robot.base
        self.footprint_base = np.array([[b.footprint_half_length_m, b.footprint_half_width_m],
                                        [b.footprint_half_length_m, -b.footprint_half_width_m],
                                        [-b.footprint_half_length_m, -b.footprint_half_width_m],
                                        [-b.footprint_half_length_m, b.footprint_half_width_m]])
        self.global_grid: GridView | None = None
        self.local_grid: GridView | None = None
        self.plan_xy = np.zeros((0, 2))
        self.last_costmap: np.ndarray | None = None
        self.grasps: list[Mat] = []
        self.grasps_frame = self.map_frame
        self.selected: Mat | None = None
        self.plate: Mat | None = None
        self.plate_dims = (cfg.scene.plate.length_m, cfg.scene.plate.width_m, cfg.scene.plate.height_m)
        self.stage = ""
        self.overlay_frames = 0
        rc = cfg.scene.authoring.room_camera
        self.room_K, self.T_roomcam_map = room_camera_model(rc)
        self.create_subscription(Image, rc.rgb_topic, self.on_room, SENSOR)
        self.create_subscription(Image, self.cam.rgb_topic, self.on_wrist, SENSOR)
        self.create_subscription(CameraInfo, self.cam.info_topic, self.on_info, SENSOR)
        self.create_subscription(PoseArray, GRASPS_TOPIC, self.on_grasps, LATCHED)
        self.create_subscription(PoseStamped, SELECTED_TOPIC, self.on_selected, LATCHED)
        self.create_subscription(String, STAGE_TOPIC, self.on_stage, LATCHED)
        self.create_subscription(PoseStamped, PLATE_TOPIC, self.on_plate, LATCHED)
        self.create_subscription(OccupancyGrid, GLOBAL_COSTMAP_TOPIC, self.on_global, LATCHED)
        self.create_subscription(OccupancyGrid, LOCAL_COSTMAP_TOPIC, self.on_local, LATCHED)
        self.create_subscription(NavPath, PLAN_TOPIC, self.on_plan, LATCHED)
        self.create_timer(1.0 / COSTMAP_HZ, self.on_costmap_tick)

    def on_global(self, msg: OccupancyGrid) -> None:
        self.global_grid = GridView(msg, COSTMAP_SCALE)

    def on_local(self, msg: OccupancyGrid) -> None:
        self.local_grid = GridView(msg, COSTMAP_SCALE)

    def on_plan(self, msg: NavPath) -> None:
        self.plan_xy = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses]).reshape(-1, 2)

    def on_costmap_tick(self) -> None:
        if self.global_grid is None:
            return
        footprint = None
        try:
            T = matrix_from_transform(self.tf.lookup_transform(self.map_frame, self.base_frame, Time()).transform)
            footprint = self.footprint_base @ T[:2, :2].T + T[:2, 3]
        except TransformException:
            pass
        img = render_costmap(self.global_grid, self.local_grid, self.plan_xy, footprint)
        t = self.get_clock().now().nanoseconds * 1e-9
        label(img, f"t={t:7.2f}s  {self.stage}", 0)
        self.costmap.add(img, t)
        self.last_costmap = img

    @staticmethod
    def stamp(msg: Image) -> float:
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def on_grasps(self, msg: PoseArray) -> None:
        self.grasps_frame = msg.header.frame_id or self.map_frame
        self.grasps = [matrix_from_pose(p) for p in msg.poses]
        self.selected = None

    def on_selected(self, msg: PoseStamped) -> None:
        self.selected = matrix_from_pose(msg.pose) if msg.header.frame_id else None

    def on_plate(self, msg: PoseStamped) -> None:
        self.plate = matrix_from_pose(msg.pose) if msg.header.frame_id else None

    def on_stage(self, msg: String) -> None:
        self.stage = msg.data

    def on_room(self, msg: Image) -> None:
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        t = self.stamp(msg)
        if self.grasps_frame == self.map_frame:
            for T in self.grasps:
                draw_axes(img, self.T_roomcam_map @ T, self.room_K, ROOM_AXIS_M, 1)
            if self.selected is not None:
                draw_axes(img, self.T_roomcam_map @ self.selected, self.room_K, 2 * ROOM_AXIS_M, 3)
        if self.plate is not None:
            draw_plate(img, self.T_roomcam_map @ self.plate, self.room_K, *self.plate_dims, 2)
        label(img, f"t={t:7.2f}s  {self.stage}", 0)
        if self.grasps:
            label(img, f"grasps {len(self.grasps)}, selected {'yes' if self.selected is not None else 'no'}", 1)
        self.room.add(img, t)

    def on_wrist(self, msg: Image) -> None:
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        t = self.stamp(msg)
        drawn = 0
        T_cam_src = None
        if self.grasps or self.selected is not None or self.plate is not None:
            frame = msg.header.frame_id or self.cam.frame
            for at in (Time.from_msg(msg.header.stamp), Time()):
                try:
                    T_cam_src = matrix_from_transform(self.tf.lookup_transform(frame, self.grasps_frame, at).transform)
                    break
                except TransformException:
                    continue
        if T_cam_src is not None:
            for T in self.grasps:
                drawn += draw_axes(img, T_cam_src @ T, self.K, 0.03, 1)
            if self.selected is not None:
                draw_axes(img, T_cam_src @ self.selected, self.K, 0.06, 3)
            if self.plate is not None:
                draw_plate(img, T_cam_src @ self.plate, self.K, *self.plate_dims, 2)
            self.overlay_frames += 1
        label(img, f"t={t:7.2f}s  {self.stage}", 0)
        if self.grasps:
            sel = "selected (thick)" if self.selected is not None else "none selected"
            label(img, f"grasps {len(self.grasps)}, in view {drawn}, {sel}", 1)
        self.wrist.add(img, t)

    def close(self) -> dict:
        if self.last_costmap is not None:
            cv2.imwrite(str(self.out / "costmap.png"), self.last_costmap)
        return {"room": self.room.close(), "wrist": self.wrist.close(), "costmap": self.costmap.close(),
                "overlay_frames": self.overlay_frames}


def main() -> int:
    parser = argparse.ArgumentParser(description="Record room and wrist camera MP4s for one trial")
    parser.add_argument("--out", required=True)
    args, _ = parser.parse_known_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Recorder(out)
    stop = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))
    try:
        while not stop["flag"] and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        summary = node.close()
        (out / "recording.json").write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


class RunOverlay:
    def __init__(self, node: Node, map_frame: str) -> None:
        self.node, self.map_frame = node, map_frame
        self._stage = node.create_publisher(String, STAGE_TOPIC, LATCHED)
        self._grasps = node.create_publisher(PoseArray, GRASPS_TOPIC, LATCHED)
        self._selected = node.create_publisher(PoseStamped, SELECTED_TOPIC, LATCHED)
        self._plate = node.create_publisher(PoseStamped, PLATE_TOPIC, LATCHED)

    def plate(self, T_map_O: Mat | None) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        if T_map_O is not None:
            msg.header.frame_id = self.map_frame
            msg.pose = pose_from_matrix(T_map_O)
        self._plate.publish(msg)

    def stage(self, text: str) -> None:
        self._stage.publish(String(data=text))

    def grasps(self, T_map_G: list[Mat]) -> None:
        msg = PoseArray()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.poses = [pose_from_matrix(T) for T in T_map_G]
        self._grasps.publish(msg)

    def selected(self, T_map_G: Mat | None) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        if T_map_G is not None:
            msg.header.frame_id = self.map_frame
            msg.pose = pose_from_matrix(T_map_G)
        self._selected.publish(msg)


class RecorderProcess:
    def __init__(self, out: Path) -> None:
        self.out = out
        log = open(out / "recorder.log", "w")
        self.proc = subprocess.Popen(["ros2", "run", "bio_demo", "record", "--out", str(out)],
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop(self, timeout_s: float = 30.0) -> dict | None:
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(timeout_s)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
        f = self.out / "recording.json"
        return json.loads(f.read_text()) if f.is_file() else None

