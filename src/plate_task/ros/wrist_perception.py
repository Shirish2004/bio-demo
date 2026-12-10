from __future__ import annotations

import threading
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from contact_graspnet_msgs.srv import GenerateGrasps
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.time import Time
from sam3_msgs.srv import SegmentImage
from sensor_msgs.msg import CameraInfo, Image

from ..core.config import Config
from ..core.frames import Mat, transform_points
from ..core.types import StageResult, gate_max, gate_min
from ..grasp.contact_graspnet import Proposal, tcp_from_cgn
from ..perception.plate_fit import PlateFit, complete_depth, plate_from_mask
from .io import matrix_from_pose
from .recorder import SENSOR, draw_axes

POLL_S = 0.05


@dataclass(frozen=True)
class Snapshot:
    rgb: Image
    depth: Image
    info: CameraInfo
    T_map_cam: Mat

    @property
    def K(self) -> np.ndarray:
        return np.array(self.info.k, dtype=float).reshape(3, 3)


class WristCamera:
    def __init__(self, rt, cfg: Config) -> None:
        self.rt, self.cfg = rt, cfg
        cam = cfg.robot.wrist_camera
        self._lock = threading.Lock()
        self._latest: dict[str, object] = {}
        rt.node.create_subscription(Image, cam.rgb_topic, lambda m: self._put("rgb", m), SENSOR)
        rt.node.create_subscription(Image, cam.depth_topic, lambda m: self._put("depth", m), SENSOR)
        rt.node.create_subscription(CameraInfo, cam.info_topic, lambda m: self._put("info", m), SENSOR)

    def _put(self, key: str, msg) -> None:
        with self._lock:
            self._latest[key] = msg

    def snapshot(self, after_s: float, timeout_s: float) -> Snapshot | None:
        start = self.rt.now_s()
        while self.rt.now_s() - start < timeout_s:
            with self._lock:
                rgb, depth, info = (self._latest.get(k) for k in ("rgb", "depth", "info"))
            if rgb is not None and depth is not None and info is not None:
                t = Time.from_msg(depth.header.stamp).nanoseconds * 1e-9
                if t >= after_s:
                    T = self.rt.lookup(self.cfg.scene.frames.map, depth.header.frame_id or self.cfg.robot.wrist_camera.frame,
                                       self.cfg.gates.nav.max_transform_age_s)
                    if T is not None:
                        return Snapshot(rgb, depth, info, T)
            self.rt.node.get_clock().sleep_for(Duration(seconds=POLL_S))
        return None


class Sam3PlateDetector:
    def __init__(self, rt, cfg: Config, out: Path) -> None:
        self.rt, self.cfg, self.out = rt, cfg, out
        self.bridge = CvBridge()
        self.client = rt.node.create_client(SegmentImage, cfg.modes.services.segmentation)

    def segment(self, snap: Snapshot, text: str, threshold: float) -> np.ndarray | None:
        req = SegmentImage.Request(image=snap.rgb, text_prompt=text, confidence_threshold=threshold)
        fut = self.client.call_async(req)
        if not self.rt.wait(fut, self.cfg.gates.perception.service_timeout_s) or not fut.result().success:
            return None
        return self.bridge.imgmsg_to_cv2(fut.result().mask, "mono8")

    def detect(self, snap: Snapshot) -> StageResult[tuple[PlateFit, np.ndarray]]:
        p, g, plate = self.cfg.robot.perception, self.cfg.gates.perception, self.cfg.scene.plate
        if not self.client.wait_for_service(timeout_sec=g.service_timeout_s):
            return StageResult.abort(f"{self.cfg.modes.services.segmentation} not available")
        depth = self.bridge.imgmsg_to_cv2(snap.depth, "passthrough").astype(float)
        if snap.depth.encoding == "16UC1":
            depth *= p.depth_scale_16u
        tried, last = [], None
        for prompt in p.prompts:
            mask = self.segment(snap, prompt.text, prompt.confidence_threshold)
            if mask is None:
                tried.append({"prompt": prompt.text, "threshold": prompt.confidence_threshold, "error": "service"})
                continue
            fit = plate_from_mask(mask, depth, snap.K, snap.T_map_cam, plate, tuple(p.z_range_m), p.top_band_m)
            entry = {"prompt": prompt.text, "threshold": prompt.confidence_threshold, "mask_px": int((mask > 0).sum())}
            if fit is not None:
                entry.update(length_mm=round(fit.length_m * 1e3, 1), width_mm=round(fit.width_m * 1e3, 1))
            tried.append(entry)
            checks = [] if fit is None else [
                gate_min("detect.points", fit.points, g.min_plate_points, "px"),
                gate_max("detect.length_error", abs(fit.length_m - plate.length_m), g.size_tolerance_m, "m"),
                gate_max("detect.width_error", abs(fit.width_m - plate.width_m), g.size_tolerance_m, "m")]
            last = (mask, fit, checks)
            if checks and all(c.passed for c in checks):
                self.save_overlay(snap, mask, fit, prompt.text)
                return StageResult.from_gates(checks, (fit, mask), diagnostics={
                    "prompt": prompt.text, "tried": tried, "xyz_m": fit.T_map_O[:3, 3].round(4).tolist()})
        if last is not None:
            self.save_overlay(snap, last[0], last[1], "no prompt passed")
        return StageResult.retry("no prompt gave a plate-sized mask", diagnostics={"tried": tried})

    def save_overlay(self, snap: Snapshot, mask: np.ndarray, fit: PlateFit | None, caption: str) -> None:
        img = self.bridge.imgmsg_to_cv2(snap.rgb, "bgr8").copy()
        img[mask > 0] = (0.5 * img[mask > 0] + (0, 110, 0)).astype(np.uint8)
        if fit is not None:
            T_cam_map = np.linalg.inv(snap.T_map_cam)
            corners = np.column_stack([fit.corners_map, np.full(4, fit.top_z_m)])
            c = transform_points(T_cam_map, corners)
            uv = (c[:, :2] / c[:, 2:3]) @ snap.K[:2, :2].T + snap.K[:2, 2]
            cv2.polylines(img, [uv.astype(np.int32)], True, (0, 0, 255), 2)
            draw_axes(img, T_cam_map @ fit.T_map_O, snap.K, 0.05, 2)
        cv2.putText(img, f"SAM3: {caption}", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        self.out.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(self.out / "sam3_detection.png"), img)


class ContactGraspNetClient:
    def __init__(self, rt, cfg: Config, out: Path) -> None:
        self.rt, self.cfg, self.out = rt, cfg, out
        self.bridge = CvBridge()
        self.client = rt.node.create_client(GenerateGrasps, cfg.modes.services.grasp_proposals)

    def propose(self, snap: Snapshot, mask: np.ndarray | None, plate_top_z_m: float | None = None) -> StageResult[list[Proposal]]:
        c, g = self.cfg.robot.contact_graspnet, self.cfg.gates.perception
        if not self.client.wait_for_service(timeout_sec=g.service_timeout_s):
            return StageResult.abort(f"{self.cfg.modes.services.grasp_proposals} not available")
        req = GenerateGrasps.Request()
        req.depth, req.camera_info = snap.depth, snap.info
        if mask is not None and plate_top_z_m is not None:
            # Clear plate: depth sees the slab through it; restore its top face from the mask.
            raw = self.bridge.imgmsg_to_cv2(snap.depth, "passthrough").astype(np.float32)
            req.depth = self.bridge.cv2_to_imgmsg(complete_depth(raw, mask, snap.K, snap.T_map_cam, plate_top_z_m), "32FC1")
            req.depth.header = snap.depth.header
        if mask is not None:
            m = self.bridge.cv2_to_imgmsg(mask.astype(np.uint8), "mono8")
            m.header = snap.depth.header
            req.mask, req.segmap_id = m, 1
        req.local_regions = mask is not None and c.local_regions
        req.filter_grasps = mask is not None and c.filter_grasps
        req.skip_border_objects = False
        req.z_range = list(c.z_range_m)
        req.forward_passes = c.forward_passes
        req.target_frame = snap.depth.header.frame_id
        fut = self.client.call_async(req)
        if not self.rt.wait(fut, g.grasp_timeout_s) or not fut.result().success:
            return StageResult.retry(f"grasp generation failed: {fut.result().message if fut.done() else 'timeout'}")
        props = [Proposal(snap.T_map_cam @ matrix_from_pose(q.pose), float(q.score), float(q.width),
                          transform_points(snap.T_map_cam, np.array([[q.contact_point.x, q.contact_point.y,
                                                                       q.contact_point.z]]))[0])
                 for q in fut.result().grasps.grasps]
        self.save_overlay(snap, props)
        return StageResult.from_gates([gate_min("grasp.proposals", len(props), 1, "")], props,
                                      diagnostics={"proposals": len(props),
                                                   "inference_s": float(fut.result().grasps.inference_time_s)})

    def save_overlay(self, snap: Snapshot, props: list[Proposal], selected: Mat | None = None) -> None:
        img = self.bridge.imgmsg_to_cv2(snap.rgb, "bgr8").copy()
        T_cam_map = np.linalg.inv(snap.T_map_cam)
        depth = self.cfg.robot.contact_graspnet.gripper_depth_m
        for p in sorted(props, key=lambda p: p.score):
            T = T_cam_map @ tcp_from_cgn(p.T_map_cgn, depth)
            draw_finger_pair(img, T, p.width_m, snap.K, score_color(p.score), 1)
        if selected is not None:
            draw_finger_pair(img, T_cam_map @ selected, self.cfg.scene.plate.width_m, snap.K, (255, 0, 255), 3)
        self.out.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(self.out / "graspnet_grasps.png"), img)


def score_color(score: float) -> tuple[int, int, int]:
    s = float(np.clip(score, 0.0, 1.0))
    return (0, int(255 * s), int(255 * (1 - s)))


def draw_finger_pair(img: np.ndarray, T_cam_tcp: Mat, width_m: float, K: np.ndarray, color, thickness: int) -> None:
    half, finger = width_m / 2, 0.04
    pts = np.array([[0, -half, 0], [0, half, 0], [0, -half, -finger], [0, half, -finger], [0, 0, -finger], [0, 0, -2 * finger]])
    c = transform_points(T_cam_tcp, pts)
    if (c[:, 2] <= 0.01).any():
        return
    uv = ((c[:, :2] / c[:, 2:3]) @ K[:2, :2].T + K[:2, 2]).astype(int)
    for a, b in ((0, 2), (1, 3), (2, 3), (4, 5)):
        cv2.line(img, tuple(uv[a]), tuple(uv[b]), color, thickness)
