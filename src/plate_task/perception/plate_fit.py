from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from ..core.config import Plate
from ..core.frames import WORLD_UP, Mat, make_T, transform_points


@dataclass(frozen=True)
class PlateFit:
    T_map_O: Mat
    length_m: float
    width_m: float
    points: int
    top_z_m: float
    corners_map: np.ndarray


def back_project(mask: np.ndarray, depth_m: np.ndarray, K: np.ndarray, z_range_m: tuple[float, float]) -> np.ndarray:
    v, u = np.nonzero((mask > 0) & np.isfinite(depth_m) & (depth_m > z_range_m[0]) & (depth_m < z_range_m[1]))
    z = depth_m[v, u]
    return np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])


def fit_plate(points_map: np.ndarray, plate: Plate, top_band_m: float) -> PlateFit | None:
    if len(points_map) < 3:
        return None
    top_z = float(np.percentile(points_map[:, 2], 95))
    top = points_map[points_map[:, 2] >= top_z - top_band_m]
    if len(top) < 3:
        return None
    (cx, cy), (a, b), angle_deg = cv2.minAreaRect(top[:, :2].astype(np.float32))
    yaw = np.radians(angle_deg) + (0.0 if a >= b else np.pi / 2)
    length, width = max(a, b), min(a, b)
    x_axis = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    y_axis = np.cross(WORLD_UP, x_axis)
    origin = np.array([cx, cy, top_z - plate.height_m])
    corners = cv2.boxPoints(((cx, cy), (a, b), angle_deg))
    return PlateFit(make_T(np.column_stack([x_axis, y_axis, WORLD_UP]), origin), float(length), float(width),
                    len(top), top_z, np.asarray(corners, dtype=float))


def pixel_rays(mask: np.ndarray, K: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    v, u = np.nonzero(mask > 0)
    return v, u, np.column_stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(len(u))])


def support_height(mask: np.ndarray, depth_m: np.ndarray, K: np.ndarray, T_map_cam: Mat,
                   z_range_m: tuple[float, float], ring_px: int) -> float | None:
    kernel = np.ones((3, 3), np.uint8)
    m = (mask > 0).astype(np.uint8)
    ring = cv2.dilate(m, kernel, iterations=2 * ring_px) - cv2.dilate(m, kernel, iterations=ring_px)
    pts = back_project(ring, depth_m, K, z_range_m)
    return float(np.median(transform_points(T_map_cam, pts)[:, 2])) if len(pts) else None


def plane_depths(mask: np.ndarray, K: np.ndarray, T_map_cam: Mat, z_plane_m: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    v, u, rays = pixel_rays(mask, K)
    dirs = rays @ T_map_cam[:3, :3].T
    s = (z_plane_m - T_map_cam[2, 3]) / dirs[:, 2]
    return v, u, s


def complete_depth(depth_m: np.ndarray, mask: np.ndarray, K: np.ndarray, T_map_cam: Mat, z_plane_m: float) -> np.ndarray:
    out = depth_m.astype(np.float32).copy()
    v, u, s = plane_depths(mask, K, T_map_cam, z_plane_m)
    ok = s > 0
    out[v[ok], u[ok]] = s[ok]
    return out


def plate_from_mask(mask: np.ndarray, depth_m: np.ndarray, K: np.ndarray, T_map_cam: Mat, plate: Plate,
                    z_range_m: tuple[float, float], top_band_m: float, ring_px: int = 6) -> PlateFit | None:
    # The plate is clear plastic: depth sees the support through it, so the top face is the
    # mask's rays intersected with the support plane raised by the plate height.
    if not (mask > 0).any():
        return None
    z_support = support_height(mask, depth_m, K, T_map_cam, z_range_m, ring_px)
    if z_support is None:
        return None
    z_top = z_support + plate.height_m
    v, u, s = plane_depths(mask, K, T_map_cam, z_top)
    _, _, rays = pixel_rays(mask, K)
    ok = s > 0
    pts = transform_points(T_map_cam, rays[ok] * s[ok, None])
    return fit_plate(pts, plate, top_band_m)
