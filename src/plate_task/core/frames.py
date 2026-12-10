from __future__ import annotations

from typing import Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

Mat = NDArray[np.float64]

WORLD_UP = np.array([0.0, 0.0, 1.0])


def make_T(R: ArrayLike, p: ArrayLike) -> Mat:
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, dtype=float)
    T[:3, 3] = np.asarray(p, dtype=float)
    return T


def translation_T(p: ArrayLike) -> Mat:
    return make_T(np.eye(3), p)


def inv_T(T: ArrayLike) -> Mat:
    T = np.asarray(T, dtype=float)
    R = T[:3, :3]
    return make_T(R.T, -R.T @ T[:3, 3])


def compose(*Ts: ArrayLike) -> Mat:
    out = np.eye(4)
    for T in Ts:
        out = out @ np.asarray(T, dtype=float)
    return out


def transform_points(T: ArrayLike, points: ArrayLike) -> Mat:
    T = np.asarray(T, dtype=float)
    pts = np.atleast_2d(np.asarray(points, dtype=float))
    return pts @ T[:3, :3].T + T[:3, 3]


def is_rigid(T: ArrayLike, tol: float = 1e-6) -> bool:
    T = np.asarray(T, dtype=float)
    if T.shape != (4, 4) or not np.allclose(T[3], [0, 0, 0, 1], atol=tol):
        return False
    R = T[:3, :3]
    return bool(np.allclose(R.T @ R, np.eye(3), atol=tol) and abs(np.linalg.det(R) - 1.0) < tol)


def Rx(a: float) -> Mat:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def Ry(a: float) -> Mat:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def Rz(a: float) -> Mat:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def R_from_rpy(roll: float, pitch: float, yaw: float) -> Mat:
    return Rz(yaw) @ Ry(pitch) @ Rx(roll)


def rpy_from_R(R: ArrayLike) -> tuple[float, float, float]:
    R = np.asarray(R, dtype=float)
    pitch = float(np.arcsin(np.clip(-R[2, 0], -1.0, 1.0)))
    if abs(np.cos(pitch)) < 1e-9:
        return float(np.arctan2(-R[1, 2], R[1, 1])), pitch, 0.0
    return float(np.arctan2(R[2, 1], R[2, 2])), pitch, float(np.arctan2(R[1, 0], R[0, 0]))


def T_from_xyz_rpy(xyz: Sequence[float], rpy: Sequence[float]) -> Mat:
    return make_T(R_from_rpy(*rpy), xyz)


def R_from_quat_xyzw(q: ArrayLike) -> Mat:
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def quat_xyzw_from_R(R: ArrayLike) -> Mat:
    R = np.asarray(R, dtype=float)
    tr = np.trace(R)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
        q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
        q[i] = 0.25 * s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s
    out = np.asarray(q)
    return out if out[3] >= 0 else -out


def planar_T(x: float, y: float, yaw: float, z: float = 0.0) -> Mat:
    return make_T(Rz(yaw), [x, y, z])


def yaw_of(T: ArrayLike) -> float:
    R = np.asarray(T, dtype=float)[:3, :3]
    return float(np.arctan2(R[1, 0], R[0, 0]))


def tilt_of(T: ArrayLike) -> float:
    z = np.asarray(T, dtype=float)[:3, 2]
    return float(np.arccos(np.clip(z @ WORLD_UP, -1.0, 1.0)))


def wrap_angle(a: float) -> float:
    return float((a + np.pi) % (2.0 * np.pi) - np.pi)


def translation_error(T_a: ArrayLike, T_b: ArrayLike) -> float:
    return float(np.linalg.norm(np.asarray(T_a)[:3, 3] - np.asarray(T_b)[:3, 3]))


def rotation_error(T_a: ArrayLike, T_b: ArrayLike) -> float:
    R = np.asarray(T_a)[:3, :3].T @ np.asarray(T_b)[:3, :3]
    return float(np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)))


def m_to_mm(v: float) -> float:
    return v * 1000.0


def rad_to_deg(v: float) -> float:
    return float(np.degrees(v))
