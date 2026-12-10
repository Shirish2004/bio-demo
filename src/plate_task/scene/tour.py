from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from ..core.config import DemoTour, Vec2


def hermite(times: np.ndarray, values: np.ndarray, t: float) -> np.ndarray:
    t = float(np.clip(t, times[0], times[-1]))
    i = int(np.clip(np.searchsorted(times, t, side="right") - 1, 0, len(times) - 2))

    def tangent(k: int) -> np.ndarray:
        if k == 0 or k == len(times) - 1:
            return np.zeros_like(values[k])
        return (values[k + 1] - values[k - 1]) / (times[k + 1] - times[k - 1])

    dt = times[i + 1] - times[i]
    s = (t - times[i]) / dt
    h00, h10 = 2 * s**3 - 3 * s**2 + 1, s**3 - 2 * s**2 + s
    h01, h11 = -2 * s**3 + 3 * s**2, s**3 - s**2
    return h00 * values[i] + h10 * dt * tangent(i) + h01 * values[i + 1] + h11 * dt * tangent(i + 1)


def eased(track: Sequence[Vec2], t: float, rest: float) -> float:
    if not track:
        return rest
    if t <= track[0][0]:
        return track[0][1]
    for (t0, v0), (t1, v1) in zip(track, track[1:]):
        if t <= t1:
            s = (t - t0) / (t1 - t0)
            return v0 + (v1 - v0) * s * s * (3.0 - 2.0 * s)
    return track[-1][1]


def duration_s(tour: DemoTour) -> float:
    return tour.keys[-1].t_s - tour.keys[0].t_s


def camera_at(tour: DemoTour, t: float) -> tuple[np.ndarray, np.ndarray]:
    times = np.array([k.t_s for k in tour.keys])
    eyes = np.array([k.eye_m for k in tour.keys])
    targets = np.array([k.target_m for k in tour.keys])
    return hermite(times, eyes, t), hermite(times, targets, t)


def frame_times(tour: DemoTour) -> np.ndarray:
    n = int(round(duration_s(tour) * tour.fps)) + 1
    return tour.keys[0].t_s + np.arange(n) / tour.fps
