from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..core.config import Plate
from ..core.frames import WORLD_UP, Mat, make_T
from .base import Grasp


@dataclass(frozen=True)
class Proposal:
    T_map_cgn: Mat
    score: float
    width_m: float
    contact_map: np.ndarray


def tcp_from_cgn(T_map_cgn: Mat, gripper_depth_m: float) -> Mat:
    approach, closing = T_map_cgn[:3, 2], T_map_cgn[:3, 0]
    return make_T(np.column_stack([np.cross(closing, approach), closing, approach]),
                  T_map_cgn[:3, 3] + gripper_depth_m * approach)


def straight_down(T_map_tcp: Mat) -> Mat:
    closing = T_map_tcp[:3, 1] - (T_map_tcp[:3, 1] @ WORLD_UP) * WORLD_UP
    closing /= np.linalg.norm(closing)
    approach = -WORLD_UP
    return make_T(np.column_stack([np.cross(closing, approach), closing, approach]), T_map_tcp[:3, 3])


def approach_tilt(T_map_tcp: Mat) -> float:
    return float(np.arccos(np.clip(-T_map_tcp[:3, 2] @ WORLD_UP, -1.0, 1.0)))


class ContactGraspNetGrasper:
    name = "contact_graspnet"

    def __init__(self, proposals: list[Proposal], gripper_depth_m: float, max_tilt_rad: float,
                 open_width_m: float, top_k: int) -> None:
        self.proposals, self.depth = proposals, gripper_depth_m
        self.max_tilt, self.open_width, self.top_k = max_tilt_rad, open_width_m, top_k
        self.rejected: dict[str, int] = {"tilt": 0, "width": 0}

    def candidates(self, T_map_O: Mat, T_map_base: Mat) -> list[Grasp]:
        out = []
        for p in sorted(self.proposals, key=lambda p: -p.score):
            T = tcp_from_cgn(p.T_map_cgn, self.depth)
            if approach_tilt(T) > self.max_tilt:
                self.rejected["tilt"] += 1
                continue
            if p.width_m > self.open_width:
                self.rejected["width"] += 1
                continue
            out.append(Grasp(straight_down(T), p.width_m, f"cgn{len(out)}_s{p.score:.2f}"))
            if len(out) >= self.top_k:
                break
        return out


class GraspNetGuidedGrasper:
    """Contact-GraspNet chooses where along the plate to grasp; the plate geometry sets the axis.

    The network's widest opening (0.085 m) is below the plate width, so its own poses cannot be
    executed top-down. Each on-plate proposal contributes its contact point (position along the
    plate length) and score; the grasp is straight down, closing across the plate width.
    """

    name = "graspnet_guided"

    def __init__(self, proposals: list[Proposal], plate: Plate, tcp_height_m: float, finger_margin_m: float,
                 top_k: int) -> None:
        self.proposals, self.plate, self.tcp_height, self.margin, self.top_k = (
            proposals, plate, tcp_height_m, finger_margin_m, top_k)
        self.rejected: dict[str, int] = {"off_plate": 0}
        self.sources: list[dict] = []

    def candidates(self, T_map_O: Mat, T_map_base: Mat) -> list[Grasp]:
        T_O_map = np.linalg.inv(T_map_O)
        half_l, half_w = self.plate.length_m / 2, self.plate.width_m / 2
        out: list[Grasp] = []
        for i, p in sorted(enumerate(self.proposals), key=lambda ip: -ip[1].score):
            contact = (T_O_map @ np.append(p.contact_map, 1.0))[:3]
            if abs(contact[0]) > half_l or abs(contact[1]) > half_w:
                self.rejected["off_plate"] += 1
                continue
            x = float(np.clip(contact[0], -half_l + self.margin, half_l - self.margin))
            for sign in (1.0, -1.0):
                closing = sign * T_map_O[:3, 1]
                approach = -WORLD_UP
                R = np.column_stack([np.cross(closing, approach), closing, approach])
                T = make_T(R, (T_map_O @ np.array([x, 0.0, self.tcp_height, 1.0]))[:3])
                out.append(Grasp(T, self.plate.width_m, f"cgn_guided{i}_s{p.score:.2f}_close{sign:+.0f}"))
            self.sources.append({"proposal": i, "score": round(p.score, 3), "contact_in_plate_mm":
                                 [round(v * 1e3, 1) for v in contact], "approach_tilt_deg":
                                 round(float(np.degrees(approach_tilt(tcp_from_cgn(p.T_map_cgn, 0.0)))), 1)})
            if len(out) >= 2 * self.top_k:
                break
        return out
