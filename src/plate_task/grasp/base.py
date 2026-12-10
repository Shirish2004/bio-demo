from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from ..core.frames import Mat


@dataclass(frozen=True)
class Grasp:
    T_map_G: Mat
    width_m: float
    label: str


class Grasper(Protocol):
    name: str

    def candidates(self, T_map_O: Mat, T_map_base: Mat) -> list[Grasp]: ...
