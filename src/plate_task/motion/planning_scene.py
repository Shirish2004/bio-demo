from __future__ import annotations

from dataclasses import dataclass

from ..core.config import SceneConfig
from ..core.frames import Mat, translation_T


@dataclass(frozen=True)
class Box:
    name: str
    T_map_box: Mat
    size_m: tuple[float, float, float]


def _box(name: str, lo: tuple[float, float, float], hi: tuple[float, float, float]) -> Box:
    centre = [(a + b) / 2.0 for a, b in zip(lo, hi)]
    return Box(name, translation_T(centre), tuple(float(b - a) for a, b in zip(lo, hi)))


def scene_boxes(scene: SceneConfig, sash_open_m: float) -> list[Box]:
    s, h, c = scene.slab, scene.hood, scene.collision
    (x0, x1), (y0, y1), w = h.chamber_x_range_m, h.chamber_y_range_m, c.hood_wall_m
    top = h.chamber_top_m
    sash_bottom = h.base_height_m + sash_open_m
    return [
        _box("slab", (s.x_range_m[0], s.y_range_m[0], s.height_m - c.slab_thickness_m),
             (s.x_range_m[1], s.y_range_m[1], s.height_m)),
        _box("slab_front", (s.x_range_m[1], s.y_range_m[0], s.height_m - c.slab_thickness_m),
             (s.x_range_m[1] + c.slab_front_padding_m, s.y_range_m[1], s.height_m)),
        _box("hood_floor", (c.hood_front_lip_x_m, y0, c.hood_shell_bottom_m), (x1, y1, h.base_height_m)),
        _box("hood_wall_right", (x0, y0 - w, h.base_height_m), (x1, y0, top)),
        _box("hood_wall_left", (x0, y1, h.base_height_m), (x1, y1 + w, top)),
        _box("hood_back", (x1, y0 - w, h.base_height_m), (x1 + w, y1 + w, top)),
        _box("hood_ceiling", (c.hood_front_lip_x_m, y0 - w, top), (x1 + w, y1 + w, top + w)),
        _box("hood_sash", (c.sash_x_range_m[0], y0, sash_bottom), (c.sash_x_range_m[1], y1, sash_bottom + c.sash_height_m)),
    ]
