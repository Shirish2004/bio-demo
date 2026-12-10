from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import numpy as np

from ..core.config import SceneConfig, Vec2, Vec3
from ..core.frames import Mat, planar_T

if TYPE_CHECKING:
    from pxr import Usd

PURPOSES = ("default", "render")


@dataclass(frozen=True)
class Box:
    x_m: Vec2
    y_m: Vec2
    z_m: Vec2


@dataclass(frozen=True)
class PlateGeometry:
    length_m: float
    width_m: float
    height_m: float
    T_map_plate: Mat


@dataclass(frozen=True)
class TagPose:
    size_m: float
    position_m: Vec3
    normal: Vec3


@dataclass(frozen=True)
class MeasuredScene:
    meters_per_unit: float
    slab: Box
    hood_chamber: Box
    plate: PlateGeometry
    tags: dict[int, TagPose]

    def to_dict(self) -> dict[str, Any]:
        box = lambda b: {"x_m": list(b.x_m), "y_m": list(b.y_m), "z_m": list(b.z_m)}  # noqa: E731
        return {
            "meters_per_unit": self.meters_per_unit,
            "slab": box(self.slab),
            "hood_chamber": box(self.hood_chamber),
            "plate": {"length_m": self.plate.length_m, "width_m": self.plate.width_m,
                      "height_m": self.plate.height_m, "T_map_plate": self.plate.T_map_plate.tolist()},
            "tags": {str(k): {"size_m": t.size_m, "position_m": list(t.position_m), "normal": list(t.normal)}
                     for k, t in self.tags.items()},
        }

    @staticmethod
    def from_dict(d: dict[str, Any]) -> MeasuredScene:
        box = lambda b: Box(tuple(b["x_m"]), tuple(b["y_m"]), tuple(b["z_m"]))  # noqa: E731
        p = d["plate"]
        return MeasuredScene(
            meters_per_unit=float(d["meters_per_unit"]),
            slab=box(d["slab"]),
            hood_chamber=box(d["hood_chamber"]),
            plate=PlateGeometry(p["length_m"], p["width_m"], p["height_m"], np.asarray(p["T_map_plate"])),
            tags={int(k): TagPose(t["size_m"], tuple(t["position_m"]), tuple(t["normal"]))
                  for k, t in d["tags"].items()},
        )


def oriented_plate(corner_axes: np.ndarray, min_corner: np.ndarray) -> PlateGeometry:
    lengths = np.linalg.norm(corner_axes, axis=1)
    vertical = int(np.argmax(np.abs(corner_axes[:, 2]) / lengths))
    horizontal = [i for i in range(3) if i != vertical]
    long_i, short_i = sorted(horizontal, key=lambda i: -lengths[i])
    centre = min_corner + 0.5 * corner_axes.sum(axis=0)
    bottom = centre - 0.5 * corner_axes[vertical] * np.sign(corner_axes[vertical, 2])
    yaw = float(np.arctan2(corner_axes[long_i, 1], corner_axes[long_i, 0]))
    return PlateGeometry(float(lengths[long_i]), float(lengths[short_i]), float(lengths[vertical]),
                         planar_T(bottom[0], bottom[1], yaw, bottom[2]))


def _prim(stage: Usd.Stage, path: str) -> Any:
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        raise LookupError(f"prim {path} not found on the stage")
    return prim


def _box(cache: Any, prim: Any) -> Box:
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if r.IsEmpty():
        raise LookupError(f"prim {prim.GetPath()} has an empty bound")
    lo, hi = r.GetMin(), r.GetMax()
    return Box((lo[0], hi[0]), (lo[1], hi[1]), (lo[2], hi[2]))


def read_scene(stage: Usd.Stage, scene: SceneConfig) -> MeasuredScene:
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), list(PURPOSES), useExtentsHint=False)
    bound = cache.ComputeWorldBound(_prim(stage, scene.plate.mesh_prim))
    rng, M = bound.GetRange(), bound.GetMatrix()
    size = rng.GetSize()
    axes = np.array([list(M.TransformDir(Gf.Vec3d(*(size[i] if j == i else 0.0 for j in range(3)))))
                     for i in range(3)])
    plate = oriented_plate(axes, np.array(list(M.Transform(rng.GetMin()))))

    tags: dict[int, TagPose] = {}
    root = stage.GetPrimAtPath(scene.tags.prim_root)
    for child in root.GetChildren() if root else []:
        info = child.GetCustomDataByKey("apriltag")
        if not info:
            continue
        W = UsdGeom.Xformable(child).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        z = W.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
        tags[int(info["id"])] = TagPose(float(info["size_m"]), tuple(W.ExtractTranslation()), tuple(z))

    return MeasuredScene(
        meters_per_unit=float(UsdGeom.GetStageMetersPerUnit(stage)),
        slab=_box(cache, _prim(stage, scene.slab.prim)),
        hood_chamber=_box(cache, _prim(stage, scene.hood.chamber_prim)),
        plate=plate,
        tags=tags,
    )
