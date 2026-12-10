# Read-only ground-truth check: minimum distance from the robot's base and
# wheel colliders to any other collider, from PhysX overlap queries with the
# base-frame bounding box grown by a bisected margin. Prints one JSON line
# prefixed with CLEARANCE.
import json
import os
import sys

import carb
import numpy as np
import omni.usd
from omni.physx import get_physx_scene_query_interface
from pxr import Gf, Usd, UsdGeom, UsdPhysics

if "project_root" not in dir():
    raise RuntimeError("pass --arg project_root=<path to bio_demo>")
ROOT = os.path.abspath(str(project_root))  # noqa: F821
sys.path.insert(0, os.path.join(ROOT, "src"))
for _m in [m for m in sys.modules if m.split(".")[0] == "plate_task"]:
    del sys.modules[_m]
from plate_task.core.config import load_config  # noqa: E402

FLOOR_GAP_M = 0.01
MAX_MARGIN_M = 0.20
RESOLUTION_M = 0.001
COLUMN = "lift_tube_link"

cfg = load_config(ROOT)
robot = cfg.scene.usd.robot_root
stage = omni.usd.get_context().get_stage()
base = stage.GetPrimAtPath(f"{robot}/Geometry/{cfg.scene.frames.base_link}")
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide],
                          useExtentsHint=False)
box = Gf.Range3d()
for p in Usd.PrimRange(base, Usd.TraverseInstanceProxies()):
    if COLUMN not in str(p.GetPath()) and p.HasAPI(UsdPhysics.CollisionAPI):
        box.UnionWith(cache.ComputeRelativeBound(p, base).ComputeAlignedRange())
T_world_base = np.array(UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
lo, hi = np.array(box.GetMin()), np.array(box.GetMax())
centre_base = (lo + hi) / 2.0
half = (hi - lo) / 2.0
centre_world = T_world_base[:3, :3] @ centre_base + T_world_base[:3, 3]
q = Gf.Matrix3d(*T_world_base[:3, :3].T.flatten().tolist()).ExtractRotation().GetQuaternion()
rot = carb.Float4(*q.GetImaginary(), q.GetReal())
bottom = max(centre_world[2] - half[2], FLOOR_GAP_M)
top = centre_world[2] + half[2]


def hits(margin: float) -> list[str]:
    found: list[str] = []

    def report(hit) -> bool:
        if not str(hit.rigid_body).startswith(robot) and not str(hit.collision).startswith(robot):
            found.append(str(hit.collision))
        return True

    z0, z1 = bottom, top + margin
    h = np.array([half[0] + margin, half[1] + margin, (z1 - z0) / 2.0])
    c = np.array([centre_world[0], centre_world[1], (z0 + z1) / 2.0])
    get_physx_scene_query_interface().overlap_box(carb.Float3(*h.tolist()), carb.Float3(*c.tolist()), rot, report, False)
    return found


if hits(0.0):
    clearance, nearest = 0.0, hits(0.0)
elif not hits(MAX_MARGIN_M):
    clearance, nearest = MAX_MARGIN_M, []
else:
    a, b = 0.0, MAX_MARGIN_M
    while b - a > RESOLUTION_M:
        mid = (a + b) / 2.0
        a, b = (a, mid) if hits(mid) else (mid, b)
    clearance, nearest = a, hits(b)
print("CLEARANCE " + json.dumps({"clearance_m": round(clearance, 4), "nearest": sorted(set(nearest))[:5],
                                 "footprint_half_m": [round(v, 3) for v in half.tolist()]}))
