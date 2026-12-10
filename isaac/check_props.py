# Read-only: compares each prop's live pose with configs/scene.yaml and reports
# drift, speed, bench-underside intrusion and overlaps between props.
import os
import sys

import numpy as np
import omni.usd
from pxr import Usd, UsdGeom, UsdPhysics

if "project_root" not in dir():
    raise RuntimeError("pass --arg project_root=<path to bio_demo>")
ROOT = os.path.abspath(str(project_root))  # noqa: F821
sys.path.insert(0, os.path.join(ROOT, "src"))
for _m in [m for m in sys.modules if m.split(".")[0] == "plate_task"]:
    del sys.modules[_m]
from plate_task.core.config import load_config  # noqa: E402

cfg = load_config(ROOT)
pr = cfg.scene.authoring.props
stage = omni.usd.get_context().get_stage()
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=False)
boxes = {}
for name, item in pr.items.items():
    p = stage.GetPrimAtPath(f"{pr.prim_root}/{name}")
    if not p:
        print(f"{name}: MISSING")
        continue
    r = cache.ComputeWorldBound(p).ComputeAlignedRange()
    lo, hi = np.array(r.GetMin()), np.array(r.GetMax())
    boxes[name] = (lo, hi)
    centre_xy = (lo[:2] + hi[:2]) / 2
    drift_xy = np.linalg.norm(centre_xy - np.array(item.position_m[:2]))
    drift_z = lo[2] - item.position_m[2]
    bodies = [q for q in Usd.PrimRange(p) if q.HasAPI(UsdPhysics.RigidBodyAPI)]
    kin = [bool(UsdPhysics.RigidBodyAPI(q).GetKinematicEnabledAttr().Get()) for q in bodies]
    speed = 0.0
    for q in bodies:
        v = q.GetAttribute("physics:velocity").Get()
        if v is not None:
            speed = max(speed, float(np.linalg.norm(np.array(v))))
    print(f"{name:20s} {item.physics:7s} bodies={len(bodies)} kin={sum(kin)} drift_xy={drift_xy*1000:7.1f}mm "
          f"bottom_dz={drift_z*1000:7.1f}mm top={hi[2]:.3f}m speed={speed:.3f}m/s")
names = list(boxes)
for i, a in enumerate(names):
    for b in names[i + 1:]:
        (alo, ahi), (blo, bhi) = boxes[a], boxes[b]
        ov = np.minimum(ahi, bhi) - np.maximum(alo, blo)
        if np.all(ov > 0.005):
            print(f"overlap {a} / {b}: {np.round(ov*1000).astype(int).tolist()} mm")
