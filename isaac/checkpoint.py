# Places the robot at a station pose (pass --arg station=slab|hood) while the
# timeline is stopped, through the session layer: base_link lands on the
# station pose, everything else keeps its authored state.
import os
import sys

import numpy as np
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom

if "project_root" not in dir() or "station" not in dir():
    raise RuntimeError("pass --arg project_root=<bio_demo> --arg station=slab|hood")
ROOT = os.path.abspath(str(project_root))  # noqa: F821
sys.path.insert(0, os.path.join(ROOT, "src"))
for _m in [m for m in sys.modules if m.split(".")[0] == "plate_task"]:
    del sys.modules[_m]
from plate_task.core.config import load_config  # noqa: E402
from plate_task.nav.navigator import station_goal  # noqa: E402

name = str(eval("station"))
if not omni.timeline.get_timeline_interface().is_stopped():
    raise RuntimeError("stop the simulation first")
cfg = load_config(ROOT)
stage = omni.usd.get_context().get_stage()
root = stage.GetPrimAtPath(cfg.scene.usd.robot_root)
base = stage.GetPrimAtPath(f"{cfg.scene.usd.robot_root}/Geometry/{cfg.scene.frames.base_link}")
t = Usd.TimeCode.Default()
T_world_root = np.array(UsdGeom.Xformable(root).ComputeLocalToWorldTransform(t)).T
T_world_base = np.array(UsdGeom.Xformable(base).ComputeLocalToWorldTransform(t)).T
T_root_base = np.linalg.inv(T_world_root) @ T_world_base
T_goal = station_goal(cfg.scene, name)
T_goal[2, 3] = T_world_base[2, 3]
T_new = T_goal @ np.linalg.inv(T_root_base)
parent = np.array(UsdGeom.Xformable(root.GetParent()).ComputeLocalToWorldTransform(t)).T
T_local = np.linalg.inv(parent) @ T_new
previous = stage.GetEditTarget()
stage.SetEditTarget(stage.GetSessionLayer())
try:
    xf = UsdGeom.Xformable(root)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(Gf.Matrix4d(T_local.T.tolist()))
finally:
    stage.SetEditTarget(previous)
print(f"robot at {name}: base {np.round(T_goal[:3, 3], 3).tolist()}")
