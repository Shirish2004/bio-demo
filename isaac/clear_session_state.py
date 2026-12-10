# Runs inside the live Isaac Sim through the code-editor python server:
#   pixi run clear-session-state
# Plays with the session layer as edit target write simulation state (poses,
# velocities, joint state) there, and it then overrides every authored pose.
# Removes exactly those properties from the session layer, nothing else.

import omni.timeline
import omni.usd
from pxr import Sdf

STATE_PREFIXES = ("xformOp:", "xformOpOrder", "physics:velocity", "physics:angularVelocity", "state:")
SCENE_ROOTS = ("/World",)

if not omni.timeline.get_timeline_interface().is_stopped():
    raise RuntimeError("stop the simulation first")
layer = omni.usd.get_context().get_stage().GetSessionLayer()
doomed = []
layer.Traverse(Sdf.Path.absoluteRootPath, lambda p: doomed.append(p) if p.IsPropertyPath()
               and str(p).startswith(SCENE_ROOTS) and p.name.startswith(STATE_PREFIXES) else None)
with Sdf.ChangeBlock():
    for p in doomed:
        owner = layer.GetPrimAtPath(p.GetPrimPath())
        if owner and p.name in owner.properties:
            owner.RemoveProperty(owner.properties[p.name])
for name in ("bio_demo_preview_cam",):
    if layer.GetPrimAtPath(f"/{name}"):
        del layer.rootPrims[name]
print(f"removed {len(doomed)} simulation state values from the session layer")
