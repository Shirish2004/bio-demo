# Enables or disables every camera render product (pass --arg enabled=0|1).
# Written to the session layer while stopped, so no render product is created
# at Play and Scene/sim_overrides.usda stays untouched.
import omni.timeline
import omni.usd
from pxr import Sdf, Usd

RENDER_PRODUCT = "isaacsim.core.nodes.IsaacCreateRenderProduct"

if "enabled" not in dir():
    raise RuntimeError("pass --arg enabled=0|1")
on = str(eval("enabled")) == "1"
if not omni.timeline.get_timeline_interface().is_stopped():
    raise RuntimeError("stop the simulation first")
stage = omni.usd.get_context().get_stage()
previous = stage.GetEditTarget()
stage.SetEditTarget(stage.GetSessionLayer())
try:
    nodes = [p for p in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies())
             if p.GetAttribute("node:type") and p.GetAttribute("node:type").Get() == RENDER_PRODUCT]
    for p in nodes:
        p.CreateAttribute("inputs:enabled", Sdf.ValueTypeNames.Bool).Set(on)
finally:
    stage.SetEditTarget(previous)
print(f"cameras {'on' if on else 'off'}: {[str(p.GetPath()) for p in nodes]}")
