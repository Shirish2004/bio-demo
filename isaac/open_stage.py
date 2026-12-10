# Opens configs/scene.yaml usd.scene in the running Kit app (used by the headless
# launch, which has no File > Open). Run through isaacsim_send.py with
# --arg project_root=<bio_demo>.
import os
import sys

import omni.kit.app
import omni.usd

if "project_root" not in dir():
    raise RuntimeError("pass --arg project_root=<path to bio_demo>")
ROOT = os.path.abspath(str(project_root))  # noqa: F821
sys.path.insert(0, os.path.join(ROOT, "src"))
for _m in [m for m in sys.modules if m.split(".")[0] == "plate_task"]:
    del sys.modules[_m]
from plate_task.core.config import load_config  # noqa: E402

STARTUP_FRAMES = 6000
ROS_BRIDGE = "isaacsim.ros2.bridge"

cfg = load_config(ROOT)
path = str(cfg.path(cfg.scene.usd.scene))
ctx = omni.usd.get_context()
app = omni.kit.app.get_app()
ext = app.get_extension_manager()
# The stage's ROS graph nodes only resolve if the bridge is loaded before the stage opens.
for _ in range(STARTUP_FRAMES):
    if ext.is_extension_enabled(ROS_BRIDGE):
        break
    await app.next_update_async()  # noqa: F704
else:
    raise RuntimeError(f"{ROS_BRIDGE} is not enabled")
current = ctx.get_stage_url() if ctx.get_stage() else ""
reload_stage = "reload" in dir() and str(eval("reload")) == "1"
if not reload_stage and os.path.abspath(current.replace("file:", "")) == os.path.abspath(path):
    print(f"already open: {path}")
else:
    for _ in range(STARTUP_FRAMES):
        if ctx.can_open_stage():
            break
        await app.next_update_async()  # noqa: F704
    ok, err = await ctx.open_stage_async(path)  # noqa: F704
    if not ok:
        raise RuntimeError(f"open_stage failed: {err}")
    print(f"opened {path}")
