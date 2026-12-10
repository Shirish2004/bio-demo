# Headless runs record through camera render products; the streaming viewport
# would be a fourth render product nobody watches.
from omni.kit.viewport.utility import get_active_viewport

vp = get_active_viewport()
if vp is None:
    print("no viewport")
else:
    vp.updates_enabled = False
    print(f"viewport updates enabled: {vp.updates_enabled}")
