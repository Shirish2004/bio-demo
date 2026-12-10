# Runs inside the live Isaac Sim through the code-editor python server:
#   pixi run check-scene
# Measures the slab, hood chamber, plate and tags from the stage and gates them
# against configs/. Writes outputs/scene/measured.json and check.json.

import json
import os
import sys

import omni.usd

if "project_root" not in dir():
    raise RuntimeError("pass --arg project_root=<path to bio_demo>")

ROOT = os.path.abspath(str(project_root))
sys.path.insert(0, os.path.join(ROOT, "src"))
for name in [m for m in sys.modules if m == "plate_task" or m.startswith("plate_task.")]:
    del sys.modules[name]
from plate_task.core.config import load_config  # noqa: E402
from plate_task.core.logging import to_jsonable  # noqa: E402
from plate_task.scene.checks import config_vs_usd  # noqa: E402
from plate_task.scene.usd_reader import read_scene  # noqa: E402

cfg = load_config(ROOT)
measured = read_scene(omni.usd.get_context().get_stage(), cfg.scene)
result = config_vs_usd(cfg, measured)

out = cfg.path("outputs/scene")
out.mkdir(parents=True, exist_ok=True)
(out / "measured.json").write_text(json.dumps(measured.to_dict(), indent=2))
(out / "check.json").write_text(json.dumps(to_jsonable(
    {"status": result.status, "reason": result.reason, "diagnostics": result.diagnostics}), indent=2))
for g in result.diagnostics.get("gates", []):
    print(f"{'✓' if g['passed'] else '✗'} {g['name']}: {g['value'] * 1000:.2f} mm (limit {g['limit'] * 1000:.1f} mm)")
print(f"{result.status.value}: {result.reason}")
