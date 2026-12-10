# Runs inside the live Isaac Sim through the code-editor python server:
#   pixi run preview
# Renders the hood interior, the fridge with both doors open, and the plate,
# with stage lights, to outputs/preview/. Every temporary change (camera, door
# poses, lighting mode) lives in the session layer and is undone afterwards.
# The capture reads the viewport texture and never steps the timeline.

import os
import sys

import omni.kit.app
import omni.kit.commands
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom

if "project_root" not in dir():
    raise RuntimeError("pass --arg project_root=<path to bio_demo>")

ROOT = os.path.abspath(str(project_root))
sys.path.insert(0, os.path.join(ROOT, "src"))
for name in [m for m in sys.modules if m == "plate_task" or m.startswith("plate_task.")]:
    del sys.modules[name]
from plate_task.core.config import load_config  # noqa: E402

cfg = load_config(ROOT)
sc = cfg.scene
CAM = "/bio_demo_preview_cam"
OPEN_DOORS = {name: Gf.Quatf(q[0], Gf.Vec3f(*q[1:])) for name, q in sc.fridge.open_door_orients.items()}
VIEWS = {
    "hood_interior": ((2.20, -1.0835, 1.05), (2.90, -1.0835, 0.70), False),
    "fridge_open": ((1.25, 0.67, 1.15), (-0.05, 0.67, 0.90), True),
    "plate_near": ((0.30, -0.30, 1.02), (0.0, -0.296, 0.80), False),
    "plate_far": ((0.95, -0.55, 1.35), (0.0, -0.296, 0.80), False),
    "room_south": ((1.6, -0.6, 1.6), (1.6, -3.4, 0.6), False),
    "room_east": ((0.2, -0.2, 1.6), (3.0, -2.2, 0.4), False),
    "east_north": ((1.3, -0.6, 1.5), (3.0, 0.6, 0.8), False),
    "window_south": ((1.3, -1.2, 1.45), (1.3, -3.8, 1.55), False),
    "room_west": ((2.9, 0.4, 1.7), (-0.4, -1.6, 0.7), False),
    "ceiling": ((2.8, 1.6, 1.2), (0.6, -2.4, 2.6), False),
    "door_west": ((1.9, 0.6, 1.5), (-0.48, 1.6, 1.0), False),
    "north_ac": ((1.3, -0.6, 1.6), (1.3, 2.08, 1.9), False),
    "slab_cabinets": ((1.6, -1.6, 1.5), (-0.48, -1.6, 1.0), False),
    "under_bench": ((1.4, -1.9, 0.75), (0.4, -3.4, 0.2), False),
}
SELECTED = str(only).split(",") if "only" in dir() else list(VIEWS)


def look_at(eye, target):
    m = Gf.Matrix4d(1.0)
    m.SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
    return m.GetInverse()


async def settle(frames):
    app = omni.kit.app.get_app()
    for _ in range(frames):
        await app.next_update_async()


async def main():
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

    if not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("stop the simulation before previewing")
    stage = omni.usd.get_context().get_stage()
    session = stage.GetSessionLayer()
    viewport = get_active_viewport()
    previous_camera = viewport.camera_path
    previous_target = stage.GetEditTarget()
    mode, previous_mode = omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="stage")[1]
    out = cfg.path("outputs/preview")
    out.mkdir(parents=True, exist_ok=True)
    door_paths = [f"{sc.fridge.prim}/{name}" for name in OPEN_DOORS]
    try:
        stage.SetEditTarget(Usd.EditTarget(session))
        cam = UsdGeom.Camera.Define(stage, CAM)
        cam.CreateFocalLengthAttr(14.0)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 50.0))
        op = UsdGeom.Xformable(cam).AddTransformOp()
        viewport.camera_path = CAM
        for view in SELECTED:
            eye, target, doors_open = VIEWS[view]
            for path, (name, q) in zip(door_paths, OPEN_DOORS.items()):
                attr = stage.GetPrimAtPath(path).GetAttribute("xformOp:orient")
                if doors_open:
                    attr.Set(q)
                elif session.GetAttributeAtPath(attr.GetPath()):
                    attr.Clear()
            op.Set(look_at(eye, target))
            await settle(90)
            png = out / f"{view}.png"
            await capture_viewport_to_file(viewport, str(png)).wait_for_result()
            await settle(5)
            print(f"saved {png}")
    finally:
        viewport.camera_path = previous_camera
        for path in door_paths + [CAM]:
            spec = session.GetPrimAtPath(path)
            if spec:
                parent = spec.nameParent
                siblings = session.rootPrims if parent is None or parent.path == Sdf.Path.absoluteRootPath else parent.nameChildren
                del siblings[spec.name]
        stage.SetEditTarget(previous_target)
        omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode=previous_mode or "stage")


await main()
