# Runs inside the live Isaac Sim through the code-editor python server:
#   pixi run tour
# Flies a camera through the room along configs/scene.yaml: demo_tour, opening
# the door and the fridge on the way (the fridge starts closed: hinge joints
# at 0), captures every frame to
# <output>/frames and encodes <output>/tour.mp4 with ffmpeg. Every temporary
# change lives in the session layer and is removed afterwards. The capture reads
# the viewport texture and never steps the timeline.

import importlib
import os
import shutil
import subprocess
import sys

import omni.kit.app
import omni.kit.commands
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

if "project_root" not in dir():
    raise RuntimeError("pass --arg project_root=<path to bio_demo>")

ROOT = os.path.abspath(str(project_root))
sys.path.insert(0, os.path.join(ROOT, "src"))
for name in [m for m in sys.modules if m == "plate_task" or m.startswith("plate_task.")]:
    del sys.modules[name]
importlib.invalidate_caches()
from plate_task.core.config import load_config  # noqa: E402
from plate_task.scene.tour import camera_at, eased, frame_times  # noqa: E402

cfg = load_config(ROOT)
sc = cfg.scene
tour = sc.demo_tour
CAM = "/bio_demo_tour_cam"
LEAF = f"{sc.authoring.fixtures.prim_root}/door/leaf"
ROTATE = "xformOp:rotateZ"


def look_at(eye, target):
    m = Gf.Matrix4d(1.0)
    m.SetLookAt(Gf.Vec3d(*map(float, eye)), Gf.Vec3d(*map(float, target)), Gf.Vec3d(0, 0, 1))
    return m.GetInverse()


def world_rotation(p):
    m = Gf.Matrix4d(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
    return m.RemoveScaleShear().ExtractRotationQuat()


def closed_orient(stage, door_path):
    door = stage.GetPrimAtPath(door_path)
    joints = [UsdPhysics.RevoluteJoint(p) for p in door.GetChildren() if p.IsA(UsdPhysics.RevoluteJoint)
              and door.GetPath() in UsdPhysics.RevoluteJoint(p).GetBody1Rel().GetTargets()]
    if len(joints) != 1:
        raise RuntimeError(f"expected one hinge joint under {door_path}, found {len(joints)}")
    body = stage.GetPrimAtPath(joints[0].GetBody0Rel().GetTargets()[0])
    q_world = world_rotation(body) * Gf.Quatd(joints[0].GetLocalRot0Attr().Get())
    return Gf.Quatf((world_rotation(door.GetParent()).GetInverse() * q_world).GetNormalized())


async def settle(frames):
    app = omni.kit.app.get_app()
    for _ in range(frames):
        await app.next_update_async()


def remove_spec(layer, path):
    spec = layer.GetPrimAtPath(path)
    if not spec:
        return
    parent = spec.nameParent
    siblings = layer.rootPrims if parent is None or parent.path == Sdf.Path.absoluteRootPath else parent.nameChildren
    del siblings[spec.name]


async def main():
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

    if not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("stop the simulation before recording the tour")
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise RuntimeError("ffmpeg not found on PATH")
    stage = omni.usd.get_context().get_stage()
    session = stage.GetSessionLayer()
    viewport = get_active_viewport()
    previous_camera, previous_resolution = viewport.camera_path, viewport.resolution
    previous_target = stage.GetEditTarget()
    _, previous_mode = omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="stage")[1]
    out = cfg.path(tour.output)
    frames_dir = out / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)
    for old in frames_dir.glob("frame_*.png"):
        old.unlink()

    fridge = {f"{sc.fridge.prim}/{n}": Gf.Quatf(q[0], Gf.Vec3f(*q[1:])) for n, q in sc.fridge.open_door_orients.items()}
    closed = {p: closed_orient(stage, p) for p in fridge}
    touched = list(fridge) + [LEAF, CAM]
    try:
        stage.SetEditTarget(Usd.EditTarget(session))
        cam = UsdGeom.Camera.Define(stage, CAM)
        cam.CreateFocalLengthAttr(tour.focal_length_mm)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 60.0))
        cam_op = UsdGeom.Xformable(cam).AddTransformOp()
        leaf = UsdGeom.Xformable(stage.GetPrimAtPath(LEAF))
        leaf_rot = leaf.AddRotateZOp()
        viewport.camera_path = CAM
        viewport.resolution = tuple(tour.resolution_px)

        times = frame_times(tour)
        for i, t in enumerate(times):
            eye, target = camera_at(tour, t)
            cam_op.Set(look_at(eye, target))
            leaf_rot.Set(eased(tour.door_angle_deg, t, 0.0))
            f = eased(tour.fridge_open, t, 0.0)
            for path, q_open in fridge.items():
                stage.GetPrimAtPath(path).GetAttribute("xformOp:orient").Set(Gf.Slerp(f, closed[path], q_open))
            await settle(tour.warmup_frames if i == 0 else tour.settle_frames)
            await capture_viewport_to_file(viewport, str(frames_dir / f"frame_{i:05d}.png")).wait_for_result()
            if i % (tour.fps * 5) == 0:
                print(f"frame {i}/{len(times)} t={t:.1f} s")
    finally:
        viewport.camera_path = previous_camera
        viewport.resolution = previous_resolution
        for path in touched:
            remove_spec(session, path)
        stage.SetEditTarget(previous_target)
        omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode=previous_mode or "stage")

    await settle(10)
    video = out / "tour.mp4"
    subprocess.run([ffmpeg, "-y", "-loglevel", "error", "-framerate", str(tour.fps),
                    "-i", str(frames_dir / "frame_%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                    "-crf", "18", str(video)], check=True)
    print(f"saved {video} ({len(times)} frames, {len(times) / tour.fps:.1f} s)")


await main()
