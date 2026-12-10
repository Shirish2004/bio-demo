# Runs inside Isaac Sim (python server). Packages Scene/scene_with_robot.usd (with the
# generated sim_overrides layer) into one self-contained folder: a flattened scene, every
# texture/MDL it needs under assets/, and a physics fingerprint proving nothing changed.
#   isaacsim_send.py --file isaac/export_scene.py --arg out=<package dir>
# Progress and the result go to <out>/export_status.json (the collection is asynchronous).
import asyncio
import json
import os
import shutil
import sys
import time
import traceback
from pathlib import Path


import yaml
from pxr import Sdf, Usd, UsdPhysics, UsdUtils

if "project_root" not in dir() or "out" not in dir():
    raise RuntimeError("pass --arg project_root=<path to bio_demo> --arg out=<package dir>")
PROJECT = Path(str(project_root)).resolve()  # noqa: F821
TOOLS = PROJECT / "export" / "tools"
sys.path.insert(0, str(TOOLS))


def _load(name):
    import importlib.util
    spec = importlib.util.spec_from_file_location(name, TOOLS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


apply_params = _load("apply_params")

SOURCE = (PROJECT / "../../../Scene/scene_with_robot.usd").resolve()
OUT = Path(str(out)).resolve()  # noqa: F821
COLLECT = OUT.parent / f"{OUT.name}_collect"
USD_EXT = (".usd", ".usda", ".usdc", ".usdz")


def status(**kw):
    OUT.mkdir(parents=True, exist_ok=True)
    kw["time"] = time.strftime("%H:%M:%S")
    (OUT / "export_status.json").write_text(json.dumps(kw, indent=1))


def _val(prim, name):
    a = prim.GetAttribute(name)
    return float(a.Get()) if a and a.HasAuthoredValue() else None


def default_params(stage: Usd.Stage, controller_prim: str | None) -> dict:
    joints, bodies, materials = {}, {}, {}
    for prim in stage.TraverseAll():
        axis = "linear" if prim.IsA(UsdPhysics.PrismaticJoint) else "angular" if prim.IsA(UsdPhysics.RevoluteJoint) else None
        if axis and prim.HasAPI(UsdPhysics.DriveAPI, axis):
            name = prim.GetName() if prim.GetName() not in joints else str(prim.GetPath()).strip("/").replace("/", "_")
            joints[name] = {
                "prim": str(prim.GetPath()), "drive_axis": axis,
                "lower_limit": _val(prim, "physics:lowerLimit"), "upper_limit": _val(prim, "physics:upperLimit"),
                "newton_velocity_limit": _val(prim, "newton:velocityLimit"),
                "physx_max_joint_velocity": _val(prim, "physxJoint:maxJointVelocity"),
                "drive": {k: _val(prim, f"drive:{axis}:physics:{a}")
                          for k, a in (("stiffness", "stiffness"), ("damping", "damping"), ("max_force", "maxForce"))}}
        if prim.HasAPI(UsdPhysics.MassAPI) and prim.HasAPI(UsdPhysics.RigidBodyAPI) and _val(prim, "physics:mass"):
            bodies[prim.GetName()] = {"prim": str(prim.GetPath()), "mass_kg": _val(prim, "physics:mass")}
        if prim.HasAPI(UsdPhysics.MaterialAPI) and "/PhysicsMaterials/" in str(prim.GetPath()) and \
                str(prim.GetPath()).startswith("/World/PhysicsMaterials"):
            materials[prim.GetName()] = {"prim": str(prim.GetPath()),
                                         "static_friction": _val(prim, "physics:staticFriction"),
                                         "dynamic_friction": _val(prim, "physics:dynamicFriction"),
                                         "restitution": _val(prim, "physics:restitution")}
    out = {"joints": joints, "bodies": bodies, "materials": materials}
    if controller_prim:
        out["ros2_control"] = {"controller_manager_prim": controller_prim, "controller_config": "config/ros2_controllers.yaml"}
    return out


PARAMS_HEADER = "".join(line + "\n" for line in (
    '# Physical parameters of bio_demo_scene.usda. Edit, then run: python tools/apply_params.py',
    '# (writes params.usda, the strongest layer). Units are the USD ones: metres, kilograms,',
    "# degrees for revolute limits; drive stiffness/damping/max_force in the joint's drive units.",
    "# null = not authored in the scene (left to the physics engine's default).",
    '# physx_max_joint_velocity is the speed limit PhysX enforces (m/s or deg/s);',
    '# newton_velocity_limit is read by the Newton engine only.',
    "# Defaults are the exported scene's values: unchanged, validate.py reports 0 physics diffs.",
))


def absolutize(layer: Sdf.Layer) -> None:
    def fix(p: str) -> str:
        if not p or "://" in p or os.path.isabs(p) or not (p.startswith("./") or p.startswith("../") or "/" in p):
            return p
        return layer.ComputeAbsolutePath(p)
    UsdUtils.ModifyAssetPaths(layer, fix)


def _string_attrs(layer: Sdf.Layer, name: str) -> list:
    found = []
    def visit(path):
        if path.IsPropertyPath() and path.name == name:
            found.append(path)
    layer.Traverse(Sdf.Path.absoluteRootPath, visit)
    return found




async def run():
    try:
        from omni.kit.usd.collect import Collector
        import omni.timeline
        if not omni.timeline.get_timeline_interface().is_stopped():
            raise RuntimeError("stop the timeline first (pixi run stop): a playing scene writes physics state into its layers")
        # Package the scene as saved on disk: drop in-memory edits (simulation writebacks) on its layers.
        reloaded = []
        for layer in Sdf.Layer.GetLoadedLayers():
            if layer.dirty and not layer.anonymous and layer.realPath and os.path.isfile(layer.realPath):
                layer.Reload(force=True)
                reloaded.append(layer.realPath)
        status(step="collect", source=str(SOURCE), reloaded_from_disk=reloaded)
        shutil.rmtree(COLLECT, ignore_errors=True)
        ok, root_url = await Collector(str(SOURCE), str(COLLECT), usd_only=False, flat_collection=False).collect()
        if not ok:
            raise RuntimeError("collector failed")
        root = Path(root_url.replace("file:", "")).resolve()
        status(step="flatten", collected_root=str(root))
        stage = Usd.Stage.Open(str(root), Usd.Stage.LoadAll)
        for layer in stage.GetUsedLayers():
            if not layer.anonymous and str(COLLECT) in layer.realPath:
                absolutize(layer)
        stage = Usd.Stage.Open(str(root), Usd.Stage.LoadAll)
        flat = stage.Flatten(addSourceFileComment=False)

        assets = OUT / "assets"
        shutil.rmtree(assets, ignore_errors=True)
        copied, outside = 0, set()
        for f in COLLECT.rglob("*"):
            if f.is_file() and f.suffix.lower() not in USD_EXT and f.name not in (".collect.mapping.json",
                                                                                     "collect_mapping.json"):
                dst = assets / f.relative_to(COLLECT)
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(f, dst)
                copied += 1

        def relocate(p: str) -> str:
            if not p or "://" in p or not os.path.isabs(p):
                return p
            try:
                return "./assets/" + str(Path(p).resolve().relative_to(COLLECT))
            except ValueError:
                outside.add(p)
                return p
        UsdUtils.ModifyAssetPaths(flat, relocate)

        controller_prim = None
        (OUT / "config").mkdir(exist_ok=True)
        for spec_path in _string_attrs(flat, "inputs:controllerConfig"):
            attr = flat.GetAttributeAtPath(spec_path)
            if attr.default and os.path.isfile(attr.default):
                shutil.copy2(attr.default, OUT / "config" / "ros2_controllers.yaml")
                attr.default = "config/ros2_controllers.yaml"
                controller_prim = str(spec_path.GetPrimPath())
        scene = OUT / "scene_flat.usdc"
        flat.Export(str(scene))

        entry = Sdf.Layer.CreateNew(str(OUT / "bio_demo_scene.usda"))
        entry.subLayerPaths = ["./params.usda", "./scene_flat.usdc"]
        entry.defaultPrim = flat.defaultPrim or "World"
        entry.startTimeCode, entry.endTimeCode = flat.startTimeCode, flat.endTimeCode
        for key in ("metersPerUnit", "upAxis", "timeCodesPerSecond", "kilogramsPerUnit"):
            if flat.pseudoRoot.HasInfo(key):
                entry.pseudoRoot.SetInfo(key, flat.pseudoRoot.GetInfo(key))
        entry.Save()
        src_stage = Usd.Stage.Open(str(SOURCE), Usd.Stage.LoadAll)
        (OUT / "params.yaml").write_text(PARAMS_HEADER + yaml.safe_dump(default_params(src_stage, controller_prim),
                                                                        sort_keys=False, width=120))
        apply_params.main(OUT, portable=True)
        await verify(diffs_from_export=sorted(outside), copied=copied, scene_bytes=scene.stat().st_size)
    except Exception:
        status(step="error", error=traceback.format_exc())


async def verify(diffs_from_export=(), copied=None, scene_bytes=None):
    outside = list(diffs_from_export)
    try:
        tools = OUT / "tools"
        tools.mkdir(exist_ok=True)
        for t in ("fingerprint.py", "apply_params.py", "validate.py"):
            shutil.copy2(PROJECT / "export" / "tools" / t, tools / t)
        for f in ("README.md", "pixi.toml"):
            if (PROJECT / "export" / f).exists():
                shutil.copy2(PROJECT / "export" / f, OUT / f)

        status(step="packaged", next="pixi run export-validate (fingerprint, validation and checksums outside the simulator)",
               assets_copied=copied, paths_outside_package=sorted(outside), scene_bytes=(OUT / "scene_flat.usdc").stat().st_size)
    except Exception:
        status(step="error", error=traceback.format_exc())


status(step="scheduled")
asyncio.ensure_future(run())
