"""Write params.usda (the strongest layer of bio_demo_scene.usda) from params.yaml.

    python tools/apply_params.py            # run from the package folder, after any edit
    python tools/apply_params.py --portable # without the machine-specific ros2_control path (for shipping)
Needs pxr (Isaac Sim's python, or `pip install usd-core`) and PyYAML.
Every value in params.yaml is written as an override; unset (null) values are left to the scene.
"""
from __future__ import annotations

import sys
from pathlib import Path

import yaml
from pxr import Sdf

PKG = Path(__file__).resolve().parent.parent

JOINT_ATTRS = {
    "lower_limit": ("physics:lowerLimit", Sdf.ValueTypeNames.Float),
    "upper_limit": ("physics:upperLimit", Sdf.ValueTypeNames.Float),
    "newton_velocity_limit": ("newton:velocityLimit", Sdf.ValueTypeNames.Float),
    "physx_max_joint_velocity": ("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float),
}
DRIVE_ATTRS = {"stiffness": "stiffness", "damping": "damping", "max_force": "maxForce"}
BODY_ATTRS = {"mass_kg": ("physics:mass", Sdf.ValueTypeNames.Float)}
MATERIAL_ATTRS = {
    "static_friction": ("physics:staticFriction", Sdf.ValueTypeNames.Float),
    "dynamic_friction": ("physics:dynamicFriction", Sdf.ValueTypeNames.Float),
    "restitution": ("physics:restitution", Sdf.ValueTypeNames.Float),
}


def over(layer: Sdf.Layer, path: str) -> Sdf.PrimSpec:
    return Sdf.CreatePrimInLayer(layer, Sdf.Path(path))


def put(spec: Sdf.PrimSpec, name: str, type_name, value) -> None:
    attr = spec.attributes.get(name) or Sdf.AttributeSpec(spec, name, type_name)
    attr.default = value


def build(params: dict, pkg: Path, portable: bool = False) -> Sdf.Layer:
    layer = Sdf.Layer.CreateAnonymous("params.usda")
    for name, j in (params.get("joints") or {}).items():
        spec = over(layer, j["prim"])
        for key, (attr, tn) in JOINT_ATTRS.items():
            if j.get(key) is not None:
                put(spec, attr, tn, float(j[key]))
        drive = j.get("drive") or {}
        for key, attr in DRIVE_ATTRS.items():
            if drive.get(key) is not None:
                put(spec, f"drive:{j['drive_axis']}:physics:{attr}", Sdf.ValueTypeNames.Float, float(drive[key]))
    for name, b in (params.get("bodies") or {}).items():
        spec = over(layer, b["prim"])
        for key, (attr, tn) in BODY_ATTRS.items():
            if b.get(key) is not None:
                put(spec, attr, tn, float(b[key]))
    for name, m in (params.get("materials") or {}).items():
        spec = over(layer, m["prim"])
        for key, (attr, tn) in MATERIAL_ATTRS.items():
            if m.get(key) is not None:
                put(spec, attr, tn, float(m[key]))
    ros = params.get("ros2_control") or {}
    if not portable and ros.get("controller_config") and ros.get("controller_manager_prim"):
        cfg = (pkg / ros["controller_config"]).resolve()
        put(over(layer, ros["controller_manager_prim"]), "inputs:controllerConfig", Sdf.ValueTypeNames.String, str(cfg))
    return layer


def main(pkg: Path = PKG, portable: bool = False) -> int:
    params = yaml.safe_load((pkg / "params.yaml").read_text())
    text = build(params, pkg, portable).ExportToString()
    (pkg / "params.usda").write_text(text.replace("#sdf 1.4.32", "#usda 1.0", 1) if text.startswith("#sdf") else text)
    print(f"wrote {pkg / 'params.usda'}")
    return 0


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--portable"]
    sys.exit(main(Path(args[0]).resolve() if args else PKG, "--portable" in sys.argv[1:]))
