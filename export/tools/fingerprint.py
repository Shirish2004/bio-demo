"""Physics fingerprint of a USD stage: every property that affects simulation.

Usable with any pxr (Isaac Sim, or `pip install usd-core`); only core USD is needed.
    python fingerprint.py <stage.usd> [out.json]
"""
from __future__ import annotations

import hashlib
import json
import math
import sys

from pxr import Gf, Sdf, Usd, UsdGeom

PHYSICS_NAMESPACES = ("physics:", "physx", "drive:", "newton:", "mjc:", "isaac")
PHYSICS_SCHEMA_HINTS = ("Physics", "Physx", "Newton", "Articulation", "Joint", "Collision", "Mass", "RigidBody",
                        "Drive", "Limit", "Material")
GEOMETRY_ATTRS = ("points", "faceVertexIndices", "faceVertexCounts", "size", "radius", "height", "axis", "extent",
                  "orientation", "doubleSided")
DIGITS = 6


def _plain(v):
    if isinstance(v, float):
        return None if math.isnan(v) else round(v, DIGITS)
    if isinstance(v, (bool, int, str)) or v is None:
        return v
    if isinstance(v, Sdf.AssetPath):
        return v.path
    if isinstance(v, (Gf.Quatf, Gf.Quatd, Gf.Quath)):
        return [round(v.GetReal(), DIGITS)] + [round(x, DIGITS) for x in v.GetImaginary()]
    if isinstance(v, (Gf.Matrix4d, Gf.Matrix4f, Gf.Matrix3d, Gf.Matrix3f)):
        return [[round(x, DIGITS) for x in row] for row in v]
    if hasattr(v, "__len__") and not isinstance(v, (str, bytes)):
        items = [_plain(x) for x in v]
        if len(items) > 64:
            return {"n": len(items), "sha1": hashlib.sha1(json.dumps(items).encode()).hexdigest()}
        return items
    return str(v)


def _is_physics_prim(prim: Usd.Prim) -> bool:
    if any(h in prim.GetTypeName() for h in PHYSICS_SCHEMA_HINTS):
        return True
    return any(any(h in s for h in PHYSICS_SCHEMA_HINTS) for s in prim.GetAppliedSchemas())


def fingerprint(stage: Usd.Stage) -> dict:
    out: dict[str, dict] = {}
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    # What the simulator sees: defined, non-abstract prims, including the contents of instances
    # (flattening stores instance prototypes as undefined `over` prims, which are skipped).
    predicate = Usd.TraverseInstanceProxies(Usd.PrimIsActive & Usd.PrimIsDefined & ~Usd.PrimIsAbstract)
    for prim in stage.Traverse(predicate):
        physics = _is_physics_prim(prim)
        props = {}
        for attr in prim.GetAttributes():
            name = attr.GetName()
            if name.startswith(PHYSICS_NAMESPACES) or (physics and name in GEOMETRY_ATTRS):
                if attr.HasAuthoredValue() or attr.HasFallbackValue():
                    props[name] = _plain(attr.Get())
        for rel in prim.GetRelationships():
            name = rel.GetName()
            if name.startswith(PHYSICS_NAMESPACES) or name.startswith("material:binding:physics"):
                props[name] = [str(t) for t in rel.GetTargets()]
        if not props and not physics:
            continue
        entry = {"type": prim.GetTypeName(), "schemas": sorted(prim.GetAppliedSchemas()), "props": props}
        if prim.IsA(UsdGeom.Xformable) and physics:
            entry["world"] = _plain(cache.GetLocalToWorldTransform(prim))
        out[str(prim.GetPath())] = entry
    return out


def compare(a: dict, b: dict, tol: float = 1e-5) -> list[str]:
    diffs = []
    for path in sorted(set(a) | set(b)):
        if path not in a or path not in b:
            diffs.append(f"{path}: only in {'source' if path in a else 'package'}")
            continue
        _cmp(a[path], b[path], path, tol, diffs)
    return diffs


def _cmp(x, y, where, tol, diffs):
    if isinstance(x, dict) and isinstance(y, dict):
        for k in sorted(set(x) | set(y)):
            if k not in x or k not in y:
                diffs.append(f"{where}.{k}: only in {'source' if k in x else 'package'}")
            else:
                _cmp(x[k], y[k], f"{where}.{k}", tol, diffs)
    elif isinstance(x, list) and isinstance(y, list) and len(x) == len(y):
        for i, (p, q) in enumerate(zip(x, y)):
            _cmp(p, q, f"{where}[{i}]", tol, diffs)
    elif isinstance(x, float) and isinstance(y, (int, float)) or isinstance(y, float) and isinstance(x, (int, float)):
        if abs(x - y) > tol * max(1.0, abs(x)):
            diffs.append(f"{where}: {x} != {y}")
    elif x != y:
        diffs.append(f"{where}: {x!r} != {y!r}")


if __name__ == "__main__":
    stage = Usd.Stage.Open(sys.argv[1], Usd.Stage.LoadAll)
    fp = fingerprint(stage)
    text = json.dumps(fp, indent=1, sort_keys=True)
    if len(sys.argv) > 2:
        open(sys.argv[2], "w").write(text)
    print(f"{len(fp)} physics prims")
