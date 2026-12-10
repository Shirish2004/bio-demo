"""Check the package opens anywhere with its physics intact.

    python tools/validate.py            # from the package folder; exit code 0 = OK
Needs pxr (Isaac Sim's python, or `pip install usd-core`).
"""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path

from pxr import Sdf, Usd, UsdUtils

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fingerprint as fp  # noqa: E402

PKG = Path(__file__).resolve().parent.parent
REQUIRED_PRIMS = ("/World", "/World/scout_mini_piper", "/World/scene_1/well_plate", "/World/scene_1/hood_2")
CORE_MDL_DIRS = ("/mdl/core/",)
CORE_MDL = ("OmniPBR.mdl", "OmniGlass.mdl", "OmniSurface.mdl", "OmniSurfaceLite.mdl", "OmniEmissive.mdl",
            "OmniPBR_ClearCoat.mdl", "OmniHair.mdl", "OmniSurfaceBase.mdl", "UsdPreviewSurface", "gltf/pbr.mdl")


def inside(path: str, pkg: Path) -> bool:
    try:
        Path(path).resolve().relative_to(pkg)
        return True
    except ValueError:
        return False


def main(pkg: Path = PKG) -> int:
    entry = pkg / "bio_demo_scene.usda"
    problems: list[str] = []
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(entry)))
    for layer in layers:
        if not inside(layer.realPath, pkg):
            problems.append(f"layer outside the package: {layer.realPath}")
    for a in assets:
        if not inside(a, pkg) and not any(d in a.replace(os.sep, "/") for d in CORE_MDL_DIRS):
            problems.append(f"asset outside the package: {a}")
    for u in unresolved:
        if os.path.basename(u) not in CORE_MDL and u.replace(os.sep, "/") not in CORE_MDL:
            problems.append(f"unresolved asset: {u}")

    stage = Usd.Stage.Open(str(entry), Usd.Stage.LoadAll)
    predicate = Usd.TraverseInstanceProxies(Usd.PrimIsActive & Usd.PrimIsDefined & ~Usd.PrimIsAbstract)
    for p in REQUIRED_PRIMS:
        if not stage.GetPrimAtPath(p):
            problems.append(f"missing prim {p}")
    for prim in stage.Traverse(predicate):
        for attr in prim.GetAttributes():
            tn = attr.GetTypeName()
            if tn not in (Sdf.ValueTypeNames.String, Sdf.ValueTypeNames.Asset) or not attr.HasAuthoredValue():
                continue
            v = attr.Get()
            s = v.path if isinstance(v, Sdf.AssetPath) else v
            # File paths only (ROS topics and prim paths have no extension).
            if isinstance(s, str) and (s.startswith("/") or s[1:3] == ":\\") and os.path.splitext(s)[1] \
                    and not inside(s, pkg) and not any(d in s for d in CORE_MDL_DIRS):
                problems.append(f"machine-specific path {prim.GetPath()}.{attr.GetName()} = {s}")

    recorded = json.loads((pkg / "physics_fingerprint.json").read_text())
    diffs = fp.compare(recorded, fp.fingerprint(stage))
    print(f"layers {len(layers)}, assets {len(assets)}, physics prims {len(recorded)}, physics diffs {len(diffs)}")
    for d in diffs[:50]:
        print("  physics:", d)
    for p in problems[:50]:
        print("  problem:", p)
    if diffs:
        print("physics differs from the export (expected only if params.yaml was edited)")
    print("OK" if not problems and not diffs else "FAILED")
    return 0 if not problems and not diffs else 1


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else PKG))
