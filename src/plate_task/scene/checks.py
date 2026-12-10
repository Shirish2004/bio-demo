from __future__ import annotations

import numpy as np
from numpy.typing import ArrayLike

from ..core.config import Config, SceneGates
from ..core.types import GateCheck, StageResult, Status, gate_max, gate_min
from .usd_reader import MeasuredScene

METERS_PER_UNIT = 1.0


def _diff(name: str, config_value: float, measured_value: float, tol: float) -> GateCheck:
    return gate_max(name, abs(config_value - measured_value), tol, "m")


def config_vs_usd(cfg: Config, measured: MeasuredScene) -> StageResult[MeasuredScene]:
    s, tol = cfg.scene, cfg.gates.scene.config_vs_usd_tolerance_m
    if measured.meters_per_unit != METERS_PER_UNIT:
        return StageResult.abort(f"stage metersPerUnit is {measured.meters_per_unit}, expected 1.0")
    m = measured
    checks = [
        _diff("slab.height", s.slab.height_m, m.slab.z_m[1], tol),
        _diff("slab.x_min", s.slab.x_range_m[0], m.slab.x_m[0], tol),
        _diff("slab.x_max", s.slab.x_range_m[1], m.slab.x_m[1], tol),
        _diff("slab.y_min", s.slab.y_range_m[0], m.slab.y_m[0], tol),
        _diff("slab.y_max", s.slab.y_range_m[1], m.slab.y_m[1], tol),
        _diff("hood.base_height", s.hood.base_height_m, m.hood_chamber.z_m[0], tol),
        _diff("hood.chamber_top", s.hood.chamber_top_m, m.hood_chamber.z_m[1], tol),
        _diff("hood.chamber_x_min", s.hood.chamber_x_range_m[0], m.hood_chamber.x_m[0], tol),
        _diff("hood.chamber_x_max", s.hood.chamber_x_range_m[1], m.hood_chamber.x_m[1], tol),
        _diff("hood.chamber_y_min", s.hood.chamber_y_range_m[0], m.hood_chamber.y_m[0], tol),
        _diff("hood.chamber_y_max", s.hood.chamber_y_range_m[1], m.hood_chamber.y_m[1], tol),
        _diff("plate.length", s.plate.length_m, m.plate.length_m, tol),
        _diff("plate.width", s.plate.width_m, m.plate.width_m, tol),
        _diff("plate.height", s.plate.height_m, m.plate.height_m, tol),
    ]
    missing = sorted(set(s.tags.map) - set(m.tags))
    if missing:
        return StageResult.abort(f"tags missing from the stage: {missing}", m,
                                 {"gates": [c.as_dict() for c in checks]})
    tag_tol = cfg.gates.scene.tag_position_tolerance_m
    for tag_id, tag in s.tags.map.items():
        err = float(np.linalg.norm(np.subtract(tag.position_m, m.tags[tag_id].position_m)))
        checks.append(gate_max(f"tag_{tag_id}.position", err, tag_tol, "m"))
        checks.append(_diff(f"tag_{tag_id}.size", tag.size_m, m.tags[tag_id].size_m, tol))
    return StageResult.from_gates(checks, m)


def surface_height(name: str, expected_m: float, points_map: ArrayLike,
                   gates: SceneGates) -> StageResult[float]:
    pts = np.asarray(points_map, dtype=float).reshape(-1, 3)
    pts = pts[np.isfinite(pts).all(axis=1)]
    count = gate_min(f"{name}.surface_points", float(len(pts)), float(gates.min_surface_points), "")
    if not count.passed:
        return StageResult.from_gates([count], on_fail=Status.RETRY)
    measured = float(np.median(pts[:, 2]))
    checks = [count, gate_max(f"{name}.height_error", abs(measured - expected_m), gates.height_tolerance_m, "m")]
    return StageResult.from_gates(checks, measured, diagnostics={"measured_height_m": measured,
                                                                 "expected_height_m": expected_m})
