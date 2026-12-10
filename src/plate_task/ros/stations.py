from __future__ import annotations

import time

import numpy as np

from ..core.config import Config
from ..core.frames import Mat, m_to_mm, planar_T, translation_T
from ..core.logging import FAIL, START, TrialLogger
from ..core.types import StageResult, Status, gate_min
from ..nav.approach import parked_at, staging_pose
from ..nav.navigator import station_goal
from .io import RosRuntime
from .nav2_navigator import Nav2Navigator
from .sim_truth import casework_clearance
from .straight_approach import StraightApproach

STATIONS = ("slab", "hood")


def route_poses(via_m: list[list[float]], T_map_staging: Mat) -> list[Mat]:
    points = [np.asarray(v, dtype=float) for v in via_m] + [T_map_staging[:2, 3]]
    poses = [planar_T(float(a[0]), float(a[1]), float(np.arctan2(*(b - a)[::-1])))
             for a, b in zip(points[:-1], points[1:])]
    return poses + [T_map_staging]


def go_to_station(rt: RosRuntime, cfg: Config, name: str, log: TrialLogger, stop_shift_m: float = 0.0) -> bool:
    approach = StraightApproach(rt, cfg)
    T_map_base = rt.lookup(cfg.scene.frames.map, cfg.scene.frames.base_link, cfg.gates.nav.max_transform_age_s)
    if T_map_base is None:
        log.event("nav", "no base pose", symbol=FAIL)
        return False
    for other in STATIONS:
        station = getattr(cfg.scene.stations, other)
        T_station = station_goal(cfg.scene, other)
        if parked_at(T_station, T_map_base, station.staging_m, cfg.gates.approach):
            started = time.time()
            log.event("depart", f"backing out of {other} to its staging pose", symbol=START)
            result = approach.run(staging_pose(T_station, station.staging_m))
            log.stage("depart", result, started)
            if not result.ok:
                return False
    staging = staging_pose(station_goal(cfg.scene, name), getattr(cfg.scene.stations, name).staging_m)
    goal = station_goal(cfg.scene, name) @ translation_T([stop_shift_m, 0.0, 0.0])
    if cfg.modes.navigator == "nav2":
        nav = Nav2Navigator(rt, cfg)
        for T_goal in route_poses(getattr(cfg.scene.stations, name).via_m, staging):
            started = time.time()
            log.event("nav", f"goal sent: {name} route at {T_goal[:2, 3].round(3).tolist()}", symbol=START)
            result = nav.run(T_goal)
            log.stage("nav", result, started)
            if not result.ok:
                return False
    if cfg.modes.navigator == "waypoints":
        for x, y in getattr(cfg.scene.stations, name).via_m:
            here = rt.lookup(cfg.scene.frames.map, cfg.scene.frames.base_link, cfg.gates.nav.max_transform_age_s)
            via = planar_T(x, y, float(np.arctan2(y - here[1, 3], x - here[0, 3]))) if here is not None else None
            if via is None:
                return False
            started = time.time()
            log.event("route", f"via {[x, y]}", symbol=START)
            result = approach.realign(via)
            log.stage("route", result, started)
            if not result.ok:
                return False
    started = time.time()
    log.event("realign", f"at staging {staging[:2, 3].round(3).tolist()}", symbol=START)
    result = approach.realign(staging)
    log.stage("realign", result, started)
    if not result.ok:
        return False
    started = time.time()
    log.event("approach", f"to {goal[:2, 3].round(3).tolist()}", symbol=START)
    result = approach.run(goal)
    log.stage("approach", result, started)
    if not result.ok:
        return False
    return clearance_ok(cfg, name, log)


def clearance_ok(cfg: Config, name: str, log: TrialLogger) -> bool:
    started = time.time()
    c = casework_clearance(cfg)
    limit = cfg.gates.nav.min_casework_clearance_m
    if c is None:
        result = StageResult.abort("ground-truth clearance unavailable")
    else:
        result = StageResult.from_gates(
            [gate_min("station.casework_clearance", c.clearance_m, limit, "m")], on_fail=Status.ABORT,
            diagnostics={"station": name, "clearance_mm": m_to_mm(c.clearance_m), "nearest": c.nearest,
                         "footprint_half_m": c.footprint_half_m})
    log.stage("clearance", result, started)
    return result.ok
