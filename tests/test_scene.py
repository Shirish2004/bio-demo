import dataclasses
from pathlib import Path

import numpy as np
import pytest

from plate_task.core import frames as F
from plate_task.core.config import load_config
from plate_task.core.types import Status
from plate_task.scene.checks import config_vs_usd, surface_height
from plate_task.scene.usd_reader import Box, MeasuredScene, PlateGeometry, TagPose, oriented_plate

ROOT = Path(__file__).resolve().parents[1]
CFG = load_config(ROOT)


def measured_from_config(cfg=CFG):
    s = cfg.scene
    return MeasuredScene(
        meters_per_unit=1.0,
        slab=Box(s.slab.x_range_m, s.slab.y_range_m, (0.76, s.slab.height_m)),
        hood_chamber=Box(s.hood.chamber_x_range_m, s.hood.chamber_y_range_m,
                         (s.hood.base_height_m, s.hood.chamber_top_m)),
        plate=PlateGeometry(s.plate.length_m, s.plate.width_m, s.plate.height_m,
                            F.planar_T(0.0, -0.3, np.pi / 2, s.slab.height_m)),
        tags={i: TagPose(t.size_m, t.position_m, t.normal) for i, t in s.tags.map.items()},
    )


def test_oriented_plate_recovers_dims_and_pose():
    yaw = 0.4
    R = F.Rz(yaw)
    axes = np.stack([R @ [0.0, 0.0855, 0.0], R @ [0.1278, 0.0, 0.0], [0.0, 0.0, 0.016]])
    centre_bottom = np.array([1.0, -0.3, 0.8])
    min_corner = centre_bottom - 0.5 * (axes[0] + axes[1])
    p = oriented_plate(axes, min_corner)
    assert (p.length_m, p.width_m, p.height_m) == pytest.approx((0.1278, 0.0855, 0.016))
    np.testing.assert_allclose(p.T_map_plate[:3, 3], centre_bottom, atol=1e-12)
    assert F.wrap_angle(F.yaw_of(p.T_map_plate) - yaw) == pytest.approx(0.0, abs=1e-12)


def test_oriented_plate_handles_mesh_with_y_up_and_flipped_axis():
    axes = np.stack([[0.1278, 0.0, 0.0], [0.0, 0.0, -0.016], [0.0, 0.0855, 0.0]])
    min_corner = np.array([-0.0639, -0.04275, 0.816])
    p = oriented_plate(axes, min_corner)
    np.testing.assert_allclose(p.T_map_plate[:3, 3], [0.0, 0.0, 0.8], atol=1e-12)
    assert p.height_m == pytest.approx(0.016)


def test_measured_scene_dict_round_trip():
    m = measured_from_config()
    back = MeasuredScene.from_dict(m.to_dict())
    assert back.slab == m.slab and back.tags == m.tags
    np.testing.assert_allclose(back.plate.T_map_plate, m.plate.T_map_plate)


def test_config_matches_consistent_scene():
    result = config_vs_usd(CFG, measured_from_config())
    assert result.status is Status.OK, result.reason
    assert all(g["passed"] for g in result.diagnostics["gates"])


def test_config_mismatch_names_the_gate():
    m = measured_from_config()
    m = dataclasses.replace(m, slab=dataclasses.replace(m.slab, z_m=(0.76, 0.82)))
    result = config_vs_usd(CFG, m)
    assert result.status is Status.ABORT
    assert "slab.height" in result.reason
    assert "hood" not in result.reason


def test_plate_scale_error_is_caught():
    m = measured_from_config()
    m = dataclasses.replace(m, plate=dataclasses.replace(m.plate, width_m=0.094))
    assert "plate.width" in config_vs_usd(CFG, m).reason


def test_missing_tag_and_units_abort():
    m = measured_from_config()
    tags = dict(m.tags)
    del tags[CFG.scene.tags.hood_id]
    result = config_vs_usd(CFG, dataclasses.replace(m, tags=tags))
    assert result.status is Status.ABORT and "missing" in result.reason
    assert config_vs_usd(CFG, dataclasses.replace(m, meters_per_unit=0.01)).status is Status.ABORT


def surface(height, n, noise=0.002, seed=3):
    r = np.random.default_rng(seed)
    xy = r.uniform(-0.2, 0.2, (n, 2))
    return np.column_stack([xy, height + r.normal(0, noise, n)])


def test_surface_height_gate():
    g = CFG.gates.scene
    ok = surface_height("hood", 0.618, surface(0.620, 500), g)
    assert ok.status is Status.OK and ok.data == pytest.approx(0.620, abs=1e-3)
    off = surface_height("hood", 0.618, surface(0.618 + 2 * g.height_tolerance_m, 500), g)
    assert off.status is Status.ABORT and "hood.height_error" in off.reason
    sparse = surface_height("hood", 0.618, surface(0.618, g.min_surface_points - 1), g)
    assert sparse.status is Status.RETRY


def test_surface_height_ignores_invalid_depth():
    pts = surface(0.8, 400)
    pts[:150] = np.nan
    result = surface_height("slab", 0.8, pts, CFG.gates.scene)
    assert result.ok and result.diagnostics["measured_height_m"] == pytest.approx(0.8, abs=1e-3)


def test_read_scene_from_synthetic_stage():
    pxr = pytest.importorskip("pxr")
    from pxr import Gf, Usd, UsdGeom

    from plate_task.scene.usd_reader import read_scene

    s = CFG.scene
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    def cube(path, lo, hi):
        UsdGeom.Xform.Define(stage, path.rsplit("/", 1)[0])
        c = UsdGeom.Cube.Define(stage, path)
        c.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(c)
        xf.AddTranslateOp().Set(Gf.Vec3d(*((np.add(lo, hi)) / 2)))
        xf.AddScaleOp().Set(Gf.Vec3d(*np.subtract(hi, lo)))

    for p in (s.slab.prim, s.hood.chamber_prim, s.plate.mesh_prim):
        for i in range(2, p.count("/")):
            UsdGeom.Xform.Define(stage, "/".join(p.split("/")[:i + 1]))
    cube(s.slab.prim, (s.slab.x_range_m[0], s.slab.y_range_m[0], 0.76),
         (s.slab.x_range_m[1], s.slab.y_range_m[1], s.slab.height_m))
    cube(s.hood.chamber_prim, (s.hood.chamber_x_range_m[0], s.hood.chamber_y_range_m[0], s.hood.base_height_m),
         (s.hood.chamber_x_range_m[1], s.hood.chamber_y_range_m[1], s.hood.chamber_top_m))
    L, W, H = s.plate.length_m, s.plate.width_m, s.plate.height_m
    cube(s.plate.mesh_prim, (-W / 2, -0.3 - L / 2, 0.8), (W / 2, -0.3 + L / 2, 0.8 + H))
    for tag_id, t in s.tags.map.items():
        x = UsdGeom.Xform.Define(stage, f"{s.tags.prim_root}/tag_{tag_id}")
        x.GetPrim().SetCustomDataByKey("apriltag", {"id": tag_id, "size_m": t.size_m})
        z = Gf.Vec3d(*t.normal)
        y = Gf.Vec3d(0, 0, 1)
        m = Gf.Matrix4d(1.0)
        for row, v in enumerate((Gf.Cross(y, z), y, z)):
            m.SetRow(row, Gf.Vec4d(v[0], v[1], v[2], 0))
        m.SetRow(3, Gf.Vec4d(*t.position_m, 1))
        x.AddTransformOp().Set(m)

    measured = read_scene(stage, s)
    assert pxr is not None
    result = config_vs_usd(CFG, measured)
    assert result.ok, result.reason
    np.testing.assert_allclose(measured.plate.T_map_plate[:3, 3], [0.0, -0.3, 0.8], atol=1e-9)
    np.testing.assert_allclose(measured.tags[s.tags.hood_id].normal, s.tags.map[s.tags.hood_id].normal, atol=1e-9)


def test_tile_maps_are_seamless_and_in_range():
    from plate_task.scene.textures import tile_maps

    for spec in CFG.scene.authoring.look.textures.values():
        small = dataclasses.replace(spec, px_per_tile=512)
        maps = tile_maps(small)
        n = small.tiles * small.px_per_tile
        assert maps.albedo_srgb.shape == (n, n, 3)
        assert 0.0 <= maps.albedo_srgb.min() and maps.albedo_srgb.max() <= 1.0
        assert 0.0 <= maps.roughness.min() and maps.roughness.max() <= 1.0
        assert np.allclose(np.linalg.norm(maps.normal, axis=-1), 1.0)
        assert np.allclose(maps.roughness[0], maps.roughness[-1], atol=0.1)
        assert maps.roughness[0, 0] == pytest.approx(small.grout_roughness, abs=0.05)
        centre = small.px_per_tile // 2
        assert maps.roughness[centre, centre] == pytest.approx(small.tile_roughness, abs=0.15)


def test_tour_passes_through_keys_and_eases_tracks():
    from plate_task.scene.tour import camera_at, eased, frame_times

    tour = CFG.scene.demo_tour
    for key in tour.keys:
        eye, target = camera_at(tour, key.t_s)
        assert np.allclose(eye, key.eye_m) and np.allclose(target, key.target_m)
    times = frame_times(tour)
    assert times[0] == tour.keys[0].t_s and times[-1] == pytest.approx(tour.keys[-1].t_s)
    track = ((0.0, 0.0), (2.0, -90.0))
    assert eased(track, -1.0, 5.0) == 0.0 and eased(track, 3.0, 5.0) == -90.0
    assert eased(track, 1.0, 5.0) == pytest.approx(-45.0)
    assert eased((), 1.0, 5.0) == 5.0
