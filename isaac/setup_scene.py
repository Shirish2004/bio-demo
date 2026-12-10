# Runs inside the live Isaac Sim through the code-editor python server:
#   pixi run scene-setup
# Rebuilds Scene/sim_overrides.usda from configs/scene.yaml. Everything else in
# that layer is discarded, so it never carries simulation state. The source
# scene files are not modified. Idempotent.

import math
import os
import sys

import numpy as np
import omni.graph.core as og
import omni.timeline
import omni.usd
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

if "project_root" not in dir():
    raise RuntimeError("pass --arg project_root=<path to bio_demo>")

ROOT = os.path.abspath(str(project_root))
sys.path.insert(0, os.path.join(ROOT, "src"))
for name in [m for m in sys.modules if m == "plate_task" or m.startswith("plate_task.")]:
    del sys.modules[name]
from plate_task.core.config import load_config  # noqa: E402
from plate_task.nav.navigator import station_goal  # noqa: E402

cfg = load_config(ROOT)
sc = cfg.scene
au = sc.authoring

CONTROL_MANAGER = "Graphs/joint_controller/ros2_control_manager"
ODOM_TO_ROBOT = "Graphs/odom_publisher/TFOdom2Robot"
WORLD_TO_ODOM = "Graphs/odom_publisher/TFWorld2Odom"
ROBOT_BASE = "Geometry/base_link"
PHYSICS_VARIANT_SET = "Physics"
PHYSX_VARIANT_SET, PHYSX_ENABLED, PHYSX_DISABLED = "PhysX", "Enabled", "Disabled"

timeline = omni.timeline.get_timeline_interface()
if not timeline.is_stopped():
    timeline.stop()

stage = omni.usd.get_context().get_stage()
ovr_path = str(cfg.path(sc.usd.overrides))
ovr = Sdf.Layer.FindOrOpen(ovr_path)
if ovr is None:
    raise RuntimeError(f"{ovr_path} is missing")
if ovr not in stage.GetLayerStack(includeSessionLayers=False):
    raise RuntimeError(f"{ovr_path} is not a sublayer of the open stage")
layer_dir = os.path.dirname(ovr.realPath)
keep = Sdf.Path(au.graphs_root)


LIFT_SLEEVE = "sleeve"

def prune(spec):
    if spec.path == keep:
        return
    if keep.HasPrefix(spec.path):
        for prop in list(spec.properties):
            spec.RemoveProperty(prop)
        for child in list(spec.nameChildren):
            prune(child)
        return
    siblings = spec.nameParent.nameChildren if spec.nameParent else ovr.rootPrims
    del siblings[spec.name]


with Sdf.ChangeBlock():
    for spec in list(ovr.rootPrims):
        prune(spec)

previous_target = stage.GetEditTarget()
stage.SetEditTarget(Usd.EditTarget(ovr))


def prim(path):
    p = stage.GetPrimAtPath(path)
    if not p or not p.IsValid():
        raise RuntimeError(f"prim {path} not found")
    return p


def world_anchor(joint_path, body_path):
    W = Gf.Matrix4d(UsdGeom.Xformable(prim(body_path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
    W = W.RemoveScaleShear()
    joint = UsdPhysics.FixedJoint.Define(stage, joint_path)
    joint.CreateBody1Rel().SetTargets([Sdf.Path(body_path)])
    joint.CreateLocalPos0Attr(Gf.Vec3f(W.ExtractTranslation()))
    joint.CreateLocalRot0Attr(Gf.Quatf(W.ExtractRotationQuat()))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))


def anchor_existing(joint_path, body_path):
    W = Gf.Matrix4d(UsdGeom.Xformable(prim(body_path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
    W = W.RemoveScaleShear()
    joint = UsdPhysics.FixedJoint(prim(joint_path))
    joint.CreateLocalPos0Attr(Gf.Vec3f(W.ExtractTranslation()))
    joint.CreateLocalRot0Attr(Gf.Quatf(W.ExtractRotationQuat()))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))


def drives():
    found = set()
    for root in (sc.usd.scene_root, sc.usd.robot_root):
        for p in Usd.PrimRange(prim(root)):
            spec = au.drives.get(p.GetName())
            if spec is None or not p.IsA(UsdPhysics.Joint):
                continue
            d = UsdPhysics.DriveAPI.Apply(p, spec.kind)
            d.CreateTypeAttr("force")
            d.CreateStiffnessAttr(spec.stiffness)
            d.CreateDampingAttr(spec.damping)
            d.CreateMaxForceAttr(spec.max_force)
            if not d.GetTargetPositionAttr().HasAuthoredValue():
                d.CreateTargetPositionAttr(0.0)
            found.add(p.GetName())
    missing = set(au.drives) - found
    if missing:
        raise RuntimeError(f"joints not found for drives: {sorted(missing)}")


def lights():
    UsdGeom.Xform.Define(stage, au.lights.prim_root)
    for group, specs in (("hood", au.lights.hood), ("fridge", au.lights.fridge)):
        UsdGeom.Xform.Define(stage, f"{au.lights.prim_root}/{group}")
        for name, s in specs.items():
            light = UsdLux.RectLight.Define(stage, f"{au.lights.prim_root}/{group}/{name}")
            light.CreateWidthAttr(s.width_m)
            light.CreateHeightAttr(s.height_m)
            light.CreateIntensityAttr(s.intensity)
            light.CreateEnableColorTemperatureAttr(True)
            light.CreateColorTemperatureAttr(s.kelvin)
            xf = UsdGeom.Xformable(light)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*s.position_m))
            xf.AddRotateXYZOp().Set(Gf.Vec3f(*s.rotate_xyz_deg))
    for path in au.lights.hide:
        UsdGeom.Imageable(prim(path)).MakeInvisible()


def mdl_shader(path, mdl):
    shader = UsdShade.Shader.Define(stage, path)
    shader.SetSourceAsset(Sdf.AssetPath(mdl), "mdl")
    shader.SetSourceAssetSubIdentifier(os.path.splitext(mdl)[0], "mdl")
    return shader


def finish_material(material, shader):
    out = shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    material.CreateSurfaceOutput("mdl").ConnectToSource(out)
    material.CreateVolumeOutput("mdl").ConnectToSource(out)
    material.CreateDisplacementOutput("mdl").ConnectToSource(out)


def texture_asset(name):
    path = cfg.path(f"{au.look.textures_dir}/{name}")
    if not path.is_file():
        raise RuntimeError(f"missing texture {path}: run `pixi run textures`")
    return Sdf.AssetPath(os.path.relpath(path, layer_dir))


def pbr_material(path, m):
    material = UsdShade.Material.Define(stage, path)
    shader = mdl_shader(f"{path}/Shader", "OmniPBR.mdl")
    f, c3, b, f2, a = (Sdf.ValueTypeNames.Float, Sdf.ValueTypeNames.Color3f, Sdf.ValueTypeNames.Bool,
                       Sdf.ValueTypeNames.Float2, Sdf.ValueTypeNames.Asset)
    shader.CreateInput("diffuse_color_constant", c3).Set(Gf.Vec3f(*m.diffuse))
    shader.CreateInput("reflection_roughness_constant", f).Set(m.roughness)
    shader.CreateInput("metallic_constant", f).Set(m.metallic)
    shader.CreateInput("specular_level", f).Set(m.specular)
    if m.albedo_texture:
        shader.CreateInput("diffuse_texture", a).Set(texture_asset(m.albedo_texture))
        shader.CreateInput("diffuse_tint", c3).Set(Gf.Vec3f(*m.diffuse))
    if m.roughness_texture:
        tex = shader.CreateInput("reflectionroughness_texture", a)
        tex.Set(texture_asset(m.roughness_texture))
        tex.GetAttr().SetColorSpace("raw")
        shader.CreateInput("reflection_roughness_texture_influence", f).Set(1.0)
    if m.normal_texture:
        tex = shader.CreateInput("normalmap_texture", a)
        tex.Set(texture_asset(m.normal_texture))
        tex.GetAttr().SetColorSpace("raw")
    if m.texture_period_m > 0.0:
        shader.CreateInput("project_uvw", b).Set(True)
        shader.CreateInput("world_or_object", b).Set(True)
        shader.CreateInput("texture_scale", f2).Set(Gf.Vec2f(1.0 / m.texture_period_m, 1.0 / m.texture_period_m))
    finish_material(material, shader)
    return material


def glass_material(path, g):
    material = UsdShade.Material.Define(stage, path)
    shader = mdl_shader(f"{path}/Shader", "OmniGlass.mdl")
    shader.CreateInput("glass_color", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*g.color))
    shader.CreateInput("glass_ior", Sdf.ValueTypeNames.Float).Set(g.ior)
    shader.CreateInput("frosting_roughness", Sdf.ValueTypeNames.Float).Set(g.frosting_roughness)
    shader.CreateInput("thin_walled", Sdf.ValueTypeNames.Bool).Set(g.thin_walled)
    finish_material(material, shader)
    return material


def quad(path, z, x_range, y_range, facing_up):
    xs, ys = x_range, y_range
    corners = [(xs[0], ys[0], z), (xs[1], ys[0], z), (xs[1], ys[1], z), (xs[0], ys[1], z)]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(corners)
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3] if facing_up else [0, 3, 2, 1])
    mesh.CreateNormalsAttr([(0, 0, 1 if facing_up else -1)] * 4)
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateDoubleSidedAttr(False)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateExtentAttr([Gf.Vec3f(xs[0], ys[0], z), Gf.Vec3f(xs[1], ys[1], z)])
    return mesh


def gprims(path):
    return [p for p in Usd.PrimRange(prim(path)) if p.IsA(UsdGeom.Gprim)]


def window_glass_faces(mesh, w):
    points = np.asarray(mesh.GetPointsAttr().Get(), float)
    T = np.asarray(mesh.ComputeLocalToWorldTransform(Usd.TimeCode.Default()), float)
    world = (np.c_[points, np.ones(len(points))] @ T)[:, :3]
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
    starts = np.r_[0, np.cumsum(counts)[:-1]]
    glass = []
    for face, (s, c) in enumerate(zip(starts, counts)):
        v = world[indices[s:s + c]]
        n = sum(np.cross(v[k] - v[0], v[k + 1] - v[0]) for k in range(1, c - 1))
        area = np.linalg.norm(n) / 2.0
        if area >= w.glass_min_area_m2 and np.hypot(n[0], n[1]) / (2.0 * area) >= w.glass_normal_min_cos:
            glass.append(face)
    return glass, len(counts)


def look():
    lk = au.look
    root = lk.prim_root
    UsdGeom.Xform.Define(stage, root)
    for path in lk.hide:
        UsdGeom.Imageable(prim(path)).MakeInvisible()
    looks = {name: pbr_material(f"{root}/Looks/{name}", m) for name, m in lk.materials.items()}
    looks.update({name: glass_material(f"{root}/Looks/{name}", g) for name, g in lk.glass.items()})

    for path, name in lk.bindings.items():
        for g in gprims(path):
            UsdShade.MaterialBindingAPI.Apply(g).Bind(looks[name])

    r = lk.room
    xs, ys = (r.min_xy_m[0], r.max_xy_m[0]), (r.min_xy_m[1], r.max_xy_m[1])
    floor = quad(f"{root}/floor", 0.0, xs, ys, True)
    ceiling = quad(f"{root}/ceiling", r.ceiling_height_m, xs, ys, False)
    UsdShade.MaterialBindingAPI.Apply(floor.GetPrim()).Bind(looks["floor_tile"])
    UsdShade.MaterialBindingAPI.Apply(ceiling.GetPrim()).Bind(looks["ceiling_tile"])

    t = lk.troffers
    UsdGeom.Xform.Define(stage, f"{root}/troffers")
    panel_look = UsdShade.Material.Define(stage, f"{root}/Looks/troffer_diffuser")
    panel_shader = mdl_shader(f"{root}/Looks/troffer_diffuser/Shader", "OmniPBR.mdl")
    panel_shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*t.panel_color))
    panel_shader.CreateInput("enable_emission", Sdf.ValueTypeNames.Bool).Set(True)
    panel_shader.CreateInput("emissive_color", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*t.panel_color))
    panel_shader.CreateInput("emissive_intensity", Sdf.ValueTypeNames.Float).Set(t.panel_intensity)
    finish_material(panel_look, panel_shader)
    hx, hy = t.size_m[0] / 2.0, t.size_m[1] / 2.0
    for i, (x, y) in enumerate(t.centres_xy_m):
        light = UsdLux.RectLight.Define(stage, f"{root}/troffers/troffer_{i}")
        light.CreateWidthAttr(t.size_m[0])
        light.CreateHeightAttr(t.size_m[1])
        light.CreateIntensityAttr(t.intensity)
        light.CreateEnableColorTemperatureAttr(True)
        light.CreateColorTemperatureAttr(t.kelvin)
        xf = UsdGeom.Xformable(light)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(x, y, r.ceiling_height_m - t.drop_m))
        panel = quad(f"{root}/troffers/panel_{i}", r.ceiling_height_m - t.panel_drop_m,
                     (x - hx, x + hx), (y - hy, y + hy), False)
        UsdGeom.PrimvarsAPI(panel).CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
        UsdShade.MaterialBindingAPI.Apply(panel.GetPrim()).Bind(panel_look)

    dome = UsdLux.DomeLight.Define(stage, f"{root}/sky")
    dome.CreateTextureFileAttr(Sdf.AssetPath(os.path.relpath(cfg.path(lk.sky.texture), layer_dir)))
    dome.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
    dome.CreateIntensityAttr(lk.sky.intensity)
    xf = UsdGeom.Xformable(dome)
    xf.ClearXformOpOrder()
    xf.AddRotateZOp().Set(lk.sky.rotate_z_deg)

    w = lk.window
    window = UsdGeom.Mesh(prim(w.mesh))
    glass, n_faces = window_glass_faces(window, w)
    if not glass:
        raise RuntimeError(f"no glass faces found in {w.mesh}")
    frame = sorted(set(range(n_faces)) - set(glass))
    binding = UsdShade.MaterialBindingAPI.Apply(window.GetPrim())
    for name, faces, material in (("glass", glass, looks[w.glass]), ("frame", frame, looks[w.frame])):
        subset = binding.CreateMaterialBindSubset(name, Vt.IntArray(faces), UsdGeom.Tokens.face)
        UsdShade.MaterialBindingAPI.Apply(subset.GetPrim()).Bind(material)
    binding.Bind(looks[w.frame])

    for kind, values in ((Sdf.ValueTypeNames.Float, lk.shader_inputs.floats),
                         (Sdf.ValueTypeNames.Bool, lk.shader_inputs.bools)):
        for path, inputs in values.items():
            shader = UsdShade.Shader(prim(path))
            for name, value in inputs.items():
                existing = shader.GetInput(name)
                (existing if existing else shader.CreateInput(name, kind)).Set(value)
    for path, inputs in lk.shader_inputs.textures.items():
        shader = UsdShade.Shader(prim(path))
        for name, file in inputs.items():
            existing = shader.GetInput(name)
            (existing if existing else shader.CreateInput(name, Sdf.ValueTypeNames.Asset)).Set(texture_asset(file))
    return len(glass)


def box(path, centre, size, material, collide=False):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*centre))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def mesh_from(path, points, counts, indices, normals, material):
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    if normals is not None:
        mesh.CreateNormalsAttr([Gf.Vec3f(*n) for n in normals])
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    pts = np.asarray(points, float)
    mesh.CreateExtentAttr([Gf.Vec3f(*pts.min(0)), Gf.Vec3f(*pts.max(0))])
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return mesh


def placed_xform(path, translate):
    xf = UsdGeom.Xform.Define(stage, path)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*translate))
    return xf


def door(looks):
    d = au.fixtures.door
    m = {role: looks[name] for role, name in d.materials.items()}
    root = f"{au.fixtures.prim_root}/door"
    UsdGeom.Xform.Define(stage, root)
    UsdPhysics.ArticulationRootAPI.Apply(prim(root))
    x0, x1 = d.opening_x_range_m
    t, g, ln = d.leaf_thickness_m, d.gap_m, d.lining_m
    width = x1 - x0 - 2.0 * (ln + g)
    x_h = x1 - ln - g
    y_h = d.wall_y_m + d.leaf_setback_m + t
    hinge = (x_h, y_h, 0.0)
    room_face = d.wall_y_m - y_h

    frame_path = f"{root}/frame"
    placed_xform(frame_path, hinge)
    UsdPhysics.RigidBodyAPI.Apply(prim(frame_path))
    UsdPhysics.MassAPI.Apply(prim(frame_path)).CreateMassAttr(d.leaf_mass_kg)
    yc, depth, ho = room_face + d.wall_thickness_m / 2.0, d.wall_thickness_m, d.opening_height_m
    box(f"{frame_path}/lining_hinge", (g + ln / 2.0, yc, ho / 2.0), (ln, depth, ho), m["frame"], True)
    box(f"{frame_path}/lining_latch", (-width - g - ln / 2.0, yc, ho / 2.0), (ln, depth, ho), m["frame"], True)
    box(f"{frame_path}/lining_head", (-width / 2.0, yc, ho - ln / 2.0), (width + 2 * g, depth, ln), m["frame"], True)
    transom_h = ho - ln - d.leaf_height_m - g
    box(f"{frame_path}/transom", (-width / 2.0, -t / 2.0, d.leaf_height_m + g + transom_h / 2.0),
        (width + 2 * g, t, transom_h), m["leaf"], True)
    aw, ad = d.architrave_width_m, d.architrave_depth_m
    ya = room_face - ad / 2.0
    box(f"{frame_path}/architrave_hinge", (x1 + aw / 2.0 - x_h, ya, (ho + aw) / 2.0), (aw, ad, ho + aw), m["frame"])
    box(f"{frame_path}/architrave_latch", (x0 - aw / 2.0 - x_h, ya, (ho + aw) / 2.0), (aw, ad, ho + aw), m["frame"])
    box(f"{frame_path}/architrave_head", ((x0 + x1) / 2.0 - x_h, ya, ho + aw / 2.0), (x1 - x0 + 2 * aw, ad, aw), m["frame"])
    world_anchor(f"{root}/frame_anchor", frame_path)

    leaf_path = f"{root}/leaf"
    placed_xform(leaf_path, hinge)
    UsdPhysics.RigidBodyAPI.Apply(prim(leaf_path))
    UsdPhysics.MassAPI.Apply(prim(leaf_path)).CreateMassAttr(d.leaf_mass_kg)
    lh = d.leaf_height_m - g
    box(f"{leaf_path}/panel", (-width / 2.0, -t / 2.0, g + lh / 2.0), (width, t, lh), m["leaf"], True)
    plate_t, bar = 0.002, 0.018
    xh_handle, zh = -width + d.handle_inset_m, d.handle_height_m
    for side, face in (("room", -t), ("outer", 0.0)):
        out = -1.0 if side == "room" else 1.0
        if side == "room":
            box(f"{leaf_path}/kick_plate", (-width / 2.0, face + out * plate_t / 2.0, g + d.kick_plate_height_m / 2.0),
                (width - 0.04, plate_t, d.kick_plate_height_m), m["hardware"])
        box(f"{leaf_path}/rose_{side}", (xh_handle, face + out * 0.004, zh), (0.055, 0.008, 0.055), m["hardware"])
        box(f"{leaf_path}/stem_{side}", (xh_handle, face + out * 0.03, zh), (bar, 0.05, bar), m["hardware"])
        box(f"{leaf_path}/lever_{side}", (xh_handle + 0.06, face + out * 0.055, zh), (0.13, bar, bar), m["hardware"])
        box(f"{leaf_path}/lock_{side}", (xh_handle, face + out * 0.004, zh - 0.08), (0.03, 0.008, 0.045), m["hardware"])
    UsdPhysics.FilteredPairsAPI.Apply(prim(leaf_path)).CreateFilteredPairsRel().SetTargets(
        [Sdf.Path(frame_path), Sdf.Path(f"{sc.usd.scene_root}/lab")])

    joint = UsdPhysics.RevoluteJoint.Define(stage, f"{root}/door_hinge")
    joint.CreateBody0Rel().SetTargets([Sdf.Path(frame_path)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(leaf_path)])
    joint.CreateAxisAttr("Z")
    joint.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLowerLimitAttr(-d.open_limit_deg)
    joint.CreateUpperLimitAttr(0.0)
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), d.drive.kind)
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(d.drive.stiffness)
    drive.CreateDampingAttr(d.drive.damping)
    drive.CreateMaxForceAttr(d.drive.max_force)
    drive.CreateTargetPositionAttr(0.0)


def rounded_profile(depth, height, radii, steps):
    corners = [((depth, 0.0), radii[0], -0.5 * math.pi), ((depth, height), radii[1], 0.0),
               ((0.0, height), radii[2], 0.5 * math.pi), ((0.0, 0.0), radii[3], math.pi)]
    pts = []
    for (cx, cy), r, start in corners:
        ox = cx - r if cx > 0 else cx + r
        oy = cy - r if cy > 0 else cy + r
        for k in range(steps + 1):
            a = start + 0.5 * math.pi * k / steps
            pts.append((ox + r * math.cos(a), oy + r * math.sin(a)))
    return pts


def air_conditioner(looks):
    a = au.fixtures.air_conditioner
    root = f"{au.fixtures.prim_root}/air_conditioner"
    UsdGeom.Xform.Define(stage, root)
    small = min(a.depth_m, a.height_m) * 0.08
    profile = rounded_profile(a.depth_m, a.height_m, (a.front_radius_m, small * 2.0, small, small), 8)
    n = len(profile)
    z0 = a.top_m - a.height_m
    x0, x1 = a.centre_x_m - a.length_m / 2.0, a.centre_x_m + a.length_m / 2.0
    to_world = lambda x, v, w: (x, a.wall_y_m - v, z0 + w)
    points = [to_world(x0, v, w) for v, w in profile] + [to_world(x1, v, w) for v, w in profile]
    counts, indices = [], []
    for i in range(n):
        j = (i + 1) % n
        counts.append(4)
        indices += [i, j, n + j, n + i]
    counts += [n, n]
    indices += list(range(n - 1, -1, -1)) + list(range(n, 2 * n))
    mesh_from(f"{root}/body", points, counts, indices, None, looks[a.materials["body"]])
    lh = a.louvre_height_m
    box(f"{root}/louvre", (a.centre_x_m, a.wall_y_m - (a.depth_m - a.front_radius_m * 0.6), z0 + lh * 0.2),
        (a.length_m - 4 * small, a.front_radius_m * 0.9, lh * 0.4), looks[a.materials["louvre"]])


def drapes(looks):
    dr = au.fixtures.drapes
    root = f"{au.fixtures.prim_root}/drapes"
    UsdGeom.Xform.Define(stage, root)
    y_rod = dr.wall_y_m + dr.rod_offset_m
    rod = UsdGeom.Cylinder.Define(stage, f"{root}/rod")
    rod.CreateAxisAttr(UsdGeom.Tokens.x)
    r, half = dr.rod_diameter_m / 2.0, (dr.rod_x_range_m[1] - dr.rod_x_range_m[0]) / 2.0
    rod.CreateRadiusAttr(r)
    rod.CreateHeightAttr(2.0 * half)
    rod.CreateExtentAttr([Gf.Vec3f(-half, -r, -r), Gf.Vec3f(half, r, r)])
    xf = UsdGeom.Xformable(rod)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(sum(dr.rod_x_range_m) / 2.0, y_rod, dr.rod_height_m))
    UsdShade.MaterialBindingAPI.Apply(rod.GetPrim()).Bind(looks[dr.materials["rod"]])
    top = dr.rod_height_m - dr.rod_diameter_m
    for i, (xa, xb) in enumerate(dr.panels_x_m):
        pleats = max(1, round((xb - xa) / dr.pleat_pitch_m))
        cols = pleats * dr.segments_per_pleat + 1
        xs = np.linspace(xa, xb, cols)
        phase = 2.0 * math.pi * (xs - xa) / ((xb - xa) / pleats)
        ys = y_rod - dr.pleat_depth_m / 2.0 * (1.0 - np.cos(phase))
        dydx = -dr.pleat_depth_m / 2.0 * np.sin(phase) * 2.0 * math.pi * pleats / (xb - xa)
        normals = np.stack([-dydx, np.ones_like(xs), np.zeros_like(xs)], axis=1)
        normals /= np.linalg.norm(normals, axis=1, keepdims=True)
        points = [(x, y, dr.bottom_m) for x, y in zip(xs, ys)] + [(x, y, top) for x, y in zip(xs, ys)]
        counts = [4] * (cols - 1)
        indices = []
        for k in range(cols - 1):
            indices += [k, k + 1, cols + k + 1, cols + k]
        mesh_from(f"{root}/panel_{i}", points, counts, indices, list(normals) * 2, looks[dr.materials["fabric"]])


def fixtures():
    UsdGeom.Xform.Define(stage, au.fixtures.prim_root)
    looks = {name: UsdShade.Material(prim(f"{au.look.prim_root}/Looks/{name}")) for name in au.look.materials}
    door(looks)
    air_conditioner(looks)
    drapes(looks)


def plate():
    p = prim(sc.plate.prim)
    UsdPhysics.MassAPI.Apply(p).CreateMassAttr(sc.plate.mass_kg)
    p.GetAttribute("xformOp:scale").Set(Gf.Vec3d(*au.plate.scale))
    half = au.plate.yaw_rad / 2.0
    p.GetAttribute("xformOp:orient").Set(Gf.Quatd(math.cos(half), 0.0, 0.0, math.sin(half)))
    mesh = prim(sc.plate.mesh_prim)

    grip = UsdShade.Material.Define(stage, "/World/PhysicsMaterials/plate_grip")
    phys = UsdPhysics.MaterialAPI.Apply(grip.GetPrim())
    phys.CreateStaticFrictionAttr(au.plate.static_friction)
    phys.CreateDynamicFrictionAttr(au.plate.dynamic_friction)
    phys.CreateRestitutionAttr(au.plate.restitution)

    m = au.plate.material
    look = UsdShade.Material.Define(stage, f"{sc.plate.prim}/Looks/clear_polystyrene")
    shader = UsdShade.Shader.Define(stage, f"{sc.plate.prim}/Looks/clear_polystyrene/Shader")
    shader.SetSourceAsset(Sdf.AssetPath(m.mdl), "mdl")
    shader.SetSourceAssetSubIdentifier(os.path.splitext(m.mdl)[0], "mdl")
    shader.CreateInput("glass_color", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*m.glass_color))
    shader.CreateInput("glass_ior", Sdf.ValueTypeNames.Float).Set(m.glass_ior)
    shader.CreateInput("frosting_roughness", Sdf.ValueTypeNames.Float).Set(m.frosting_roughness)
    shader.CreateInput("depth", Sdf.ValueTypeNames.Float).Set(m.absorption_depth_m)
    shader.CreateInput("thin_walled", Sdf.ValueTypeNames.Bool).Set(m.thin_walled)
    out = shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    look.CreateSurfaceOutput("mdl").ConnectToSource(out)
    look.CreateVolumeOutput("mdl").ConnectToSource(out)
    look.CreateDisplacementOutput("mdl").ConnectToSource(out)

    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(not m.cast_shadows)
    binding = UsdShade.MaterialBindingAPI.Apply(mesh)
    binding.Bind(look)
    binding.Bind(grip, UsdShade.Tokens.weakerThanDescendants, "physics")


def tag_frame(position, normal):
    z = Gf.Vec3d(*normal).GetNormalized()
    up = Gf.Vec3d(0, 0, 1)
    y = (up - z * Gf.Dot(up, z)).GetNormalized()
    x = Gf.Cross(y, z)
    m = Gf.Matrix4d(1.0)
    for row, v in enumerate((x, y, z)):
        m.SetRow(row, Gf.Vec4d(v[0], v[1], v[2], 0))
    m.SetRow(3, Gf.Vec4d(position[0], position[1], position[2], 1))
    return m


def tags():
    root = sc.tags.prim_root
    for tag_id, t in sc.tags.map.items():
        png = cfg.path(f"assets/tags/{sc.tags.family}_{tag_id}.png")
        if not png.is_file():
            raise RuntimeError(f"missing tag image {png}")
        mat_path = f"{root}/Materials/tag_{tag_id}"
        mat = UsdShade.Material.Define(stage, mat_path)
        surf = UsdShade.Shader.Define(stage, f"{mat_path}/PreviewSurface")
        surf.CreateIdAttr("UsdPreviewSurface")
        surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
        surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.85)
        reader = UsdShade.Shader.Define(stage, f"{mat_path}/stReader")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tex = UsdShade.Shader.Define(stage, f"{mat_path}/albedoTexture")
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(os.path.relpath(png, layer_dir)))
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("raw")
        tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
        tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
        rgb = tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rgb)
        mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")

        xf = UsdGeom.Xform.Define(stage, f"{root}/tag_{tag_id}")
        xf.GetPrim().SetCustomDataByKey("apriltag", {"id": int(tag_id), "size_m": float(t.size_m),
                                                      "note": t.note})
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(tag_frame(t.position_m, t.normal))
        h = t.size_m / sc.tags.marker_fraction / 2.0
        quad = UsdGeom.Mesh.Define(stage, f"{root}/tag_{tag_id}/quad")
        quad.CreatePointsAttr([(-h, -h, 0), (h, -h, 0), (h, h, 0), (-h, h, 0)])
        quad.CreateFaceVertexCountsAttr([4])
        quad.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        quad.CreateNormalsAttr([(0, 0, 1)] * 4)
        quad.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        quad.CreateDoubleSidedAttr(True)
        quad.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        UsdGeom.PrimvarsAPI(quad).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                UsdGeom.Tokens.vertex).Set([(0, 0), (1, 0), (1, 1), (0, 1)])
        UsdShade.MaterialBindingAPI.Apply(quad.GetPrim()).Bind(mat)


def room_camera():
    c = au.room_camera
    cam = UsdGeom.Camera.Define(stage, c.prim)
    cam.CreateFocalLengthAttr(c.focal_length_mm)
    cam.CreateHorizontalApertureAttr(c.horizontal_aperture_mm)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 20.0))
    z = -Gf.Vec3d(*c.look_dir).GetNormalized()
    x = Gf.Cross(Gf.Vec3d(0, 0, 1), z).GetNormalized()
    y = Gf.Cross(z, x)
    m = Gf.Matrix4d(1.0)
    for row, v in enumerate((x, y, z)):
        m.SetRow(row, Gf.Vec4d(v[0], v[1], v[2], 0))
    m.SetRow(3, Gf.Vec4d(*c.position_m, 1))
    xf = UsdGeom.Xformable(cam)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(m)


def preserved_xforms():
    for path, x in au.preserved_xforms.items():
        p = prim(path)
        p.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*x.translate))
        p.GetAttribute("xformOp:rotateYXZ").Set(Gf.Vec3f(*x.rotateYXZ))


def markers():
    mk, base = au.markers, cfg.robot.base
    hx, hy = base.footprint_half_length_m, base.footprint_half_width_m
    lw, h = mk.line_width_m, mk.height_m
    UsdGeom.Xform.Define(stage, mk.prim_root)
    edges = {"front": (hx, 0.0, lw, 2 * hy), "back": (-hx, 0.0, lw, 2 * hy),
             "left": (0.0, hy, 2 * hx, lw), "right": (0.0, -hy, 2 * hx, lw),
             "heading": (hx / 2.0, 0.0, hx, lw)}
    for name, color in mk.colors.items():
        T = station_goal(sc, name)
        root = UsdGeom.Xform.Define(stage, f"{mk.prim_root}/{name}")
        root.ClearXformOpOrder()
        root.AddTranslateOp().Set(Gf.Vec3d(float(T[0, 3]), float(T[1, 3]), h / 2.0))
        root.AddRotateZOp().Set(float(math.degrees(math.atan2(T[1, 0], T[0, 0]))))
        for edge, (x, y, sx, sy) in edges.items():
            cube = UsdGeom.Cube.Define(stage, f"{mk.prim_root}/{name}/{edge}")
            cube.CreateSizeAttr(1.0)
            cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            xf = UsdGeom.Xformable(cube)
            xf.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))
            xf.AddScaleOp().Set(Gf.Vec3d(sx, sy, h))
            UsdGeom.PrimvarsAPI(cube).CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)


def props():
    pr = au.props
    UsdGeom.Xform.Define(stage, pr.prim_root)
    assets = cfg.path(pr.assets_root)
    proxies = Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)
    for name, item in pr.items.items():
        found = sorted((assets / item.asset / "simready_usd").glob("sm_*.usd*"))
        if not found:
            raise RuntimeError(f"asset {item.asset} not found under {assets}")
        xf = UsdGeom.Xform.Define(stage, f"{pr.prim_root}/{name}")
        p = xf.GetPrim()
        p.GetReferences().ClearReferences()
        p.GetReferences().AddReference(os.path.relpath(found[0], layer_dir))
        p.GetVariantSets().GetVariantSet(PHYSX_VARIANT_SET).SetVariantSelection(PHYSX_ENABLED)
        xf.ClearXformOpOrder()
        local = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"]).ComputeUntransformedBound(p)
        r = local.ComputeAlignedRange()
        cx, cy = (r.GetMin()[0] + r.GetMax()[0]) / 2.0, (r.GetMin()[1] + r.GetMax()[1]) / 2.0
        yaw = math.radians(item.yaw_deg)
        ox, oy = cx * math.cos(yaw) - cy * math.sin(yaw), cx * math.sin(yaw) + cy * math.cos(yaw)
        x, y, surface = item.position_m
        xf.AddTranslateOp().Set(Gf.Vec3d(x - ox, y - oy, surface + pr.gap_m - r.GetMin()[2]))
        xf.AddRotateZOp().Set(float(item.yaw_deg))
        if item.physics == "static":
            while True:
                instances = [q.GetPath() for q in Usd.PrimRange(p, proxies) if q.IsInstance()]
                if not instances:
                    break
                for path in instances:
                    stage.GetPrimAtPath(path).SetInstanceable(False)
            for q in Usd.PrimRange(p):
                if q.HasAPI(UsdPhysics.RigidBodyAPI):
                    UsdPhysics.RigidBodyAPI(q).CreateKinematicEnabledAttr(True)
                if q.IsA(UsdPhysics.Joint):
                    UsdPhysics.Joint(q).CreateJointEnabledAttr(False)


def physics_scene():
    scenes = [p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    if len(scenes) != 1:
        raise RuntimeError(f"expected one physics scene, found {len(scenes)}")
    api = PhysxSchema.PhysxSceneAPI.Apply(scenes[0])
    api.CreateEnableGPUDynamicsAttr(au.physics.gpu_dynamics)
    api.CreateBroadphaseTypeAttr("GPU" if au.physics.gpu_dynamics else "MBP")
    api.CreateTimeStepsPerSecondAttr(au.physics.steps_per_second)


def fresh_graph(path):
    graph = og.get_graph_by_path(path)
    if graph is not None and graph.is_valid():
        nodes = [c.GetName() for c in stage.GetPrimAtPath(path).GetChildren()]
        if nodes:
            og.Controller.edit(graph, {og.Controller.Keys.DELETE_NODES: nodes})
        return
    if stage.GetPrimAtPath(path):
        stage.RemovePrim(path)
    og.Controller.edit({"graph_path": path, "evaluator_name": "execution"}, {})


def tf_graph(path, topic, targets):
    keys = og.Controller.Keys
    fresh_graph(path)
    og.Controller.edit(path, {
        keys.CREATE_NODES: [
            ("Tick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("Tf", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
        ],
        keys.SET_VALUES: [
            ("Tf.inputs:topicName", topic),
            ("Tf.inputs:targetPrims", [Sdf.Path(t) for t in targets]),
        ],
        keys.CONNECT: [
            ("Tick.outputs:tick", "Tf.inputs:execIn"),
            ("Context.outputs:context", "Tf.inputs:context"),
            ("SimTime.outputs:simulationTime", "Tf.inputs:timeStamp"),
        ],
    })


def joint_graph(path, articulation, state_topic, command_topic):
    keys = og.Controller.Keys
    fresh_graph(path)
    og.Controller.edit(path, {
        keys.CREATE_NODES: [
            ("Tick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("Read", "isaacsim.sensors.physics.IsaacReadJointState"),
            ("Pub", "isaacsim.ros2.bridge.ROS2PublishJointState"),
            ("Sub", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
            ("Ctrl", "isaacsim.core.nodes.IsaacArticulationController"),
        ],
        keys.SET_VALUES: [
            ("Read.inputs:prim", [Sdf.Path(articulation)]),
            ("Pub.inputs:topicName", state_topic),
            ("Sub.inputs:topicName", command_topic),
            ("Ctrl.inputs:targetPrim", [Sdf.Path(articulation)]),
        ],
        keys.CONNECT: [
            ("Tick.outputs:tick", "Read.inputs:execIn"),
            ("Read.outputs:execOut", "Pub.inputs:execIn"),
            ("Context.outputs:context", "Pub.inputs:context"),
            ("SimTime.outputs:simulationTime", "Pub.inputs:timeStamp"),
        ] + [(f"Read.outputs:{a}", f"Pub.inputs:{a}") for a in (
            "jointNames", "jointPositions", "jointVelocities", "jointEfforts",
            "jointDofTypes", "stageMetersPerUnit", "sensorTime")] + [
            ("Tick.outputs:tick", "Sub.inputs:execIn"),
            ("Context.outputs:context", "Sub.inputs:context"),
            ("Tick.outputs:tick", "Ctrl.inputs:execIn"),
            ("Sub.outputs:jointNames", "Ctrl.inputs:jointNames"),
            ("Sub.outputs:positionCommand", "Ctrl.inputs:positionCommand"),
            ("Sub.outputs:velocityCommand", "Ctrl.inputs:velocityCommand"),
            ("Sub.outputs:effortCommand", "Ctrl.inputs:effortCommand"),
        ],
    })


def camera_graph(path, camera, topic, frame_id, width, height, frame_skip):
    keys = og.Controller.Keys
    fresh_graph(path)
    og.Controller.edit(path, {
        keys.CREATE_NODES: [
            ("Tick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("Render", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
            ("Rgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
        ],
        keys.SET_VALUES: [
            ("Render.inputs:cameraPrim", [Sdf.Path(camera)]),
            ("Render.inputs:width", width),
            ("Render.inputs:height", height),
            ("Rgb.inputs:type", "rgb"),
            ("Rgb.inputs:topicName", topic),
            ("Rgb.inputs:frameId", frame_id),
            ("Rgb.inputs:frameSkipCount", frame_skip),
        ],
        keys.CONNECT: [
            ("Tick.outputs:tick", "Render.inputs:execIn"),
            ("Render.outputs:execOut", "Rgb.inputs:execIn"),
            ("Render.outputs:renderProductPath", "Rgb.inputs:renderProductPath"),
            ("Context.outputs:context", "Rgb.inputs:context"),
        ],
    })


def lift_column():
    lift, robot = cfg.robot.lift, sc.usd.robot_root
    tube = f"{robot}/Geometry/base_link/lift_tube_link"
    length = lift.column_length_m
    for link in (tube, f"{tube}/lift_rod_link"):
        cyl = UsdGeom.Cylinder(prim(f"{link}/cylinder"))
        cyl.GetHeightAttr().Set(length)
        r = cyl.GetRadiusAttr().Get()
        cyl.GetExtentAttr().Set([Gf.Vec3f(-r, -r, -length / 2), Gf.Vec3f(r, r, length / 2)])
        cyl.GetPrim().GetAttribute("xformOp:translate").Set(Gf.Vec3d(0, 0, length / 2))
    # The rod's Cube "box" is the arm mounting plate: it rides at the mount height, unscaled.
    plate = prim(f"{tube}/lift_rod_link/box")
    plate.GetAttribute("xformOp:scale").Clear()
    plate.GetAttribute("xformOp:translate").Set(Gf.Vec3d(0, 0, lift.arm_mount_above_rod_m))
    prim(f"{tube}/lift_rod_link/piper_base_link").GetAttribute("xformOp:translate").Set(
        Gf.Vec3d(0, 0, lift.arm_mount_above_rod_m))
    prim(f"{robot}/Physics/lift_mount_joint_arm").GetAttribute("physics:localPos0").Set(
        Gf.Vec3f(0, 0, lift.arm_mount_above_rod_m))
    prim(f"{robot}/Physics/{lift.joint}").GetAttribute("physics:upperLimit").Set(lift.max_m)
    # Visual-only sleeve under the rod, as long as the travel: above column_length_m of
    # travel the rod rises clear of the tube, and the sleeve fills that span (no collider).
    rod = UsdGeom.Cylinder(prim(f"{tube}/lift_rod_link/cylinder"))
    r = rod.GetRadiusAttr().Get()
    sleeve = UsdGeom.Cylinder.Define(stage, f"{tube}/lift_rod_link/{LIFT_SLEEVE}")
    sleeve.CreateRadiusAttr(r)
    sleeve.CreateHeightAttr(lift.max_m)
    sleeve.CreateAxisAttr(rod.GetAxisAttr().Get())
    sleeve.CreateExtentAttr([Gf.Vec3f(-r, -r, -lift.max_m / 2), Gf.Vec3f(r, r, lift.max_m / 2)])
    xf = UsdGeom.Xformable(sleeve)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(0, 0, -lift.max_m / 2))
    material, _ = UsdShade.MaterialBindingAPI(rod.GetPrim()).ComputeBoundMaterial()
    if material:
        UsdShade.MaterialBindingAPI.Apply(sleeve.GetPrim()).Bind(material)


def robot_physics():
    variants = prim(sc.usd.robot_root).GetVariantSets().GetVariantSet(PHYSICS_VARIANT_SET)
    if au.robot_physics_variant not in variants.GetVariantNames():
        raise RuntimeError(f"robot has no {PHYSICS_VARIANT_SET} variant {au.robot_physics_variant!r}")
    variants.SetVariantSelection(au.robot_physics_variant)


def robot_graphs():
    robot = sc.usd.robot_root
    controllers = cfg.path(au.controller_config)
    if not controllers.is_file():
        raise RuntimeError(f"controller config not found: {controllers}")
    prim(f"{robot}/{CONTROL_MANAGER}").GetAttribute("inputs:controllerConfig").Set(str(controllers))
    prim(f"{robot}/{ODOM_TO_ROBOT}").GetAttribute("inputs:childFrameId").Set(au.odom_child_frame)
    prim(f"{robot}/{WORLD_TO_ODOM}").GetAttribute("inputs:topicName").Set(au.world_to_odom_topic)


def strip_sim_state(layer):
    doomed = []
    layer.Traverse(Sdf.Path.absoluteRootPath, lambda p: doomed.append(p) if p.IsPropertyPath() and (
        p.name.startswith("state:") or p.name in ("physics:velocity", "physics:angularVelocity")) else None)
    with Sdf.ChangeBlock():
        for p in doomed:
            owner = layer.GetPrimAtPath(p.GetPrimPath())
            if owner and p.name in owner.properties:
                owner.RemoveProperty(owner.properties[p.name])
    return len(doomed)


try:
    UsdPhysics.RigidBodyAPI(prim(f"{sc.usd.scene_root}/lab")).CreateRigidBodyEnabledAttr(False)
    world_anchor(f"{sc.hood.prim}/world_anchor", f"{sc.hood.prim}/cabinet_chassis")
    world_anchor(f"{sc.fridge.body_prim}/world_anchor", sc.fridge.body_prim)
    for a in au.anchors:
        anchor_existing(a.joint, a.body)
    glass_faces = look()
    fixtures()
    for spec in au.articulations.values():
        UsdPhysics.ArticulationRootAPI.Apply(prim(spec.root))
    robot_physics()
    lift_column()
    drives()
    lights()
    plate()
    tags()
    room_camera()
    preserved_xforms()
    markers()
    props()
    physics_scene()
    robot_graphs()
    UsdGeom.Xform.Define(stage, au.graphs_root)
    # Session-layer opinions (cameras.py toggles) on graph nodes would survive node deletion as typeless overs.
    session = stage.GetSessionLayer()
    if session.GetPrimAtPath(au.graphs_root):
        parent = session.GetPrimAtPath(au.graphs_root).nameParent
        del parent.nameChildren[Sdf.Path(au.graphs_root).name]
    tf_graph(f"{au.graphs_root}/ground_truth_tf", au.ground_truth_tf_topic,
             [f"{sc.usd.robot_root}/{ROBOT_BASE}", sc.plate.prim])
    joint_graph(f"{au.graphs_root}/hood_joints", sc.hood.prim,
                sc.hood.joint_state_topic, sc.hood.joint_command_topic)
    joint_graph(f"{au.graphs_root}/fridge_joints", sc.fridge.body_prim,
                sc.fridge.joint_state_topic, sc.fridge.joint_command_topic)
    rc = au.room_camera
    camera_graph(f"{au.graphs_root}/room_camera", rc.prim, rc.rgb_topic, rc.frame_id,
                 rc.width, rc.height, rc.frame_skip)
    for name, spec in au.articulations.items():
        joint_graph(f"{au.graphs_root}/{name}_joints", spec.root, spec.state_topic, spec.command_topic)
finally:
    stage.SetEditTarget(previous_target)

print(f"stripped {strip_sim_state(ovr)} simulation state values")
ovr.Save()
print(f"saved {ovr_path}")
print(f"look: {len(au.look.materials) + len(au.look.glass)} materials, "
      f"{len(au.look.troffers.centres_xy_m)} troffers, {glass_faces} window glass faces")
print(f"tags {sorted(sc.tags.map)}, lights {len(au.lights.hood) + len(au.lights.fridge)}, "
      f"plate scale {au.plate.scale}, glass ior {au.plate.material.glass_ior}")
