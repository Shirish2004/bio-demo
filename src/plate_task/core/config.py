from __future__ import annotations

import os
from dataclasses import dataclass, fields, is_dataclass
from pathlib import Path
from typing import Any, Mapping, get_args, get_origin, get_type_hints

import numpy as np
import yaml

from .frames import Mat, T_from_xyz_rpy, compose, is_rigid, make_T
from .types import GateCheck, gate_max

Vec2 = tuple[float, float]
Vec3 = tuple[float, float, float]

PLACE_MODES = ("task", "copy", "geometric", "oracle_render_gtdepth", "oracle_render", "local")
GRASPERS = ("rim_grasp", "graspnet_guided", "contact_graspnet")
DETECTORS = ("ground_truth", "sam3")
GENERATORS = ("none", "qwen_sdxl")
NAVIGATORS = ("waypoints", "nav2")
CONFIG_FILES = ("scene", "robot", "gates", "modes")
ROOT_ENV = "BIO_DEMO_ROOT"


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class XyzRpy:
    xyz_m: Vec3
    rpy_rad: Vec3

    def T(self) -> Mat:
        return T_from_xyz_rpy(self.xyz_m, self.rpy_rad)


@dataclass(frozen=True)
class UsdPaths:
    scene: str
    overrides: str
    scene_root: str
    robot_root: str


@dataclass(frozen=True)
class Frames:
    map: str
    odom: str
    base_footprint: str
    base_link: str
    lift_link: str
    ee_link: str
    wrist_cam: str
    plate: str
    tag_slab: str
    tag_hood: str
    hood_base: str


@dataclass(frozen=True)
class Tag:
    size_m: float
    position_m: Vec3
    normal: Vec3
    note: str


@dataclass(frozen=True)
class Tags:
    family: str
    marker_fraction: float
    slab_id: int
    hood_id: int
    prim_root: str
    map: dict[int, Tag]


@dataclass(frozen=True)
class Slab:
    prim: str
    height_m: float
    x_range_m: Vec2
    y_range_m: Vec2


@dataclass(frozen=True)
class PlaceTarget:
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class Hood:
    prim: str
    chamber_prim: str
    base_height_m: float
    chamber_x_range_m: Vec2
    chamber_y_range_m: Vec2
    chamber_top_m: float
    sash_joint: str
    sash_travel_m: Vec2
    sash_open_m: float
    joint_command_topic: str
    joint_state_topic: str
    place_target: PlaceTarget


@dataclass(frozen=True)
class Fridge:
    prim: str
    body_prim: str
    joint_command_topic: str
    joint_state_topic: str
    open_door_orients: dict[str, tuple[float, float, float, float]]


@dataclass(frozen=True)
class Plate:
    prim: str
    mesh_prim: str
    length_m: float
    width_m: float
    height_m: float
    mass_kg: float
    O_in_prim_rotation: tuple[Vec3, Vec3, Vec3]

    def T_prim_O(self) -> Mat:
        return make_T(np.asarray(self.O_in_prim_rotation, dtype=float), [0.0, 0.0, 0.0])


@dataclass(frozen=True)
class Collision:
    slab_thickness_m: float
    slab_front_padding_m: float
    hood_wall_m: float
    hood_front_lip_x_m: float
    hood_shell_bottom_m: float
    sash_x_range_m: Vec2
    sash_height_m: float


@dataclass(frozen=True)
class Station:
    forward_m: float
    left_m: float
    yaw_rad: float
    staging_m: float
    via_m: tuple[Vec2, ...]


@dataclass(frozen=True)
class Stations:
    slab: Station
    hood: Station


@dataclass(frozen=True)
class OccupancyMap:
    yaml: str


@dataclass(frozen=True)
class PhysicsAuthoring:
    gpu_dynamics: bool
    steps_per_second: int


@dataclass(frozen=True)
class PlateMaterial:
    mdl: str
    glass_color: Vec3
    glass_ior: float
    frosting_roughness: float
    absorption_depth_m: float
    thin_walled: bool
    cast_shadows: bool


@dataclass(frozen=True)
class PlateAuthoring:
    scale: Vec3
    yaw_rad: float
    static_friction: float
    dynamic_friction: float
    restitution: float
    material: PlateMaterial


@dataclass(frozen=True)
class Drive:
    kind: str
    stiffness: float
    damping: float
    max_force: float


@dataclass(frozen=True)
class Light:
    position_m: Vec3
    rotate_xyz_deg: Vec3
    width_m: float
    height_m: float
    intensity: float
    kelvin: float


@dataclass(frozen=True)
class Lights:
    prim_root: str
    hide: tuple[str, ...]
    hood: dict[str, Light]
    fridge: dict[str, Light]


@dataclass(frozen=True)
class Room:
    min_xy_m: Vec2
    max_xy_m: Vec2
    ceiling_height_m: float


@dataclass(frozen=True)
class Sky:
    texture: str
    intensity: float
    rotate_z_deg: float


@dataclass(frozen=True)
class Troffers:
    size_m: Vec2
    centres_xy_m: tuple[Vec2, ...]
    drop_m: float
    panel_drop_m: float
    intensity: float
    kelvin: float
    panel_color: Vec3
    panel_intensity: float


@dataclass(frozen=True)
class TileTexture:
    tile_m: float
    tiles: int
    px_per_tile: int
    grout_m: float
    tile_srgb: Vec3
    tile_jitter: float
    mottle: float
    grout_srgb: Vec3
    tile_roughness: float
    grout_roughness: float
    grout_depth: float
    seed: int


@dataclass(frozen=True)
class PbrMaterial:
    diffuse: Vec3
    roughness: float
    metallic: float
    specular: float
    albedo_texture: str
    roughness_texture: str
    normal_texture: str
    texture_period_m: float


@dataclass(frozen=True)
class GlassMaterial:
    color: Vec3
    ior: float
    frosting_roughness: float
    thin_walled: bool


@dataclass(frozen=True)
class Window:
    mesh: str
    glass_min_area_m2: float
    glass_normal_min_cos: float
    frame: str
    glass: str


@dataclass(frozen=True)
class ShaderInputs:
    floats: dict[str, dict[str, float]]
    bools: dict[str, dict[str, bool]]
    textures: dict[str, dict[str, str]]


@dataclass(frozen=True)
class EnhancedTexture:
    source: str
    denoise_px: int
    sharpen: float
    sigma_px: float


@dataclass(frozen=True)
class Look:
    prim_root: str
    textures_dir: str
    hide: tuple[str, ...]
    room: Room
    sky: Sky
    troffers: Troffers
    textures: dict[str, TileTexture]
    enhanced_textures: dict[str, EnhancedTexture]
    materials: dict[str, PbrMaterial]
    glass: dict[str, GlassMaterial]
    bindings: dict[str, str]
    window: Window
    shader_inputs: ShaderInputs


@dataclass(frozen=True)
class Door:
    opening_x_range_m: Vec2
    wall_y_m: float
    wall_thickness_m: float
    opening_height_m: float
    leaf_height_m: float
    leaf_thickness_m: float
    leaf_setback_m: float
    lining_m: float
    gap_m: float
    architrave_width_m: float
    architrave_depth_m: float
    handle_height_m: float
    handle_inset_m: float
    kick_plate_height_m: float
    leaf_mass_kg: float
    open_limit_deg: float
    drive: Drive
    materials: dict[str, str]


@dataclass(frozen=True)
class AirConditioner:
    wall_y_m: float
    centre_x_m: float
    top_m: float
    length_m: float
    depth_m: float
    height_m: float
    front_radius_m: float
    louvre_height_m: float
    materials: dict[str, str]


@dataclass(frozen=True)
class Drapes:
    wall_y_m: float
    rod_x_range_m: Vec2
    rod_height_m: float
    rod_offset_m: float
    rod_diameter_m: float
    bottom_m: float
    panels_x_m: tuple[Vec2, ...]
    pleat_pitch_m: float
    pleat_depth_m: float
    segments_per_pleat: int
    materials: dict[str, str]


@dataclass(frozen=True)
class Fixtures:
    prim_root: str
    door: Door
    air_conditioner: AirConditioner
    drapes: Drapes


@dataclass(frozen=True)
class RoomCamera:
    prim: str
    position_m: Vec3
    look_dir: Vec3
    focal_length_mm: float
    horizontal_aperture_mm: float
    # ROS publisher for recording (headless runs have no viewport to capture).
    rgb_topic: str
    frame_id: str
    width: int
    height: int
    frame_skip: int


@dataclass(frozen=True)
class PreservedXform:
    translate: Vec3
    rotateYXZ: Vec3


@dataclass(frozen=True)
class Markers:
    prim_root: str
    line_width_m: float
    height_m: float
    colors: dict[str, Vec3]


@dataclass(frozen=True)
class Prop:
    asset: str
    position_m: Vec3
    yaw_deg: float
    physics: str


@dataclass(frozen=True)
class Props:
    prim_root: str
    assets_root: str
    gap_m: float
    items: dict[str, Prop]


@dataclass(frozen=True)
class Anchor:
    body: str
    joint: str


@dataclass(frozen=True)
class ArticulationSpec:
    root: str
    state_topic: str
    command_topic: str


@dataclass(frozen=True)
class Authoring:
    physics: PhysicsAuthoring
    plate: PlateAuthoring
    drives: dict[str, Drive]
    lights: Lights
    look: Look
    fixtures: Fixtures
    room_camera: RoomCamera
    preserved_xforms: dict[str, PreservedXform]
    robot_physics_variant: str
    markers: Markers
    anchors: tuple[Anchor, ...]
    articulations: dict[str, ArticulationSpec]
    props: Props
    graphs_root: str
    ground_truth_tf_topic: str
    world_to_odom_topic: str
    odom_child_frame: str
    controller_config: str


@dataclass(frozen=True)
class TourKey:
    t_s: float
    eye_m: Vec3
    target_m: Vec3


@dataclass(frozen=True)
class DemoTour:
    fps: int
    resolution_px: tuple[int, int]
    focal_length_mm: float
    warmup_frames: int
    settle_frames: int
    output: str
    keys: tuple[TourKey, ...]
    door_angle_deg: tuple[Vec2, ...]
    fridge_open: tuple[Vec2, ...]


@dataclass(frozen=True)
class SceneConfig:
    usd: UsdPaths
    frames: Frames
    tags: Tags
    slab: Slab
    hood: Hood
    fridge: Fridge
    plate: Plate
    occupancy_map: OccupancyMap
    collision: Collision
    stations: Stations
    authoring: Authoring
    demo_tour: DemoTour


@dataclass(frozen=True)
class MoveGroups:
    arm: str
    gripper: str
    arm_without_lift: str
    goal_joint_tolerance_rad: float
    goal_lift_tolerance_m: float
    hold_tolerance_rad: float


@dataclass(frozen=True)
class Lift:
    joint: str
    min_m: float
    max_m: float
    column_length_m: float
    max_velocity_mps: float
    pin_tolerance_m: float
    arm_mount_above_rod_m: float
    rod_mount_above_base_link_m: float


@dataclass(frozen=True)
class Gripper:
    joints: tuple[str, ...]
    finger_travel_m: float
    open_width_m: float
    tcp_in_ee: XyzRpy


@dataclass(frozen=True)
class WristCamera:
    frame: str
    rgb_topic: str
    depth_topic: str
    info_topic: str
    width_px: int
    height_px: int
    fx_px: float
    fy_px: float
    cx_px: float
    cy_px: float
    mount_in_ee: XyzRpy
    optical_in_mount: XyzRpy

    def K(self) -> Mat:
        return np.array([[self.fx_px, 0.0, self.cx_px], [0.0, self.fy_px, self.cy_px], [0.0, 0.0, 1.0]])

    def T_ee_cam(self) -> Mat:
        return compose(self.mount_in_ee.T(), self.optical_in_mount.T())


@dataclass(frozen=True)
class Approach:
    max_speed_mps: float
    cruise_speed_mps: float
    min_speed_mps: float
    max_turn_rps: float
    gain_along: float
    gain_lateral: float
    gain_heading: float
    final_turn_gain: float
    min_turn_rps: float
    rate_hz: float
    axis_lead_m: float
    track_max_heading_rad: float
    track_max_lateral_m: float
    lead_per_lateral: float
    max_lead_m: float


@dataclass(frozen=True)
class Base:
    footprint_half_length_m: float
    footprint_half_width_m: float
    footprint_padding_m: float
    arm_mount_ahead_m: float
    cmd_vel_topic: str
    approach: Approach
    odom_topic: str


@dataclass(frozen=True)
class Scripted:
    joint_speed_rps: float
    lift_speed_mps: float
    min_segment_s: float
    cartesian_step_m: float


@dataclass(frozen=True)
class Manipulation:
    grasp_tilt_rad: float
    tcp_height_m: float
    squeeze_m: float
    pre_grasp_m: float
    lift_m: float
    lift_back_m: float
    pre_place_m: float
    hood_lift_m: float
    park_lift_m: float
    release_height_m: float
    retreat_m: float
    carry_tcp_in_base_m: Vec3
    stow_joints: dict[str, float]
    home_joints: dict[str, float]
    velocity_scale: float
    acceleration_scale: float
    cartesian_step_m: float
    planning_time_s: float
    gripper_motion_s: float
    scripted: Scripted
    finger_links: tuple[str, ...]
    surface_contact_links: tuple[str, ...]


@dataclass(frozen=True)
class Prompt:
    text: str
    confidence_threshold: float


@dataclass(frozen=True)
class Perception:
    prompts: tuple[Prompt, ...]
    z_range_m: tuple[float, float]
    top_band_m: float
    depth_scale_16u: float
    look_joints: dict[str, float]


@dataclass(frozen=True)
class ContactGraspNet:
    gripper_depth_m: float
    z_range_m: tuple[float, float]
    forward_passes: int
    max_approach_tilt_rad: float
    top_k: int
    finger_margin_m: float
    local_regions: bool
    filter_grasps: bool


@dataclass(frozen=True)
class RobotConfig:
    move_group: MoveGroups
    lift: Lift
    gripper: Gripper
    wrist_camera: WristCamera
    base: Base
    manipulation: Manipulation
    perception: Perception
    contact_graspnet: ContactGraspNet


@dataclass(frozen=True)
class SceneGates:
    config_vs_usd_tolerance_m: float
    tag_position_tolerance_m: float
    height_tolerance_m: float
    min_surface_points: int


@dataclass(frozen=True)
class TagServoBudget:
    tag_servo_tolerance_m: float
    execution_error_m: float
    perception_error_m: float
    clearance_fraction: float


@dataclass(frozen=True)
class NavGates:
    timeout_s: float
    station_position_tolerance_m: float
    station_yaw_tolerance_rad: float
    max_transform_age_s: float
    station_clearance_m: float
    min_casework_clearance_m: float


@dataclass(frozen=True)
class ApproachGates:
    along_tolerance_m: float
    lateral_tolerance_m: float
    yaw_tolerance_rad: float
    timeout_s: float
    max_travel_margin_m: float
    max_final_turn_rad: float
    max_realign_passes: int


@dataclass(frozen=True)
class ManipulationGates:
    min_cartesian_fraction: float
    held_width_tolerance_m: float
    carry_tilt_tolerance_rad: float
    motion_timeout_s: float
    sash_tolerance_m: float
    sash_timeout_s: float
    settle_velocity_rps: float
    settle_timeout_s: float
    held_distance_m: float
    hold_min_rise_m: float
    hold_dwell_s: float
    hold_max_slip_m: float


@dataclass(frozen=True)
class PlaceGates:
    final_position_tolerance_m: float
    final_tilt_tolerance_rad: float
    vertical_approach_tolerance_rad: float


@dataclass(frozen=True)
class PerceptionGates:
    service_timeout_s: float
    grasp_timeout_s: float
    min_plate_points: int
    size_tolerance_m: float
    settle_s: float


@dataclass(frozen=True)
class GatesConfig:
    scene: SceneGates
    tag_servo_budget: TagServoBudget
    nav: NavGates
    approach: ApproachGates
    manipulation: ManipulationGates
    place: PlaceGates
    perception: PerceptionGates


@dataclass(frozen=True)
class Services:
    segmentation: str
    grasp_proposals: str


@dataclass(frozen=True)
class ModesConfig:
    place_mode: str
    navigator: str
    grasper: str
    detector: str
    generator: str
    services: Services


@dataclass(frozen=True)
class Config:
    root: Path
    scene: SceneConfig
    robot: RobotConfig
    gates: GatesConfig
    modes: ModesConfig

    def path(self, relative: str) -> Path:
        return (self.root / relative).resolve()


def _build(tp: Any, data: Any, where: str) -> Any:
    if is_dataclass(tp):
        if not isinstance(data, Mapping):
            raise ConfigError(f"{where}: expected a mapping, got {type(data).__name__}")
        hints = get_type_hints(tp)
        names = [f.name for f in fields(tp)]
        missing = [n for n in names if n not in data]
        unknown = [k for k in data if k not in names]
        if missing or unknown:
            raise ConfigError(f"{where}: missing keys {missing}, unknown keys {unknown}")
        return tp(**{n: _build(hints[n], data[n], f"{where}.{n}") for n in names})
    origin = get_origin(tp)
    if origin is tuple:
        args = get_args(tp)
        if not isinstance(data, (list, tuple)):
            raise ConfigError(f"{where}: expected a list, got {type(data).__name__}")
        if len(args) == 2 and args[1] is Ellipsis:
            return tuple(_build(args[0], v, f"{where}[{i}]") for i, v in enumerate(data))
        if len(data) != len(args):
            raise ConfigError(f"{where}: expected {len(args)} values, got {len(data)}")
        return tuple(_build(a, v, f"{where}[{i}]") for i, (a, v) in enumerate(zip(args, data)))
    if origin is dict:
        kt, vt = get_args(tp)
        if not isinstance(data, Mapping):
            raise ConfigError(f"{where}: expected a mapping, got {type(data).__name__}")
        return {_build(kt, k, f"{where}.<key>"): _build(vt, v, f"{where}.{k}") for k, v in data.items()}
    if tp is float:
        if isinstance(data, bool) or not isinstance(data, (int, float)):
            raise ConfigError(f"{where}: expected a number, got {data!r}")
        return float(data)
    if tp is int:
        if isinstance(data, bool) or not isinstance(data, int):
            raise ConfigError(f"{where}: expected an integer, got {data!r}")
        return data
    if tp in (bool, str):
        if not isinstance(data, tp):
            raise ConfigError(f"{where}: expected {tp.__name__}, got {data!r}")
        return data
    raise ConfigError(f"{where}: unsupported config type {tp!r}")


def plate_half_extents(length_m: float, width_m: float, yaw_rad: float) -> Vec2:
    c, s = abs(np.cos(yaw_rad)), abs(np.sin(yaw_rad))
    return float(c * length_m / 2 + s * width_m / 2), float(s * length_m / 2 + c * width_m / 2)


def hood_clearances(scene: SceneConfig) -> dict[str, float]:
    t, h = scene.hood.place_target, scene.hood
    hx, hy = plate_half_extents(scene.plate.length_m, scene.plate.width_m, t.yaw_rad)
    return {
        "front_m": t.x_m - hx - h.chamber_x_range_m[0],
        "back_m": h.chamber_x_range_m[1] - (t.x_m + hx),
        "right_m": t.y_m - hy - h.chamber_y_range_m[0],
        "left_m": h.chamber_y_range_m[1] - (t.y_m + hy),
    }


def tag_servo_budget(cfg: Config) -> GateCheck:
    b = cfg.gates.tag_servo_budget
    total = b.tag_servo_tolerance_m + b.execution_error_m + b.perception_error_m
    limit = b.clearance_fraction * min(hood_clearances(cfg.scene).values())
    return gate_max("tag_servo_error_budget", total, limit, "m")


def _ordered(name: str, r: Vec2, problems: list[str]) -> None:
    if not r[0] < r[1]:
        problems.append(f"{name}: range {r} is not increasing")


def validate(cfg: Config) -> None:
    s, r, problems = cfg.scene, cfg.robot, []
    for name, rng in (("slab.x_range_m", s.slab.x_range_m), ("slab.y_range_m", s.slab.y_range_m),
                      ("hood.chamber_x_range_m", s.hood.chamber_x_range_m),
                      ("hood.chamber_y_range_m", s.hood.chamber_y_range_m),
                      ("hood.sash_travel_m", s.hood.sash_travel_m),
                      ("lift", (r.lift.min_m, r.lift.max_m))):
        _ordered(name, rng, problems)
    if not s.hood.sash_travel_m[0] <= s.hood.sash_open_m <= s.hood.sash_travel_m[1]:
        problems.append(f"hood.sash_open_m {s.hood.sash_open_m} outside travel {s.hood.sash_travel_m}")
    if s.hood.chamber_top_m <= s.hood.base_height_m:
        problems.append("hood.chamber_top_m must be above hood.base_height_m")
    for key, tag_id, frame in (("slab_id", s.tags.slab_id, s.frames.tag_slab),
                               ("hood_id", s.tags.hood_id, s.frames.tag_hood)):
        if tag_id not in s.tags.map:
            problems.append(f"tags.{key} {tag_id} is not in tags.map")
        if frame != f"tag_{tag_id}":
            problems.append(f"frame {frame!r} does not match tags.{key} {tag_id}")
    for tag_id, tag in s.tags.map.items():
        if abs(np.linalg.norm(tag.normal) - 1.0) > 1e-6 or abs(tag.normal[2]) > 1e-6:
            problems.append(f"tag {tag_id}: normal must be a horizontal unit vector")
        if tag.size_m <= 0:
            problems.append(f"tag {tag_id}: size_m must be positive")
    p = s.plate
    if not is_rigid(p.T_prim_O()):
        problems.append("plate.O_in_prim_rotation is not a rotation matrix")
    if min(p.length_m, p.width_m, p.height_m, p.mass_kg) <= 0:
        problems.append("plate dimensions and mass must be positive")
    if p.width_m >= r.gripper.open_width_m:
        problems.append(f"plate.width_m {p.width_m} does not fit the open gripper {r.gripper.open_width_m}")
    if 2 * r.gripper.finger_travel_m < r.gripper.open_width_m - p.width_m:
        problems.append("gripper cannot close onto the plate width")
    clear = hood_clearances(s)
    if min(clear.values()) <= 0:
        problems.append(f"hood.place_target puts the plate outside the chamber: {clear}")
    else:
        budget = tag_servo_budget(cfg)
        if not budget.passed:
            problems.append(f"tag servo budget {budget.value:.4f} m exceeds "
                            f"{budget.limit:.4f} m (fraction of the smallest hood clearance)")
    for name, value, allowed in (("place_mode", cfg.modes.place_mode, PLACE_MODES),
                                 ("grasper", cfg.modes.grasper, GRASPERS),
                                 ("detector", cfg.modes.detector, DETECTORS),
                                 ("generator", cfg.modes.generator, GENERATORS),
                                 ("navigator", cfg.modes.navigator, NAVIGATORS)):
        if value not in allowed:
            problems.append(f"modes.{name} {value!r} not in {allowed}")
    for name, prop in s.authoring.props.items.items():
        if prop.physics not in ("dynamic", "static"):
            problems.append(f"authoring.props.items.{name}.physics must be dynamic or static")
    for name, drive in s.authoring.drives.items():
        if drive.kind not in ("linear", "angular"):
            problems.append(f"authoring.drives.{name}.kind must be linear or angular")
    look = s.authoring.look
    for path, name in list(look.bindings.items()) + [(look.window.mesh, look.window.frame)]:
        if name not in look.materials:
            problems.append(f"authoring.look: {path} binds undefined material {name!r}")
    fx = s.authoring.fixtures
    for owner, names in (("door", fx.door.materials), ("air_conditioner", fx.air_conditioner.materials),
                         ("drapes", fx.drapes.materials)):
        for role, name in names.items():
            if name not in look.materials:
                problems.append(f"authoring.fixtures.{owner}.materials.{role} {name!r} is not in look.materials")
    _ordered("authoring.fixtures.door.opening_x_range_m", fx.door.opening_x_range_m, problems)
    tour = s.demo_tour
    times = [k.t_s for k in tour.keys]
    if len(times) < 2 or any(b <= a for a, b in zip(times, times[1:])):
        problems.append("demo_tour.keys: need two or more keys with increasing t_s")
    for name, track in (("door_angle_deg", tour.door_angle_deg), ("fridge_open", tour.fridge_open)):
        if any(b[0] <= a[0] for a, b in zip(track, track[1:])):
            problems.append(f"demo_tour.{name}: times must increase")
    if look.window.glass not in look.glass:
        problems.append(f"authoring.look.window.glass {look.window.glass!r} is not in look.glass")
    _ordered("authoring.look.room x", (look.room.min_xy_m[0], look.room.max_xy_m[0]), problems)
    _ordered("authoring.look.room y", (look.room.min_xy_m[1], look.room.max_xy_m[1]), problems)
    if problems:
        raise ConfigError("invalid configuration:\n  " + "\n  ".join(problems))


def default_root() -> Path:
    env = os.environ.get(ROOT_ENV)
    return Path(env).resolve() if env else Path(__file__).resolve().parents[3]


def load_yaml(path: Path) -> Any:
    if not path.is_file():
        raise ConfigError(f"missing config file {path}")
    with path.open() as f:
        return yaml.safe_load(f)


def load_config(root: Path | None = None, overrides: Mapping[str, Any] | None = None) -> Config:
    root = Path(root).resolve() if root else default_root()
    raw = {name: load_yaml(root / "configs" / f"{name}.yaml") for name in CONFIG_FILES}
    for name, value in (overrides or {}).items():
        raw[name] = value
    cfg = Config(
        root=root,
        scene=_build(SceneConfig, raw["scene"], "scene"),
        robot=_build(RobotConfig, raw["robot"], "robot"),
        gates=_build(GatesConfig, raw["gates"], "gates"),
        modes=_build(ModesConfig, raw["modes"], "modes"),
    )
    validate(cfg)
    return cfg
