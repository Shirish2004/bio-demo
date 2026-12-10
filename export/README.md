# bio_demo scene package

Self-contained Isaac Sim scene of the Bio-1 lab with the Scout Mini + lift + Piper robot,
the well plate, the hood and every OmniGraph (ROS 2 bridge, cameras, ros2_control).
Everything the scene needs is inside this folder; paths are relative, so copy the
folder anywhere and open it.

## Contents

| File | What it is |
|---|---|
| `bio_demo_scene.usda` | **Open this.** Entry layer: `params.usda` over `scene_flat.usdc`. |
| `scene_flat.usdc` | The whole composed scene flattened into one layer: geometry, materials, physics, robot articulation, graphs. |
| `params.usda` | Generated from `params.yaml`; do not edit by hand. |
| `params.yaml` | Physical parameters you may change: joint limits, drive gains, speed limits (lift, arm, gripper, hood sash, doors), body masses, friction materials, ros2_control config. |
| `assets/` | Every texture, MDL and other file the scene references. |
| `config/ros2_controllers.yaml` | ros2_control configuration used by the robot's control graph. |
| `physics_fingerprint.json` | Every physics property of the scene at export (masses, inertia, colliders, joints, limits, drives, materials, rigid-body poses). |
| `tools/` | `validate.py`, `apply_params.py`, `fingerprint.py` (core USD only). |
| `MANIFEST.sha256` | Checksums of every file. |

## Open the scene

Requirements: Isaac Sim 6.x (the scene was exported from 6.2), an RTX GPU. ROS 2 Jazzy
is needed only for the robot's ROS graphs (cameras, odometry, ros2_control).

1. Unpack and check the copy:
   ```
   tar xzf bio_demo_scene.tar.gz && cd bio_demo_scene
   sha256sum -c MANIFEST.sha256 --quiet && echo "copy OK"
   ```
2. Point the robot's ros2_control graph at this folder. This writes the absolute path of
   `config/ros2_controllers.yaml` into `params.usda`; rerun it whenever the folder moves:
   ```
   pixi run apply-params          # or: <isaac-sim>/python.sh tools/apply_params.py
   ```
3. Validate (no simulator needed; expects 0 physics diffs and no paths outside the folder):
   ```
   pixi run validate              # prints OK
   ```
4. Start Isaac Sim with the ROS 2 bridge **enabled before the stage opens** (otherwise the
   ROS graph nodes do not resolve), in the same ROS environment as your ROS nodes:
   ```
   export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
   <isaac-sim>/isaac-sim.sh --/isaac/startup/ros_bridge_extension=isaacsim.ros2.bridge
   ```
5. **File > Open > `bio_demo_scene.usda`** (open this file only; `scene_flat.usdc` and
   `params.usda` are loaded by it). Keep the timeline stopped until it has finished loading.
6. Viewport: lighting mode **Stage Lights** (the default mode hides the hood and fridge
   lights). Press **Play**.

What loads: `/World/scene_1` (lab, slab, fume hood `hood_2`, fridge, incubator, well plate),
`/World/scout_mini_piper` (Scout Mini + lift + Piper articulation and its graphs),
`/World/bio_demo_graphs` (hood/fridge/incubator/door joint topics, room camera, ground-truth
TF), `/World/bio_demo_props`, `/PhysicsScene` (PhysX). Topics: `/mini_piper/...` for the
robot, `/hood/joint_command`, `/room_cam/rgb`, `/ground_truth/tf`, `/odom`.

Do not **Save** over `bio_demo_scene.usda` while playing: the simulator writes physics
state into open layers. Make changes through `params.yaml`, or in your own layer.

## Changing parameters

Edit `params.yaml` (for example `joints.lift_joint.physx_max_joint_velocity` for the lift
speed, `upper_limit` for its travel, `drive.stiffness/damping/max_force` for its drive),
then `pixi run apply-params`. `validate` then lists exactly the properties that differ
from the export, so every change is visible. Keep the ROS side consistent: MoveIt
`joint_limits.yaml` and the URDF carry their own copies of joint limits and speeds.

## Notes

- Units: metres, kilograms, seconds; revolute limits in degrees (USD convention).
- The well plate uses a clear `OmniGlass` material: RTX depth sees through it, as real
  depth sensors largely do with clear plastic.
- Core MDLs (`OmniPBR.mdl`, `OmniGlass.mdl`, ...) ship with every Isaac Sim and are not copied.
- Regenerate this package from the bio_demo repo with `pixi run export-scene`.
