---
title: Scene
description: The packaged Bio-1 lab scene, its contents, ROS topics and physical parameters.
---

# Scene

The demo runs in a digital twin of the Bio-1 laboratory: the room, the slab with the
96-well plate, the fume hood `hood_2`, a fridge, an incubator, a door, and the Scout Mini
+ lift + Piper robot with its ROS 2 graphs.

<figure class="video">
  <video controls muted loop playsinline preload="metadata"
         width="1280" height="720" poster="../media/tour_poster.jpg"
         aria-label="Camera fly-through of the Bio-1 lab scene">
    <source src="../media/tour.mp4" type="video/mp4">
    Your browser cannot play embedded video. <a href="../media/tour.mp4">Download the scene tour</a>.
  </video>
  <figcaption>Camera fly-through of the lab: bench, fume hood, plate on the slab and the robot.</figcaption>
</figure>

<div class="grid" markdown>

![Bench and windows](media/scene_lab.jpg)

![Fume hood and its floor marker](media/scene_hood.jpg)

![Well plate on the slab](media/scene_plate.jpg)

</div>

## The scene package

The scene ships as a release asset, `bio_demo_scene.tar.gz`: the composed scene flattened
into one layer, every texture and material it uses, a small parameter layer on top, and
tools to check it. Paths are relative, so the folder works anywhere.

```text
bio_demo_scene/
├── bio_demo_scene.usda        ← open this: params.usda over scene_flat.usdc
├── scene_flat.usdc            the flattened scene
├── params.yaml                editable physical parameters
├── params.usda                generated from params.yaml
├── config/ros2_controllers.yaml
├── assets/                    textures, MDLs
├── physics_fingerprint.json   every physics property at export
├── tools/                     validate.py, apply_params.py, fingerprint.py
└── MANIFEST.sha256
```

Installing it is step 3 of [Getting started](getting-started.md#3-get-the-scene). The
package's own
[README](https://github.com/Shirish2004/bio-demo/blob/main/export/README.md) covers it in
full, including opening it in Isaac Sim without this repository.

## What is in the stage

| Prim | Contents |
|---|---|
| `/World/scene_1` | Lab, slab, fume hood `hood_2`, fridge, incubator, well plate |
| `/World/scout_mini_piper` | Scout Mini + lift + Piper articulation and its ROS graphs |
| `/World/bio_demo_graphs` | Hood, fridge, incubator and door joint topics; room camera; ground-truth TF |
| `/World/bio_demo_props` | Lab props (chairs, boxes, instruments) |
| `/PhysicsScene` | PhysX settings |

## Topics

| Topic | Contents |
|---|---|
| `/mini_piper/gripper_camera/left/{rgb,depth,camera_info}` | Wrist camera |
| `/mini_piper/cmd_vel` | Base velocity command |
| `/joint_states`, `/controller_manager/...` | ros2_control |
| `/odom` | Base odometry |
| `/ground_truth/tf` | Ground-truth poses of the robot and the plate |
| `/room_cam/rgb` | Fixed room camera used for the trial video |
| `/hood/joint_command`, `/hood/joint_states` | Hood sash; `/fridge/…`, `/incubator/…`, `/door/…` follow the same pattern |

## Changing physical parameters

Edit `release/bio_demo_scene/params.yaml`, then apply:

```bash
cd release/bio_demo_scene
pixi run apply-params
pixi run validate     # lists every property that now differs from the export
```

| Example | Key |
|---|---|
| Lift speed | `joints.lift_joint.physx_max_joint_velocity` |
| Lift travel | `joints.lift_joint.upper_limit` |
| Lift drive | `joints.lift_joint.drive.stiffness`, `damping`, `max_force` |
| Plate mass | `bodies.well_plate.mass_kg` |
| Plate friction | `materials.plate_grip` |

!!! warning "Keep the ROS side in step"
    MoveIt's `joint_limits.yaml`, the robot URDF and `configs/robot.yaml` carry their own
    copies of the lift limits and speeds.

## Good to know

- Viewport lighting mode **Stage Lights** shows the hood and fridge interior lights;
  **Default** hides them.
- The plate's clear `OmniGlass` material is invisible to RTX depth, as clear plastic largely
  is to real depth sensors.
- Do not **Save** the stage while it plays: the simulator writes physics state into open
  layers. Make changes through `params.yaml` or in your own layer.
- Units: metres, kilograms, seconds; revolute limits in degrees (USD convention).
