# Scene

The demo runs in a digital twin of the Bio-1 laboratory: the room, the slab with the
96-well plate, the fume hood `hood_2`, a fridge, an incubator, a north-wall door, and the
Scout Mini + lift + Piper robot with its ROS 2 graphs.

<p align="center">
  <a href="media/tour.mp4"><img src="media/tour.gif" width="80%" alt="Camera tour of the Bio-1 lab"></a>
  <br><em>Camera tour of the lab. <a href="media/tour.mp4">Full video</a>.</em>
</p>

| | | |
|---|---|---|
| ![Lab overview](media/scene_lab.jpg) | ![Fume hood and pick/place markers](media/scene_hood.jpg) | ![Well plate on the slab](media/scene_plate.jpg) |
| Bench and windows | Fume hood `hood_2` with its floor marker | 96-well plate on the slab (clear `OmniGlass`) |

The scene comes in two forms:

| | Packaged scene | Source scene |
|---|---|---|
| For | Running the demo | Changing the scene |
| Entry file | `release/bio_demo_scene/bio_demo_scene.usda` | `Scene/scene_with_robot.usd` + `Scene/sim_overrides.usda` |
| Dependencies | None outside its folder | The original Bio-1 asset tree |
| Parameters | `params.yaml` in the package | `configs/scene.yaml: authoring` |

## The packaged scene

A self-contained folder: the composed scene flattened into one layer, every texture and
material it references, a small parameter layer on top, and tools to check it. Paths are
relative, so the folder can be copied anywhere. The full description ships inside the
archive as its README ([export/README.md](../export/README.md)); the essentials:

```
bio_demo_scene/
  bio_demo_scene.usda        open this: params.usda over scene_flat.usdc
  scene_flat.usdc            the flattened scene
  params.yaml / params.usda  editable physical parameters and the layer generated from them
  config/ros2_controllers.yaml
  assets/                    textures, MDLs
  physics_fingerprint.json   every physics property at export
  tools/                     validate.py, apply_params.py, fingerprint.py (plain usd-core)
  MANIFEST.sha256
```

To open it outside this repository:

1. `pixi run apply-params` in the package folder (rerun after moving it).
2. `pixi run validate` must print `OK`.
3. Start Isaac Sim with the ROS 2 bridge enabled before the stage opens:
   ```bash
   export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
   ~/isaacsim/isaac-sim.sh --/isaac/startup/ros_bridge_extension=isaacsim.ros2.bridge
   ```
4. **File > Open** `bio_demo_scene.usda`, wait for loading to finish, set the viewport
   lighting mode to **Stage Lights**, press **Play**.

To change a physical parameter (lift speed, joint limits, drive gains, masses, friction),
edit `params.yaml` and run `pixi run apply-params`. `validate` then lists exactly the
properties that differ from the export.

### Topics published by the scene

| Topic | Contents |
|---|---|
| `/mini_piper/gripper_camera/left/{rgb,depth,camera_info}` | Wrist camera |
| `/mini_piper/cmd_vel` | Base velocity command |
| `/joint_states`, `/controller_manager/...` | ros2_control |
| `/odom` | Base odometry |
| `/ground_truth/tf` | Ground-truth poses of the robot and the plate |
| `/room_cam/rgb` | Fixed room camera used for the trial video |
| `/hood/joint_command`, `/hood/joint_states` | Hood sash; `/fridge/...`, `/incubator/...` and `/door/...` follow the same pattern |

## Authoring the source scene

Scene changes are never made in the source USD files. Everything the demo adds or fixes
(physics on the robot, the plate's material and mass, the hood sash joint, room lighting and
textures, the door, cameras, ROS graphs) is written into one override layer,
`Scene/sim_overrides.usda`, by a script that reads `configs/scene.yaml: authoring`. The
layer is regenerated, not edited by hand.

Start the simulator with a window and keep the timeline **stopped** (not paused) while
editing:

```bash
pixi run sim
pixi run open-stage                 # with usd.scene pointing at scene_with_robot.usd
pixi run scene-setup                # rebuild Scene/sim_overrides.usda from configs/scene.yaml
pixi run check-scene                # measure the stage and gate it against configs/
```

`pixi run -e core textures` regenerates the floor and ceiling textures after changing
`authoring.look.textures`.

Notes:

- The robot asset's `Physics` variant has no default. `authoring.robot_physics_variant`
  selects it; without it there is no articulation and ros2_control does not start.
- Runtime toggles (cameras, viewport, checkpoint poses) live only in the session layer and
  are cleared by `pixi run reset`. Do not save them into the override layer.
- Do not save the stage while the simulation is playing: the simulator writes physics state
  back into open layers.

## Exporting a new package

```bash
pixi run export-scene       # stops the sim and packages from disk into ../../../release/bio_demo_scene
pixi run export-validate    # fingerprint, validate and checksum outside the simulator: must print OK
```

`export-validate` uses plain `usd-core` in its own environment, not the simulator, so it
checks the files as they are on disk. The physics fingerprint of the package is compared
against the source scene; the last export matched on all 2057 physics prims with zero
differences. Archive the folder with:

```bash
cd ../../../release && tar czf bio_demo_scene.tar.gz bio_demo_scene
```
