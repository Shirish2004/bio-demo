# bio_demo

Autonomous 96-well plate pick and place in the Bio-1 laboratory digital twin, built on
Isaac Sim 6 and ROS 2 Jazzy.

A Scout Mini mobile base with a vertical lift and a Piper 6-DoF arm starts at its spawn
pose, drives to the slab, locates the well plate with its wrist camera, picks it, carries
it to the fume hood (`hood_2`) and places it on the chamber floor. Every stage is gated on
numeric checks, and every trial leaves a JSONL record and videos behind.

| | |
|---|---|
| Simulator | Isaac Sim 6.2, RTX rendering, PhysX, ROS 2 bridge over Zenoh |
| Manipulation | MoveIt 2 (`arm` group, lift held fixed during arm motions) |
| Perception | SAM3 segmentation on the wrist camera, plate pose fitted on the support plane |
| Grasping | Pre-defined top-down grasp or Contact-GraspNet-guided grasp position |
| Placement | Transform from the grasp-time relation, `T_G* = T_O* · inv(T_O_in_G)` |
| Navigation | Pre-planned waypoint routes (default) or Nav2 |

## Results

The full chain (spawn, slab, pick, hood, place) passes in `task` mode, seed 0:

| Configuration | Detection error | Slip | Final place error | Plate tilt |
|---|---|---|---|---|
| Ground-truth pose, top-down grasp | n/a | 2.3 mm | 1.99 mm | < 0.001° |
| SAM3 pose, top-down grasp | 0.99 mm / 0.21° | 7.3 mm | 3.0 mm | < 0.001° |
| SAM3 pose, GraspNet-guided grasp | 1.09 mm / 0.25° | 4.4 mm | 5.3 mm | < 0.001° |

Place gate: 15 mm position, 0.05 rad tilt. These are single-seed runs; they show that
the pipeline works, not how often it does. See [docs/results.md](docs/results.md) for the
details and known limitations.

## Quick start

Assumes Isaac Sim 6.x in `~/isaacsim`, [pixi](https://pixi.sh) ≥ 0.68, an NVIDIA RTX GPU,
and the sibling workspaces checked out next to this package (see
[Getting started](docs/getting-started.md)).

```bash
cd sim_ws/src/bio_demo
pixi install
pixi run build                 # this package + robot description, MoveIt config, perception messages
pixi run -e core test          # unit tests, no simulator needed

pixi run sim-headless          # terminal 1: Isaac Sim (use `pixi run sim` for a window)

pixi run open-stage            # terminal 2: load the scene from configs/scene.yaml
pixi run reset                 # stop, clear runtime state, enable cameras, play
pixi run up-headless           # Zenoh, robot bringup, MoveIt, SAM3 / GraspNet servers as selected
pixi run run-task --mode task --seed 0
```

Results land in `outputs/<trial>/`: `events.jsonl`, `room.mp4`, `wrist.mp4` and the
perception overlays.

## Documentation

| Document | Contents |
|---|---|
| [Getting started](docs/getting-started.md) | Requirements, workspace layout, scene, configuration, build |
| [Running trials](docs/running.md) | Simulator loop, `run-task` options, checkpoints, outputs, troubleshooting |
| [Architecture](docs/architecture.md) | Stages and gates, frames, perception, grasping, placement, configuration files |
| [Scene](docs/scene.md) | Shareable scene package, scene authoring and export |
| [Results](docs/results.md) | Measured trials, findings and open items |
| [Scene package README](export/README.md) | Shipped inside the exported scene archive |

## Repository layout

```
bio_demo/
  configs/          scene.yaml, robot.yaml, gates.yaml, modes.yaml, nav2.yaml, graspnet/
  src/plate_task/   the pipeline: core, scene, nav, perception, grasp, place, motion, ros
  isaac/            scripts run inside the live simulator through its Python server
  launch/           robot.launch.py (bringup + MoveIt), nav.launch.py (Nav2)
  scripts/          stack.sh (starts and stops the ROS side), activate.sh
  export/           scene packaging and validation
  maps/             occupancy map of the lab
  assets/           AprilTag textures, HDRI, generated room textures
  tests/            unit tests, one module per package
  outputs/          trial records and videos (not tracked)
```

## Status

- Implemented: `task` placement mode, waypoint and Nav2 navigation, ground-truth and SAM3
  detection, top-down and GraspNet-guided grasping, hold verification, place verification,
  per-trial recording, shareable scene export.
- Not yet implemented: AprilTag servoing (localization currently comes from simulator
  ground truth), the `copy` / `geometric` / `oracle_render` / `local` placement modes, and
  the paired-seed trial runner.
