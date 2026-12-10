---
title: Architecture
description: Stages and gates, frames, perception, grasping, placement and configuration of the bio_demo pipeline.
---

# Architecture

## Design principles

<div class="grid cards" markdown>

-   :material-axis-arrow: **Placement is a transform**

    Once the plate is held, the gripper target in the hood follows from the grasp-time
    relation `T_map_G* = T_map_O* · inv(T_G_O)`. No grasp planner runs for placement.

-   :material-ruler-square: **Geometry first**

    The pipeline works end to end with geometric components only. SAM 3 and
    Contact-GraspNet plug in behind the same interfaces, selected in `modes.yaml`.

-   :material-gate: **Every stage is gated**

    Each stage returns a typed `StageResult` (`status`, `reason`, `data`, `diagnostics`)
    with numeric gates. Expected failures never raise; no motion follows a failed gate.

-   :material-file-cog-outline: **No magic numbers**

    Scene measurements live in `scene.yaml`, robot values in `robot.yaml`, every threshold
    in `gates.yaml`.

</div>

## System overview

```mermaid
flowchart TB
    subgraph Sim["Isaac Sim 6.2"]
        Scene[(Lab scene<br/>robot · plate · hood)]
    end
    subgraph ROS["ROS 2 Jazzy · Zenoh · domain 0"]
        Task[run_task]
        MoveIt[move_group]
        Ctrl[ros2_control]
        Loc[ground_truth_localizer]
        Nav[Nav2 · optional]
    end
    subgraph Perception["Perception servers"]
        SAM[SAM 3<br/>/segment]
        CGN[Contact-GraspNet<br/>/graspnet/generate_grasps]
    end
    Scene -- wrist RGB-D · joint states · TF --> Task
    Scene -- /ground_truth/tf --> Loc
    Task -- plan --> MoveIt --> Ctrl --> Scene
    Task -- cmd_vel --> Scene
    Task <--> SAM
    Task <--> CGN
    Task -. goals .-> Nav
```

The simulator, the ROS side and the two perception servers are separate processes, each in
its own pixi environment, connected over Zenoh on ROS domain 0.

## Pipeline

```mermaid
flowchart LR
    subgraph slab ["Stage: slab"]
        direction TB
        N1[Waypoint route] --> N2[Realign] --> N3[Approach] --> N4{{Clearance ≥ 30 mm}}
    end
    subgraph pick ["Stage: pick"]
        direction TB
        P1[Look pose] --> P2{{Detect: size ± 8 mm}} --> P3{{Grasp: ≥ 1 executable}} --> P4[Pick] --> P5{{Hold: rise ≥ 50 mm<br/>slip ≤ 10 mm · tilt ≤ 0.15 rad}}
    end
    subgraph hood ["Stage: hood"]
        direction TB
        H1[Route with held-offset stop] --> H2[Realign + approach] --> H3{{Sash open}}
    end
    subgraph place ["Stage: place"]
        direction TB
        L1[Target from held transform] --> L2[Descend · release · retreat] --> L3{{Final ≤ 15 mm<br/>tilt ≤ 0.05 rad}} --> L4[Park]
    end
    slab --> pick --> hood --> place
```

`run-task --stages` selects any of the four stages; each starts from the state the previous
one left.

??? abstract "Every step and its gates"

    | Step | What happens | Gates (`gates.yaml`) |
    |---|---|---|
    | Navigate to slab | Waypoint route (or Nav2) to a staging pose, then a straight line-tracking approach | Position and yaw tolerance, realign passes, casework clearance ≥ 30 mm (USD colliders) |
    | Look | Lift to 0.56 m, gripper straight down, wrist camera 0.23 m above the plate | Pose reached |
    | Detect | SAM 3 + support-plane fit, or simulator ground truth | Point count; fitted size vs plate footprint ± 8 mm |
    | Grasp | Candidates from the selected grasper, filtered for reach and approach direction | At least one executable grasp |
    | Pick | Pre-grasp, straight descent, close, lift, in the MoveIt `arm` group | Cartesian fraction ≥ 0.98; gripper width within 4 mm of plate width |
    | Carry / hold | Plate level, risen and fixed to the gripper after a 2 s dwell | Tilt ≤ 0.15 rad; rise ≥ 50 mm; slip ≤ 10 mm |
    | Navigate to hood | Route to the hood; the stop backs off by the held-grasp offset | As for the slab |
    | Sash | Hood sash to its working height | Within 20 mm, timeout |
    | Place | Gripper target from the held transform; pre-place, descend, release, retreat | Cartesian fraction |
    | Verify | Plate pose in the hood against the target | Position ≤ 15 mm; tilt ≤ 0.05 rad |
    | Park | Arm home, lift to 0.10 m | |

## Frames and conventions

| Logical frame | TF frame | Notes |
|---|---|---|
| `map` | `world` | Simulator world, z up |
| `base_link` | `base_link` | Scout Mini base |
| `ee_link` (`G`) | `gripper_base_link` | TCP offset `robot.yaml: gripper.tcp_in_ee`; +z approach, +y closing |
| `wrist_cam` | `gripper_left_camera_optical_link` | Optical convention |
| `plate` (`O`) | n/a | Bottom centre of the footprint, z up, x along the 127.76 mm side |

- Metres and radians internally; millimetres and degrees only in logs, always labelled.
- Transforms are 4×4 homogeneous matrices named `T_<to>_<from>`.

## Localization and navigation

!!! info "Localization uses simulator ground truth"
    `ground_truth_localizer` publishes `map → odom` from the scene's ground-truth TF.
    AprilTag servoing is planned; the tags are already in the scene.

=== "Waypoints (default)"

    Turn-drive-turn routes through fixed via points on clear floor, then a line-tracking
    realignment onto the station axis and a straight approach. Needs no Nav2; faster and
    more repeatable in this room.

=== "Nav2"

    Nav2 with the lab occupancy map (`maps/lab.yaml`) and the robot footprint
    (0.344 × 0.293 m). The last stretch is still the line-tracking approach.

Station poses are in `configs/scene.yaml: stations`, relative to the slab and the hood.

## Manipulation

- MoveIt 2 plans arm motions in the SRDF `arm` group (joint1–6). The lift joint is appended
  to each trajectory at its current position and moves only through its own command;
  moving the lift with the arm made the arm lag its plan and swing low.
- Lift: 0–0.60 m at up to 0.05 m/s. Pick at 0.56 m, place at 0.50 m, park at 0.10 m.
- The slab, the hood and the base are boxes in the planning scene
  (`configs/scene.yaml: collision`).

## Perception

```mermaid
flowchart LR
    A[Wrist RGB] --> B[SAM 3<br/>prompt ladder]
    B --> C{Mask size<br/>matches plate?}
    C -- no --> B
    C -- yes --> D[Project mask onto<br/>slab plane from depth]
    E[Wrist depth<br/>around the plate] --> D
    D --> F[Fit 127.76 × 85.48 mm<br/>rectangle]
    F --> G[Plate pose<br/>x · y · yaw]
```

1. The arm moves to the look pose (`robot.yaml: perception.look_joints`).
2. The RGB image goes to SAM 3 with a ladder of prompts (`perception.prompts`). The first
   mask whose fitted rectangle matches the plate is used.
3. The plate is clear and RTX depth sees through it, so the mask is projected onto the slab
   plane measured from depth around it, and a rectangle with the known footprint is fitted
   there.

!!! tip "Why a prompt ladder"
    In the slab's shadow the clear plate looks like a dark grid. "well plate" never
    segments it; "black rectangular plate" and "rectangular plate" do, with a size check as
    the arbiter.

<figure markdown>
  ![SAM 3 mask and fitted plate pose](media/sam3_detection.png){ width="49%" }
  ![Contact-GraspNet proposals and the executed grasp](media/graspnet_grasps.png){ width="49%" }
  <figcaption>Left: SAM 3 mask (green), fitted rectangle and axes. Right: Contact-GraspNet
  proposals (red/orange) and the executed top-down grasp (magenta).</figcaption>
</figure>

## Grasping

=== "`rim_grasp`"

    Pre-defined top-down grasp across the 85.48 mm width at the plate centre, from the
    detected plate pose.

=== "`graspnet_guided` (default)"

    The SAM 3 mask and depth, with the plate's top surface restored on the slab plane, go
    to Contact-GraspNet. Its contacts on the plate choose the grasp **position** along the
    plate, ranked by score; the grasp is executed straight down across the width.

=== "`contact_graspnet`"

    Raw network poses, accepted only within `contact_graspnet.max_approach_tilt_rad` of
    vertical. On this plate none qualify, and the trial stops before any motion.

??? question "Why not execute Contact-GraspNet's poses directly?"
    The network predicts widths in the Panda gripper's bins; the widest is 0.085 m. The
    plate is 0.0855 m wide, so the only grasps it can propose are side pinches across the
    16 mm thickness, which the Piper cannot reach against the slab. `graspnet_guided` keeps
    the network's answer to *where* and uses geometry for *how*.

## Placement

Only the `task` mode exists: the target is a known pose on the hood chamber floor,
`configs/scene.yaml: hood.place_target` (x 2.74 m, y −1.083 m, yaw 0 in `map`). `T_G_O` is
measured right after the pick, so grasp offset and in-hand slip are compensated.

Planned modes, in order:

- [x] `task`: known target
- [ ] `copy`: fixed baseline
- [ ] `geometric`: clearance map from hood depth
- [ ] `oracle_render_gtdepth`, `oracle_render`: rendered candidates
- [ ] `local`: VLM proposals

## Code layout

```text
src/plate_task/
  core/         StageResult and gates, frames, config loading and validation, JSONL logger
  scene/        USD reader, scene checks, texture generation, camera tour
  nav/          station goals, line-tracking approach
  perception/   plate rectangle fit on the support plane
  grasp/        Grasper interface, known-pose grasp, Contact-GraspNet graspers
  place/        gripper target from the held transform, held-offset stop shift
  motion/       pick, carry and place sequences; planning-scene boxes
  ros/          run_task, MoveIt backend, stations, wrist perception, recorder,
                ground-truth localizer, preflight, teleop
```

Everything outside `ros/` is plain Python with no ROS imports, covered by unit tests that
run without the simulator: `pixi run -e core test`.

## Configuration files

| File | Contents |
|---|---|
| `configs/scene.yaml` | Scene path, frame ids, tags, slab / hood / plate geometry, stations, collision boxes, scene authoring, camera tour |
| `configs/robot.yaml` | MoveIt groups, lift, gripper and TCP, wrist camera, base, manipulation heights, perception prompts and look pose |
| `configs/gates.yaml` | Every numeric threshold used by a gate |
| `configs/modes.yaml` | Navigator, detector, grasper, placement mode; service names |
| `configs/nav2.yaml` | Nav2 parameters |
| `configs/graspnet/` | Contact-GraspNet server and model configuration |

`pixi run -e core check-config` validates all of them; a missing key fails at startup.
