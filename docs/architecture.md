# Architecture

## Design principles

- **Placement is a transform problem.** Once the plate is held, the gripper target in the
  hood follows from the grasp-time relation between gripper and plate:
  `T_map_G* = T_map_O* · inv(T_G_O)`. No grasp planner runs for placement.
- **Geometry first.** The pipeline works end to end with geometric components only.
  Learned models (SAM3, Contact-GraspNet) sit behind the same interfaces and can be swapped
  out through `configs/modes.yaml`.
- **Every stage is gated.** Each stage returns a typed `StageResult` (`status`, `reason`,
  `data`, `diagnostics`) with a list of numeric gates. Expected failures never raise, and no
  motion runs after a failed gate.
- **No magic numbers.** Scene measurements live in `configs/scene.yaml`, robot values in
  `configs/robot.yaml`, every threshold in `configs/gates.yaml`.

## Pipeline

```
 spawn ─► slab ─► look ─► detect ─► grasp ─► pick ─► carry ─► hold ─► hood ─► sash ─► place ─► verify ─► park
          nav     arm     SAM3 or   rim /    MoveIt  tilt     rise,   nav     open    MoveIt   final
                          truth     GraspNet         gate     slip                             pose
```

`run-task --stages` groups these into four resumable stages: `slab`, `pick`, `hood`, `place`.

| Step | What happens | Gates (`gates.yaml`) |
|---|---|---|
| Navigate to slab | Waypoint route (or Nav2) to a staging pose, then a straight line-tracking approach to the station. | Position and yaw tolerance, realign passes, casework clearance ≥ 30 mm (USD colliders) |
| Look | Lift to 0.56 m, arm to the look pose: gripper straight down, wrist camera 0.23 m above the plate. | Pose reached |
| Detect | Plate pose from SAM3 + support-plane fit, or from simulator ground truth. | Point count, fitted size vs plate footprint ± 8 mm |
| Grasp | Candidate grasps from the chosen grasper, filtered for reachability and approach direction. | At least one executable grasp |
| Pick | Pre-grasp, straight descent, close, lift, all in the MoveIt `arm` group. | Cartesian fraction ≥ 0.98, gripper width within 4 mm of plate width |
| Carry / hold | Plate checked level, risen and fixed to the gripper after a 2 s dwell. | Tilt ≤ 0.15 rad, rise ≥ 50 mm, slip ≤ 10 mm |
| Navigate to hood | Route to the hood station; the stop backs off by the held-grasp offset so an off-centre grasp still reaches the place pose. | As for the slab |
| Sash | Hood sash opened to its working height. | Within 20 mm, timeout |
| Place | Gripper target from the transform above; pre-place, straight descent, release, retreat. | Cartesian fraction |
| Verify | Final plate pose in the hood measured against the target. | Position ≤ 15 mm, tilt ≤ 0.05 rad |
| Park | Arm home, lift to 0.10 m. | |

## Frames and conventions

- Units are metres and radians internally; millimetres and degrees appear only in logs, and
  are always labelled.
- Transforms are 4×4 homogeneous matrices named `T_<to>_<from>`.
- Logical frames (`map`, `base_link`, `ee_link` = `G`, `wrist_cam`, `plate` = `O`) map to TF
  frame ids in `configs/scene.yaml: frames`. `map` is the simulator's `world`; `ee_link` is
  `gripper_base_link`; `wrist_cam` is `gripper_left_camera_optical_link`.
- The TCP is `robot.yaml: gripper.tcp_in_ee`: +z is the approach direction, +y the closing
  direction.
- Plate frame `O`: origin at the bottom centre of the footprint, z up, x along the
  127.76 mm side (ANSI/SLAS footprint 127.76 × 85.48 mm, 16 mm tall).

## Localization and navigation

Base localization currently comes from the simulator: `ground_truth_localizer` publishes the
`map → odom` transform from the ground-truth TF that the scene publishes. AprilTag servoing
is planned but not implemented.

- `navigator: waypoints` (default): turn-drive-turn routes through fixed via points on
  clear floor, followed by a line-tracking realignment onto the station axis. Needs no Nav2.
- `navigator: nav2`: Nav2 with the lab occupancy map (`maps/lab.yaml`) and the robot
  footprint (0.344 × 0.293 m); the approach to the station is still the line-tracking
  controller.

Station poses are in `configs/scene.yaml: stations`, expressed relative to the slab and
hood.

## Manipulation

- MoveIt 2 plans arm motions in the SRDF `arm` group (joint1–6). The lift joint is appended
  to every trajectory at its current position, and moves only through a separate lift
  command. Moving the lift together with the arm made the arm lag its plan and swing low.
- Lift: 0–0.60 m travel at up to 0.05 m/s. Pick at 0.56 m, place at 0.50 m, park at 0.10 m.
- The slab, the hood and the robot base are loaded into the planning scene as boxes from
  `configs/scene.yaml: collision`.

## Perception

`--detector sam3`:

1. The arm moves to the look pose (`robot.yaml: perception.look_joints`) and waits for the
   image to settle.
2. The wrist RGB image goes to the SAM3 `/segment` service with a ladder of text prompts
   (`robot.yaml: perception.prompts`). The first mask whose fitted rectangle matches the
   plate size is used. The slab is in shadow and the clear plate reads as a dark grid, so a
   single prompt is not reliable; "well plate" in particular never segments it.
3. The plate is clear and RTX depth sees through it. The mask is therefore projected onto
   the slab plane measured from depth around the plate, and a rectangle with the known
   footprint is fitted there to give position and yaw.

<p align="center">
  <img src="media/sam3_detection.png" width="48%" alt="SAM3 mask and fitted plate pose">
  <img src="media/graspnet_grasps.png" width="48%" alt="Contact-GraspNet proposals and the selected grasp">
  <br><em>Left: SAM3 mask (green) and fitted plate rectangle and axes. Right: Contact-GraspNet
  proposals (red/orange) and the executed top-down grasp (magenta).</em>
</p>

`--detector ground_truth` reads the plate pose from the simulator and skips the look step.

## Grasping

| Grasper | Behaviour |
|---|---|
| `rim_grasp` | Pre-defined top-down grasp across the 85.48 mm width at the plate centre, from the detected plate pose. |
| `graspnet_guided` | The SAM3 mask and depth (with the clear plate's top surface restored on the slab plane) go to Contact-GraspNet. Its contacts on the plate choose the grasp position along the plate, ranked by score; the grasp is executed straight down across the width. |
| `contact_graspnet` | Raw Contact-GraspNet poses, accepted only within `robot.yaml: contact_graspnet.max_approach_tilt_rad` of vertical. On this plate none qualify and the trial stops before any motion. |

Why the network's poses are not executed directly: Contact-GraspNet predicts grasp widths
in the Panda gripper's offset bins, whose largest opening is 0.085 m. The plate is
0.0855 m wide, so the only grasps the network can propose are side pinches across the
16 mm thickness, which the Piper cannot execute against the slab. `graspnet_guided` keeps
the network's information about *where* along the plate to grasp and uses the geometric
top-down approach for *how*.

## Placement

Only the `task` mode is implemented: the target plate pose `T_map_O*` is a fixed,
known pose on the hood chamber floor, `configs/scene.yaml: hood.place_target` (x 2.74 m, y −1.083 m, yaw 0 in `map`). The gripper target follows
from the transform above, using `T_G_O` measured right after the pick, so grasp offsets and
small in-hand slips are compensated automatically.

The planned placement ladder, in order: `task` → `copy` → `geometric` (clearance map from
hood depth) → `oracle_render_gtdepth` → `oracle_render` → `local` (VLM proposals).

## Code layout

```
src/plate_task/
  core/         types (StageResult, gates), frames, config loading and validation, JSONL logger
  scene/        USD reader, scene checks, texture generation, camera tour
  nav/          station goals, line-tracking approach
  perception/   plate rectangle fit on the support plane
  grasp/        Grasper interface, known-pose (rim) grasp, Contact-GraspNet graspers
  place/        gripper target from the held transform, held-offset stop shift
  motion/       executor (pick, carry, place sequences), planning-scene boxes
  ros/          ROS 2 nodes and adapters: run_task, MoveIt backend, stations, wrist perception,
                recorder, ground-truth localizer, preflight, teleop
```

Pure logic (`core`, `nav`, `perception`, `grasp`, `place`, `motion`) has no ROS imports and
is covered by unit tests in `tests/`, which run without the simulator:

```bash
pixi run -e core test
```

## Configuration files

| File | Contents |
|---|---|
| `configs/scene.yaml` | Scene path, frame ids, tag ids, slab / hood / plate geometry, stations, collision boxes, scene-authoring settings, camera tour |
| `configs/robot.yaml` | MoveIt groups, lift, gripper and TCP, wrist camera topics and intrinsics, base, manipulation heights, perception prompts and look pose, Contact-GraspNet filter |
| `configs/gates.yaml` | Every numeric threshold used by a gate |
| `configs/modes.yaml` | Active navigator, detector, grasper and placement mode; service names |
| `configs/nav2.yaml` | Nav2 parameters |
| `configs/graspnet/` | Contact-GraspNet server and model configuration |

`pixi run -e core check-config` validates all of them; every loader fails fast on a missing
key.
