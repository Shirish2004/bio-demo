---
title: Running trials
description: Start the simulator, bring up the ROS side and run pick-and-place trials.
---

# Running trials

Prerequisite: a built workspace with the scene in `release/` ([Getting started](getting-started.md)).

## The run loop

A trial uses two terminals, both in the repository root.

```mermaid
sequenceDiagram
    participant T1 as Terminal 1
    participant Sim as Isaac Sim
    participant T2 as Terminal 2
    participant ROS as ROS side
    T1->>Sim: pixi run sim-headless
    T2->>Sim: pixi run open-stage
    T2->>Sim: pixi run reset (stop, clear, cameras on, play)
    T2->>ROS: pixi run up-headless
    ROS-->>T2: ✓ stack up
    T2->>ROS: pixi run run-task
    ROS->>Sim: drive, pick, place
    ROS-->>T2: outputs/trial-.../
```

=== "Terminal 1: simulator"

    ```bash
    pixi run sim-headless       # no window; or `pixi run sim` to watch the viewport
    ```

    Wait until the simulator has finished starting before using terminal 2.

=== "Terminal 2: trial"

    ```bash
    pixi run open-stage         # once per simulator session
    pixi run reset              # robot and plate back to their initial state, then play
    pixi run up-headless        # Zenoh, robot, MoveIt (+ Nav2, SAM 3, GraspNet as selected)
    pixi run run-task --mode task --seed 0
    ```

Between trials, run `pixi run reset` and `pixi run up-headless` again. `pixi run down`
stops everything `up` started.

??? info "What `up` starts, and how it knows it is ready"

    `up` (with RViz) and `up-headless` (without) start each component as its own process
    group and wait for its ready line, so a failure shows up immediately with the first
    error. Logs go to `outputs/stack/<component>.log`.

    | Component | Started when | Ready line |
    |---|---|---|
    | Zenoh router | always | n/a |
    | Robot bringup + MoveIt | always | `You can start planning` |
    | Nav2 | `navigator: nav2` | lifecycle manager: nodes active |
    | SAM 3 server | `detector: sam3` | `Serving ... on service segment` |
    | Contact-GraspNet server | `grasper: graspnet_guided` or `contact_graspnet` | `Service ready: ...generate_grasps` |

## Choosing components

Pick a configuration; each tab shows what it needs.

=== "Ground truth + top-down"

    The lightest run: no perception servers, the plate pose comes from the simulator.

    ```yaml title="configs/modes.yaml"
    detector: ground_truth
    grasper: rim_grasp
    ```

=== "SAM 3 + top-down"

    SAM 3 finds the plate on the wrist camera; the grasp is the pre-defined top-down pinch
    at the plate centre.

    ```yaml title="configs/modes.yaml"
    detector: sam3
    grasper: rim_grasp
    ```

=== "SAM 3 + GraspNet-guided (default)"

    Full perception: SAM 3 finds the plate, Contact-GraspNet chooses the grasp position.

    ```yaml title="configs/modes.yaml"
    detector: sam3
    grasper: graspnet_guided
    ```

=== "Nav2"

    Any of the above with Nav2 driving between stations instead of the waypoint routes.

    ```yaml title="configs/modes.yaml"
    navigator: nav2
    ```

    Adds `costmap.mp4` to the trial outputs.

Then run `pixi run up-headless` and `pixi run run-task --mode task --seed 0` as usual.

!!! warning "Command-line overrides do not start servers"
    `--detector` and `--grasper` override `modes.yaml` for one trial, but `up` decides what
    to start from `modes.yaml`. Overriding to `sam3` or a GraspNet grasper requires that
    server to be running already.

## `run-task` reference

```text
pixi run run-task [--mode task] [--seed N] [--stages slab,pick,hood,place]
                  [--detector ground_truth|sam3]
                  [--grasper rim_grasp|graspnet_guided|contact_graspnet]
                  [--no-record]
```

| Option | Default | Meaning |
|---|---|---|
| `--mode` | `modes.yaml: place_mode` | Placement mode. Only `task` (known target) is implemented. |
| `--seed` | `0` | Recorded with the trial. |
| `--stages` | all four | Run a subset; a later stage starts from whatever state the earlier ones left. |
| `--detector` | `modes.yaml` | Plate pose from simulator ground truth or from SAM 3. |
| `--grasper` | `modes.yaml` | See [Grasping](architecture.md#grasping). |
| `--no-record` | off | Skip the MP4 recording. |

### Start at the slab

Iterating on the pick? Skip the first drive (about a minute):

```bash
pixi run checkpoint-slab        # reset, then place the robot at the slab station
pixi run up-headless
pixi run run-task --mode task --stages pick,hood,place
```

## Trial outputs

Each trial writes `outputs/trial-<date>-<time>-<mode>-<grasper>-<detector>-s<seed>-<stages>/`:

| File | Contents |
|---|---|
| `events.jsonl` | One record per stage (status, reason, diagnostics, every gate with value, limit and unit), events, and a final `trial` record |
| `room.mp4` | Fixed room camera with both stations in view, stage labels overlaid |
| `wrist.mp4` | Wrist camera with grasp candidates, the selected grasp and the detected plate |
| `sam3_detection.png` | SAM 3 mask and fitted plate rectangle |
| `graspnet_grasps.png` | Contact-GraspNet proposals and the executed grasp |
| `costmap.mp4` | Nav2 costmap and path (`navigator: nav2`) |

<figure markdown>
  ![Frames from wrist.mp4](media/wrist_sequence.jpg)
  <figcaption>Frames from <code>wrist.mp4</code>: look pose, grasp selection, carry, place.
  Each frame carries the sim time, the stage and its status.</figcaption>
</figure>

Read the outcome without opening a video:

```bash
tail -n 1 outputs/<trial>/events.jsonl | python -m json.tool
```

```json
{
  "kind": "trial",
  "seed": 0,
  "mode": "task",
  "task_success": true,
  "success": true,
  "errors": {
    "detect_t_mm": 1.09,
    "slip_mm": 4.38,
    "e_exec_t_mm": 3.37,
    "e_final_t_mm": 5.30,
    "tilt_deg": 0.00003
  }
}
```

`task_success` means the plate ended up inside the hood. `success` also requires every gate
to have passed, including final position and tilt.

## Other tasks

| Task | Purpose |
|---|---|
| `pixi run preflight` | Checks sim clock, joint states, wrist RGB and depth, TF, `move_group` and the three controllers; prints ✓/✗ per item |
| `pixi run navigate slab` / `hood` | Drives to a station with Nav2 (requires `navigator: nav2`) |
| `pixi run teleop` | Keyboard driving; once parked on a floor marker, ++p++ picks and ++l++ places |
| `pixi run cameras-on` / `cameras-off` | Toggle the robot's camera rendering |
| `pixi run stop` / `play` | Timeline control |
| `pixi run tour` | Camera fly-through of the lab to `outputs/tour/tour.mp4` |

## Troubleshooting

??? failure "`up` times out waiting for the robot"
    The simulator is not playing, or it is on another ROS domain. Run `pixi run reset`,
    and make sure Isaac Sim was started with `pixi run sim` / `sim-headless` from this
    repository so it uses `ROS_DOMAIN_ID=0` and Zenoh.

??? failure "No controllers, ros2_control does not start"
    The scene package does not know where its controller config is. Run
    `pixi run apply-params` inside `release/bio_demo_scene/`, then `pixi run open-stage`
    again.

??? failure "The lift stops at 0.15 m or MoveIt reports no group `arm`"
    The submodule patches are not applied. Run `pixi run patch-submodules`, then
    `pixi run build`.

??? failure "SAM 3 crashes on start or the GPU runs out of memory"
    A previous SAM 3 or GraspNet server still holds the GPU. Run `pixi run down`, check
    `nvidia-smi` for leftover Python processes and stop them.

??? question "The hood and fridge look dark in the viewport"
    Set the viewport lighting mode to **Stage Lights**; **Default** hides the stage lights.

??? question "The plate is missing from the depth image"
    Expected. The plate material is clear and RTX depth sees through it, as most real depth
    sensors do with clear plastic. The detector fits the plate on the slab plane from the
    SAM 3 mask instead.

??? failure "The simulator crashes after editing the stage or capturing images"
    Stop the timeline (`pixi run stop`) before editing or capturing; never do either while
    paused.
