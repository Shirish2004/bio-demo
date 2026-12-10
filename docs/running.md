# Running trials

Prerequisite: a built workspace and a configured scene ([getting-started.md](getting-started.md)).

## The run loop

A trial uses two terminals, both in `sim_ws/src/bio_demo`.

**Terminal 1: simulator**

```bash
pixi run sim-headless      # streaming/headless; or `pixi run sim` for a window
```

Wait until the simulator has finished starting (the Python server answers on port 8226).

**Terminal 2: scene, ROS side, trial**

```bash
pixi run open-stage        # opens configs/scene.yaml: usd.scene
pixi run reset             # stop, clear runtime state, viewport off, cameras on, play
pixi run up-headless       # Zenoh router, robot bringup, MoveIt (+ Nav2, SAM3, GraspNet as selected)
pixi run run-task --mode task --seed 0
```

`open-stage` is needed once per simulator session. Between trials, `pixi run reset` returns
the robot and plate to their initial state; then bring the ROS side up again and start the
next trial. `pixi run down` stops every ROS process started by `up`.

`up` (with RViz) and `up-headless` (without) start each component as its own process group
and wait for its ready message, so they fail fast and print the first error. Logs are in
`outputs/stack/<component>.log`.

| Component | Started when | Ready message |
|---|---|---|
| Zenoh router | always | n/a |
| Robot bringup + MoveIt | always | `You can start planning` |
| Nav2 | `navigator: nav2` | lifecycle manager reports nodes active |
| SAM3 server | `detector: sam3` | `Serving ... on service segment` |
| Contact-GraspNet server | `grasper: graspnet_guided` or `contact_graspnet` | `Service ready: ...generate_grasps` |

## `run-task` options

```
pixi run run-task [--mode task] [--seed N] [--stages slab,pick,hood,place]
                  [--detector ground_truth|sam3]
                  [--grasper rim_grasp|graspnet_guided|contact_graspnet]
                  [--no-record]
```

| Option | Default | Meaning |
|---|---|---|
| `--mode` | `modes.yaml: place_mode` | Placement mode. Only `task` (known target) is implemented. |
| `--seed` | `0` | Recorded with the trial. |
| `--stages` | all four | Run a subset. A later stage starts from whatever state the earlier ones left. |
| `--detector` | `modes.yaml: detector` | Plate pose from simulator ground truth or from SAM3 on the wrist camera. |
| `--grasper` | `modes.yaml: grasper` | See [architecture.md](architecture.md#grasping). |
| `--no-record` | off | Skip the MP4 recording. |

The navigator (`waypoints` or `nav2`) is chosen in `modes.yaml` only, because it also
decides whether `up` starts Nav2.

If you override `--detector` or `--grasper` on the command line, make sure the server it
needs is running: `up` decides what to start from `modes.yaml`, not from the command line.

### Examples

```bash
# Full chain with ground-truth pose and the pre-defined grasp (no perception servers)
pixi run run-task --mode task --seed 0 --detector ground_truth --grasper rim_grasp

# Full chain with SAM3 detection and the GraspNet-guided grasp
pixi run run-task --mode task --seed 0 --detector sam3 --grasper graspnet_guided

# Start at the slab: skip the first drive
pixi run checkpoint-slab
pixi run up-headless
pixi run run-task --mode task --stages pick,hood,place
```

`checkpoint-slab` is `reset` followed by teleporting the robot to the slab station, which
saves about a minute per iteration when working on the pick.

## Trial outputs

Each trial writes `outputs/trial-<date>-<time>-<mode>-<grasper>-<detector>-s<seed>-<stages>/`:

| File | Contents |
|---|---|
| `events.jsonl` | One record per stage (status, reason, diagnostics, every gate with value, limit and unit), free-form events, and a final `trial` record with `success`, `task_success` and the error summary. |
| `room.mp4` | Fixed room camera with both stations in frame, stage labels overlaid. |
| `wrist.mp4` | Wrist camera with grasp candidates, the selected grasp and the detected plate outline drawn in. |
| `sam3_detection.png` | SAM3 mask and fitted plate rectangle (`--detector sam3`). |
| `graspnet_grasps.png` | Contact-GraspNet proposals (GraspNet graspers). |
| `costmap.mp4` | Nav2 costmap and path (`navigator: nav2`). |

<p align="center">
  <img src="media/wrist_sequence.jpg" width="100%" alt="Frames from wrist.mp4">
  <br><em>Frames from <code>wrist.mp4</code>: each frame carries the sim time, the current stage and its status.</em>
</p>

Two success flags are reported separately: `task_success` means the plate ended up inside
the hood; `success` additionally requires that every gate passed, including final position
and tilt. Errors are in millimetres and degrees in the summary (`e_exec_t_mm`,
`e_final_t_mm`, `tilt_deg`, `slip_mm`, `detect_t_mm`, `detect_yaw_deg`).

To read the outcome of a trial without opening the videos:

```bash
tail -n 1 outputs/<trial>/events.jsonl | python -m json.tool
```

## Other tasks

| Task | Purpose |
|---|---|
| `pixi run preflight` | Checks the sim clock, joint states, wrist RGB and depth, TF, `move_group` and the three controllers; prints ✓/✗ per item. |
| `pixi run navigate slab\|hood` | Drives the base to a station with Nav2 (requires `navigator: nav2`). |
| `pixi run teleop` | Keyboard driving of the base; once parked on a floor marker, `p` picks and `l` places. |
| `pixi run cameras-on` / `cameras-off` | Toggle the robot's camera render products (session layer only). |
| `pixi run stop` / `play` | Timeline control. |
| `pixi run preview` | Renders stills of the hood, fridge and plate to `outputs/preview/`. |
| `pixi run tour` | Camera fly-through of the lab to `outputs/tour/tour.mp4`. |

## Troubleshooting

**`up` times out waiting for the robot.** The simulator is not playing, or it is on a
different ROS domain. Run `pixi run reset`, and make sure Isaac Sim was started with
`pixi run sim` / `sim-headless` from this package so it uses `ROS_DOMAIN_ID=0` and Zenoh.

**No controllers / ros2_control does not start.** With the source scene, the robot's
`Physics` variant must be selected (`scene.yaml: authoring.robot_physics_variant`, applied
by `scene-setup`). With the packaged scene, rerun `pixi run apply-params` in the package
folder after moving it.

**SAM3 crashes on start, or the GPU runs out of memory.** A previous SAM3 or GraspNet
server is still holding the GPU. Run `pixi run down`, check `nvidia-smi` for leftover
Python processes from a manual start, and stop them.

**The hood and fridge are dark in the viewport.** Switch the viewport lighting mode to
**Stage Lights**; **Default** hides the stage lights.

**The simulator crashes after editing or capturing.** Always stop the timeline (not pause)
before editing the stage or capturing images. `pixi run stop` does this.

**The plate is not visible in the depth image.** Expected: the plate material is clear
glass and RTX depth sees through it, as most real depth sensors do with clear plastic. The
detector fits the plate on the slab plane from the SAM3 mask instead.
