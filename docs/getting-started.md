# Getting started

This guide takes a fresh machine to a built workspace with the scene configured. Running
trials is covered in [running.md](running.md).

## Requirements

| Component | Version / notes |
|---|---|
| OS | Ubuntu 22.04 or newer (glibc ≥ 2.35), x86_64 |
| GPU | NVIDIA RTX, ≥ 16 GB VRAM recommended (Isaac Sim, SAM3 and Contact-GraspNet share it). Developed on an RTX A4500 (20 GB). |
| Driver / CUDA | Driver supporting CUDA 12.9 |
| Isaac Sim | 6.x standalone install, developed on 6.2. Default location `~/isaacsim` |
| pixi | ≥ 0.68 ([install](https://pixi.sh)) |
| ROS 2 | Jazzy, installed by pixi from RoboStack; no system ROS needed |

Everything except Isaac Sim is installed by pixi into per-workspace environments.

## Workspace layout

This repository is one package of a small ROS 2 workspace. The tasks refer to their
neighbours by relative path, so the layout below matters:

```
Bio-1/                       any name
  release/bio_demo_scene/    packaged scene, unpacked from the release archive
  sim_ws/src/
    bio_demo/                this repository
    scout_piper_robot/       robot URDF, MoveIt config, Isaac Sim launcher
    sam3_ros/                SAM3 segmentation server  (/segment)
    contact_graspnet_ros/    Contact-GraspNet server   (/graspnet/generate_grasps)
```

| Repository | Branch | Provides |
|---|---|---|
| [bio-demo](https://github.com/Shirish2004/bio-demo) | `main` | This package |
| [scout_piper_robot](https://github.com/sattwik-sahu/scout_piper_robot) | `bio-demo-autonomy` | Robot description with the 0.60 m lift, MoveIt config with the lift-free `arm` group, Isaac Sim launcher with the Zenoh shim |
| [sam3_ros](https://github.com/sattwik-sahu/sam3_ros) | `main` | SAM3 server and `sam3_msgs` |
| [contact_graspnet_ros](https://github.com/sattwik-sahu/contact_graspnet_ros) | `main` | Contact-GraspNet server and `contact_graspnet_msgs` |

The robot branch matters: `main` of `scout_piper_robot` has the older, taller lift, and the
demo's lift heights and planning group will not match it.

`pixi run build` in this package builds the robot description, the MoveIt config and the
two perception message packages into this workspace. The SAM3 and Contact-GraspNet servers
themselves run in their own pixi environments and are started on demand by
`scripts/stack.sh`.

## 0. Clone

```bash
mkdir -p Bio-1/sim_ws/src Bio-1/release
cd Bio-1/sim_ws/src
git clone https://github.com/Shirish2004/bio-demo.git bio_demo
git clone -b bio-demo-autonomy https://github.com/sattwik-sahu/scout_piper_robot.git
git clone https://github.com/sattwik-sahu/sam3_ros.git
git clone --recurse-submodules https://github.com/sattwik-sahu/contact_graspnet_ros.git
```

Clone this repository as `bio_demo` (the package name); the other three keep their
repository names.

## 1. Isaac Sim

Install Isaac Sim 6.x and check it starts. If it is not in `~/isaacsim`, export its path
before running any pixi task:

```bash
export ISAACSIM_PATH=/path/to/isaacsim
```

The `open-stage`, `reset`, `scene-setup` and similar tasks drive the running simulator
through its Python server on `127.0.0.1:8226`, using the client at
`$ISAACSIM_PATH/skills/isaac-sim-remote/scripts/isaacsim_send.py`. `pixi run sim` and
`pixi run sim-headless` enable that server automatically.

## 2. Get the scene

Choose one:

- **Packaged scene (recommended).** Download `bio_demo_scene.tar.gz` (about 1.6 GB) from
  the [Releases page](https://github.com/Shirish2004/bio-demo/releases), unpack it into
  `Bio-1/release/` and prepare it:

  ```bash
  cd Bio-1/release
  tar xzf bio_demo_scene.tar.gz && cd bio_demo_scene
  sha256sum -c MANIFEST.sha256 --quiet && echo "copy OK"
  pixi run apply-params      # writes this folder's absolute path into params.usda
  pixi run validate          # must print OK
  ```

  Rerun `apply-params` whenever you move the folder. See [scene.md](scene.md) for what the
  package contains.

- **Source scene (scene authors).** Use `Bio-1/Scene/scene_with_robot.usd` with the
  generated override layer `Bio-1/Scene/sim_overrides.usda`. See
  [scene.md](scene.md#authoring-the-source-scene).

## 3. Configure

Point `configs/scene.yaml` at the scene you chose. Relative paths resolve from the
`bio_demo/` directory.

```yaml
usd:
  scene: ../../../release/bio_demo_scene/bio_demo_scene.usda      # packaged scene
  # scene: ../../../Scene/scene_with_robot.usd                    # source scene
  overrides: ../../../Scene/sim_overrides.usda                    # used by scene-setup only
```

With the packaged scene, do **not** run `pixi run scene-setup`: the package already
contains every override, and its physical parameters come from its own `params.yaml`. If
you change parameters there, keep the ROS side consistent:

| Package `params.yaml` | Matching setting on the ROS side |
|---|---|
| `joints.lift_joint.upper_limit`, velocity limits | `configs/robot.yaml: lift`, `scout_piper_robot/.../config/robot.yaml`, MoveIt `joint_limits.yaml` |
| `bodies.well_plate.mass_kg`, `materials.plate_grip` | `configs/scene.yaml: plate` |
| `ros2_control.controller_config` | `configs/scene.yaml: authoring.controller_config` |

Choose the components for a run in `configs/modes.yaml` (all can be overridden on the
command line):

```yaml
navigator: waypoints        # waypoints | nav2
detector: sam3              # ground_truth | sam3
grasper: graspnet_guided    # rim_grasp | graspnet_guided | contact_graspnet
```

### ROS environment

All processes must share one ROS domain and middleware:

```
ROS_DOMAIN_ID=0
RMW_IMPLEMENTATION=rmw_zenoh_cpp
```

This package's pixi environment and `pixi run sim` both set these. If your shell profile
exports a different `ROS_DOMAIN_ID`, start Isaac Sim through `pixi run sim` /
`pixi run sim-headless` from this package rather than directly, otherwise the simulator
and the ROS nodes will not see each other.

## 4. Build

```bash
cd sim_ws/src/bio_demo
pixi install
pixi run build
pixi run -e core test           # unit tests, no simulator
pixi run -e core check-config   # validates every YAML under configs/
```

Build the perception servers once in their own workspaces:

```bash
(cd ../sam3_ros && pixi run -e sam3 build)
(cd ../contact_graspnet_ros && pixi run -e jazzy build)
```

Model weights:

- **SAM3**: `facebook/sam3` from the Hugging Face cache. The model is gated; accept its
  licence on Hugging Face and log in (`huggingface-cli login`) before the first run.
- **Contact-GraspNet**: the PyTorch checkpoint, expected at
  `contact_graspnet_ros/third_party/contact_graspnet_pytorch/checkpoints/contact_graspnet/checkpoints/model.pt`
  (see that repository's getting-started guide).

You only need the servers for the modes that use them: `detector: sam3` needs SAM3,
`grasper: graspnet_guided | contact_graspnet` needs Contact-GraspNet. With
`detector: ground_truth` and `grasper: rim_grasp` neither is started.

## Next

Continue with [running.md](running.md).
