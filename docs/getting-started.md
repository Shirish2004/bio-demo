---
title: Getting started
description: Clone bio_demo with its submodules, get the scene, build and test.
---

# Getting started

From a fresh machine to a built workspace with the scene in place. Running trials is
covered in [Running trials](running.md).

## Prerequisites

| Requirement | Notes |
|---|---|
| Ubuntu 22.04+ x86_64 | glibc ≥ 2.35 |
| NVIDIA RTX GPU | ≥ 16 GB VRAM recommended: Isaac Sim (~6 GB), SAM 3 (~4 GB) and Contact-GraspNet (~3 GB) run at the same time. Developed on an RTX A4500 (20 GB). |
| NVIDIA driver | CUDA 12.9 capable |
| [Isaac Sim 6.x](https://docs.isaacsim.omniverse.nvidia.com/) | Standalone install, developed on 6.2. Default location `~/isaacsim`. |
| [pixi](https://pixi.sh) ≥ 0.68 | Installs ROS 2 Jazzy, MoveIt 2, Nav2, PyTorch and everything else from `pixi.lock`. No system ROS needed. |
| Hugging Face access | Accept the licence at [facebook/sam3](https://huggingface.co/facebook/sam3). |
| Disk | ~40 GB for the pixi environments, ~3.5 GB for the scene |

## 1. Clone with submodules

```bash
git clone --recurse-submodules https://github.com/Shirish2004/bio-demo.git bio_demo
cd bio_demo
```

The robot and the two perception servers are git submodules:

| Submodule | Pinned at | Provides |
|---|---|---|
| `scout_piper_robot/` | `dev/feature/moveit` | Robot URDF, MoveIt config, Isaac Sim launcher |
| `sam3_ros/` | `main` | SAM 3 segmentation server and `sam3_msgs` |
| `contact_graspnet_ros/` | `main` | Contact-GraspNet server and `contact_graspnet_msgs` (has its own submodule) |

??? tip "Already cloned without `--recurse-submodules`?"

    ```bash
    git submodule update --init --recursive
    ```

## 2. Apply the submodule patches

The demo needs a few changes in the submodules that are not upstream yet. They are kept
as patches in [`patches/`](https://github.com/Shirish2004/bio-demo/tree/main/patches) and
applied with one command:

```bash
pixi run patch-submodules
```

```text
✓ sam3_ros: applied
✓ scout_piper_robot: applied
```

The command is safe to rerun; an applied patch is reported as `already applied`.

| Patch | Changes |
|---|---|
| `scout_piper_robot.patch` | Lift travel 0–0.60 m (URDF and `robot.yaml`); lift-free MoveIt `arm` group (SRDF, kinematics); Isaac Sim launcher loads the Zenoh libraries with a compatible `libstdc++` |
| `sam3_ros.patch` | Adds `rmw_zenoh_cpp` to the SAM 3 environment, on ROS domain 0 |

!!! warning "Run it after every `git submodule update`"
    Updating a submodule resets its working tree and removes the patch. Without the robot
    patch, the lift stops at 0.15 m and MoveIt has no `arm` group, so the pick fails.

## 3. Get the scene

The lab scene ships as a release asset: a self-contained folder with every texture,
material and physics setting.

=== "Command line"

    ```bash
    mkdir -p release && cd release
    curl -LO https://github.com/Shirish2004/bio-demo/releases/latest/download/bio_demo_scene.tar.gz
    curl -LO https://github.com/Shirish2004/bio-demo/releases/latest/download/bio_demo_scene.tar.gz.sha256
    sha256sum -c bio_demo_scene.tar.gz.sha256
    tar xzf bio_demo_scene.tar.gz
    cd bio_demo_scene
    sha256sum -c MANIFEST.sha256 --quiet && echo "copy OK"
    pixi run apply-params       # writes this folder's absolute path into params.usda
    pixi run validate           # must print OK
    cd ../..
    ```

=== "Browser"

    1. Download `bio_demo_scene.tar.gz` (≈ 1.6 GB) and its `.sha256` from the
       [Releases page](https://github.com/Shirish2004/bio-demo/releases).
    2. Put both in `bio_demo/release/` and continue with the `sha256sum` line of the
       command-line tab.

You should end up with `release/bio_demo_scene/bio_demo_scene.usda`, which is where
`configs/scene.yaml` already points. The `release/` folder is ignored by git.

!!! note "Moved the folder?"
    Rerun `pixi run apply-params` inside it. The robot's ros2_control graph needs the
    absolute path of the package's `config/ros2_controllers.yaml`.

## 4. Configure

Most users change nothing. The settings worth knowing:

=== "Isaac Sim location"

    ```bash
    export ISAACSIM_PATH=/path/to/isaacsim   # default: ~/isaacsim
    ```

    The scene and timeline tasks (`open-stage`, `reset`, ...) drive the running simulator
    through its Python server on `127.0.0.1:8226`, with the client in
    `$ISAACSIM_PATH/skills/isaac-sim-remote/`. `pixi run sim` / `sim-headless` enable the
    server.

=== "Components (`configs/modes.yaml`)"

    ```yaml
    navigator: waypoints        # waypoints | nav2
    detector: sam3              # ground_truth | sam3
    grasper: graspnet_guided    # rim_grasp | graspnet_guided | contact_graspnet
    ```

    `detector: ground_truth` with `grasper: rim_grasp` needs neither perception server,
    which is the lightest way to see the full chain.

=== "ROS environment"

    Every process must share one domain and middleware:

    ```text
    ROS_DOMAIN_ID=0
    RMW_IMPLEMENTATION=rmw_zenoh_cpp
    ```

    This package's pixi environment and `pixi run sim` set both. If your shell profile
    exports another `ROS_DOMAIN_ID`, start Isaac Sim through `pixi run sim` /
    `sim-headless` rather than directly.

=== "Scene parameters"

    Physical parameters (joint limits, drive gains, masses, friction) live in
    `release/bio_demo_scene/params.yaml`. If you change them, keep the ROS side in step:

    | `params.yaml` | ROS side |
    |---|---|
    | `joints.lift_joint.upper_limit`, velocities | `configs/robot.yaml: lift`, robot `robot.yaml`, MoveIt `joint_limits.yaml` |
    | `bodies.well_plate.mass_kg`, `materials.plate_grip` | `configs/scene.yaml: plate` |

## 5. Build

```bash
pixi install                    # first install is large (ROS 2, MoveIt, Nav2, PyTorch)
pixi run build                  # bio_demo + robot description + MoveIt config + perception messages
pixi run build-perception       # SAM 3 and Contact-GraspNet servers, in their own environments
```

Then the Contact-GraspNet checkpoint, which is not downloaded automatically:

```text
contact_graspnet_ros/third_party/contact_graspnet_pytorch/checkpoints/contact_graspnet/checkpoints/model.pt
```

See the
[Contact-GraspNet ROS guide](https://github.com/sattwik-sahu/contact_graspnet_ros/blob/main/docs/getting-started.md)
for where to get it. SAM 3 weights come from the Hugging Face cache on first use: run
`hf auth login` (or export `HF_TOKEN`) once.

## 6. Check

```bash
pixi run -e core test           # unit tests, no simulator
pixi run -e core check-config   # validates every file under configs/
```

!!! success "Ready"
    Both pass? Continue with [Running trials](running.md).
