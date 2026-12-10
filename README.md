<div align="center">

# bio_demo

**Autonomous 96-well plate pick and place in a laboratory digital twin**

[![Isaac Sim 6.2](https://img.shields.io/badge/Isaac_Sim-6.2-76B900?logo=nvidia&logoColor=white)](https://developer.nvidia.com/isaac/sim)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![MoveIt 2](https://img.shields.io/badge/MoveIt-2-1f6feb)](https://moveit.ai/)
[![Python 3.12](https://img.shields.io/badge/python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![pixi](https://img.shields.io/badge/env-pixi-f7d046)](https://pixi.sh)
[![Docs](https://img.shields.io/badge/docs-shirish2004.github.io%2Fbio--demo-0f9f8a)](https://shirish2004.github.io/bio-demo/)

<a href="docs/media/demo.mp4"><img src="docs/media/demo.gif" width="100%" alt="Full pick-and-place trial: room camera and wrist camera"></a>

<sub>One full trial at 12× speed: room camera (left), wrist camera with detection and grasp overlays (right). <a href="docs/media/demo.mp4">Video at 3×</a></sub>

[**Documentation**](https://shirish2004.github.io/bio-demo/) ·
[Getting started](https://shirish2004.github.io/bio-demo/getting-started/) ·
[Running trials](https://shirish2004.github.io/bio-demo/running/) ·
[Architecture](https://shirish2004.github.io/bio-demo/architecture/) ·
[Results](https://shirish2004.github.io/bio-demo/results/)

</div>

---

A Scout Mini mobile base with a vertical lift and a Piper 6-DoF arm drives to the slab,
finds a clear 96-well plate with its wrist camera, picks it, carries it across the room and
places it inside the fume hood. Every motion is planned, and every stage must pass numeric
checks before the next one runs.

| | |
|---|---|
| 👁️ **Perception** | SAM 3 segments the plate; its pose is fitted on the support plane, because depth sees through clear plastic |
| ✋ **Grasping** | Contact-GraspNet contacts choose the grasp position; the grasp is a top-down pinch across the plate |
| 📐 **Placement** | Gripper target from the grasp-time relation `T_G* = T_O* · inv(T_O_in_G)`, so off-centre grasps are compensated |
| 🧭 **Navigation** | Pre-planned waypoint routes (default) or Nav2 |
| ✅ **Evidence** | Typed, gated stages; JSONL record, room and wrist videos, and overlays for every trial |

<p align="center">
  <img src="docs/media/room_pick_place.jpg" width="100%" alt="Pick at the slab and place in the fume hood">
  <br><sub>Pick at the slab (green marker) and place in the fume hood (blue marker).</sub>
</p>

## How a trial runs

```mermaid
flowchart LR
    subgraph S1 ["① slab"]
        direction TB
        A([Spawn]) --> B[Drive to slab] --> C{{Station clearance}}
    end
    subgraph S2 ["② pick"]
        direction TB
        D[Look pose] --> E{{Detect plate · SAM 3}} --> F{{Grasp · Contact-GraspNet}} --> G[Pick] --> H{{Hold: rise · slip · tilt}}
    end
    subgraph S3 ["③ hood"]
        direction TB
        I[Drive to hood] --> J{{Sash open}}
    end
    subgraph S4 ["④ place"]
        direction TB
        K[Place] --> L{{Verify ≤ 15 mm · ≤ 0.05 rad}} --> M([Park])
    end
    S1 --> S2 --> S3 --> S4
```

Hexagons are gates. If one fails, the trial stops with the arm in a safe pose and logs the
gate with its value and limit.

<p align="center">
  <img src="docs/media/wrist_sequence.jpg" width="100%" alt="Wrist camera: look, grasp selection, carry, place">
  <br><sub>Wrist camera: look pose, Contact-GraspNet proposals with the selected grasp, carry, place.</sub>
</p>

## Results

| Detector | Grasper | Detection error | Slip | Final place error | Tilt |
|---|---|---|---|---|---|
| ground truth | top-down | n/a | 2.3 mm | **1.99 mm** | < 0.001° |
| SAM 3 | top-down | 0.99 mm / 0.21° | 7.3 mm | **3.0 mm** | < 0.001° |
| SAM 3 | GraspNet-guided | 1.09 mm / 0.25° | 4.4 mm | **5.3 mm** | < 0.001° |

> [!NOTE]
> Each row is one passing trial (seed 0); place gate 15 mm and 0.05 rad. They show that each
> configuration works, not how often. See [Results](https://shirish2004.github.io/bio-demo/results/).

## Quick start

**Requirements:** Ubuntu 22.04+, NVIDIA RTX GPU (≥ 16 GB VRAM recommended),
[Isaac Sim 6.x](https://docs.isaacsim.omniverse.nvidia.com/) in `~/isaacsim`,
[pixi](https://pixi.sh) ≥ 0.68, access to [facebook/sam3](https://huggingface.co/facebook/sam3).

**1. Clone with submodules and apply their patches**

```bash
git clone --recurse-submodules https://github.com/Shirish2004/bio-demo.git bio_demo
cd bio_demo
pixi run patch-submodules
```

**2. Get the scene** from the [latest release](https://github.com/Shirish2004/bio-demo/releases/latest)

```bash
mkdir -p release && cd release
curl -LO https://github.com/Shirish2004/bio-demo/releases/latest/download/bio_demo_scene.tar.gz
curl -LO https://github.com/Shirish2004/bio-demo/releases/latest/download/bio_demo_scene.tar.gz.sha256
sha256sum -c bio_demo_scene.tar.gz.sha256 && tar xzf bio_demo_scene.tar.gz
cd bio_demo_scene && pixi run apply-params && pixi run validate && cd ../..
```

**3. Build and test**

```bash
pixi install
pixi run build                  # bio_demo + robot description + MoveIt config + perception messages
pixi run build-perception       # SAM 3 and Contact-GraspNet servers
pixi run -e core test           # unit tests, no simulator
```

**4. Run** (two terminals)

```bash
pixi run sim-headless                       # terminal 1: Isaac Sim
```

```bash
pixi run open-stage && pixi run reset       # terminal 2: load the scene and play
pixi run up-headless                        # robot, MoveIt, SAM 3, Contact-GraspNet
pixi run run-task --mode task --seed 0
```

Each trial writes `outputs/<trial>/` with `events.jsonl`, `room.mp4`, `wrist.mp4` and the
perception overlays.

> [!TIP]
> No GPU headroom for the perception servers? Set `detector: ground_truth` and
> `grasper: rim_grasp` in `configs/modes.yaml`; `up` then starts neither.

<details>
<summary><b>Submodules and patches</b></summary>

<br>

| Submodule | Pinned at | Provides |
|---|---|---|
| [`scout_piper_robot`](https://github.com/sattwik-sahu/scout_piper_robot) | `dev/feature/moveit` | Robot URDF, MoveIt config, Isaac Sim launcher |
| [`sam3_ros`](https://github.com/sattwik-sahu/sam3_ros) | `main` | SAM 3 segmentation server, `sam3_msgs` |
| [`contact_graspnet_ros`](https://github.com/sattwik-sahu/contact_graspnet_ros) | `main` | Contact-GraspNet server, `contact_graspnet_msgs` |

Changes the demo needs in the submodules live in [`patches/`](patches) and are applied by
`pixi run patch-submodules`. The robot patch raises the lift travel to 0.60 m, adds the
lift-free MoveIt `arm` group, and makes the Isaac Sim launcher load the Zenoh libraries;
the SAM 3 patch adds Zenoh to its environment.

> [!IMPORTANT]
> `git submodule update` resets the submodules and drops the patches. Run
> `pixi run patch-submodules` again afterwards.

</details>

<details>
<summary><b>Repository layout</b></summary>

```text
bio_demo/
├── configs/              scene.yaml, robot.yaml, gates.yaml, modes.yaml, nav2.yaml, graspnet/
├── src/plate_task/       the pipeline: core, scene, nav, perception, grasp, place, motion, ros
├── isaac/                scripts run inside the live simulator through its Python server
├── launch/               robot bringup + MoveIt, Nav2
├── scripts/              stack.sh (ROS side up/down), patch_submodules.sh
├── patches/              changes applied to the submodules
├── export/               scene packaging and validation
├── maps/                 occupancy map of the lab
├── assets/               AprilTag textures, HDRI, room textures
├── docs/                 documentation site and media
├── tests/                unit tests, one module per package
├── scout_piper_robot/    submodule
├── sam3_ros/             submodule
├── contact_graspnet_ros/ submodule
├── release/              unpacked scene (not tracked)
└── outputs/              trial records and videos (not tracked)
```

</details>

<details>
<summary><b>Status</b></summary>

<br>

- [x] Full chain spawn → slab → pick → hood → place in `task` mode
- [x] SAM 3 detection and GraspNet-guided grasping
- [x] Waypoint and Nav2 navigation
- [x] Gated stages, per-trial recording, shareable scene package
- [ ] AprilTag servoing (localization currently uses simulator ground truth)
- [ ] Placement modes beyond `task` (geometric, rendered-oracle, VLM)
- [ ] Paired-seed trial runner and success rates

</details>

## Documentation

The full documentation is at **[shirish2004.github.io/bio-demo](https://shirish2004.github.io/bio-demo/)**.
To preview it locally:

```bash
pixi run -e docs docs-serve     # http://localhost:8000
```

| Page | Contents |
|---|---|
| [Getting started](docs/getting-started.md) | Prerequisites, submodules, scene, configuration, build |
| [Running trials](docs/running.md) | Run loop, component choices, `run-task` options, outputs, troubleshooting |
| [Architecture](docs/architecture.md) | System overview, stages and gates, perception, grasping, placement |
| [Scene](docs/scene.md) | Scene package, topics, physical parameters |
| [Results](docs/results.md) | Measured trials, findings, limitations |
| [Maintainers](docs/maintainers.md) | Patches, scene export, releases, media, docs site |
