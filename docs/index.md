---
title: Overview
description: Autonomous 96-well plate pick and place in an Isaac Sim lab digital twin, with ROS 2 Jazzy, MoveIt 2, SAM 3 and Contact-GraspNet.
---

# bio_demo

<figure class="video">
  <video controls autoplay muted loop playsinline preload="metadata"
         width="1680" height="540" poster="media/demo_poster.jpg"
         aria-label="One full pick-and-place trial, room camera and wrist camera side by side">
    <source src="media/demo.mp4" type="video/mp4">
    Your browser cannot play embedded video. <a href="media/demo.mp4">Download the trial video</a>.
  </video>
  <figcaption>One full trial at 3× speed: room camera (left), wrist camera with detection and grasp overlays (right).</figcaption>
</figure>

[![Isaac Sim 6.2](https://img.shields.io/badge/Isaac_Sim-6.2-76B900?logo=nvidia&logoColor=white)](https://developer.nvidia.com/isaac/sim)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![MoveIt 2](https://img.shields.io/badge/MoveIt-2-1f6feb)](https://moveit.ai/)
[![Python 3.12](https://img.shields.io/badge/python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![pixi](https://img.shields.io/badge/env-pixi-f7d046)](https://pixi.sh)

**bio_demo** is an autonomous mobile-manipulation pipeline running in a digital twin of the
Bio-1 laboratory. A Scout Mini base with a vertical lift and a Piper 6-DoF arm drives to
the slab, finds a clear 96-well plate with its wrist camera, picks it, carries it across
the room and places it inside the fume hood. No step is scripted by hand: every motion is
planned, and every stage must pass numeric checks before the next one runs.

<div class="grid cards" markdown>

-   :material-eye-outline: **Sees a clear plate**

    SAM 3 segments the plate from a text prompt; its pose is fitted on the support plane
    because RTX depth, like real depth sensors, sees through clear plastic.

-   :material-hand-back-right-outline: **Learned grasp position**

    Contact-GraspNet contacts choose where along the plate to grasp; the grasp itself is a
    straight-down pinch across the 85.5 mm width.

-   :material-axis-arrow: **Placement as a transform**

    The hood target follows from the grasp-time gripper–plate relation, so off-centre
    grasps and in-hand slip are compensated automatically.

-   :material-check-decagram-outline: **Gated and recorded**

    Every stage returns typed results with numeric gates. Every trial writes a JSONL record,
    room and wrist videos, and perception overlays.

</div>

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

Hexagons are gates: if one fails, the trial stops with the arm in a safe pose and the
failing gate is logged with its value and limit.

## Results at a glance

| Detector | Grasper | Detection error | Slip | Final place error | Tilt |
|---|---|---|---|---|---|
| ground truth | top-down | n/a | 2.3 mm | **1.99 mm** | < 0.001° |
| SAM 3 | top-down | 0.99 mm / 0.21° | 7.3 mm | **3.0 mm** | < 0.001° |
| SAM 3 | GraspNet-guided | 1.09 mm / 0.25° | 4.4 mm | **5.3 mm** | < 0.001° |

!!! note "Single-seed runs"
    Each row is one passing trial (seed 0). They show that each configuration works, not
    how often it does. Success rates will come from paired-seed batches. See
    [Results](results.md).

## Where to go next

<div class="grid cards" markdown>

-   :material-rocket-launch-outline: **[Getting started](getting-started.md)**

    Clone with submodules, download the scene, build, run the unit tests.

-   :material-play-circle-outline: **[Running trials](running.md)**

    The two-terminal loop, every `run-task` option, outputs, troubleshooting.

-   :material-sitemap-outline: **[Architecture](architecture.md)**

    Stages and gates, frames, perception, grasping and placement in detail.

-   :material-floor-plan: **[Scene](scene.md)**

    The packaged lab scene, its topics and parameters.

</div>
