---
title: Release notes
description: Release notes for bio_demo.
---

# bio_demo v0.1.0

First public release: autonomous 96-well plate pick and place in the Bio-1 lab digital
twin.

## Assets

| File | Contents |
|---|---|
| `bio_demo_scene.tar.gz` | Self-contained Isaac Sim 6.x scene: lab, robot, plate, hood, ROS 2 graphs (≈ 1.6 GB) |
| `bio_demo_scene.tar.gz.sha256` | Checksum of the archive |

Unpack into `release/` in the repository and follow
[Getting started](https://shirish2004.github.io/bio-demo/getting-started/).

## Highlights

- Full chain spawn → slab → pick → hood → place in `task` mode.
- Plate detection with SAM 3 on the wrist camera and a support-plane fit for the clear plate
  (1.09 mm / 0.25° against ground truth).
- Grasp position chosen from Contact-GraspNet contacts, executed top-down across the plate.
- Placement from the grasp-time transform: final error 5.3 mm, tilt < 0.001°.
- Waypoint or Nav2 navigation, gated stages, JSONL records and room/wrist videos per trial.

## Requirements

Isaac Sim 6.x (developed on 6.2), an NVIDIA RTX GPU with ≥ 16 GB VRAM, pixi ≥ 0.68.
