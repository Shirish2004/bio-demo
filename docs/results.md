---
title: Results
description: Measured pick-and-place trials, findings and known limitations.
---

# Results

All trials ran in `task` placement mode, seed 0, with the waypoint navigator, on an RTX
A4500 with Isaac Sim 6.2.

!!! note "One seed proves that it works, not how often"
    Each result is a single passing trial. Success rates will be reported from paired-seed
    batches (≥ 50 seeds, with confidence intervals) once the trial runner exists.

## Full chain: spawn → slab → pick → hood → place

<figure class="video">
  <video controls muted playsinline preload="metadata"
         width="1680" height="540" poster="../media/demo_poster.jpg"
         aria-label="Full chain trial: spawn, slab, pick, hood, place">
    <source src="../media/demo.mp4" type="video/mp4">
    Your browser cannot play embedded video. <a href="../media/demo.mp4">Download the trial video</a>.
  </video>
  <figcaption>Full chain at 3× speed: room camera (left) and wrist camera with the SAM 3 and GraspNet overlays (right).</figcaption>
</figure>

| Detector | Grasper | Detection error | Slip | Exec error | Final error | Final tilt |
|---|---|---|---|---|---|---|
| ground truth | `rim_grasp` | n/a | 2.3 mm | n/a | **1.99 mm** | 0.00004° |
| SAM 3 | `rim_grasp` | 0.99 mm / 0.21° | 7.3 mm | n/a | **3.0 mm** | < 0.001° |
| SAM 3 | `graspnet_guided` | 1.09 mm / 0.25° | 4.4 mm | 3.4 mm | **5.3 mm** | 0.00003° |

| Gate | Limit |
|---|---|
| Hold rise | ≥ 50 mm |
| Slip after dwell | ≤ 10 mm |
| Carry tilt | ≤ 0.15 rad (8.6°) |
| Final position | ≤ 15 mm |
| Final tilt | ≤ 0.05 rad (2.9°) |

Detection error is the SAM 3 plate pose against simulator ground truth (position / yaw).
Final error is the plate's resting pose in the hood against the target. Gripper width on
the 85.48 mm plate was 84.96 mm (top-down) and 85.1 mm (GraspNet-guided). A full trial is
about three minutes of simulated time.

??? example "Slab pick from the slab checkpoint"
    Ground-truth pose, `rim_grasp`: rise 89.3 mm (86.9 mm after a 2 s dwell), slip
    1.71 mm, carry tilt 1.0°, gripper width 84.96 mm on an 85.48 mm plate. Casework
    clearance at the station 63.3 mm (gate ≥ 30 mm).

## Findings

??? tip "A clear plate is invisible to depth"
    The plate's glass material does not appear in RTX depth. Detection fits the plate on
    the slab plane from the SAM 3 mask instead of using plate depth, and GraspNet receives
    depth with the plate's top surface restored on that plane.

??? tip "SAM 3 needs a prompt ladder here"
    In the slab's shadow the clear plate looks like a dark grid. "well plate" never
    segments it; a short ladder ("black rectangular plate", "rectangular plate", …) with a
    size check on the fitted rectangle finds it.

??? tip "Contact-GraspNet cannot propose a top-down grasp on this plate"
    The network's widest grasp is 0.085 m (Panda width bins); the plate is 0.0855 m wide.
    With the server's `filter_grasps` it returns nothing on the plate; without it, 4 of 200
    contacts fall on the plate, all side pinches 91–113° from vertical with scores ≤ 0.24.
    `graspnet_guided` uses those contacts only to choose the grasp position.

??? tip "Off-centre grasps move the place pose"
    A grasp off the plate centre shifts where the gripper must go. The hood stop backs off
    by the held offset (−28.3 mm in the `graspnet_guided` trial), so the arm reaches the
    place pose as for a centred grasp.

??? tip "Plan the arm without the lift"
    Planning lift and arm together made the lift lag its trajectory and swing the arm into
    the slab edge. The arm plans in the lift-free `arm` group with the lift at a fixed
    working height (0.56 m pick, 0.50 m place).

## Known limitations

- [ ] AprilTag servoing; localization uses simulator ground truth
- [ ] Placement modes beyond `task`
- [ ] Paired-seed trial runner and success rates
- [ ] TCP sits about 4 mm off in x at the pre-grasp (joint tracking); within gates
- [x] Nav2 navigation works; the waypoint navigator stays the default

The full trial log with diagnostics is
[PROGRESS.md](https://github.com/Shirish2004/bio-demo/blob/main/PROGRESS.md); raw records
are in each trial's `events.jsonl`.
