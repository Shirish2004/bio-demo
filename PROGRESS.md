# Progress

## 2026-12-10 Step 1: slab pick from the slab checkpoint (task mode, seed 0)
- Passed: pick, carry, hold. Rise 89.3 mm (gate >= 50), 86.9 mm after a 2 s dwell, slip 1.71 mm (<= 10), carry tilt 1.0 deg; width 84.96 mm (plate 85.48, tol 4).
- Lift raised once to 0.15 m at start and held; all arm moves plan in the lift-free `arm` group with the lift appended fixed. Gripper straight down throughout.
- Station: clearance 0.05 m, forward 0.976 m; USD ground-truth casework clearance at the slab 63.3 mm (gate >= 30).
- Recorded: room.mp4 (both stations in frame, own prim `/World/sensors/bio_demo_room_cam`) and wrist.mp4 with grasp overlay.
- Open: TCP sits ~4 mm off in x at the pre-grasp (joint tracking); hood carry/place, Nav2 staging, perception not yet run.

## 2026-12-10 Step 2: full chain spawn -> slab -> pick -> hood -> place (task mode, seed 0)
- Waypoint navigator + line-tracking realign (lead point scaled to the lateral offset): passed, final place error 1.99 mm, tilt 0.00004 deg, slip 2.3 mm.
- Lift redesigned: short column, travel 0-0.60 m, pick at 0.56, place at 0.50; visual sleeve fills the rod gap; after place the arm homes and the lift parks at 0.10 m.
- Nav2 mode (footprint 0.344 x 0.293, route via points, position-only handover) runs but the waypoint navigator stays the default.

## 2026-12-10 Step 3: SAM3 detection and Contact-GraspNet (selectable: --detector, --grasper)
- SAM3 + clear-plate support-plane fit: full chain passed, detection error 0.99 mm / 0.21 deg, place 3.0 mm, slip 7.3 mm. Overlays: sam3_detection.png, plate outline in room/wrist videos.
- Contact-GraspNet: proposals only as side pinches (~90 deg from vertical) or none; the straight-down filter rejects them and the trial stops before any motion. graspnet_grasps.png saved per trial.

## Step 4 (2026-12-10): full chain with SAM3 + GraspNet-guided grasp; shareable scene

- Trial `trial-20261210-172751-task-graspnet_guided-sam3-s0-slab-pick-hood-place`: success,
  task_success. Detection 1.09 mm / 0.25 deg vs truth; pick width 85.1 mm; slip 4.4 mm;
  place exec 3.4 mm, final 5.3 mm, tilt 0.00003 deg; park ok.
- Contact-GraspNet cannot output a top-down plate grasp: its widest opening is 0.085 m (Panda
  offset bins) and the plate is 0.0855 m. With the server's `filter_grasps` it returns no grasps
  on the clear plate; without it, 4 of 200 contacts fall on the plate footprint, all side
  pinches (tilt 91-113 deg, score <= 0.24). `graspnet_guided` uses those contacts to choose the
  grasp position along the plate and executes straight down across the width. Thresholds 0.05
  (`configs/graspnet/graspnet.yaml`).
- A grasp off the plate centre moves the gripper's place pose; the hood stop now backs off by
  the held offset (`held_stop_shift`, -28.3 mm in this trial), so the arm reaches the place
  pose as for a centred grasp. Plate target and gates unchanged.
- Earlier attempts: stale manually started SAM3/GraspNet servers on the GPU made SAM3 crash at
  start (stack.sh now records the true process group); zero proposals with `filter_grasps`;
  place unreachable with the off-centre grasp (fixed above).
- Shareable scene: `release/bio_demo_scene.tar.gz`, physics fingerprint vs source 2057 prims,
  0 diffs; validate OK with usd-core outside Kit.
