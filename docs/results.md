# Results

All trials below ran in `task` placement mode, seed 0, with the waypoint navigator, on an
RTX A4500 with Isaac Sim 6.2. Each is a single run: the numbers show that a configuration
works, not its success rate. Rates will be reported from paired-seed batches (≥ 50 seeds,
with confidence intervals) once the trial runner exists.

Gates for reference: hold rise ≥ 50 mm, slip ≤ 10 mm, carry tilt ≤ 0.15 rad (8.6°),
final place position ≤ 15 mm, final tilt ≤ 0.05 rad (2.9°).

## Full chain: spawn → slab → pick → hood → place

<p align="center">
  <a href="media/demo.mp4"><img src="media/demo.gif" width="100%" alt="SAM3 + GraspNet-guided trial"></a>
  <br><em>SAM3 + GraspNet-guided trial, 12× speed. <a href="media/demo.mp4">Full video (3×)</a>.</em>
</p>

| Detector | Grasper | Detection error | Pick width | Slip | Exec error | Final error | Final tilt |
|---|---|---|---|---|---|---|---|
| ground truth | rim_grasp | n/a | 84.96 mm | 2.3 mm | n/a | 1.99 mm | 0.00004° |
| SAM3 | rim_grasp | 0.99 mm / 0.21° | n/a | 7.3 mm | n/a | 3.0 mm | < 0.001° |
| SAM3 | graspnet_guided | 1.09 mm / 0.25° | 85.1 mm | 4.4 mm | 3.4 mm | 5.3 mm | 0.00003° |

Detection error is the SAM3 plate pose against simulator ground truth (position / yaw).
Final error is the plate's resting pose in the hood against the target.

A full trial takes about three minutes of wall time at the default simulation speed.

## Slab pick (from the slab checkpoint)

Ground-truth pose, `rim_grasp`: rise 89.3 mm, 86.9 mm after a 2 s dwell, slip 1.71 mm,
carry tilt 1.0°, gripper width 84.96 mm on an 85.48 mm plate. Casework clearance at the
station 63.3 mm (gate ≥ 30 mm).

## Findings

**Clear plate and depth.** The plate's glass material is invisible to RTX depth. Detection
therefore fits the plate on the slab plane from the SAM3 mask rather than from plate depth,
and GraspNet receives depth with the plate's top surface restored on that plane.

**SAM3 prompts.** In the slab's shadow the clear plate looks like a dark grid. "well plate"
never segments it; a short ladder of prompts ("black rectangular plate", "rectangular
plate", ...) with a size check on the fitted rectangle finds it reliably.

**Contact-GraspNet on a 96-well plate.** The network's widest grasp is 0.085 m (Panda
gripper width bins) and the plate is 0.0855 m wide. With the server's `filter_grasps` it
returns nothing on the plate; without it, 4 of 200 contacts fall on the plate footprint,
all side pinches 91–113° from vertical with scores ≤ 0.24. Raw poses are therefore not
executable (`contact_graspnet` stops before any motion), and `graspnet_guided` uses the
contacts only to choose the grasp position along the plate.

**Off-centre grasps and placement.** A grasp off the plate centre shifts where the gripper
must go to place the plate. The hood stop now backs off by the held offset (−28.3 mm in the
`graspnet_guided` trial), so the arm reaches the place pose as it would for a centred grasp.

**Lift and arm planning.** Planning the lift together with the arm made the lift lag its
trajectory and swing the arm into the slab edge. The arm now plans in the lift-free `arm`
group with the lift held at a fixed working height (0.56 m for the pick, 0.50 m for the
place).

## Known limitations and open items

- Localization uses simulator ground truth; AprilTag servoing is not implemented.
- Only the `task` placement mode exists; geometric and rendered-oracle placement are next.
- No paired-seed trial runner yet, so there are no success rates.
- The TCP sits about 4 mm off in x at the pre-grasp (joint tracking); within gates but
  visible in the logs.
- Nav2 navigation works but is not the default; the waypoint routes are faster and more
  repeatable in this room.

A running log of every trial with its full diagnostics is kept in
[PROGRESS.md](../PROGRESS.md); the raw records are in `outputs/<trial>/events.jsonl`.
