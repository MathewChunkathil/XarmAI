# Demo script - 13 Nov 2026 (about 5 minutes)

**Say this first (honesty banner):** SIMULATION ONLY. The camera is a C270 model built from public specs plus PLACEHOLDER noise.
The grasp is a kinematic attach (no contact physics). The gripper is the xArm Gripper as a stand-in. IK is PyBullet, not MoveIt.
No real robot and no real camera are used in this demo.

Live GUI demo: `.venv\Scripts\python -I scripts\sim_app.py` (Dear PyGui control window + 3D view; calibration is cached, ready in about 1 s;
one pick-and-place takes about 17 s of simulated time at speed 1x, the Speed slider only changes playback).
Scored batch: `.venv\Scripts\python -I scripts\sim_demo.py --runs 10 --seed 0` (headless, about 3 min, always calibrates for real) or the
same with windows: `scripts\sim_demo.py --gui --auto --runs 10 --seed 0`.
All numbers below come from `results/sim_demo/summary.md` (seed 0, headless batch). Re-run to refresh them.
Every run (app and batch) also writes a validation log pair `results/kin_logs/<time>_runNN_x.._y.._yaw.._OUTCOME.txt/.csv`
(FK check vs an independent FK, IK errors, trajectory equations, joint speed/acceleration vs limits, model torques).

## 0. GUI v2 live tour (use this when you demo the app, about 4 minutes)
Start the app (`run_app.bat`); wait for the green **Calibrated** chip. Say the honesty banner above first: the amber **SIMULATION ONLY** label is always on screen.
1. **Tour** (30 s): let the walkthrough run (Next), or skip it with Esc. It names the status bar, talk, map, cubes, conveyor, details.
2. **Chat + plan card** (60 s): type `put the red cube in zone 2` (or click the "Red to 1" chip). A card and a ghost arm preview the plan. Untick a step to show it can be dropped, press **Yes** (or Y). Then ask `where is the red cube?` and `undo`.
3. **Click to act** (30 s): click a cube on the scene map, choose **Stack on ...**. Point at the dashed safety box; click-place a cube outside it to show the refusal reason.
4. **Conveyor** (60 s): **Start belt**, tick **Auto-catch** into zone 3, **Feed now**. The readout shows the camera speed estimate against the true speed. Or say `catch everything from the belt into zone 3`.
5. **Scenarios** (30 s): open **Scenarios**, run "Sort by colour"; tick "Answer the plan cards for me" for a hands-off run. Show the score.
6. **PDF** (20 s): **Make PDF report** - session story, calc sheets per task and per belt catch.
7. **Hardware prep** (30 s, optional): Details > Backends. Open **Realism sliders**, raise noise / lower light, press **Run robustness check** (about 1 minute) and read the table. Switch **Robot** to xArm dry-run: the chip turns amber `Robot: DRY-RUN, no real motion`; run a pick and show the command log in `results/dry_run`. Say clearly that nothing real moved.
If something fails mid-demo: **STOP NOW** (Esc), then **Reset all cubes** (R).

## 1. Problem (30 s)
A UFACTORY xArm 5 must pick a 50 mm cube from a random place and put it at a target, using a cheap USB webcam (Logitech C270)
and AprilTags on the cube. The hard parts are: knowing where the camera is relative to the robot, getting the cube pose
accurately from tags, choosing a grasp the 5-DOF arm can reach, and doing all this without trusting anything blindly.

## 2. Architecture (45 s) - from `02_SYSTEM_ARCHITECTURE.md`
Layers: camera -> vision/AprilTag pose -> camera-to-base transform -> grasp candidate generator -> kinematics/reachability
-> motion planning (MoveIt 2) -> digital twin (Gazebo) -> ranking -> deterministic execution gate -> execution manager -> robot,
with verification and logging after the move. The AI supervisor sits above and cannot bypass the gate.
What this sim exercises: the **pure-Python modules that will be reused unchanged in the ROS 2 nodes**:
`cube_perception` (multi-tag PnP), `calibration_tools` (checkerboard + hand-eye), `candidate_evaluator` (generate + rank, behind an `IKBackend`
interface). Only the simulator pieces (`sim/`) and the script itself are throw-away.

## 3. What the sim shows, step by step (2 min)
1. **Window opens**: xArm 5 on a table, a C270 on a stand, a second window "C270 sim" with what the camera sees.
2. **Intrinsics**: a checkerboard is shown at 20 poses; `cv2.calibrateCamera` gives K. The pipeline uses this K, not the true one.
3. **Extrinsics (method A)**: a tag (ID 10) is mounted on the gripper at a mount the solver does not know. The arm visits about 20
   poses; for each, the tag pose in the camera and the arm's forward kinematics go into an eye-to-hand solver (A X = Y B). It returns camera-to-base and the tag mount.
4. **Ten pick-and-place runs**. Each run: cube spawns at a random x, y and yaw -> 3 camera frames -> tags (IDs 0-4) detected -> multi-tag PnP
   -> median over frames -> cube pose in the robot frame, constrained to the table -> 4 grasp candidates (90 degree yaw steps)
   -> IK check -> ranking table printed -> best candidate executes: pregrasp, grasp (gripper closes), lift, move, place, release, retreat.
5. **Result files**: annotated camera frame per run (tag outlines, IDs, estimated cube axes) and a results table.

## 4. Real numbers (45 s) - seed 0, from `summary.md`
| quantity | result |
|---|---|
| Pick-and-place success (place error < 10 mm and cube upright) | **10 / 10** |
| Intrinsics: RMS reprojection | 0.19 px; fx, fy within 0.06 %, cx 1.2 px, cy 3.4 px off |
| Intrinsics: model difference vs true distortion | 4.4 px mean, 19 px max (image corners; the cube stays near the centre) |
| Camera-to-base calibration error (vs truth, scoring only) | 0.8 mm / 0.21 deg (19 of 20 poses used, 1 outlier dropped) |
| Cube position error (xy) | mean 0.68 mm, max 1.00 mm |
| Cube yaw error (mod 90 deg) | mean 0.06 deg, max 0.14 deg |
| Grasp offset TCP to cube centre | mean 0.73 mm, max 1.02 mm |
| Place error | mean 0.76 mm, max 1.16 mm |

## 5. What it proves and what it does NOT (60 s)
**Proves:** the software chain is consistent end to end: frame conventions (cube model, tag corners, hand-eye, base frame), the multi-tag PnP,
the calibration that does not use ground truth, the candidate generation + IK + ranking logic, and the yaw handling of a 90-degree-symmetric cube.
Errors are measured against ground truth that the pipeline never reads. Reproducible with `--seed`.

**Does NOT prove:**
- Real accuracy. The C270 noise, blur, distortion, JPEG quality and lighting are **PLACEHOLDER**, tuned by eye. The sub-millimetre numbers are a best case: a noise-free pinhole world with a perfect robot model. Real numbers will likely be worse.
- Grasping. The grasp is a **kinematic attach**: the cube is rigidly tied to the TCP. Friction, slip, finger collision and force are not tested.
- The real gripper. It is unidentified (photo pending); the xArm Gripper is a stand-in, and its TCP offset is not measured.
- Motion planning. IK is **PyBullet**; transit moves are joint-space quintics and the vertical approach/lift/place moves are straight Cartesian lines, with no collision checking along the path. Speed (50 % of the URDF joint velocity limit) and acceleration limits, gripper time and Cartesian speed are **PLACEHOLDER** values. The torques in the kin logs are model values from the URDF inertials (the sim is kinematic), not measurements. MoveIt, Gazebo and the execution gate are not exercised.
- Safety, recovery and timing. Nothing here touches the real robot.
- The arm must be parked aside while the camera looks (at the ready pose it would block the view). That is a layout finding for the real cell.
- Place tolerance (10 mm) and the cube workspace are PLACEHOLDERs until measured in the lab.
- Calibration method B was cut to save time.

## 6. Next steps (30 s)
1. **ROS 2 port** (`IMPLEMENTATION_PLAN.md` work packages): WP2 description + Gazebo + MoveIt, WP3 vision/calibration nodes, WP4 gripper interface, WP5/WP6 candidate generation and MTC planner with ranking, WP7 digital-twin validation, WP8 execution manager, gate, verification and orchestrator.
2. **Lab sessions**: L1 facts (gripper photo/label, controller, workspace and camera position measurements), L2 tool (gripper mapping, TCP, low-speed moves), L3 calibration (real intrinsics, extrinsics A and B, accuracy study).
3. **Identify the gripper** (decision D1) and replace the stand-in.
4. Replace PLACEHOLDER camera values with real C270 measurements, and repeat these 10 runs with them to see how the numbers change.
