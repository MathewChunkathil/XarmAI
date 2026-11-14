# Backends: sim now, real xArm + C270 later

SIMULATION ONLY today. `sim/backends.py` defines two interfaces (`typing.Protocol`) and the wrappers that exist now:

| interface | what it does | exists now |
|---|---|---|
| `CameraBackend` | `start()`, `grab()` (BGR frame), `close()`, flag `is_sim` | `SimCamera` (full C270 model), `WebcamCamera` (cv2.VideoCapture) |
| `RobotBackend` | `attach(world)`, `move_joints`, `move_gripper`, `stop`, `joint_state`, flag `real_motion` | `SimRobot`, `XArmDryRun` (log only) |

`BackendSwitch` holds the selected pair. In the app: Details > Backends (menus `Camera` and `Robot`), saved in the settings file.

## What the two non-sim backends do
- **Webcam**: live picture in the camera panel and AprilTag outlines. It has no calibration and no pose truth, so picks still use the simulated camera. No webcam: a clear message and the simulation stays. Device number: env `XARM_WEBCAM_INDEX` (default 0).
- **xArm dry-run**: hooks `SimWorld.play`. For every planned motion segment it writes one JSON line to `results/dry_run/xarm_dry_run_<time>.jsonl`: `set_servo_angle` (target joints in degrees, speed, acceleration, duration), `set_gripper_position`, `emergency_stop`, with wall time and sim time and `"sent": false`. The sim arm still moves. The module has no socket and no xArm SDK import; a test proves it. The chip row shows `Robot: DRY-RUN, no real motion`.

## Plugging in the real hardware (later, in the lab)
1. **Real C270**: write `C270Camera(CameraBackend)` that grabs frames at the real resolution. Then do the real checkerboard calibration (intrinsics) and eye-to-hand calibration (T_base_cam) with `src/calibration_tools` (see `05_VISION_AND_CALIBRATION.md`). Replace the placeholders in `config/camera/c270_sim.yaml` with measurements. `Pipeline.grab()` then calls this backend instead of the renderer; perception already uses only the ESTIMATED K and T_base_cam, never the true ones.
2. **Real xArm 5**: write `XArmReal(RobotBackend)` next to `XArmDryRun`, using the UFACTORY SDK (`xarm-python-sdk`, `XArmAPI(ip)`): `set_servo_angle(angle=..., speed=..., mvacc=..., wait=True)`, gripper through `set_gripper_position`. Reuse the line format of the dry-run log as the command list; compare a real run with a dry-run of the same task first. Keep the SDK import inside the new class only.
3. **Before any real motion**: gripper identified and its TCP measured (`04_ROBOT_AND_TOOL_INTEGRATION.md`), joint map and gripper position mapping filled in (the dry-run log says "mapping not set yet"), speed cap and the safety box set to the real workspace, STOP NOW wired to `emergency_stop()`, first moves at 5-10 % speed with the arm clear, someone at the e-stop.
4. Keep the dry-run as the default; real motion needs a separate, explicit selection and a confirmation.

## Realism and the robustness check
Details > Backends > Realism sliders: noise, light, blur, hidden tag. Image effects only: the lens model and the calibration stay valid, Reset returns the placeholder camera exactly. **Run robustness check** (`sim/robustness.py`) runs N picks (default 2) at five levels in a hidden headless simulation and reports picks ok, rate and mean place error. Use it to decide how much margin the real C270 needs (good light, matte tags, no finger over the cube).
