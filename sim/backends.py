"""Camera / robot backends: the switch between simulation and (later) real hardware.  SIMULATION ONLY today.

    sw = BackendSwitch(world, pipeline_grab, log_dir)           # holds the current camera + robot backend
    ok, msg = sw.select_camera("webcam")                         # no webcam found -> (False, message) and the sim camera stays
    ok, msg = sw.select_robot("xarm_dry_run")                    # logs every command to a file; the SIM arm still does the moving
    sw.robot.log_path, sw.robot.count, sw.robot.last_lines       # what the dry-run wrote

Interfaces (typing.Protocol): CameraBackend (grab frames) and RobotBackend (attach to a world, send / log motion, stop).
  SimCamera / SimRobot   thin wrappers around the current simulation code (nothing changes when they are selected).
  WebcamCamera           cv2.VideoCapture, used for the live preview and AprilTag detection ONLY. It has no pose truth and no
                         calibration, so picks keep using the simulated camera. No webcam -> a clear message, sim stays.
  XArmDryRun             a RobotBackend that LOGS every command it would send to the xArm (joint targets, gripper, speed,
                         acceleration, timestamps) and sends NOTHING: this module has no socket / xArm SDK import, never opens a
                         network connection, and `real_motion` is always False. Tests prove it (tests/unit/test_backends.py).
How to plug the real xArm and C270 later: docs/BACKENDS.md.
"""
import datetime
import json
import os
import time
from collections import deque
from typing import List, Optional, Protocol, Tuple, runtime_checkable

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DRY_RUN_DIR = os.path.join(ROOT, "results", "dry_run")
CAMERA_KINDS = ("sim", "webcam")
ROBOT_KINDS = ("sim", "xarm_dry_run")
CAMERA_LABELS = {"sim": "Simulated C270", "webcam": "Webcam (preview only)"}
ROBOT_LABELS = {"sim": "Simulated xArm", "xarm_dry_run": "xArm dry-run (log only)"}
DRY_RUN_CHIP = "Robot: DRY-RUN, no real motion"
XARM_IP_PLACEHOLDER = "192.168.1.xxx"              # example only; the dry-run never connects


@runtime_checkable
class CameraBackend(Protocol):
    name: str                       # "sim" | "webcam"
    is_sim: bool                    # True: frames come from the simulator (pose truth exists, calibration applies)

    def start(self) -> Tuple[bool, str]: ...        # open the device; (ok, plain message)
    def grab(self) -> Optional[np.ndarray]: ...      # one BGR frame, or None when none is ready
    def close(self) -> None: ...


@runtime_checkable
class RobotBackend(Protocol):
    name: str                       # "sim" | "xarm_dry_run"
    real_motion: bool               # True only for a backend that can move a real arm (none exists yet)

    def attach(self, world) -> None: ...             # start watching / driving this SimWorld
    def detach(self) -> None: ...
    def joint_state(self) -> List[float]: ...        # current joint angles, rad
    def move_joints(self, q_to, name: str = "move"): ...
    def move_gripper(self, angle: float, name: str = "gripper"): ...
    def stop(self, reason: str = "stop") -> None: ...
    def close(self) -> None: ...


# ------------------------------------------------------------------------------------------------ camera
class SimCamera:
    """The simulated C270 as a backend: grab() = the full camera model through the pipeline (distortion, noise, blur, JPEG)."""
    name, is_sim = "sim", True

    def __init__(self, grab_fn=None):
        self._grab = grab_fn

    def start(self):
        return True, "Simulated camera."

    def grab(self):
        return self._grab() if self._grab is not None else None

    def close(self):
        pass


class WebcamCamera:
    """A real webcam for the live preview and tag detection. Never used for picking (no calibration, no pose truth)."""
    name, is_sim = "webcam", False

    def __init__(self, index=0, capture_factory=None):
        self.index = int(index)
        self._factory = capture_factory
        self.cap = None
        self.last_error = ""

    def _open(self):
        if self._factory is not None:
            return self._factory(self.index)
        import cv2
        api = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY
        return cv2.VideoCapture(self.index, api)

    def start(self):
        try:
            cap = self._open()
            if cap is None or not cap.isOpened():
                if cap is not None:
                    cap.release()
                self.last_error = "No webcam found (tried device %d)." % self.index
                return False, self.last_error
            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                self.last_error = "The webcam (device %d) opened but gave no picture. Is another program using it?" % self.index
                return False, self.last_error
        except Exception as e:                                      # noqa: BLE001  a driver problem must never break the app
            self.last_error = "Webcam error: %s" % e
            return False, self.last_error
        self.cap = cap
        return True, "Webcam %d is on: preview and tag detection only." % self.index

    def grab(self):
        if self.cap is None:
            return None
        try:
            ok, frame = self.cap.read()
        except Exception:                                           # noqa: BLE001
            return None
        return frame if ok else None

    def close(self):
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:                                       # noqa: BLE001
                pass
            self.cap = None


# ------------------------------------------------------------------------------------------------ robot
class SimRobot:
    """The simulated xArm as a backend: forwards to SimWorld (move_joints / move_gripper / stop-by-flag)."""
    name, real_motion = "sim", False

    def __init__(self, world=None):
        self.world = world

    def attach(self, world):
        self.world = world

    def detach(self):
        pass

    def joint_state(self):
        return list(self.world.arm_q())

    def move_joints(self, q_to, name="move"):
        return self.world.move_joints(self.world.arm_q(), q_to, name=name)

    def move_gripper(self, angle, name="gripper"):
        return self.world.move_gripper(angle, name=name)

    def stop(self, reason="stop"):
        pass                                                         # the app raises EmergencyStop from the step hook

    def close(self):
        self.detach()


class XArmDryRun(SimRobot):
    """Logs every command that would go to a real xArm 5; the simulated arm still moves so the whole app keeps working.

    Hooks SimWorld.play (every motion goes through it): one JSON line per segment in `log_path`, plus connect / stop events.
    It has NO network code: no socket, no xArm SDK. `sent` counts commands actually sent and stays 0.
    """
    name, real_motion = "xarm_dry_run", False

    def __init__(self, world=None, log_dir=DRY_RUN_DIR, speed_cap=None, on_line=None):
        super().__init__(world)
        self.log_dir = log_dir
        self.log_path = None
        self.count = 0                                              # commands logged (would-send)
        self.sent = 0                                               # commands really sent: always 0
        self.last_lines = deque(maxlen=6)                           # short texts for the Details panel / chat
        self.on_line = on_line                                      # callback(text) for each logged command
        self._orig_play = None
        self._fh = None
        self._t0 = time.perf_counter()

    # -- log file --
    def _ensure_log(self):
        if self._fh is None:
            os.makedirs(self.log_dir, exist_ok=True)
            self.log_path = os.path.join(self.log_dir, "xarm_dry_run_%s.jsonl" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
            self._fh = open(self.log_path, "a", encoding="utf-8", buffering=1)
            self._write({"cmd": "dry_run_start", "note": "DRY-RUN: nothing below was sent to any robot",
                         "would_connect_to": XARM_IP_PLACEHOLDER, "connected": False})

    def _write(self, rec):
        self._ensure_log() if self._fh is None else None
        rec = dict(rec)
        rec.setdefault("t_wall", datetime.datetime.now().isoformat(timespec="milliseconds"))
        rec["t_since_start_s"] = round(time.perf_counter() - self._t0, 3)
        rec["seq"] = self.count
        rec["sent"] = False
        self._fh.write(json.dumps(rec) + "\n")
        self.count += 1

    def _line(self, text):
        self.last_lines.append(text)
        if self.on_line is not None:
            self.on_line(text)

    # -- hook --
    def attach(self, world):
        self.detach()
        super().attach(world)
        self._ensure_log()
        self._orig_play = world.play

        def play(seg):
            self.log_segment(seg)
            return self._orig_play(seg)
        world.play = play                                            # instance attribute: shadows the method, removed by detach()

    def detach(self):
        w = self.world
        if w is not None and self._orig_play is not None and "play" in getattr(w, "__dict__", {}):
            del w.__dict__["play"]
        self._orig_play = None

    def log_segment(self, seg):
        """One planned trajectory.Segment -> the command(s) a real xArm would get."""
        q1 = np.degrees(np.asarray(seg.q1, float))
        speed = float(np.max(np.abs(np.degrees(seg.QD)))) if getattr(seg, "QD", None) is not None and len(seg.QD) else 0.0
        acc = float(np.max(np.abs(np.degrees(seg.QDD)))) if getattr(seg, "QDD", None) is not None and len(seg.QDD) else 0.0
        t_sim = float(getattr(self.world, "sim_t", 0.0)) if self.world is not None else 0.0
        if seg.kind != "gripper-quintic":
            rec = {"cmd": "set_servo_angle", "segment": seg.name, "kind": seg.kind, "target_deg": [round(float(v), 3) for v in q1],
                   "speed_deg_s": round(speed, 2), "acc_deg_s2": round(acc, 2), "duration_s": round(float(seg.T), 3),
                   "t_sim_s": round(t_sim, 3),
                   "would_send": "arm.set_servo_angle(angle=%s, speed=%.1f, mvacc=%.1f, wait=True)" % (
                       [round(float(v), 2) for v in q1], speed, acc)}
            self._write(rec)
            self._line("%s: joints %s deg, %.0f deg/s, %.1f s" % (seg.name, " ".join("%.0f" % v for v in q1), speed, seg.T))
        if seg.kind == "gripper-quintic" or abs(float(seg.g1) - float(seg.g0)) > 1e-9:
            g = float(np.degrees(seg.g1))
            self._write({"cmd": "set_gripper_position", "segment": seg.name, "gripper_target_deg": round(g, 3),
                         "gripper_target_rad": round(float(seg.g1), 5), "duration_s": round(float(seg.T), 3), "t_sim_s": round(t_sim, 3),
                         "note": "gripper angle -> xArm gripper position units: mapping not set yet (docs/BACKENDS.md)"})
            self._line("%s: gripper %.1f deg" % (seg.name, g))

    def stop(self, reason="stop"):
        self._write({"cmd": "emergency_stop", "reason": reason, "would_send": "arm.emergency_stop()"})
        self._line("STOP (%s)" % reason)

    def close(self):
        self.detach()
        if self._fh is not None:
            try:
                self._write({"cmd": "dry_run_end", "commands_logged": self.count, "sent": self.sent})
                self._fh.close()
            except Exception:                                       # noqa: BLE001
                pass
            self._fh = None


# ------------------------------------------------------------------------------------------------ the switch
class BackendSwitch:
    """Holds the selected camera / robot backend. Selecting webcam or dry-run never breaks the simulation."""

    def __init__(self, world, sim_grab=None, log_dir=DRY_RUN_DIR, webcam_index=0, on_line=None, capture_factory=None):
        self.world = world
        self.sim_camera = SimCamera(sim_grab)
        self.camera: CameraBackend = self.sim_camera
        self.sim_robot = SimRobot(world)
        self.robot: RobotBackend = self.sim_robot
        self.log_dir, self.webcam_index, self.on_line, self._factory = log_dir, webcam_index, on_line, capture_factory

    @property
    def camera_kind(self):
        return self.camera.name

    @property
    def robot_kind(self):
        return self.robot.name

    @property
    def dry_run(self):
        return self.robot.name == "xarm_dry_run"

    def select_camera(self, kind):
        """-> (ok, message). On failure the simulated camera stays and the message says why."""
        if kind not in CAMERA_KINDS:
            return False, "Unknown camera '%s'. Using the simulated camera." % kind
        if kind == self.camera.name:
            return True, "Camera: %s." % CAMERA_LABELS[kind]
        if kind == "sim":
            old, self.camera = self.camera, self.sim_camera
            old.close()
            return True, "Camera: simulated C270."
        cam = WebcamCamera(self.webcam_index, self._factory)
        ok, msg = cam.start()
        return self.adopt_camera(cam, ok, msg)

    def adopt_camera(self, cam, ok, msg):
        """A started WebcamCamera (the app probes it in a thread): use it, or stay on the simulation with the reason."""
        if not ok:
            if self.camera is not self.sim_camera and self.camera is not cam:
                self.camera.close()
            self.camera = self.sim_camera
            return False, msg + " Staying on the simulated camera."
        old = self.camera
        self.camera = cam
        if old is not cam:
            old.close()
        return True, msg

    def select_robot(self, kind):
        if kind not in ROBOT_KINDS:
            return False, "Unknown robot '%s'. Using the simulated arm." % kind
        if kind == self.robot.name:
            return True, "Robot: %s." % ROBOT_LABELS[kind]
        self.robot.close()
        if kind == "sim":
            self.robot = self.sim_robot
            self.sim_robot.attach(self.world)
            return True, "Robot: simulated xArm."
        r = XArmDryRun(self.world, self.log_dir, on_line=self.on_line)
        r.attach(self.world)
        self.robot = r
        return True, "Robot: DRY-RUN. Every command is logged to %s and nothing is sent." % os.path.relpath(r.log_path, ROOT).replace("\\", "/") \
            if r.log_path.startswith(ROOT) else "Robot: DRY-RUN. Every command is logged to %s and nothing is sent." % r.log_path

    def chip(self):
        """(text, level) for the status chip: level is a chip theme name (ok / warn / off)."""
        if self.dry_run:
            return DRY_RUN_CHIP, "warn"
        if self.camera.name == "webcam":
            return "Camera: webcam (tags only)", "warn"
        return "Hardware: simulated", "off"

    def close(self):
        self.robot.close()
        self.camera.close()
