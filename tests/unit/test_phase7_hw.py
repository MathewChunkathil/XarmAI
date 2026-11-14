"""Phase 7: realism sliders, robustness logic, backend interfaces, dry-run sends nothing. SIMULATION ONLY."""
import json
import os
import socket
import sys
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from sim import backends as bk  # noqa: E402
from sim import realism, robustness, settings  # noqa: E402


# ---------------------------------------------------------------- realism
def test_clean_defaults_and_clamp():
    assert realism.clean(None) == realism.DEFAULTS
    r = realism.clean({"noise": 99, "light": -5, "blur": "x", "hidden": float("nan")})
    assert r["noise"] == 5.0 and r["light"] == 20.0 and r["blur"] == 0.0 and r["hidden"] == 0.0
    assert realism.is_default({}) and not realism.is_default({"noise": 2})


def test_describe():
    assert realism.describe({}) == "normal camera"
    assert "noise 3.0x" in realism.describe({"noise": 3})


def test_camera_args_units():
    a = realism.camera_args({"light": 50, "hidden": 40})
    assert a["light"] == pytest.approx(0.5) and a["hidden"] == pytest.approx(0.4)


def test_tag_patches_top_only_and_in_frame():
    K = np.array([[1410.5, 0, 640], [0, 1410.5, 360], [0, 0, 1.0]])
    T_wc = np.eye(4)
    T_wc[:3, :3] = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1.0]])       # camera looks down -z world
    T_wc[:3, 3] = [0, 0, 0.6]
    cube = np.eye(4)
    cube[:3, 3] = [0.0, 0.0, 0.025]
    p = realism.tag_patches(K, T_wc, [cube], 0.05)
    assert len(p) == 1 and abs(p[0][0] - 640) < 1 and abs(p[0][1] - 360) < 1
    far = np.eye(4)
    far[:3, 3] = [5.0, 0, 0.025]
    assert realism.tag_patches(K, T_wc, [far], 0.05) == []


def test_degrade_preview_default_is_identity_and_noise_changes():
    img = np.full((90, 160, 3), 120, np.uint8)
    rng = np.random.default_rng(0)
    assert realism.degrade_preview(img, {}, rng) is img
    out = realism.degrade_preview(img, {"noise": 4, "light": 50}, rng, scale=0.125)
    assert out.shape == img.shape and out.mean() < img.mean()


# ---------------------------------------------------------------- camera model: effects only
def test_set_effects_keeps_calibration_and_reset_restores():
    import sim.c270_camera as c
    cfg = c.load_cfg(os.path.join(ROOT, "config", "camera", "c270_sim.yaml"))
    cam = c.C270SimCamera(cfg, np.random.default_rng(0))
    K, d, T = cam.K_true, cam.dist_true, cam.T_world_cam_true
    cam.set_effects(noise=4, light=0.4, blur_px=2, hidden=0.4)
    assert cam.cfg["noise"]["read_sigma_gray"] == pytest.approx(4 * cfg["noise"]["read_sigma_gray"])
    assert cam.cfg["blur_sigma_px"] == pytest.approx(cfg["blur_sigma_px"] + 2)
    assert cam.cfg["light_gain"] == pytest.approx(0.4) and cam.cfg["hidden_frac"] == pytest.approx(0.4)
    assert np.array_equal(K, cam.K_true) and np.array_equal(d, cam.dist_true) and np.array_equal(T, cam.T_world_cam_true)
    cam.set_effects()
    assert cam.cfg["noise"] == cfg["noise"] and cam.cfg["blur_sigma_px"] == cfg["blur_sigma_px"]
    assert cam.cfg.get("light_gain", 1.0) == 1.0 and cam.cfg.get("hidden_frac", 0.0) == 0.0


def test_cover_tags_paints_left_part_only():
    import sim.c270_camera as c
    img = np.full((100, 100, 3), 255, np.uint8)
    c.C270SimCamera.cover_tags(img, [(50, 50, 40, 40)], 0.5)
    assert img[50, 32].max() < 100 and img[50, 70].min() == 255


# ---------------------------------------------------------------- settings
def test_settings_realism_backends_repaired():
    s = settings.clean({"realism": {"noise": "bad", "hidden": 20}, "backends": {"camera": "toaster", "robot": "xarm_dry_run"}})
    assert s["realism"]["noise"] == 1.0 and s["realism"]["hidden"] == 20.0
    assert s["backends"] == {"camera": "sim", "robot": "xarm_dry_run"}
    d = settings.clean({})
    assert d["realism"] == realism.DEFAULTS and d["backends"] == {"camera": "sim", "robot": "sim"}


# ---------------------------------------------------------------- robustness logic
def test_run_counts_and_hint():
    def attempt(params, i):
        return (params["noise"] < 3, 1.5)           # fails at the noisy level only
    rows = robustness.run(attempt, realism.LEVELS, n=2)
    assert [r["n"] for r in rows] == [2] * 5
    assert rows[0]["rate"] == 1.0 and rows[1]["rate"] == 0.0 and rows[1]["mean_err_mm"] is None
    assert rows[0]["mean_err_mm"] == pytest.approx(1.5)
    assert "Noisy" in robustness.hint_text(rows)
    assert len(robustness.table_lines(rows)) == 5


def test_run_exception_is_a_miss_and_cancel_stops():
    def boom(params, i):
        raise RuntimeError("x")
    rows = robustness.run(boom, realism.LEVELS[:1], n=2)
    assert rows[0]["ok"] == 0 and rows[0]["n"] == 2
    calls = []
    robustness.run(lambda p, i: (calls.append(1) or True, 1.0), realism.LEVELS, n=3, cancel=lambda: len(calls) >= 2)
    assert len(calls) == 2


def test_hint_all_ok():
    rows = robustness.run(lambda p, i: (True, 1.0), realism.LEVELS, n=1)
    assert "margin" in robustness.hint_text(rows)


# ---------------------------------------------------------------- backends
class FakeSeg:
    def __init__(self, kind="joint-quintic", g0=0.0, g1=0.0):
        self.name, self.kind, self.q1, self.g0, self.g1, self.T = "seg", kind, np.radians([10, 20, 30, 0, 0]), g0, g1, 1.0
        self.QD = np.radians(np.ones((5, 5)) * 30)
        self.QDD = np.radians(np.ones((5, 5)) * 60)


class FakeWorld:
    sim_t = 1.25

    def __init__(self):
        self.played = []

    def play(self, seg):
        self.played.append(seg)
        return seg

    def arm_q(self):
        return [0.0] * 5


def test_protocols_satisfied():
    assert isinstance(bk.SimCamera(), bk.CameraBackend)
    assert isinstance(bk.WebcamCamera(), bk.CameraBackend)
    assert isinstance(bk.SimRobot(FakeWorld()), bk.RobotBackend)
    assert isinstance(bk.XArmDryRun(FakeWorld(), "x"), bk.RobotBackend)


def test_webcam_missing_falls_back_with_message():
    sw = bk.BackendSwitch(FakeWorld(), capture_factory=lambda i: SimpleNamespace(isOpened=lambda: False, release=lambda: None))
    ok, msg = sw.select_camera("webcam")
    assert not ok and "No webcam found" in msg and "simulated camera" in msg
    assert sw.camera_kind == "sim"


def test_webcam_ok_with_fake_capture_and_back_to_sim():
    frame = np.zeros((10, 10, 3), np.uint8)
    cap = SimpleNamespace(isOpened=lambda: True, read=lambda: (True, frame), release=lambda: None)
    sw = bk.BackendSwitch(FakeWorld(), capture_factory=lambda i: cap)
    ok, msg = sw.select_camera("webcam")
    assert ok and sw.camera_kind == "webcam" and sw.camera.grab() is frame
    assert sw.chip()[0].startswith("Camera: webcam")
    assert sw.select_camera("sim")[0] and sw.camera_kind == "sim"


def test_webcam_opens_but_no_picture():
    cap = SimpleNamespace(isOpened=lambda: True, read=lambda: (False, None), release=lambda: None)
    ok, msg = bk.WebcamCamera(0, lambda i: cap).start()
    assert not ok and "no picture" in msg


def test_dry_run_logs_every_command_and_sends_nothing(tmp_path, monkeypatch):
    def no_net(*a, **k):
        raise AssertionError("network used by the dry-run")
    monkeypatch.setattr(socket, "socket", no_net)
    monkeypatch.setattr(socket, "create_connection", no_net)
    w = FakeWorld()
    sw = bk.BackendSwitch(w, log_dir=str(tmp_path))
    ok, msg = sw.select_robot("xarm_dry_run")
    assert ok and sw.dry_run and "nothing is sent" in msg
    assert sw.chip() == (bk.DRY_RUN_CHIP, "warn") and "no real motion" in bk.DRY_RUN_CHIP
    w.play(FakeSeg())
    w.play(FakeSeg("gripper-quintic", 0.0, 0.5))
    w.play(FakeSeg("cartesian-line", 0.0, 0.3))
    sw.robot.stop("test")
    sw.select_robot("sim")                                   # closes the log
    rows = [json.loads(ln) for ln in open(next(tmp_path.glob("*.jsonl")), encoding="utf-8")]
    cmds = [r["cmd"] for r in rows]
    assert cmds == ["dry_run_start", "set_servo_angle", "set_gripper_position", "set_servo_angle", "set_gripper_position",
                    "emergency_stop", "dry_run_end"]
    assert all(r["sent"] is False for r in rows)
    j = rows[1]
    assert j["target_deg"] == [10.0, 20.0, 30.0, 0.0, 0.0] and j["speed_deg_s"] == pytest.approx(30.0) and "t_wall" in j and j["t_sim_s"] == 1.25
    assert len(w.played) == 3 and "play" not in w.__dict__    # motion still ran (sim), hook removed on switching back


def test_dry_run_object_counts_and_sent_zero(tmp_path):
    w = FakeWorld()
    r = bk.XArmDryRun(w, str(tmp_path))
    r.attach(w)
    w.play(FakeSeg())
    assert r.count == 2 and r.sent == 0 and r.real_motion is False and len(r.last_lines) == 1
    r.close()


def test_backends_module_has_no_network_or_sdk_import():
    src = open(os.path.join(ROOT, "sim", "backends.py"), encoding="utf-8").read()
    for bad in ("import socket", "import xarm", "from xarm", "import requests", "urllib", "XArmAPI("):
        assert bad not in src, bad
    assert "xarm" not in sys.modules


def test_unknown_kinds_are_refused_not_crashed(tmp_path):
    sw = bk.BackendSwitch(FakeWorld(), log_dir=str(tmp_path))
    assert not sw.select_camera("toaster")[0] and not sw.select_robot("laser")[0]
    assert sw.camera_kind == "sim" and sw.robot_kind == "sim"
