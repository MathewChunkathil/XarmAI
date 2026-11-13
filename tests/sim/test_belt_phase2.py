"""Phase 2 conveyor, headless end to end: belt pick -> stack, 'the cube on the conveyor', structured catch records,
auto-feed / auto-catch scheduling against a real belt world. SIMULATION ONLY."""
import json
import os
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "src", "cube_perception"))
from sim import commands as cm  # noqa: E402
from sim.pyb_world import SimWorld  # noqa: E402
from sim.task_runner import TaskRunner  # noqa: E402


# ------------------------------------------------------------------ full pipeline (camera, fit, intercept, stack)
@pytest.fixture(scope="module")
def run(tmp_path_factory):
    d = tmp_path_factory.mktemp("belt2")
    out, kin = d / "out", d / "kin"
    text = ("start the conveyor and feed the red cube and pick the cube on the conveyor and place it on the blue cube "
            "and feed the green cube and pick the green cube from the belt and place it in zone 2")
    r = subprocess.run(
        [sys.executable, "-I", os.path.join(ROOT, "scripts", "sim_demo.py"), "--conveyor", "--conveyor-speed", "0.03",
         "--cubes", "red,green,blue", "--layout", "0.45,0.12,10;0.30,-0.03,0;0.38,0.05,-20", "--command", text, "--seed", "0",
         "--calib-poses", "6", "--board-poses", "6", "--out", str(out), "--kin-dir", str(kin)],
        capture_output=True, text=True, timeout=1500)
    return r, out


def test_belt_to_stack_and_cubeless_pick_succeed(run):
    r, out = run
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-1500:]
    assert "the cube on the conveyor' = red cube" in r.stdout
    assert "stack xy err" in r.stdout and "TASKS 5/5 SUCCESS" in r.stdout


def test_structured_catch_records_are_written(run):
    r, out = run
    files = list((out / "belt_catches").glob("catches_*.json"))
    assert len(files) == 1, r.stdout[-2000:]
    d = json.loads(files[0].read_text(encoding="utf-8"))
    assert len(d["catches"]) == 2
    c = d["catches"][0]
    assert c["target"]["kind"] == "cube" and c["target"]["cube"] == 3 and c["cube"] == 1
    # camera frames: time + measured belt position, with the fit residual and whether the frame was used
    assert len(c["frames"]) == c["fit"]["n_frames"] >= 3
    for f in c["frames"]:
        assert {"i", "t_s", "s_m", "c_m", "x_m", "y_m", "resid_m", "used", "tags"} <= set(f)
    ts = [f["t_s"] for f in c["frames"]]
    assert ts == sorted(ts) and ts[-1] - ts[0] == pytest.approx(0.4, abs=0.02)
    # least squares fit: s(t) = s0 + v (t - t_mean)
    fit = c["fit"]
    assert {"s0_m", "v_m_s", "t_mean_s", "sigma_v_m_s", "rms_m", "n_used", "rejected_frames", "stationary"} <= set(fit)
    assert fit["v_m_s"] == pytest.approx(c["true"]["v_m_s"], abs=0.002)
    assert c["true"]["v_m_s"] == pytest.approx(0.03)
    # re-derive the fit from the recorded frames: the numbers must be reproducible by the PDF
    import numpy as np
    used = [f for f in c["frames"] if f["used"]]
    t = np.array([f["t_s"] for f in used])
    s = np.array([f["s_m"] for f in used])
    v, s0 = np.polyfit(t - t.mean(), s, 1)
    assert v == pytest.approx(fit["v_m_s"], abs=1e-9) and s0 == pytest.approx(fit["s0_m"], abs=1e-9)
    assert t.mean() == pytest.approx(fit["t_mean_s"], abs=1e-9)
    # intercept time parts: t* = t_now + join + hover + descend
    ic = c["intercept"]
    assert ic["t_star_rel_s"] == pytest.approx(ic["join_s"] + ic["hover_s"] + ic["descend_s"], abs=1e-6)
    assert ic["window_s_m"][0] <= ic["s_star_m"] <= ic["window_s_m"][1]
    # tracking equation inputs
    te = c["tracking_eq"]
    assert len(te["p0_m"]) == 3 and len(te["v_vec_m_s"]) == 3 and set(te["weights"]) == {"hover_track", "track_descend", "track_close", "lift_blend"}
    assert te["v_vec_m_s"][0] ** 2 + te["v_vec_m_s"][1] ** 2 == pytest.approx(fit["v_used_m_s"] ** 2, rel=1e-6)
    # final contact error + outcome
    res = c["result"]
    assert res["outcome"] == "SUCCESS" and res["contact_err_xy_mm"] < 3.0 and res["stack_z_err_mm"] is not None
    assert d["catches"][1]["target"] == {"kind": "zone", "zone": 2, "src": d["catches"][1]["target"]["src"],
                                         "xyz_m": d["catches"][1]["target"]["xyz_m"]}


# ------------------------------------------------------------------ world-level: tasks, scheduler, STOP-style reset
@pytest.fixture()
def runner():
    w = SimWorld(gui=False)
    P = SimpleNamespace(world=w, ws=w.workspace, edge=w.edge, table_z=w.table_top_z, cfg={"gripper": {}},
                        args=SimpleNamespace(gui=False, out=None), log=lambda *a: None,
                        rng=np.random.default_rng(0))
    R = TaskRunner(P)
    R.start_pos = {1: (0.375, 0.05, 0.0), 2: (0.30, -0.03, 0.0), 3: (0.45, 0.13, 0.0)}
    for n, (x, y, yaw) in R.start_pos.items():
        R.put_cube(n, x, y, yaw)
    yield R
    w.close()


def run_simple(R, text):
    r = R.parse(text)
    assert not r.errors, r.errors
    out = []
    for i, t in enumerate(r.tasks, 1):
        rec = R._blank_rec(t, i)
        out.append(R.belt.run_simple(t, rec) if t.action != "feed" else R.belt.feed(t, rec))
    return out


def test_mode_tasks_change_the_control_state(runner):
    R = runner
    R.belt.ensure()
    run_simple(R, "start the conveyor")
    assert R.w.belt.running
    run_simple(R, "set conveyor speed to 4")
    run_simple(R, "slow the belt down")
    assert R.w.belt.speed == pytest.approx(0.03)
    run_simple(R, "speed up the belt")
    run_simple(R, "speed up the belt")
    assert R.w.belt.speed == pytest.approx(0.05)
    run_simple(R, "feed a cube every 10 seconds")
    assert R.belt.ctl.auto_feed_on and R.belt.ctl.auto_feed_s == 10.0 and R.belt.ctl.feed_cube == 0
    run_simple(R, "catch everything from the belt into zone 3")
    assert R.belt.ctl.auto_catch and R.belt.ctl.catch_kind == "zone" and R.belt.ctl.catch_zone == 3
    run_simple(R, "catch everything from the belt on top of the blue cube")
    assert R.belt.ctl.catch_kind == "cube" and R.belt.ctl.catch_cube == 3
    run_simple(R, "stop catching")
    run_simple(R, "stop feeding")
    assert not R.belt.ctl.auto_catch and not R.belt.ctl.auto_feed_on


def test_feed_at_a_start_point_next_free_cube_and_busy_start(runner):
    R = runner
    R.belt.ensure()
    run_simple(R, "feed the red cube at 12 cm")
    s, c = R.belt.cfg.from_world(*R.w.cube_pose_true(1)[:2, 3])
    assert s == pytest.approx(0.12, abs=0.002) and R.belt.ctl.feed_pos_cm == 12.0 and R.belt.ctl.last_fed == 1
    assert R.belt.cube_on_belt() == 1
    run_simple(R, "feed a cube at 20 cm")                            # next free cube after red = green
    assert 2 in R.w.cubes and R.belt.ctl.last_fed == 2
    t = cm.Task("feed", 3, value=11.0)                                # start point 1 cm from the other fed cube
    from sim.task_runner import TaskError
    with pytest.raises(TaskError, match="busy"):
        R.belt.feed(t, R._blank_rec(t, 1))
    t = cm.Task("feed", 3, value=60.0)
    with pytest.raises(TaskError, match="outside the belt"):
        R.belt.feed(t, R._blank_rec(t, 1))


def test_cube_on_belt_needs_a_cube(runner):
    from sim.task_runner import TaskError
    runner.belt.ensure()
    with pytest.raises(TaskError, match="no cube on the conveyor"):
        runner.belt.cube_on_belt()


def test_scheduler_feeds_and_asks_for_catches_in_sim_time(runner):
    """Drive BeltCtl the way the app does: sim time passes, a cube is fed when due, and a catch is asked for exactly once."""
    R = runner
    ops = R.belt
    ops.ensure()
    w, ctl = R.w, ops.ctl
    run_simple(R, "start the conveyor")
    ctl.start_auto_feed(10.0, None, w.sim_t)
    ctl.auto_catch = True
    ctl.set_catch(zone=2)
    fed, asked = [], []
    for step in range(60):                                             # 60 s of simulated time in 1 s steps
        w.idle(1.0)
        belt_s = {n: sc[0] for n, sc in ops.on_belt().items()}
        t = ctl.due_catch(belt_s, ops.cfg.window[1], R.in_scene())
        if t is not None:
            asked.append((round(w.sim_t), t.cube, t.zone))
            R.remove_cube(t.cube)                                      # pretend the arm took it off the belt
            continue
        n = ctl.due_feed(w.sim_t, belt_s, ops.cfg, R.in_scene(), R.names, ops.blocked_cubes())
        if n is not None:
            run_simple_task = cm.Task("feed", n)
            ops.feed(run_simple_task, R._blank_rec(run_simple_task, 1))
            fed.append((round(w.sim_t), n))
    assert len(fed) >= 4 and [n for _, n in fed][:3] == [1, 2, 3], fed        # next-free order, wraps around
    gaps = [b[0] - a[0] for a, b in zip(fed, fed[1:])]
    assert all(9 <= g <= 12 for g in gaps), gaps                      # one cube about every 10 s of sim time
    assert len(asked) == len(fed) and all(z == 2 for _, _, z in asked)
