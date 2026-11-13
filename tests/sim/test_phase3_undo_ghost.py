"""Phase 3: undo stack, ghost arm safety, preview planner (headless PyBullet, no calibration). SIMULATION ONLY."""
import argparse
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
sys.path.insert(0, os.path.join(ROOT, "src", "cube_perception"))
from sim import commands as cm  # noqa: E402
from sim import ghost as gh  # noqa: E402
from sim.pyb_world import SimWorld  # noqa: E402
from sim.task_runner import TaskRunner  # noqa: E402

START = {1: (0.375, 0.05, 0.0), 2: (0.30, -0.03, 0.0), 3: (0.45, 0.13, 0.0)}


# ------------------------------------------------------------------ undo (light runner: no camera, no IK)
@pytest.fixture(scope="module")
def world():
    w = SimWorld(gui=False)
    yield w
    w.close()


@pytest.fixture()
def runner(world):
    for n in list(world.cubes):
        world.remove(world.cubes[n])
    P = SimpleNamespace(world=world, ws=world.workspace, edge=world.edge, table_z=world.table_top_z,
                        cfg={"gripper": {}}, args=SimpleNamespace(gui=False), log=lambda *a: None)
    R = TaskRunner(P)
    R.start_pos = dict(START)
    for n, (x, y, yaw) in START.items():
        R.put_cube(n, x, y, yaw)
    return R


def test_nothing_to_undo(runner):
    assert runner.undo_task() is None
    assert runner.last_move_text() == ""


def test_undo_is_a_moveto_back_to_the_from_pose(runner):
    t = cm.Task("place", 2, zone=1)
    runner._record_move(t, 2, (0.30, -0.03, 0.2), None, (0.32, -0.29, 0.0))
    u = runner.undo_task()
    assert u.action == "moveto" and u.cube == 2 and u.undo is True
    assert u.pose == pytest.approx((0.30, -0.03, 0.2))
    assert "put the green" in runner.last_move_text() or "green" in runner.last_move_text()
    assert "x 300" in u.describe(runner.names)


def test_undo_of_a_stack_is_a_stack_back_onto_the_old_support(runner):
    runner._record_move(cm.Task("stack", 1, onto=2), 1, (0.375, 0.05, 0.0), 3, (0.30, -0.03, 0.0))
    u = runner.undo_task()
    assert (u.action, u.cube, u.onto, u.undo) == ("stack", 1, 3, True)


def test_stack_order_and_pop_on_success(runner):
    runner._record_move(cm.Task("place", 1, zone=1), 1, (0.375, 0.05, 0.0), None, (0.3, -0.3, 0.0))
    runner._record_move(cm.Task("place", 2, zone=2), 2, (0.30, -0.03, 0.0), None, (0.3, 0.0, 0.0))
    assert runner.undo_task().cube == 2                       # newest first
    runner._record_move(runner.undo_task(), 2, (0, 0, 0), None, (0, 0, 0))    # the undo task succeeded: pops, does not push
    assert [m["cube"] for m in runner.undo_stack] == [1]
    assert runner.undo_task().cube == 1


def test_undo_stack_is_capped(runner):
    for i in range(runner.UNDO_MAX + 7):
        runner._record_move(cm.Task("place", 1, zone=1), 1, (0.3, 0.0, 0.0), None, (0.3, -0.3, 0.0))
    assert len(runner.undo_stack) == runner.UNDO_MAX


def test_reset_and_remove_forget_the_moves(runner):
    runner._record_move(cm.Task("place", 1, zone=1), 1, (0.375, 0.05, 0.0), None, (0.3, -0.3, 0.0))
    runner._record_move(cm.Task("place", 2, zone=2), 2, (0.30, -0.03, 0.0), None, (0.3, 0.0, 0.0))
    runner.reset_cubes([1])
    assert [m["cube"] for m in runner.undo_stack] == [2]
    runner.remove_cube(2)
    assert runner.undo_task() is None


def test_moveto_is_internal_not_parsed(runner):
    assert "moveto" not in cm.ALL_ACTIONS and "moveto" in cm.INTERNAL_ACTIONS
    from sim import intent
    assert "moveto" not in intent.ACTIONS
    r = cm.parse("moveto red", cubes=runner.names, zones=runner.zone_numbers)
    assert not r.ok


# ------------------------------------------------------------------ ghost + preview (full pipeline, headless)
@pytest.fixture(scope="module")
def pipe(tmp_path_factory):
    import sim_demo as sd
    out = str(tmp_path_factory.mktemp("pv"))
    a = argparse.Namespace(gui=False, auto=True, app=False, seed=0, runs=1, calib_poses=6, board_poses=6, out=out,
                           use_calib_cache=False, hold=False, window=(400, 300), no_kin_log=True)
    P = sd.Pipeline(a)
    yield P
    P.close()


@pytest.fixture()
def prunner(pipe):
    w = pipe.world
    for n in list(w.cubes):
        w.remove(w.cubes[n])
    R = TaskRunner(pipe)
    R.start_pos = dict(START)
    for n, (x, y, yaw) in START.items():
        R.put_cube(n, x, y, yaw)
    w.set_arm(pipe.q_park)
    return R


def test_preview_plans_place_and_stack(prunner):
    R = prunner
    tasks = cm.parse("put the green cube in zone 2 and stack red on green", cubes=R.names, zones=R.zone_numbers,
                     in_scene=R.in_scene()).tasks
    pv = gh.plan_preview(R, tasks)
    assert pv.ok and pv.status == ["ok", "ok"] and not pv.warnings
    assert [m["i"] for m in pv.marks] == [1, 2]
    assert len(pv.xy) == len(pv.wps) and len(pv.times) == len(pv.wps)
    assert all(len(w.q) == 5 for w in pv.wps)
    # the second step stacks red on green AT THE PLACE POSE of step 1, not where green is now
    assert math.dist(pv.marks[1]["place"], pv.marks[0]["place"]) < 0.02
    # real cubes / arm untouched by planning
    assert abs(R.w.cube_pose_true(2)[0, 3] - START[2][0]) < 0.004


def test_preview_pose_at_loops_and_is_smooth(prunner):
    R = prunner
    pv = gh.plan_preview(R, cm.parse("put red in zone 1", cubes=R.names, zones=R.zone_numbers, in_scene=R.in_scene()).tasks)
    q0, g0, xy0 = pv.pose_at(0.0)
    assert np.allclose(q0, pv.wps[0].q)
    qe, ge, _ = pv.pose_at(pv.times[-1] + 0.1)
    assert np.allclose(qe, pv.wps[-1].q)
    assert np.allclose(pv.pose_at(pv.duration + 0.0)[0], pv.wps[0].q)             # wraps
    prev = np.array(q0)
    for t in np.linspace(0, pv.duration, 200):
        q = np.array(pv.pose_at(t)[0])
        assert np.max(np.abs(q - prev)) < 0.6                                       # no jumps between samples
        prev = q
    assert max(g for _, g, _ in (pv.pose_at(t) for t in np.linspace(0, pv.duration, 100))) > 0.2    # the gripper closes


def test_preview_warns_for_unreachable_cube(prunner):
    R = prunner
    R.put_cube(1, 0.66, 0.0, 0.0)
    pv = gh.plan_preview(R, [cm.Task("place", 1, zone=1)])
    assert pv.status == ["warn"] and pv.warnings and "Step 1" in pv.warnings[0]
    assert not pv.ok


def test_preview_home_and_unpreviewable(prunner):
    R = prunner
    pv = gh.plan_preview(R, [cm.Task("home"), cm.Task("belt_start"), cm.Task("pick_belt", None, zone=1)])
    assert pv.status == ["ok", "none", "none"] and pv.notes
    assert gh.needs_preview([cm.Task("home")]) and not gh.needs_preview([cm.Task("belt_start"), cm.Task("reset")])


def test_ghost_is_collision_free_and_removable(pipe, prunner):
    w = pipe.world
    n0 = w.p.getNumBodies()
    g = gh.GhostArm(w)
    assert w.p.getNumBodies() == n0 + 1
    pos0 = [w.cube_pose_true(n)[:3, 3].copy() for n in (1, 2, 3)]
    # park the ghost right on top of cube 1 (it would shove it if it collided) and run the physics
    ok, q, *_ = w.ik_tcp(np.block([[np.eye(3), np.array([[0.375], [0.05], [0.06]])], [np.zeros((1, 3)), np.ones((1, 1))]]),
                         seed=pipe.q_ready)
    g.set(q, 0.0)
    q_real = list(w.arm_q())
    for _ in range(120):
        w.p.stepSimulation()
    for n, p0 in zip((1, 2, 3), pos0):
        assert np.linalg.norm(w.cube_pose_true(n)[:3, 3] - p0) < 1e-3
    assert np.allclose(w.arm_q(), q_real, atol=1e-4)                                # the real arm did not move
    vis = w.p.getVisualShapeData(g.body)
    assert vis and all(abs(v[7][3] - gh.ALPHA) < 1e-6 for v in vis)                  # see-through
    ghost_q = [w.p.getJointState(g.body, j)[0] for j in w.arm_j]
    assert np.allclose(ghost_q, q, atol=0.05)                                       # held, did not sag
    g.remove()
    assert w.p.getNumBodies() == n0
    g.set(q, 0.0)                                                                   # after remove: harmless
    g.remove()
