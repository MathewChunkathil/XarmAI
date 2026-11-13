"""Reset-the-cubes task + STOP NOW hard abort (headless PyBullet, no calibration). SIMULATION ONLY."""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "src", "cube_perception"))
from sim import commands as cm  # noqa: E402
from sim.pyb_world import SimWorld  # noqa: E402
from sim.safety import EmergencyStop  # noqa: E402
from sim.task_runner import TaskRunner  # noqa: E402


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
    R.start_pos = {1: (0.375, 0.05, 0.0), 2: (0.30, -0.03, 0.0), 3: (0.45, 0.13, 0.0)}
    for n, (x, y, yaw) in R.start_pos.items():
        R.put_cube(n, x, y, yaw)
    return R


def xy(world, n):
    T = world.cube_pose_true(n)
    return float(T[0, 3]), float(T[1, 3])


def test_reset_all_returns_every_cube(world, runner):
    runner.put_cube(1, 0.30, 0.15, 1.0)
    runner.put_cube(2, 0.45, -0.05, 0.3)
    moved = runner.reset_cubes()
    assert sorted(moved) == [1, 2, 3]
    for n, (x, y, _) in runner.start_pos.items():
        cx, cy = xy(world, n)
        assert math.hypot(cx - x, cy - y) < 0.004, (n, cx, cy)


def test_reset_one_cube_only(world, runner):
    runner.put_cube(1, 0.30, 0.15, 0.0)
    runner.put_cube(2, 0.45, -0.05, 0.0)
    assert runner.reset_cubes([1]) == [1]
    assert math.hypot(xy(world, 1)[0] - 0.375, xy(world, 1)[1] - 0.05) < 0.004
    assert math.hypot(xy(world, 2)[0] - 0.45, xy(world, 2)[1] + 0.05) < 0.004          # untouched


def test_reset_task_through_execute(world, runner):
    runner.put_cube(3, 0.28, 0.18, 0.0)
    P = runner.P
    P.run_logged = lambda idx, body, task_meta=None: body()
    P.task_meta = None
    r = cm.parse("reset the cubes", cubes=runner.names, zones=runner.zone_numbers, in_scene=runner.in_scene())
    recs = runner.execute(r.tasks, "reset the cubes")
    assert recs[0]["outcome"] == "SUCCESS"
    assert math.hypot(xy(world, 3)[0] - 0.45, xy(world, 3)[1] - 0.13) < 0.004


def test_emergency_stop_unwinds_through_except_exception(world):
    """EmergencyStop is a BaseException: `except Exception` blocks do not swallow it; it comes out of the step hook."""
    n = [0]

    def hook():
        n[0] += 1
        if n[0] == 5:
            raise EmergencyStop()
    world.on_step = hook
    try:
        with pytest.raises(EmergencyStop):
            try:
                world.idle(1.0)
            except Exception:                      # noqa: BLE001  (must NOT catch it)
                pytest.fail("EmergencyStop was swallowed by except Exception")
        assert n[0] == 5                           # stopped at once, not after the 1 s of steps
    finally:
        world.on_step = None
