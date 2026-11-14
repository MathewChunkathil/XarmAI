"""Phase 7 on a real headless SimWorld: dry-run logs real motion, tag hiding hides the top tag. SIMULATION ONLY."""
import json
import os
import sys

import cv2
import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "src", "cube_perception"))
from pupil_apriltags import Detector  # noqa: E402
from sim import backends as bk  # noqa: E402
from sim import realism  # noqa: E402
from sim.c270_camera import C270SimCamera, load_cfg  # noqa: E402
from sim.pyb_world import SimWorld, T_from  # noqa: E402


@pytest.fixture(scope="module")
def world():
    w = SimWorld(gui=False)
    yield w
    w.close()


def test_dry_run_logs_sim_motion_and_arm_still_moves(world, tmp_path):
    sw = bk.BackendSwitch(world, log_dir=str(tmp_path))
    sw.select_robot("xarm_dry_run")
    q0 = np.array(world.arm_q())
    q1 = q0 + np.radians([10, 5, 0, 0, 0])
    world.move_joints(q0, q1, name="t_move")
    world.move_gripper(0.4, name="t_grip")
    assert np.allclose(world.arm_q(), q1, atol=1e-6)                     # the sim arm really moved
    sw.select_robot("sim")
    rows = [json.loads(ln) for ln in open(next(tmp_path.glob("*.jsonl")), encoding="utf-8")]
    assert [r["cmd"] for r in rows if r["cmd"] != "dry_run_start" and r["cmd"] != "dry_run_end"] == ["set_servo_angle", "set_gripper_position"]
    assert rows[1]["target_deg"] == pytest.approx(list(np.degrees(q1)), abs=1e-2)
    assert all(r["sent"] is False for r in rows)


def test_hidden_top_tag_is_not_detected_but_normal_is(world):
    for n in list(world.cubes):
        world.remove(world.cubes[n])
    world.spawn_cube(0.375, 0.05, 0.0, number=1)
    cam = C270SimCamera(load_cfg(world.cfg_paths["camera"]), np.random.default_rng(0))
    det = Detector(families="tag36h11")

    def ids(patches=None):
        img = cam.render(world.p, patches=patches)
        return {d.tag_id for d in det.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))}
    base = ids()
    assert base
    T = T_from(*world.p.getBasePositionAndOrientation(world.cubes[1]))
    patches = realism.tag_patches(cam.K_true, cam.T_world_cam_true, [T], world.edge)
    assert patches
    realism.apply(cam, {"hidden": 40})
    hidden = ids(patches)
    assert len(hidden) < len(base)                                         # the top tag is gone, side tags may remain
    realism.apply(cam, {})
    assert ids() == base                                                   # reset gives the normal picture back
    world.remove(world.cubes[1])
