"""Click to act: hit tests, menu items, task building. Run: python -m pytest tests/unit/test_click_act.py"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from sim import click_act as ca, commands as cm, ui_scene as us  # noqa: E402

NAMES = {1: "red", 2: "green", 3: "blue"}
EDGE = 0.05


def test_hit_map_centre_and_miss():
    v = us.MapView(500, 410)
    cubes = {1: (0.375, 0.05, 0.025), 2: (0.30, -0.03, 0.025)}
    u, w = v.to_px(0.375, 0.05)
    assert ca.hit_map(v, cubes, u, w, EDGE) == 1
    assert ca.hit_map(v, cubes, u + 3, w - 2, EDGE) == 1
    assert ca.hit_map(v, cubes, 5, 5, EDGE) is None


def test_hit_map_min_target_size_on_tiny_map():
    v = us.MapView(200, 164)                           # a cube is only ~10 px here: the click target is still >= 16 px
    cubes = {3: (0.45, 0.13, 0.025)}
    u, w = v.to_px(0.45, 0.13)
    assert ca.hit_map(v, cubes, u + 14, w, EDGE) == 3
    assert ca.hit_map(v, cubes, u + 30, w, EDGE) is None


def test_hit_map_stack_prefers_top_cube():
    v = us.MapView(500, 410)
    cubes = {1: (0.3, 0.0, 0.025), 2: (0.3, 0.0, 0.075)}
    u, w = v.to_px(0.3, 0.0)
    assert ca.hit_map(v, cubes, u, w, EDGE) == 2


def _cam():
    f = 1410.0
    K = np.array([[f, 0, 640], [0, f, 360], [0, 0, 1.0]])
    T = np.eye(4)
    T[:3, :3] = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float).T @ np.eye(3)     # any proper rotation
    R = np.array([[0.0, -1, 0], [-1, 0, 0], [0, 0, -1]])                              # looks straight down (det +1)
    T[:3, :3] = R
    T[:3, 3] = [0.35, 0.0, 0.7]
    return K, T


def test_project_straight_down_centre():
    K, T = _cam()
    u, v, d = ca.project_point(K, T, (0.35, 0.0, 0.0))
    assert (u, v) == pytest.approx((640, 360), abs=1e-6) and d == pytest.approx(0.7)
    assert ca.project_point(K, T, (0.35, 0.0, 1.0)) is None          # behind the camera


def test_cam_hit_nearest_and_closest_to_camera():
    K, T = _cam()
    cubes = {1: (0.35, 0.0, 0.025), 2: (0.35, -0.10, 0.025)}
    px = ca.project_cubes(K, T, cubes, 1280, 720, 400, 225, EDGE)
    assert set(px) == {1, 2}
    u, v = px[2][:2]
    assert ca.hit_cam(px, u + 2, v - 2) == 2
    assert ca.hit_cam(px, 0, 0) is None
    # two cubes overlapping in the image: the one closer to the camera (the upper cube of a stack) wins
    px2 = ca.project_cubes(K, T, {1: (0.35, 0.0, 0.025), 2: (0.35, 0.0, 0.075)}, 1280, 720, 400, 225, EDGE)
    assert ca.hit_cam(px2, *px2[1][:2]) == 2


def test_project_cubes_drops_cubes_outside_frame():
    K, T = _cam()
    assert ca.project_cubes(K, T, {1: (0.35, 5.0, 0.0)}, 1280, 720, 400, 225) == {}


def test_menu_items_lists_zones_other_cubes_feed_back():
    items = ca.menu_items(1, NAMES, [1, 2, 3], (1, 2, 3), {1: "in the pick zone", 2: "in zone 1", 3: "in the pick zone"})
    labels = [i.label for i in items]
    assert labels == ["Place in zone 1", "Place in zone 2", "Place in zone 3", "Stack on Green", "Stack on Blue", "Feed to belt",
                      "Back to start"]
    assert all(i.enabled for i in items)


def test_menu_only_cubes_in_scene_and_no_self_stack():
    items = ca.menu_items(2, NAMES, [2, 3], (1, 2, 3), {})
    assert [i.label for i in items if i.kind == "stack"] == ["Stack on Blue"]
    assert not [i for i in ca.menu_items(2, NAMES, [2], (1, 2, 3), {}) if i.kind == "stack"]


def test_menu_disables_pointless_moves_with_a_reason():
    w = {1: "in zone 2", 2: "on the red cube", 3: "on the belt"}
    it = {i.label: i for i in ca.menu_items(1, NAMES, [1, 2, 3], (1, 2, 3), w)}
    assert not it["Place in zone 2"].enabled and "already" in it["Place in zone 2"].why
    assert not it["Stack on Green"].enabled and "top" in it["Stack on Green"].why          # green sits on red: red cannot go on green
    assert "(" in it["Stack on Green"].shown()                                              # the reason is written, not only dimmed
    it3 = {i.label: i for i in ca.menu_items(3, NAMES, [1, 2, 3], (1, 2, 3), w)}
    assert not it3["Feed to belt"].enabled
    assert it["Back to start"].enabled


def test_menu_without_belt_has_no_feed():
    assert not [i for i in ca.menu_items(1, NAMES, [1], (1,), {}, belt_present=False) if i.kind == "feed"]


def test_build_tasks_equal_typed_command():
    for item, typed in ((ca.MenuItem("Place in zone 2", "place", 2), "put the red cube in zone 2"),
                        (ca.MenuItem("Stack on Green", "stack", 2), "stack red on green"),
                        (ca.MenuItem("Feed to belt", "feed"), "feed the red cube onto the conveyor"),
                        (ca.MenuItem("Back to start", "back"), "reset red")):
        tasks, text = ca.build_tasks(item, 1, NAMES)
        r = cm.parse(typed, NAMES, (1, 2, 3), {1, 2, 3}) if "names" in cm.parse.__code__.co_varnames else cm.parse(typed)
        assert [t.key() for t in tasks] == [t.key() for t in r.tasks], (typed, tasks, r.tasks, r.errors)
        assert text


def test_tasks_pass_finalize():
    for item in ca.menu_items(1, NAMES, [1, 2, 3], (1, 2, 3), {}):
        tasks, _ = ca.build_tasks(item, 1, NAMES)
        res = cm.finalize(tasks, NAMES, (1, 2, 3), {1, 2, 3})
        assert not res.errors and res.tasks
