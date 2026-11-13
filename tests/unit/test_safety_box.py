"""Safety box: limits, refusals, speed cap, config consistency. Run: python -m pytest tests/unit/test_safety_box.py"""
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from sim import safety as sf, settings as st, zones as zn  # noqa: E402
from sim.commands import Task  # noqa: E402

WS = yaml.safe_load((ROOT / "config" / "workspace" / "workspace.yaml").read_text(encoding="utf-8"))
LIM = sf.load_limits(WS)
ZONES = zn.place_zones(WS)
NAMES = {1: "red", 2: "green", 3: "blue"}
START = {1: (0.375, 0.05, 0.0), 2: (0.30, -0.03, 0.0), 3: (0.45, 0.13, 0.0)}


def test_limits_loaded_from_yaml():
    assert LIM.x_m == (0.12, 0.62) and LIM.y_m == (-0.40, 0.42)
    assert sf.load_limits({}).max_reach_m == sf.DEFAULT_REACH[1]


def test_everything_the_app_uses_is_inside_the_box():
    pick = WS["cube_workspace_box"]
    for x in pick["x_m"]:
        for y in pick["y_m"]:
            assert LIM.contains(x, y), (x, y)                         # pick zone corners (sliders / random pose stay inside)
    for z in ZONES:
        assert LIM.contains(z["target"]["x_m"], z["target"]["y_m"]), z["number"]
    for x, y, _ in START.values():
        assert LIM.contains(x, y)
    lane = WS["conveyor"]["lane_box"]
    assert LIM.contains(sum(lane["x_m"]) / 2, sum(lane["y_m"]) / 2)


@pytest.mark.parametrize("x,y,word", [(0.64, 0.0, "too far from the robot"), (0.05, 0.0, "too close"), (0.3, 0.5, "left"),
                                      (0.3, -0.5, "right"), (0.60, 0.40, "reach")])
def test_problem_words(x, y, word):
    assert word in sf.problem(LIM, x, y)


def test_inside_is_none():
    assert sf.problem(LIM, 0.375, 0.05) is None


def test_plan_inside_passes():
    t = [Task("place", cube=1, zone=1), Task("stack", cube=2, onto=1), Task("home"), Task("belt_start")]
    assert sf.check_plan(t, LIM, {1: (0.375, 0.05), 2: (0.3, -0.03)}, ZONES, START, NAMES) == []


def test_pick_outside_is_refused_with_reason():
    r = sf.check_plan([Task("place", cube=1, zone=1)], LIM, {1: (0.64, 0.0)}, ZONES, START, NAMES)
    assert len(r) == 1 and r[0].role == "pick" and r[0].step == 1
    assert "red cube" in r[0].text and "640" in r[0].text and "too far from the robot" in r[0].text and "sliders" in r[0].text


def test_place_outside_is_refused():
    zones = [dict(z) for z in ZONES]
    zones[0] = dict(zones[0], target={"x_m": 0.70, "y_m": 0.0, "yaw_rad": 0.0})
    r = sf.check_plan([Task("place", cube=1, zone=1)], LIM, {1: (0.375, 0.05)}, zones, START, NAMES)
    assert len(r) == 1 and r[0].role == "place" and "SAFETY BOX" in r[0].text


def test_stack_target_uses_where_the_other_cube_will_be():
    # green is outside, red is stacked on it: refused. If green is first moved into zone 1, red-on-green is fine.
    bad = sf.check_plan([Task("stack", cube=1, onto=2)], LIM, {1: (0.375, 0.05), 2: (0.66, 0.0)}, ZONES, START, NAMES)
    assert bad and bad[0].role == "place"
    ok = sf.check_plan([Task("place", cube=2, zone=1), Task("stack", cube=1, onto=2)], LIM, {1: (0.375, 0.05), 2: (0.30, 0.0)}, ZONES,
                       START, NAMES)
    assert ok == []


def test_reset_is_never_refused():
    assert sf.check_plan([Task("reset"), Task("reset", cube=1)], LIM, {1: (0.7, 0.0)}, ZONES, START, NAMES) == []
    # and it fixes the position for later steps
    assert sf.check_plan([Task("reset", cube=1), Task("place", cube=1, zone=2)], LIM, {1: (0.7, 0.0)}, ZONES, START, NAMES) == []


def test_undo_moveto_target_checked():
    t = Task("moveto", cube=1, pose=(0.8, 0.0, 0.0))
    assert sf.check_plan([t], LIM, {1: (0.3, 0.0)}, ZONES, START, NAMES)


def test_each_refused_step_is_listed():
    r = sf.check_plan([Task("place", cube=1, zone=1), Task("place", cube=2, zone=2)], LIM, {1: (0.7, 0), 2: (0.3, 0.9)}, ZONES, START, NAMES)
    assert [x.step for x in r] == [1, 2]
    assert "Step 1" in sf.refusal_message(r) and "Step 2" in sf.refusal_message(r)


def test_speed_cap():
    assert sf.clamp_speed(3.0, 1.5) == 1.5
    assert sf.clamp_speed(0.1, 1.5) == 0.25
    assert sf.clamp_speed(2.0, 9.0) == 2.0


def test_settings_speed_cap_and_limits_flag():
    s = st.clean({"speed_cap": 1.5, "playback_speed": 3.0})
    assert s["speed_cap"] == 1.5 and s["playback_speed"] == 1.5 and s["show_limits"] is True
    assert st.clean({"speed_cap": "x", "show_limits": 5})["speed_cap"] == 4.0
    assert st.clean({})["show_limits"] is True
