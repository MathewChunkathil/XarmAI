"""Conveyor control state: speed steps, auto-feed / auto-catch scheduling, readout text, intent whitelist for the new actions.
Run: python -m pytest tests/unit/test_belt_ctl.py"""
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from sim import belt_ctl as bc  # noqa: E402
from sim import commands as cm  # noqa: E402
from sim import intent as it  # noqa: E402
from sim import settings  # noqa: E402

NAMES = {1: "red", 2: "green", 3: "blue"}


def cfg():
    """lane along -x from x = 0.47 (s = 0) to 0.18 (s = 0.29), 7 cm wide; same numbers as workspace.yaml."""
    c = SimpleNamespace(length=0.29, width=0.07, window=(0.07, 0.215), feed_s=0.04, rest_z=0.0385)
    c.from_world = lambda x, y: (0.47 - x, y + 0.17)
    return c


# ------------------------------------------------------------------ speed steps
def test_step_speed_slower_and_faster_stay_in_range():
    assert bc.step_speed_cm_s(3.0, -1) == pytest.approx(2.0)
    assert bc.step_speed_cm_s(3.0, +1) == pytest.approx(4.0)
    assert bc.step_speed_cm_s(6.0, +1) == pytest.approx(6.0)
    assert bc.step_speed_cm_s(5.5, +1) == pytest.approx(6.0)
    assert bc.step_speed_cm_s(1.2, -1) == pytest.approx(0.5)          # never down to 0 by "slow down"
    assert bc.step_speed_cm_s(0.5, -1) == pytest.approx(0.5)
    assert bc.step_speed_cm_s(0.0, -1) == pytest.approx(0.0)
    assert bc.step_speed_cm_s(0.0, +1) == pytest.approx(1.0)


def test_belt_cubes_and_time_to_stop():
    c = cfg()
    poses = {1: (0.43, -0.17, 0.0385), 2: (0.30, -0.17, 0.07), 3: (0.30, -0.50, 0.0385), 4: (0.20, -0.17, 0.0385)}
    on = bc.belt_cubes(c, poses, 0.05)
    assert set(on) == {1, 4}                                          # 2 is lifted / on the table height, 3 is off the lane
    assert on[1][0] == pytest.approx(0.04)
    assert bc.time_to_stop(c, 0.04, 0.03, 0.05) == pytest.approx((0.29 - 0.025 - 0.0005 - 0.04) / 0.03)
    assert bc.time_to_stop(c, 0.04, 0.0, 0.05) is None                # belt stopped
    assert bc.time_to_stop(c, 0.27, 0.03, 0.05) == 0.0                # already against the end stop


# ------------------------------------------------------------------ auto feed
def test_pick_feed_cube_fixed_and_next_free():
    k = bc.BeltCtl()
    k.feed_cube = 2
    assert k.pick_feed_cube([], NAMES, NAMES) == 2
    assert k.pick_feed_cube([2], NAMES, NAMES) is None                # that cube is still on the belt
    assert k.pick_feed_cube([], NAMES, NAMES, blocked=[2]) is None    # it is in a stack
    k.feed_cube, k.last_fed = k.FEED_ANY, 1
    assert k.pick_feed_cube([], NAMES, NAMES) == 2                    # next after the last fed one
    assert k.pick_feed_cube([2], NAMES, NAMES) == 3
    assert k.pick_feed_cube([2, 3], NAMES, NAMES, blocked=[1]) is None
    k.last_fed = 3
    assert k.pick_feed_cube([], NAMES, NAMES) == 1                    # wraps around
    assert k.pick_feed_cube([], NAMES, NAMES, want=3) == 3


def test_due_feed_waits_for_the_interval_and_a_clear_start():
    c, k = cfg(), bc.BeltCtl()
    assert k.due_feed(0.0, {}, c, NAMES, NAMES) is None               # off
    k.start_auto_feed(10.0, None, sim_t=100.0)
    assert k.feed_cube == k.FEED_ANY and k.auto_feed_on
    assert k.due_feed(100.0, {}, c, NAMES, NAMES) == 1                # the first cube comes right away
    k.mark_fed(1, 100.0)
    assert k.next_feed_t == pytest.approx(110.0)
    assert k.due_feed(105.0, {}, c, NAMES, NAMES) is None             # not yet
    assert k.due_feed(110.0, {1: 0.04}, c, NAMES, NAMES) is None      # a cube still sits at the feed point
    assert k.due_feed(110.0, {1: 0.20}, c, NAMES, NAMES) == 2         # clear: next free cube, the one on the belt is skipped
    k.feed_pos_cm = 12.0
    assert k.due_feed(110.0, {1: 0.15}, c, NAMES, NAMES) is None      # start point is now 12 cm: 15 cm is too close (< 9 cm gap)
    k.stop_all()
    assert not k.auto_feed_on and k.due_feed(500.0, {}, c, NAMES, NAMES) is None


def test_start_auto_feed_with_a_named_cube():
    k = bc.BeltCtl()
    k.start_auto_feed(20.0, 3, 0.0)
    assert k.feed_cube == 3 and k.auto_feed_s == 20.0


# ------------------------------------------------------------------ auto catch
def test_due_catch_tries_each_fed_cube_once_and_prefers_the_one_furthest_along():
    k = bc.BeltCtl()
    assert k.due_catch({1: 0.05}, 0.215, NAMES) is None               # off
    k.auto_catch = True
    k.set_catch(zone=3)
    k.mark_fed(1)
    k.mark_fed(2)
    t = k.due_catch({1: 0.15, 2: 0.05}, 0.215, NAMES)
    assert (t.action, t.cube, t.zone, t.onto) == ("pick_belt", 1, 3, None)
    t = k.due_catch({1: 0.15, 2: 0.05}, 0.215, NAMES)
    assert t.cube == 2                                                # cube 1 was tried already
    assert k.due_catch({1: 0.15, 2: 0.05}, 0.215, NAMES) is None
    k.mark_fed(1)                                                     # fed again = a new attempt
    assert k.due_catch({1: 0.04}, 0.215, NAMES).cube == 1


def test_due_catch_skips_cubes_past_the_window_and_handles_cube_targets():
    k = bc.BeltCtl()
    k.auto_catch = True
    k.mark_fed(1)
    assert k.due_catch({1: 0.25}, 0.215, NAMES) is None               # already beyond the catch window
    k.set_catch(onto=3)
    assert k.catch_kind == "cube" and k.catch_label(NAMES) == "on the blue cube"
    k.mark_fed(2)
    t = k.due_catch({2: 0.05}, 0.215, NAMES)
    assert (t.cube, t.zone, t.onto) == (2, None, 3)
    k.mark_fed(3)
    assert k.due_catch({3: 0.05}, 0.215, NAMES) is None               # never stack the target on itself
    assert k.due_catch({2: 0.05}, 0.215, [1, 2]) is None              # target cube not in the scene


def test_stop_all_switches_both_modes_off_and_clears_the_live_plan():
    k = bc.BeltCtl()
    k.auto_catch = k.auto_feed_on = True
    k.live = {"s_star_cm": 12}
    assert k.stop_all() is True and not k.auto_catch and not k.auto_feed_on and k.live == {}
    assert k.stop_all() is False


# ------------------------------------------------------------------ readout text
def test_readout_text():
    c, k = cfg(), bc.BeltCtl()
    ro = k.readout(c, {1: 0.12, 2: 0.27}, 0.03, NAMES, 0.05)
    assert [x["name"] for x in ro["cubes"]] == ["green", "red"]       # furthest along first
    assert ro["cubes"][0]["at_stop"] and not ro["cubes"][1]["at_stop"] and ro["cubes"][1]["in_window"]
    assert "at the end stop" in bc.fmt_cube_line(ro["cubes"][0])
    assert "12.0 cm" in bc.fmt_cube_line(ro["cubes"][1]) and "s to the end stop" in bc.fmt_cube_line(ro["cubes"][1])
    assert "belt stopped" in bc.fmt_cube_line(k.readout(c, {1: 0.12}, 0.0, NAMES, 0.05)["cubes"][0])
    assert "measured at the start of each catch" in bc.fmt_speed_line(None, 3.0)
    line = bc.fmt_speed_line({"v_est_cm_s": 2.96, "sigma_cm_s": 0.04, "v_true_cm_s": 3.0}, 3.0)
    assert "29.6 +- 0.4 mm/s" in line and "true 30.0 mm/s" in line
    assert "none" in bc.fmt_plan_line({}).lower()
    assert "14.0 cm" in bc.fmt_plan_line({"s_star_cm": 14.0, "t_star_s": 2.1})


# ------------------------------------------------------------------ intent whitelist for the new actions
CTX = it.Context(NAMES, (1, 2, 3), {1, 2, 3})


def tasks(items):
    return it.tasks_from_dicts(items, CTX)


def test_intent_accepts_the_new_actions():
    r = tasks([{"action": "belt_step", "value": -1}, {"action": "feed_every", "cube": None, "value": 12},
               {"action": "feed_stop"}, {"action": "catch_all", "zone": 3}, {"action": "catch_stop"},
               {"action": "pick_belt", "cube": None, "onto": 3}, {"action": "feed", "cube": 1, "value": 12.5}])
    assert not r.errors, r.errors
    got = [(t.action, t.cube, t.zone, t.onto, t.value) for t in r.tasks]
    assert ("belt_step", None, None, None, -1.0) in got and ("feed_every", None, None, None, 12.0) in got
    assert ("catch_all", None, 3, None, None) in got and ("pick_belt", None, None, 3, None) in got
    assert ("feed", 1, None, None, 12.5) in got


@pytest.mark.parametrize("item,frag", [
    ({"action": "belt_step", "value": 0}, "belt_step"),
    ({"action": "belt_step"}, "belt_step"),
    ({"action": "feed_every", "value": 1}, "outside"),
    ({"action": "feed_every"}, "feed_every needs"),
    ({"action": "pick_belt", "cube": 1}, "exactly one target"),
    ({"action": "pick_belt", "cube": 1, "zone": 1, "onto": 3}, "exactly one target"),
    ({"action": "pick_belt", "cube": 3, "onto": 3}, "itself"),
    ({"action": "pick_belt", "cube": None, "zone": 9}, "zone 9"),
    ({"action": "catch_all", "zone": 1, "onto": 2}, "one target"),
    ({"action": "catch_all", "zone": 9}, "zone 9"),
    ({"action": "feed", "cube": 1, "value": 500}, "outside"),
    ({"action": "delete_everything"}, "unknown action"),
])
def test_intent_rejects_bad_new_actions(item, frag):
    r = tasks([item])
    assert r.errors and any(frag in e for e in r.errors), (item, r.errors)


def test_intent_prompt_lists_the_new_actions():
    p = it.build_system_prompt(CTX)
    for a in ("belt_step", "feed_every", "feed_stop", "catch_all", "catch_stop"):
        assert a in p
    assert set(it.SCHEMA["properties"]["tasks"]["items"]["properties"]["action"]["enum"]) == set(it.ACTIONS)
    assert set(cm.BELT_ACTIONS) <= set(it.ACTIONS)


class Fake(it.IntentProvider):
    def __init__(self, items):
        self.items = items

    def interpret(self, text, c):
        return self.items, "ok", False


def test_llm_proposal_for_a_new_action_is_confirmed_and_checked_like_the_rules():
    eng = it.IntentEngine({"provider": "none"}, provider=Fake([{"action": "catch_all", "zone": 3}]))
    p = eng.understand("grab whatever floats by on the belt and dump it in area three", CTX)
    assert p.ok and p.needs_confirm and p.tasks[0].action == "catch_all" and "keep catching" in p.question
    eng = it.IntentEngine({"provider": "none"}, provider=Fake([{"action": "catch_all", "zone": 8}]))
    p = eng.understand("grab whatever floats by on the belt and dump it in area eight", CTX)
    assert not p.ok and "zone 8" in " ".join(p.errors)


# ------------------------------------------------------------------ remembered settings
def test_settings_keep_the_new_belt_keys_and_repair_bad_values():
    s = settings.clean({"belt": {"feed_cube": 0, "feed_pos_cm": 12, "auto_feed_s": 15, "auto_catch": True, "catch_kind": "cube",
                                 "catch_zone": 2, "catch_cube": 2}})
    b = s["belt"]
    assert b["feed_cube"] == 0 and b["feed_pos_cm"] == 12 and b["auto_feed_s"] == 15 and b["catch_kind"] == "cube" and b["catch_cube"] == 2
    bad = settings.clean({"belt": {"feed_pos_cm": 1, "auto_feed_s": 1, "catch_kind": "sideways", "catch_cube": 99}})["belt"]
    assert bad["feed_pos_cm"] == 4.0 and bad["auto_feed_s"] == 10.0 and bad["catch_kind"] == "zone" and bad["catch_cube"] == 3
    assert settings.clean({})["belt"]["feed_cube"] == 1
