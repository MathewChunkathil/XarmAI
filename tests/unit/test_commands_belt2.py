"""GUI v2 phase 2 conveyor phrasings: belt -> stack, continuous catch, auto feed, relative speed.
Run: python -m pytest tests/unit/test_commands_belt2.py"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from sim.commands import parse  # noqa: E402

SCENE = [1, 2, 3]


def full(t):
    return (t.action, t.cube, t.zone, t.onto, t.value)


OK = [
    # belt pick -> stack
    ("pick the cube on the conveyor and place it on the blue cube", [("pick_belt", None, None, 3, None)]),
    ("pick the cube on the conveyor and put it on top of the blue cube", [("pick_belt", None, None, 3, None)]),
    ("pick the red cube from the belt and put it on the blue cube", [("pick_belt", 1, None, 3, None)]),
    ("catch the red cube from the conveyor and stack it on the green cube", [("pick_belt", 1, None, 2, None)]),
    ("put the red cube from the belt on the blue cube", [("pick_belt", 1, None, 3, None)]),
    ("pick the cube on the conveyor and place it in zone 2", [("pick_belt", None, 2, None, None)]),
    ("grab the cube from the belt into zone 1", [("pick_belt", None, 1, None, None)]),
    ("feed the green cube and pick the cube on the conveyor and place it on the blue cube",
     [("feed", 2, None, None, None), ("pick_belt", None, None, 3, None)]),
    # continuous catch
    ("catch everything from the belt into zone 3", [("catch_all", None, 3, None, None)]),
    ("catch everything from the conveyor in zone two", [("catch_all", None, 2, None, None)]),
    ("keep catching cubes from the conveyor into zone 2", [("catch_all", None, 2, None, None)]),
    ("catch every cube that arrives on the belt in zone 1", [("catch_all", None, 1, None, None)]),
    ("catch all cubes from the belt to zone 3", [("catch_all", None, 3, None, None)]),
    ("catch everything from the belt on top of the blue cube", [("catch_all", None, None, 3, None)]),
    ("turn on auto catch", [("catch_all", None, None, None, None)]),
    ("auto catch on", [("catch_all", None, None, None, None)]),
    ("stop catching", [("catch_stop", None, None, None, None)]),
    ("please stop catching cubes", [("catch_stop", None, None, None, None)]),
    ("stop catching from the belt", [("catch_stop", None, None, None, None)]),
    ("no more catching", [("catch_stop", None, None, None, None)]),
    ("turn off auto catch", [("catch_stop", None, None, None, None)]),
    # auto feed
    ("feed a cube every 10 seconds", [("feed_every", None, None, None, 10.0)]),
    ("feed the red cube every 20 seconds", [("feed_every", 1, None, None, 20.0)]),
    ("feed every ten seconds", [("feed_every", None, None, None, 10.0)]),
    ("put a cube on the belt every 15 seconds", [("feed_every", None, None, None, 15.0)]),
    ("feed a cube every 2 minutes", [("feed_every", None, None, None, 120.0)]),
    ("stop feeding", [("feed_stop", None, None, None, None)]),
    ("stop feeding cubes", [("feed_stop", None, None, None, None)]),
    ("turn off auto feed", [("feed_stop", None, None, None, None)]),
    # feed start point / next free cube
    ("feed the red cube at 12 cm", [("feed", 1, None, None, 12.0)]),
    ("feed the green cube at 80 millimetres", [("feed", 2, None, None, 8.0)]),
    ("feed a cube", [("feed", None, None, None, None)]),
    # relative speed
    ("slow the belt down", [("belt_step", None, None, None, -1.0)]),
    ("slow down the conveyor", [("belt_step", None, None, None, -1.0)]),
    ("make the belt slower", [("belt_step", None, None, None, -1.0)]),
    ("speed up the belt", [("belt_step", None, None, None, 1.0)]),
    ("speed the conveyor up", [("belt_step", None, None, None, 1.0)]),
    ("make the conveyor faster", [("belt_step", None, None, None, 1.0)]),
    # sequences
    ("start the belt and feed a cube every 10 seconds and catch everything from the belt into zone 3",
     [("belt_start", None, None, None, None), ("feed_every", None, None, None, 10.0), ("catch_all", None, 3, None, None)]),
    ("stop catching and stop feeding and stop the belt",
     [("catch_stop", None, None, None, None), ("feed_stop", None, None, None, None), ("belt_stop", None, None, None, None)]),
]


@pytest.mark.parametrize("text,want", [c for c in OK if c[1] is not None])
def test_phase2_ok(text, want):
    r = parse(text, in_scene=SCENE)
    assert not r.errors, (text, r.errors)
    assert [full(t) for t in r.tasks] == [tuple(x) for x in want], (text, [full(t) for t in r.tasks])


ERR = [
    ("feed a cube every 1 second", "outside"),                     # below the 3 s minimum
    ("feed a cube every 9000 seconds", "outside"),
    ("pick the cube on the conveyor", "target"),                     # needs a zone or a cube to go on
    ("pick the cube on the conveyor and place it in zone 9", "zone 9"),
    ("catch everything from the belt into zone 7", "zone 7"),
    ("pick the red cube from the belt and put it on the red cube", "itself"),
    ("pick the cube on the conveyor and place it on the yellow cube", "unknown cube"),
    ("feed", "which cube"),                                          # unchanged old behaviour
    ("pick the red cube from the belt", "zone"),
]


@pytest.mark.parametrize("text,frag", ERR)
def test_phase2_errors(text, frag):
    r = parse(text, in_scene=SCENE)
    assert r.errors and any(frag in e for e in r.errors), (text, r.errors)


def test_stack_target_must_be_in_the_scene():
    r = parse("pick the cube on the conveyor and place it on the blue cube", in_scene=[1, 2])
    assert r.errors and any("blue cube (cube 3) is not in the scene" in e for e in r.errors)


def test_stack_on_a_cube_is_ordered_after_the_cube_it_stands_on():
    r = parse("pick the red cube from the belt and put it on the blue cube and put blue in zone 2", in_scene=SCENE)
    assert not r.errors
    assert [(t.action, t.cube) for t in r.tasks] == [("place", 3), ("pick_belt", 1)]


def test_tower_height_counts_belt_stacks():
    r = parse("pick the red cube from the belt and place it on the green cube and pick the green cube from the belt "
              "and place it on the blue cube and pick the blue cube from the belt and place it on the red cube", in_scene=SCENE)
    assert r.errors                                                    # circular


def test_describe_and_short_new_tasks():
    r = parse("pick the cube on the conveyor and place it on the blue cube", in_scene=SCENE)
    t = r.tasks[0]
    assert "on top of the blue cube" in t.describe() and "the cube on the conveyor" in t.describe()
    assert t.short() == "belt_cube_belt_on_blue"
    for text, short, frag in [("catch everything from the belt into zone 3", "catch_all_to_zone3", "keep catching"),
                              ("feed a cube every 10 seconds", "feed_every10", "every 10 seconds"),
                              ("slow the belt down", "belt_slower", "slow"), ("speed up the belt", "belt_faster", "speed"),
                              ("stop catching", "catchstop", "stop catching"), ("stop feeding", "feedstop", "stop feeding")]:
        t = parse(text, in_scene=SCENE).tasks[0]
        assert t.short() == short and frag in t.describe(), (text, t.short(), t.describe())


def test_old_conveyor_and_static_commands_unchanged():
    for text, want in [("start the conveyor", "belt_start"), ("stop the conveyor", "belt_stop"),
                       ("set conveyor speed to 4 cm per second", "belt_speed"), ("feed the red cube", "feed"),
                       ("put all cubes in zone 3", "place"), ("stack red on green", "stack"), ("reset the cubes", "reset"), ("home", "home")]:
        r = parse(text, in_scene=SCENE)
        assert not r.errors and r.tasks[0].action == want, (text, r.errors)
    # a speed number never turns into a relative step, and 'stop' alone stays an error
    assert parse("set the belt speed to 5", in_scene=SCENE).tasks[0].value == 5.0
    assert parse("stop", in_scene=SCENE).errors
