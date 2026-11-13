"""Phase 3: questions (qa), failure explanations (explain), beep switch. No PyBullet."""
import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from sim import beep, explain as ex, qa  # noqa: E402
from sim import commands as cm  # noqa: E402

NAMES = {1: "red", 2: "green", 3: "blue"}
SNAP = {"names": NAMES, "where": {1: "in zone 2", 2: "on the belt", 3: None},
        "xy_mm": {1: (320.0, -290.0), 2: (200.0, 410.0)},
        "belt": {"present": True, "running": True, "speed_cm_s": 3.0, "cubes": [2]}}


@pytest.mark.parametrize("text,kind,cube", [
    ("where is the red cube?", "where", 1), ("Where's the green cube", "where", 2), ("where is cube 3", "where", 3),
    ("where is the blue one", "where", 3), ("where are the cubes", "where", None), ("where is everything?", "where", None),
    ("find the red cube", "where", 1),
    ("what is on the belt?", "belt", None), ("what's on the conveyor", "belt", None), ("is anything on the belt", "belt", None),
    ("which cube is on the belt?", "belt", None),
    ("is the belt running?", "beltstate", None), ("how fast is the belt", "beltstate", None), ("what is the belt speed", "beltstate", None),
    ("what can you do?", "help", None), ("help", "help", None), ("Help me", "help", None), ("how does this work", "help", None),
    ("what are your commands", "help", None),
    ("which cubes are in the scene?", "scene", None), ("what cubes are there", "scene", None), ("how many cubes are there", "scene", None),
    ("list the cubes", "scene", None), ("what do you see", "scene", None),
    ("why did it fail?", "explain", None), ("why did that fail", "explain", None), ("what went wrong", "explain", None),
    ("why didn't that work", "explain", None), ("what happened?", "explain", None),
    ("undo", "undo", None), ("Undo that", "undo", None), ("undo the last move", "undo", None), ("take that back", "undo", None),
    ("please undo", "undo", None), ("put it back", "undo", None),
])
def test_questions_are_recognised(text, kind, cube):
    it = qa.classify(text, NAMES)
    assert it is not None, text
    assert (it.kind, it.cube) == (kind, cube), text


@pytest.mark.parametrize("text", [
    "put the red cube in zone 1", "stack red on green", "start the conveyor", "set the belt speed to 4", "slow the belt down",
    "reset the cubes", "home", "feed the red cube", "pick the cube on the conveyor and place it in zone 2",
    "catch everything from the belt into zone 3", "put all cubes back to start", "move the green cube over there",
    "stop catching", "feed a cube every 10 seconds", "help me put red in zone 1", "", "   ",
])
def test_commands_are_not_questions(text):
    assert qa.classify(text, NAMES) is None, text


def test_every_example_command_still_parses_as_command():
    for text in ("put the red cube in zone 1", "stack red on green", "put all cubes in zone 3", "reset the cubes",
                 "start the conveyor", "home"):
        assert qa.classify(text, NAMES) is None
        assert cm.parse(text, NAMES).ok


def test_answers():
    a = qa.answer(qa.Intent("where", 1), SNAP)
    assert "red cube" in a and "zone 2" in a and "320" in a
    assert "not in the scene" in qa.answer(qa.Intent("where", 3), SNAP)
    assert qa.answer(qa.Intent("where"), SNAP).count(";") == 2
    assert "green" in qa.answer(qa.Intent("belt"), SNAP) and "on the belt" in qa.answer(qa.Intent("belt"), SNAP)
    s2 = dict(SNAP, belt={"present": True, "running": False, "speed_cm_s": 3.0, "cubes": []})
    assert "Nothing is on the belt" in qa.answer(qa.Intent("belt"), s2)
    assert "stopped" in qa.answer(qa.Intent("beltstate"), s2)
    assert "3.0 cm/s" in qa.answer(qa.Intent("beltstate"), SNAP)
    assert "no conveyor" in qa.answer(qa.Intent("belt"), dict(SNAP, belt={"present": False}))
    sc = qa.answer(qa.Intent("scene"), SNAP)
    assert "Red and Green are in the scene" in sc and "blue" in sc
    assert "No cubes" in qa.answer(qa.Intent("scene"), dict(SNAP, where={1: None, 2: None, 3: None}))
    h = qa.answer(qa.Intent("help"), SNAP)
    assert "zone" in h and "undo" in h.lower() and "belt" in h


# ------------------------------------------------------------------ explain
@pytest.mark.parametrize("outcome,detail,needle", [
    ("PERCEPTION_FAIL", "red cube not seen and no recorded pose", "could not see"),
    ("PERCEPTION_FAIL", "red cube seen (valid) in 1 of 3 frames (need 3)", "lost"),
    ("NO_FEASIBLE", "no feasible grasp (OUT_OF_WORKSPACE)", "outside the area"),
    ("NO_FEASIBLE", "no feasible grasp (NO_IK, JOINT_LIMIT)", "cannot reach"),
    ("NO_FEASIBLE", "no feasible grasp (NEIGHBOR_COLLISION)", "next to it"),
    ("NO_FEASIBLE", "no candidate can place: NO_IK x4", "not put it down"),
    ("PLACE_FAIL", "", "did not land"),
    ("MISSED", "cube already beyond the pick window (s = 600 mm > 500 mm)", "too late"),
    ("MISSED", "cube would reach the end stop before the gripper is closed", "too late"),
    ("MISSED", "intercept impossible: NO_IK x2", "in time"),
    ("GRASP_MISS", "closing-axis offset 9 mm", "beside"),
    ("PRECONDITION_FAIL", "green cube is not in the scene", "not in the scene"),
    ("PRECONDITION_FAIL", "red cube has green on top: it cannot be picked", "stacked on top"),
    ("PRECONDITION_FAIL", "zone 2 is full (no free slot at 70 mm spacing)", "zone is full"),
    ("PRECONDITION_FAIL", "stack would be 4 cubes high (maximum 3)", "too tall"),
    ("PRECONDITION_FAIL", "no cube on the conveyor (feed one first, e.g. 'feed the red cube')", "no cube on the belt"),
    ("SKIPPED", "an earlier task for this cube failed", "skipped"),
    ("STOPPED", "", "STOP NOW"),
    ("WEIRD", "x", "did not work"),
])
def test_explain_words(outcome, detail, needle):
    e = ex.explain(outcome, detail, cube="red")
    assert needle.lower() in e.text().lower(), (outcome, e.text())
    assert e.summary and len(e.text()) < 400


def test_explain_names_the_cube_and_retry_hint():
    assert "red cube" in ex.explain("PERCEPTION_FAIL", "red cube not seen and no recorded pose", cube="red").summary
    assert ex.explain("PRECONDITION_FAIL", "zone 2 is full (x)").retry_helps is False
    assert ex.explain("PERCEPTION_FAIL", "x").retry_helps is True


def test_beep_switch(monkeypatch):
    monkeypatch.setattr(beep, "enabled", False)
    assert beep.beep("start") is False
    monkeypatch.setattr(beep, "enabled", True)
    calls = []
    monkeypatch.setattr(beep.threading, "Thread", lambda target=None, daemon=None: type("T", (), {"start": lambda s: calls.append(1)})())
    assert beep.beep("start") is beep.available()
    assert beep.beep("nope") is False
