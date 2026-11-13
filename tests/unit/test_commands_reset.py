"""'reset the cubes' command (cubes back to their start spots). Run: python -m pytest tests/unit/test_commands_reset.py"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from sim.commands import parse  # noqa: E402

ALL = ("reset", None, None, None)


def keys(text, **kw):
    r = parse(text, **kw)
    assert not r.errors, r.errors
    return [t.key() for t in r.tasks]


@pytest.mark.parametrize("text", ["reset the cubes", "Reset all cubes", "reset all the cubes", "reset everything cubes",
                                  "reset cubes.", "restore the cubes", "put all cubes back to start",
                                  "move all cubes back to their original spots", "respawn the cubes",
                                  "reset all"])
def test_reset_all(text):
    assert keys(text) == [ALL]


def test_reset_one_or_two_cubes():
    assert keys("reset the red cube") == [("reset", 1, None, None)]
    assert keys("reset red and blue") == [("reset", 1, None, None), ("reset", 3, None, None)]


def test_bare_reset_is_still_home():
    assert keys("reset") == [("home", None, None, None)]
    assert keys("go home") == [("home", None, None, None)]


def test_reset_does_not_steal_other_commands():
    assert keys("put the red cube in zone 1") == [("place", 1, 1, None)]
    assert keys("start the conveyor") == [("belt_start", None, None, None)]
    assert keys("reset the red cube in zone 2")[0][0] != "reset"      # a zone is given: not a reset


def test_reset_in_a_sequence():
    assert keys("place red in zone 1 then reset the cubes") == [("place", 1, 1, None), ALL]


def test_describe_short():
    r = parse("reset all cubes")
    assert r.tasks[0].describe() == "reset all cubes to their start spots"
    assert r.tasks[0].short() == "reset_all"
    r = parse("reset red")
    assert "red" in r.tasks[0].describe() and r.tasks[0].short() == "reset_red"
