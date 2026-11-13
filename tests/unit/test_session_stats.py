"""Session log, session files and live stats (pure Python). SIMULATION ONLY."""
import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402
import session_fixture as sf  # noqa: E402
from sim import commands as cm  # noqa: E402
from sim import session_log as sl  # noqa: E402
from sim import stats  # noqa: E402


def test_log_is_json_clean_and_ordered():
    lg = sl.SessionLog()
    lg.add("command", text="x", source="text", arr=np.array([1.0, 2.0]), f=np.float64(1.5), bad=float("nan"), tup=(1, 2))
    lg.add("task", idx=1)
    ev = json.loads(json.dumps(lg.events))
    assert [e["i"] for e in ev] == [0, 1]
    assert ev[0]["arr"] == [1.0, 2.0] and ev[0]["bad"] is None and ev[0]["tup"] == [1, 2] and ev[0]["f"] == 1.5
    assert ev[0]["kind"] == "command" and ev[1]["dt"] >= ev[0]["dt"]
    assert lg.last("task")["idx"] == 1 and lg.last("nope") is None


def test_story_groups_events_per_command():
    s = sf.make_session()
    story = sl.build_story(s["events"])
    cmds = [e for e in story if e["kind"] == "command"]
    assert [c["text"] for c in cmds][:3] == ["put the red cube in zone 2", "stack the green on the blue then the red", "put the blue cube in zone 1"]
    c1, c2, c3 = cmds[0], cmds[1], cmds[2]
    assert c1["by"] == "rules" and c1["decision"] == "Yes" and c1["ok"] is True and len(c1["tasks"]) == 1
    assert c2["by"] == "ollama" and "1 of 2 steps kept" in c2["decision"] and c2["source"] == "voice"
    assert c3["ok"] is False and c3["decision"].startswith("Yes (automatic)") and c3["tasks"][0]["outcome"] == "NO_FEASIBLE"
    assert any(e["kind"] == "question" and "red cube is in zone 2" in e["outcome"] for e in story)
    assert any(e["kind"] == "system" and e["text"] == "STOP NOW" for e in story)
    assert all(e["text"] != "Session started" for e in story)


def test_cancelled_command_story():
    lg = sl.SessionLog()
    lg.add("command", text="stack red on blue", source="text")
    lg.add("proposal", question="ok?", rows=["a"], by="rules")
    lg.add("cancel", reason="OK, cancelled.")
    e = sl.build_story(lg.events)[0]
    assert e["decision"].startswith("No") and "cancelled" in e["outcome"]


def test_replay_items_skip_auto_and_retry():
    lg = sl.SessionLog()
    lg.add("run_start", text="a", source="text", tasks=["x"], tasks_data=[{"action": "home"}])
    lg.add("run_start", text="b", source="auto", tasks=["x"], tasks_data=[{"action": "home"}])
    lg.add("run_start", text="c", source="retry", tasks=["x"], tasks_data=[{"action": "home"}])
    lg.add("question", text="where is red?", qkind="where", answer="zone 1")
    lg.add("run_start", text="d", source="mission", tasks=["x"], tasks_data=[{"action": "reset"}])
    it = sl.replay_items(lg.events)
    assert [(i["type"], i["text"]) for i in it] == [("run", "a"), ("ask", "where is red?"), ("run", "d")]


def test_task_dict_roundtrip():
    t = cm.Task("place", 1, zone=2, text="put red in 2")
    d = sl.task_to_dict(t)
    assert json.loads(json.dumps(d)) == d
    assert sl.task_from_dict(d) == t
    t2 = cm.Task("moveto", 3, pose=(0.1, 0.2, 0.3), undo=True)
    assert sl.task_from_dict(json.loads(json.dumps(sl.task_to_dict(t2)))) == t2
    assert sl.task_from_dict({"action": "home", "future_field": 1}).action == "home"        # unknown keys are ignored


def test_session_file_roundtrip(tmp_path):
    s = sf.make_session()
    p = str(tmp_path / "sessions" / "a.json")
    out = sl.save_session(p, s["log"], s["records"], s["catches"], s["stats"], scene0={"cubes": {"1": [1, 2, 3, True]}})
    assert out == p
    d = sl.load_session(p)
    assert d["version"] == 1 and len(d["events"]) == len(s["events"]) and len(d["records"]) == 3 and len(d["catches"]) == 2
    assert d["scene0"]["cubes"]["1"][0] == 1 and [c["type"] for c in d["commands"]] == ["run", "run", "ask", "run"]
    assert sl.list_sessions(str(tmp_path / "sessions"))[0][0] == p


def test_bad_session_files(tmp_path):
    p = tmp_path / "x.json"
    p.write_text("{not json")
    with pytest.raises(ValueError):
        sl.load_session(str(p))
    p.write_text(json.dumps({"hello": 1}))
    with pytest.raises(ValueError):
        sl.load_session(str(p))
    with pytest.raises(ValueError):
        sl.load_session(str(tmp_path / "missing.json"))
    assert sl.list_sessions(str(tmp_path)) == []


def test_stats_summary_counts_only_arm_tasks():
    recs = [{"action": "place", "outcome": "SUCCESS", "place_err_mm": 1.0, "cycle_s": 10.0},
            {"action": "stack", "outcome": "SUCCESS", "place_err_mm": 3.0, "cycle_s": 14.0},
            {"action": "pick_belt", "outcome": "MISSED", "place_err_mm": "", "cycle_s": 9.0},
            {"action": "feed", "outcome": "SUCCESS", "cycle_s": 0.1},
            {"action": "reset", "outcome": "SUCCESS"},
            {"action": "place", "outcome": "SKIPPED"},
            {"action": "place", "outcome": "PLACE_FAIL", "place_err_mm": 40.0, "cycle_s": 11.0}]
    s = stats.summarize(recs)
    assert s["n"] == 4 and s["n_ok"] == 2 and s["success_pct"] == 50.0
    assert s["mean_place_err_mm"] == 2.0                          # failed placements are not averaged in
    assert abs(s["mean_cycle_s"] - 11.0) < 1e-9
    line = stats.format_strip(s)
    assert "4 tasks" in line and "50 % OK" in line and "2.0 mm" in line and "11.0 s" in line


def test_stats_empty_and_missing_numbers():
    assert stats.summarize([])["success_pct"] is None
    assert "no arm task yet" in stats.format_strip(stats.summarize([{"action": "reset", "outcome": "SUCCESS"}]))
    s = stats.summarize([{"action": "place", "outcome": "SUCCESS", "place_err_mm": "", "cycle_s": None}])
    assert s["mean_place_err_mm"] is None and s["mean_cycle_s"] is None
    assert "place error -" in stats.format_strip(s) and "time -" in stats.format_strip(s)
