"""Phase 5 Learn: tour, missions, box placement, smart hints, calibration wizard. Run: python -m pytest tests/unit/test_learn.py"""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from sim import calib_wizard as cw, hints, tutorial as tu, ui_theme  # noqa: E402


# ---------------------------------------------------------------- tour
def test_tour_walks_forward_and_back():
    t = tu.Tour()
    assert not t.active and t.current is None
    t.start()
    assert t.active and t.current.id == "status" and t.label == "Step 1 of 6"
    t.back()
    assert t.i == 0                                   # cannot go before the first stop
    for _ in range(3):
        t.next()
    assert t.current.id == "cubes" and t.label == "Step 4 of 6"
    t.back()
    assert t.current.id == "map"


def test_tour_covers_all_panels_and_ends_with_a_card():
    ids = [s.target for s in tu.TOUR_STEPS if s.target]
    assert ids == ["status", "talk", "map", "cubes", "conveyor", "details"]
    t = tu.Tour()
    t.start()
    while not t.at_end:
        t.next()
    assert t.current.target == "" and t.label == "All done"
    t.next()                                          # past the end = finished
    assert not t.active and t.result == "done"


def test_tour_skip_and_restart():
    t = tu.Tour()
    t.start()
    t.next()
    t.skip()
    assert not t.active and t.result == "skipped"
    t.start()
    assert t.active and t.i == 0 and t.result is None
    t.next()                                          # no-ops when not active
    t.skip()
    t.next()
    assert t.result == "skipped"


def test_tour_texts_are_short_and_plain():
    for s in tu.TOUR_STEPS:
        assert 0 < len(s.title) <= 30 and 40 <= len(s.body) <= 330


# ---------------------------------------------------------------- box placement
VW, VH = 1366, 768


@pytest.mark.parametrize("target", [(10, 10, 1000, 62), (10, 110, 314, 560), (334, 110, 360, 300), (1040, 110, 314, 350),
                                    (1040, 470, 314, 200), (10, 700, 400, 40)])
def test_box_stays_inside_and_clear_of_the_panel(target):
    bw, bh = 392, 250
    x, y = tu.place_box(target, bw, bh, VW, VH)
    assert 0 <= x <= VW - bw and 0 <= y <= VH - bh
    tx, ty, tw, th = target
    overlap = not (x + bw <= tx or tx + tw <= x or y + bh <= ty or ty + th <= y)
    assert not overlap


def test_box_without_target_is_centred_and_oversized_box_is_clamped():
    x, y = tu.place_box(None, 400, 200, VW, VH)
    assert abs(x - (VW - 400) / 2) <= 1 and abs(y - (VH - 200) / 2) <= 1
    x, y = tu.place_box((0, 0, VW, VH), 400, 200, VW, VH)         # the lit panel is the whole window: still inside
    assert 0 <= x <= VW - 400 and 0 <= y <= VH - 200


# ---------------------------------------------------------------- missions
def test_missions_are_the_three_from_the_plan():
    t = tu.Tutorial()
    assert [m.id for m in t.missions] == ["move", "belt", "reset"]
    t.start()
    assert t.rows() == [("Move a cube", "current"), ("Catch from the belt", "todo"), ("Reset the cubes", "todo")]


def test_mission_one_needs_say_confirm_finish_in_order():
    t = tu.Tutorial()
    t.start()
    assert not t.feed("confirmed")                    # too early: the user has not said anything yet
    assert not t.feed("proposal", actions=["reset"])  # not a move
    assert t.feed("proposal", actions=["place"]) and t.step == 1
    assert not t.feed("run_done", ok=True)            # must confirm first
    assert t.feed("confirmed") and t.step == 2
    assert t.status[0] == "todo"
    assert t.feed("run_done", ok=True)
    assert t.status[0] == "done" and t.cur == 1 and t.step == 0 and "moved the cube" in t.note


def test_mission_one_run_without_card_skips_ahead():
    t = tu.Tutorial()
    t.start()
    assert t.feed("run_started", actions=["stack"])   # preview off: no plan card, the run starts at once
    assert t.step == 2
    assert t.feed("run_done", ok=True) and t.status[0] == "done"


def test_failed_run_does_not_tick_and_says_so():
    t = tu.Tutorial()
    t.start()
    t.feed("proposal", actions=["place"])
    t.feed("confirmed")
    assert not t.feed("run_done", ok=False)
    assert t.status[0] == "todo" and t.step == 2 and "did not finish" in t.note


def test_mission_two_belt_then_catch_via_task_events():
    t = tu.Tutorial()
    t.start()
    t.skip_mission()                                  # skip mission 1
    assert t.status[0] == "skipped" and t.cur == 1
    assert t.feed("task_done", action="belt_start", ok=True) and t.step == 1       # voice "start the belt" counts
    assert not t.feed("task_done", action="pick_belt", ok=False)                   # a failed catch does not
    assert t.feed("task_done", action="pick_belt", ok=True)
    assert t.status[1] == "done" and t.cur == 2


def test_belt_step_is_ticked_at_once_when_the_belt_already_runs():
    t = tu.Tutorial()
    t.start({"belt_running": True})
    t.skip_mission()
    assert t.cur == 1 and t.step == 1                 # step 1 (start belt) was already true


def test_reset_mission_and_finish():
    t = tu.Tutorial()
    t.start()
    t.skip_mission()
    t.skip_mission()
    assert t.cur == 2 and not t.finished
    assert not t.feed("task_done", action="reset", ok=False)
    assert t.feed("task_done", action="reset", ok=True)
    assert t.finished and t.mission is None
    assert [s for _, s in t.rows()] == ["skipped", "skipped", "done"]
    assert not t.feed("task_done", action="reset", ok=True)                         # nothing left to feed


def test_exit_and_events_when_inactive_do_nothing():
    t = tu.Tutorial()
    assert not t.feed("proposal", actions=["place"])
    t.start()
    v = t.version
    t.exit()
    assert not t.active and t.version > v
    assert not t.feed("proposal", actions=["place"]) and t.step == 0


def test_version_bumps_only_on_change():
    t = tu.Tutorial()
    t.start()
    v = t.version
    t.feed("confirmed")
    assert t.version == v
    t.feed("proposal", actions=["place"])
    assert t.version == v + 1


def test_mission_texts_are_plain():
    for m in tu.MISSIONS:
        for s in m.steps:
            assert 10 <= len(s.text) <= 140


# ---------------------------------------------------------------- hints
def cube(name, where):
    return {"name": name, "where": where}


BASE = {"calibrated": True, "calib_level": "good", "commands_run": 1,
        "cubes": {1: cube("red", "in the pick zone"), 2: cube("green", "in the pick zone")},
        "belt": {"present": True, "running": False, "auto_catch": False}}


def test_not_calibrated_hint_points_to_details():
    h = hints.pick({"calibrated": False})
    assert h.id == "not_calibrated" and "Details > Calibration" in h.text and h.level == "warn"
    assert hints.pick({"calibrated": False, "calib_running": True}) is None      # the banner shows the progress


def test_no_cubes_hint():
    h = hints.pick(dict(BASE, cubes={1: cube("red", None), 2: cube("green", None)}))
    assert h.id == "no_cubes" and "tick one" in h.text


def test_belt_off_with_cube_on_belt():
    s = dict(BASE, cubes={1: cube("red", "on the belt")})
    assert hints.pick(s).text.startswith("A cube is on the belt but the belt is off") and "start the belt" in hints.pick(s).text
    s["belt"] = {"present": True, "running": True, "auto_catch": False}
    assert hints.pick(s).id == "belt_catch"
    s["belt"]["auto_catch"] = True
    assert all(h.id != "belt_catch" for h in hints.candidates(s))


def test_already_in_zone_hint():
    s = dict(BASE, cubes={1: cube("red", "in the pick zone"), 3: cube("blue", "in zone 2")})
    ids = [h.id for h in hints.candidates(s)]
    assert "in_zone_3" in ids
    txt = next(h.text for h in hints.candidates(s) if h.id == "in_zone_3")
    assert txt.startswith("Blue is already in zone 2") and "stack red on blue" in txt


def test_first_command_hint_only_before_any_command():
    assert any(h.id == "first_cmd" for h in hints.candidates(dict(BASE, commands_run=0)))
    assert all(h.id != "first_cmd" for h in hints.candidates(BASE))


def test_bad_calibration_hint_comes_first_and_hints_rotate():
    s = dict(BASE, calib_level="bad")
    assert hints.pick(s).id == "calib_bad"
    many = dict(BASE, commands_run=0, calib_level="bad")
    c = hints.candidates(many)
    assert len(c) >= 2
    assert hints.pick(many, 0).id == c[0].id and hints.pick(many, 1).id == c[1].id and hints.pick(many, len(c)).id == c[0].id


def test_hint_always_idle_text_is_short_enough_for_the_bar():
    for s in (BASE, dict(BASE, commands_run=0), {"calibrated": False}, dict(BASE, cubes={1: cube("red", "on the belt")}),
              dict(BASE, cubes={1: cube("red", "in zone 1"), 2: cube("green", "in the pick zone")})):
        for h in hints.candidates(s):
            assert len(h.text) <= 100 and h.level in hints.LEVELS


def test_nothing_to_say_returns_none():
    assert hints.pick({"calibrated": True, "cubes": {1: cube("red", "in the pick zone")}, "belt": {"present": False},
                       "commands_run": 0, "calib_level": "good"}).id == "first_cmd"
    assert hints.pick({"calibrated": True, "cubes": {1: cube("red", "in the pick zone")}, "belt": {"present": False},
                       "commands_run": 3}).id == "reset_tip"


# ---------------------------------------------------------------- calibration wizard
def test_grade_thresholds():
    lim = (0.5, 1.0)
    assert cw.grade(0.2, lim) == "good" and cw.grade(0.5, lim) == "good"
    assert cw.grade(0.8, lim) == "ok" and cw.grade(1.0, lim) == "ok"
    assert cw.grade(1.2, lim) == "bad"
    assert cw.grade(None, lim) == "bad" and cw.grade(float("nan"), lim) == "bad"


def test_interpret_good_ok_bad_in_words():
    good = cw.interpret({"rms": 0.3, "views": 20}, {"cam_pos_mm": 1.5, "cam_rot_deg": 0.2, "poses": 20})
    assert good.level == "good" and good.headline.startswith("Good") and len(good.lines) == 3
    ok = cw.interpret({"rms": 0.3}, {"cam_pos_mm": 5.0, "cam_rot_deg": 0.2})
    assert ok.level == "ok" and ok.headline.startswith("OK")
    bad = cw.interpret({"rms": 2.5}, {"cam_pos_mm": 1.0, "cam_rot_deg": 0.1})
    assert bad.level == "bad" and "Recalibrate" in bad.headline
    assert "2.50 px" in bad.lines[0][0] and bad.lines[0][1] == "bad" and bad.lines[1][1] == "good"


def test_interpret_missing_numbers_count_as_bad():
    assert cw.interpret({}, {}).level == "bad"
    assert cw.interpret(None, None).level == "bad"


def test_thresholds_are_config_and_file_override_works(tmp_path):
    assert set(cw.THRESHOLDS) == {"rms_px", "cam_pos_mm", "cam_rot_deg"}
    f = tmp_path / "t.json"
    f.write_text(json.dumps({"rms_px": [0.1, 0.2], "cam_pos_mm": "junk", "cam_rot_deg": [3, 1]}))
    th = cw.load_thresholds(str(f))
    assert th["rms_px"] == (0.1, 0.2)
    assert th["cam_pos_mm"] == cw.THRESHOLDS["cam_pos_mm"] and th["cam_rot_deg"] == cw.THRESHOLDS["cam_rot_deg"]
    assert cw.load_thresholds(str(tmp_path / "missing.json")) == cw.THRESHOLDS
    assert cw.interpret({"rms": 0.3}, {"cam_pos_mm": 1, "cam_rot_deg": 0.1}, th).level == "bad"


def test_wizard_has_the_three_explanations():
    assert "camera" in cw.WHAT_IS and len(cw.NUMBERS) == 3 and len(cw.WHEN) == 3
    assert any("moved" in w for w in cw.WHEN)


# ---------------------------------------------------------------- design tokens
def test_scrim_token_in_both_palettes():
    assert "scrim" in ui_theme.NORMAL and "scrim" in ui_theme.HIGH_CONTRAST
    assert ui_theme.SCRIM_ALPHA[True] > ui_theme.SCRIM_ALPHA[False] > 100


# ---------------------------------------------------------------- dim rectangles (everything but the holes)
def _area(rs):
    return sum((x1 - x0) * (y1 - y0) for x0, y0, x1, y1 in rs)


def test_dim_rects_cover_everything_but_the_holes():
    vw, vh = 1366, 768
    assert tu.dim_rects(vw, vh, []) == [(0, 0, vw, vh)]
    assert tu.dim_rects(vw, vh, [None, (5, 5, 0, 10)]) == [(0, 0, vw, vh)]
    h1, h2 = (10, 110, 314, 560), (500, 120, 392, 250)
    rs = tu.dim_rects(vw, vh, [h1, h2])
    assert _area(rs) == vw * vh - h1[2] * h1[3] - h2[2] * h2[3]
    for x0, y0, x1, y1 in rs:                                     # no dim rectangle touches a hole
        for hx, hy, hw, hh in (h1, h2):
            assert x1 <= hx or hx + hw <= x0 or y1 <= hy or hy + hh <= y0


def test_dim_rects_overlapping_and_offscreen_holes():
    vw, vh = 400, 300
    rs = tu.dim_rects(vw, vh, [(50, 50, 100, 100), (100, 80, 100, 100), (-20, -20, 60, 60), (380, 280, 100, 100)])
    union = 100 * 100 + 100 * 100 - 50 * 70 + 40 * 40 + 20 * 20            # second overlaps the first by 50 x 70
    assert _area(rs) == vw * vh - union
