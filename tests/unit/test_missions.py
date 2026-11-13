"""Scenarios / missions: commands parse, score formula, best record, settings keys. SIMULATION ONLY."""
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from sim import commands as cm  # noqa: E402
from sim import missions as ms  # noqa: E402
from sim import settings as st  # noqa: E402


def _rec(outcome="SUCCESS", err=1.0, cyc=10.0, action="place"):
    return {"action": action, "outcome": outcome, "place_err_mm": err, "cycle_s": cyc}


@pytest.mark.parametrize("mid", ms.ORDER)
def test_every_scenario_command_parses_and_counts_arm_steps(mid):
    m = ms.MISSIONS[mid]
    arm = 0
    for text in m.commands:
        res = cm.parse(text, cubes=cm.DEFAULT_CUBES, zones=(1, 2, 3), in_scene={1, 2, 3})
        assert res.ok, (text, res.errors)
        arm += sum(1 for t in res.tasks if t.action in ("place", "stack", "pick_belt"))
    assert arm == m.arm_steps


def test_order_lists_all_scenarios_once():
    assert sorted(ms.ORDER) == sorted(ms.MISSIONS) and len(set(ms.ORDER)) == 4


def test_config_file_has_placeholder_weights_for_every_scenario():
    cfg = ms.load_config()
    assert set(cfg["par_s"]) >= set(ms.ORDER)
    assert cfg["score"]["points_full"] == 1000.0
    assert "PLACEHOLDER" in open(ms.CONFIG_PATH, encoding="utf-8").read()


def test_config_missing_or_broken_falls_back(tmp_path):
    assert ms.load_config(str(tmp_path / "nope.yaml")) == ms.DEFAULT_CONFIG
    p = tmp_path / "m.yaml"
    p.write_text("score: {points_full: -5, accuracy_bonus: abc, time_penalty_per_s: 3}\npar_s: {sort: 10}\n")
    cfg = ms.load_config(str(p))
    assert cfg["score"]["points_full"] == 1000.0 and cfg["score"]["accuracy_bonus"] == 200.0 and cfg["score"]["time_penalty_per_s"] == 3.0
    assert cfg["par_s"]["sort"] == 10.0 and cfg["par_s"]["tower"] == 60.0
    p.write_text(":::not yaml [")
    assert ms.load_config(str(p)) == ms.DEFAULT_CONFIG


def test_perfect_run_inside_par():
    m, cfg = ms.MISSIONS["sort"], ms.DEFAULT_CONFIG
    res = ms.evaluate(m, [_rec(err=0.0, cyc=20.0)] * 3, cfg)
    assert res["ok"] == 3 and res["score"] == 1200 and res["time_penalty"] == 0.0
    assert len(res["parts"]) == 3


def test_accuracy_time_and_failures_change_the_score():
    m, cfg = ms.MISSIONS["sort"], ms.DEFAULT_CONFIG
    a = ms.evaluate(m, [_rec(err=5.0, cyc=20.0)] * 3, cfg)                    # 5 mm of 10 mm: half the bonus
    assert a["score"] == 1100
    slow = ms.evaluate(m, [_rec(err=0.0, cyc=50.0)] * 3, cfg)                 # 150 s vs par 90: 60 s * 2
    assert slow["score"] == 1200 - 120 and slow["time_penalty"] == 120.0
    one_fail = ms.evaluate(m, [_rec(), _rec(), _rec("PLACE_FAIL", err=40.0)], cfg)
    assert one_fail["ok"] == 2 and one_fail["ok_frac"] == pytest.approx(2 / 3)
    assert one_fail["score"] < a["score"]
    none = ms.evaluate(m, [], cfg)
    assert none["score"] == 0 and none["time_s"] == 0.0 and none["mean_err_mm"] is None


def test_score_never_negative_and_extra_records_do_not_inflate():
    m, cfg = ms.MISSIONS["tower"], ms.DEFAULT_CONFIG
    assert ms.evaluate(m, [_rec("PLACE_FAIL", cyc=900.0)], cfg)["score"] == 0
    res = ms.evaluate(m, [_rec(err=0.0, cyc=5.0)] * 5, cfg)                   # more successes than steps: capped
    assert res["ok"] == 2 and res["score"] == 1200


def test_belt_controls_count_for_time_not_for_steps():
    m, cfg = ms.MISSIONS["belt3"], ms.DEFAULT_CONFIG
    recs = [{"action": "belt_start", "outcome": "SUCCESS", "cycle_s": 0.0}, {"action": "feed", "outcome": "SUCCESS", "cycle_s": 0.2},
            _rec(action="pick_belt", err=2.0, cyc=30.0)]
    res = ms.evaluate(m, recs, cfg)
    assert res["ok"] == 1 and res["time_s"] == pytest.approx(30.2)


def test_best_score_record():
    best = {}
    r1 = {"score": 900, "time_s": 80.0}
    assert ms.update_best(best, "sort", r1, "t1") is True and best["sort"] == {"score": 900, "time_s": 80.0, "stamp": "t1"}
    assert ms.update_best(best, "sort", {"score": 800, "time_s": 50.0}, "t2") is False
    assert ms.update_best(best, "sort", {"score": 900, "time_s": 70.0}, "t3") is True            # same score, faster
    assert ms.update_best(best, "sort", {"score": 900, "time_s": 70.0}, "t4") is False
    assert ms.update_best(best, "tower", {"score": 0, "time_s": 5.0}) is False and "tower" not in best
    assert "900" in ms.best_text(best, "sort") and ms.best_text(best, "tower") == "no best yet"
    lines = ms.card_lines(ms.evaluate(ms.MISSIONS["tower"], [_rec(err=0.0, cyc=10.0)] * 2), True)
    assert "new best" in lines[0] and lines[1].startswith("2 of 2 steps")


def test_settings_keep_and_repair_best_scores(tmp_path):
    d = st.clean({"mission_best": {"sort": {"score": 950, "time_s": 70.5, "stamp": "x"}, "bad": 3, "tower": {"score": "nan"}},
                  "auto_confirm_demo": "yes", "rec_max_s": 99999})
    assert d["mission_best"] == {"sort": {"score": 950, "time_s": 70.5, "stamp": "x"}}
    assert d["auto_confirm_demo"] is False and d["rec_max_s"] == 60
    p = str(tmp_path / "s.json")
    d["auto_confirm_demo"] = True
    assert st.save(d, p) and st.load(p)["auto_confirm_demo"] is True and st.load(p)["mission_best"]["sort"]["score"] == 950
    assert st.clean({})["mission_best"] == {}
