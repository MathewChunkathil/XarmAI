"""Scenarios ("missions"): a set-up, a list of commands, a score and a best-score record (no GUI imports).  SIMULATION ONLY.

    cfg = load_config()                       # config/missions.yaml (placeholder weights), defaults when the file is missing
    m = MISSIONS["sort"]; m.commands          # typed through the normal command flow (confirm card, or auto-confirm demo)
    res = evaluate(m, records, cfg)           # score card: {score, ok, total, time_s, mean_err_mm, ...}
    new_best = update_best(best_dict, m.id, res)

The App runs the commands one by one (sim_app.App.mission_gen); this module is only data + maths so it is unit tested.
"HANDS-ON" missions of the first-run tutorial (sim/tutorial.py) are a different thing: they teach the buttons.
"""
import copy
import datetime
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_PATH = os.path.join(ROOT, "config", "missions.yaml")
DEFAULT_CONFIG = {"score": {"points_full": 1000.0, "accuracy_bonus": 200.0, "accuracy_ref_mm": 10.0, "time_penalty_per_s": 2.0},
                  "par_s": {"sort": 90.0, "tower": 60.0, "belt3": 150.0, "mixed": 120.0}}


class Mission:
    def __init__(self, id, title, blurb, commands, arm_steps):
        self.id, self.title, self.blurb, self.commands, self.arm_steps = id, title, blurb, list(commands), arm_steps


MISSIONS = {m.id: m for m in (
    Mission("sort", "Sort by colour", "Red to zone 1, green to zone 2, blue to zone 3.",
            ["put the red cube in zone 1", "put the green cube in zone 2", "put the blue cube in zone 3"], 3),
    Mission("tower", "Build a tower", "Stack green on blue, then red on green: three cubes high.",
            ["stack green on blue", "stack red on green"], 2),
    Mission("belt3", "Catch 3 from the belt", "Start the belt. Feed red, green and blue one by one and catch each into its own zone.",
            ["start the conveyor",
             "feed the red cube and pick the red cube from the belt and place it in zone 1",
             "feed the green cube and pick the green cube from the belt and place it in zone 2",
             "feed the blue cube and pick the blue cube from the belt and place it in zone 3",
             "stop the conveyor"], 3),
    Mission("mixed", "Mixed job", "Red to zone 1, stack green on blue, then catch red from the belt into zone 3.",
            ["put the red cube in zone 1", "stack green on blue", "start the conveyor",
             "feed the red cube and pick the red cube from the belt and place it in zone 3", "stop the conveyor"], 3),
)}
ORDER = ("sort", "tower", "belt3", "mixed")


def load_config(path=CONFIG_PATH):
    """config/missions.yaml merged over the defaults (a missing / broken file or a bad value falls back to the default)."""
    cfg = copy.deepcopy(DEFAULT_CONFIG)
    try:
        import yaml
        with open(path, encoding="utf-8") as f:
            d = yaml.safe_load(f)
    except Exception:                                    # noqa: BLE001  (no file, no PyYAML, bad YAML: defaults)
        return cfg
    if isinstance(d, dict):
        for sec in ("score", "par_s"):
            if isinstance(d.get(sec), dict):
                for k, v in d[sec].items():
                    if k in cfg[sec] and isinstance(v, (int, float)) and not isinstance(v, bool) and v == v and v >= 0:
                        cfg[sec][k] = float(v)
    return cfg


def _num(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if f == f and abs(f) != float("inf") else None


def evaluate(mission, records, cfg=None):
    """Score card for the task records of ONE run of a scenario.
    -> {id, title, ok, total, ok_frac, mean_err_mm, time_s, par_s, base, accuracy, time_penalty, score, parts: [text]}"""
    from sim import stats
    cfg = cfg or DEFAULT_CONFIG
    sc = cfg["score"]
    arm = [r for r in records if stats.is_arm_task(r)]
    total = mission.arm_steps
    ok_recs = [r for r in arm if r.get("outcome") == "SUCCESS"]
    ok = min(len(ok_recs), total)
    errs = [e for e in (_num(r.get("place_err_mm")) for r in ok_recs) if e is not None]
    mean_err = (sum(errs) / len(errs)) if errs else None
    t = sum(c for c in (_num(r.get("cycle_s")) for r in records) if c is not None)
    par = float(cfg["par_s"].get(mission.id, 0.0))
    base = sc["points_full"] * ok / max(1, total)
    acc = 0.0
    if mean_err is not None and sc["accuracy_ref_mm"] > 0:
        acc = sc["accuracy_bonus"] * max(0.0, 1.0 - mean_err / sc["accuracy_ref_mm"]) * (ok / max(1, total))
    pen = sc["time_penalty_per_s"] * max(0.0, t - par)
    score = int(round(max(0.0, base + acc - pen)))
    return {"id": mission.id, "title": mission.title, "ok": ok, "total": total, "ok_frac": ok / max(1, total), "mean_err_mm": mean_err,
            "time_s": t, "par_s": par, "base": base, "accuracy": acc, "time_penalty": pen, "score": score,
            "parts": ["steps %d of %d  ->  %.0f" % (ok, total, base),
                      "accuracy %s mm  ->  +%.0f" % (("%.1f" % mean_err) if mean_err is not None else "-", acc),
                      ("time %.0f s (par %.0f s)  ->  " % (t, par)) + ("no penalty" if pen <= 0 else "-%.0f" % pen)]}


def update_best(best, mission_id, res, stamp=None):
    """best: settings["mission_best"] dict (changed in place). A run counts when it scores higher, or equal but faster.
    -> True when it is a new best."""
    stamp = stamp or datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    cur = best.get(mission_id) if isinstance(best, dict) else None
    better = (cur is None or not isinstance(cur, dict) or res["score"] > cur.get("score", -1)
              or (res["score"] == cur.get("score") and res["time_s"] < cur.get("time_s", 1e18)))
    if better and res["score"] > 0:
        best[mission_id] = {"score": int(res["score"]), "time_s": round(float(res["time_s"]), 1), "stamp": stamp}
        return True
    return False


def best_text(best, mission_id):
    b = (best or {}).get(mission_id)
    if not isinstance(b, dict):
        return "no best yet"
    return "best %d points, %.0f s" % (b.get("score", 0), b.get("time_s", 0.0))


def card_lines(res, new_best, prev_best=None):
    """Plain lines for the result card (chat + scenarios window)."""
    head = "%s: %d points" % (res["title"], res["score"])
    if new_best:
        head += "  - new best!"
    elif isinstance(prev_best, dict):
        head += "  (best %d)" % prev_best.get("score", 0)
    sub = "%d of %d steps done in %.0f s of robot time" % (res["ok"], res["total"], res["time_s"])
    return [head, sub] + res["parts"]
