"""Robustness check: N pick attempts at a few camera realism levels, headless.  SIMULATION ONLY.

    rows = run(attempt, LEVELS, n=3, progress=cb, cancel=lambda: False)     # pure logic, `attempt(params, i) -> (ok, err_mm | None)`
    lines = table_lines(rows); hint = hint_text(rows)
    attempt, close = make_attempt(pipeline_args, calib_dict)                 # the real thing: hidden SimWorld + TaskRunner

Each attempt puts the red cube on one of a few fixed spots in the pick zone, looks with the degraded camera (sim/realism.py),
and runs the normal perceive -> plan -> pick -> place task into a zone. Nothing is shown and the visible arm never moves.
The calibration comes from the app (made with the normal camera): only the picture is worse, the lens model is the same.
"""
import math
import os
import sys

from sim import realism

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
N_DEFAULT = 3                                     # picks per level (short on purpose: ~5 levels x 3 picks)
SPOTS = ((0.375, 0.05, 0.0), (0.33, -0.02, math.radians(20)), (0.43, 0.10, math.radians(-25)), (0.30, 0.08, math.radians(35)),
         (0.40, -0.04, math.radians(10)))         # (x, y, yaw) inside the pick zone, spread out on purpose


def level_params(overrides):
    """Overrides on top of the default realism dict -> complete dict (UI units)."""
    d = dict(realism.DEFAULTS)
    d.update(overrides)
    return realism.clean(d)


def run(attempt, levels=realism.LEVELS, n=N_DEFAULT, progress=None, cancel=None):
    """attempt(params, i) -> (ok: bool, err_mm: float | None). Returns [{label, params, n, ok, rate, mean_err_mm}] (one per level
    that was finished or started; a cancelled run returns what it has)."""
    rows = []
    for li, (label, over) in enumerate(levels):
        params = level_params(over)
        row = {"label": label, "params": params, "n": 0, "ok": 0, "rate": None, "mean_err_mm": None, "errs": []}
        rows.append(row)
        for i in range(n):
            if cancel is not None and cancel():
                _fin(row)
                return rows
            if progress is not None:
                progress(li, len(levels), i, n, label)
            try:
                ok, err = attempt(params, i)
            except Exception:                         # noqa: BLE001  one bad attempt counts as a miss, the check goes on
                ok, err = False, None
            row["n"] += 1
            row["ok"] += 1 if ok else 0
            if ok and err is not None:
                row["errs"].append(float(err))
            _fin(row)
    return rows


def _fin(row):
    row["rate"] = row["ok"] / row["n"] if row["n"] else None
    row["mean_err_mm"] = sum(row["errs"]) / len(row["errs"]) if row["errs"] else None


def table_lines(rows):
    """Plain text lines for the chat: 'Level | picks ok | rate | place error'."""
    out = []
    for r in rows:
        out.append("%-18s %d/%d ok   %3.0f %%   %s" % (r["label"], r["ok"], r["n"], 100 * (r["rate"] or 0.0),
                                                      "%.1f mm" % r["mean_err_mm"] if r["mean_err_mm"] is not None else "-"))
    return out


def hint_text(rows):
    """One sentence: how robust, and what broke first."""
    rows = [r for r in rows if r["n"]]
    if not rows:
        return "No result yet."
    base = rows[0]
    if base["rate"] is not None and base["rate"] < 1.0 and len(rows) > 1:
        return "Even the normal camera missed %d of %d picks - fix that first." % (base["n"] - base["ok"], base["n"])
    bad = [r for r in rows[1:] if r["rate"] is not None and r["rate"] < 1.0]
    if not bad:
        return "All picks worked at every level tested. The pipeline has margin against these camera problems."
    worst = min(bad, key=lambda r: r["rate"])
    names = ", ".join(r["label"] for r in bad)
    return "Weak against: %s (worst: %s, %.0f %% ok). Test the real camera in good light first." % (names, worst["label"], 100 * worst["rate"])


def make_attempt(args, calib):
    """Hidden SimWorld + Pipeline + TaskRunner with the app's calibration. -> (attempt, close). Import here: heavy."""
    sys.path.insert(0, os.path.join(ROOT, "scripts"))
    import argparse
    import sim_demo as sd
    from sim import commands as cmd_mod
    from sim.task_runner import TaskRunner
    hargs = argparse.Namespace(**vars(args))
    hargs.gui, hargs.app, hargs.no_kin_log = False, False, True        # no kin-log files for the hidden picks
    hp = sd.Pipeline(hargs)
    hp.apply_calib(calib)
    hp.world.set_arm(sd.S["park_q"])
    R = TaskRunner(hp)
    counter = {"k": 0}

    def attempt(params, i):
        realism.apply(hp.cam, params)
        for n in list(hp.world.cubes):
            hp.world.remove(hp.world.cubes[n])
        x, y, yaw = SPOTS[i % len(SPOTS)]
        R.put_cube(1, x, y, yaw)
        hp.world.set_arm(sd.S["park_q"])
        counter["k"] += 1
        rec = R.run_task(cmd_mod.Task("place", 1, zone=1 + i % 3, text="robustness"), counter["k"], "robustness check")
        ok = bool(rec) and rec.get("outcome") == "SUCCESS"
        err = rec.get("place_err_mm") if rec else None
        return ok, (float(err) if isinstance(err, (int, float)) else None)

    def close():
        try:
            hp.close()
        except Exception:                             # noqa: BLE001
            pass
    return attempt, close
