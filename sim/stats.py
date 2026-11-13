"""Live session statistics (no GUI imports).  SIMULATION ONLY.

    s = summarize(task_records)      # success %, mean place error, mean cycle time of the ARM tasks of this session
    format_strip(s)                  # "This session: 5 tasks, 80 % OK, place error 1.2 mm, 14.3 s per task"

Only tasks that move the arm count (place, stack, undo move, pick from the belt). Belt controls, feeds, resets and home are
not "cycles". Skipped tasks (an earlier step failed) do not count either. cycle_s is SIMULATED time (independent of the
playback speed).
"""
ARM_ACTIONS = ("place", "stack", "moveto", "pick_belt")


def is_arm_task(rec):
    return isinstance(rec, dict) and rec.get("action") in ARM_ACTIONS and rec.get("outcome") not in ("SKIPPED", "", None)


def _num(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if f == f and abs(f) != float("inf") else None


def summarize(records):
    """-> {n, n_ok, success_pct (None when n == 0), mean_place_err_mm (None), mean_cycle_s (None), n_err, n_cycle}"""
    arm = [r for r in records if is_arm_task(r)]
    n_ok = sum(1 for r in arm if r.get("outcome") == "SUCCESS")
    errs = [e for e in (_num(r.get("place_err_mm")) for r in arm if r.get("outcome") == "SUCCESS") if e is not None]
    cyc = [c for c in (_num(r.get("cycle_s")) for r in arm) if c is not None]
    return {"n": len(arm), "n_ok": n_ok, "success_pct": (100.0 * n_ok / len(arm)) if arm else None,
            "mean_place_err_mm": (sum(errs) / len(errs)) if errs else None,
            "mean_cycle_s": (sum(cyc) / len(cyc)) if cyc else None, "n_err": len(errs), "n_cycle": len(cyc)}


def format_strip(s):
    """One short line for the status area. Empty session -> a hint, never zeros that look like data."""
    if not s or not s.get("n"):
        return "This session: no arm task yet"
    parts = ["%d task%s" % (s["n"], "" if s["n"] == 1 else "s"), "%.0f %% OK" % s["success_pct"]]
    parts.append(("place error %.1f mm" % s["mean_place_err_mm"]) if s["mean_place_err_mm"] is not None else "place error -")
    parts.append(("%.1f s per task" % s["mean_cycle_s"]) if s["mean_cycle_s"] is not None else "time -")
    return "This session: " + ", ".join(parts)


def format_short(s):
    """Very short form for the status row: 'Session: 5 tasks, 80 % OK, 1.2 mm, 14 s'."""
    if not s or not s.get("n"):
        return "Session: no arm task yet"
    return "Session: %d task%s, %.0f %% OK, %s, %s" % (
        s["n"], "" if s["n"] == 1 else "s", s["success_pct"],
        ("%.1f mm" % s["mean_place_err_mm"]) if s["mean_place_err_mm"] is not None else "- mm",
        ("%.0f s" % s["mean_cycle_s"]) if s["mean_cycle_s"] is not None else "- s")


def format_lines(s):
    """Three plain lines for the 'This session' block."""
    if not s or not s.get("n"):
        return "No arm task yet. Place, stack or catch a cube and the numbers appear here."
    return "%d arm task%s, %d worked (%.0f %%)\nPlace error %s, %s per task (simulated)" % (
        s["n"], "" if s["n"] == 1 else "s", s["n_ok"], s["success_pct"],
        ("%.1f mm" % s["mean_place_err_mm"]) if s["mean_place_err_mm"] is not None else "-",
        ("%.1f s" % s["mean_cycle_s"]) if s["mean_cycle_s"] is not None else "-")
