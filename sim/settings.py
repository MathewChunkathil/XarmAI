"""Remembered UI settings (JSON, no GUI imports).  SIMULATION ONLY.

    s = load()                      # dict with every key present (defaults filled in, bad values repaired)
    s["text_scale"] = 1.15
    save(s)                         # atomic write

Default file: results/sim_app/settings.json (git-ignored). Unknown keys are kept; wrong types / out-of-range values fall
back to the default so a hand-edited or old file never breaks the app.
"""
import copy
import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PATH = os.path.join(ROOT, "results", "sim_app", "settings.json")
VERSION = 1
TEXT_SCALES = (0.85, 1.0, 1.15, 1.3, 1.5)           # A- / A+ steps

DEFAULTS = {
    "version": VERSION,
    "text_scale": 1.0,                  # one of TEXT_SCALES
    "high_contrast": False,
    "show_tour": True,                  # first-run walkthrough flag (phase 5 uses it)
    "details_open": False,
    "playback_speed": 1.0,              # 0.25 .. 4 (never above speed_cap)
    "speed_cap": 4.0,                   # safety: the playback speed can never be set above this (0.25 .. 4)
    "show_limits": True,                # draw the safety box on the scene map and in 3D
    "viewport": None,                   # [w, h] physical px of the last window, or None
    "voice": {"speak_replies": True},
    "beep": True,                       # short beeps at the start / end of voice listening
    "preview": True,                    # ghost-arm preview + confirm card before any arm motion (typed commands too)
    "auto_retry": False,                # a failed step is retried once by itself (otherwise the failure card asks)
    "belt": {"speed_cm_s": 3.0, "feed_cube": 1,          # feed_cube 0 = next free cube
             "feed_pos_cm": 4.0, "auto_feed_s": 10.0,       # where on the belt a fed cube starts; auto-feed interval (the ON state is never saved)
             "auto_catch": False, "catch_kind": "zone", "catch_zone": 1, "catch_cube": 3},
    "start_layout": None,               # {"1": [x_mm, y_mm, yaw_deg], ...}  saved with "Save as start"
    "mission_best": {},                 # {scenario id: {"score": int, "time_s": float, "stamp": str}}  best scenario scores (sim/missions.py)
    "auto_confirm_demo": False,         # scenarios / session replay answer the plan card by themselves (demo mode)
    "rec_max_s": 60,                    # a recording stops by itself after this many seconds (keeps the clip small)
    "realism": {"noise": 1.0, "light": 100.0, "blur": 0.0, "hidden": 0.0},      # camera realism sliders (sim/realism.py), UI units
    "backends": {"camera": "sim", "robot": "sim"},      # camera: sim | webcam   robot: sim | xarm_dry_run  (webcam falls back to sim when none)
}


def _num(v, lo, hi, default):
    if isinstance(v, bool):
        return default
    try:
        f = float(v)
    except (TypeError, ValueError):
        return default
    if f != f or not (lo <= f <= hi):          # NaN or out of range
        return default
    return f


def _bool(v, default):
    return v if isinstance(v, bool) else default


def clean(d):
    """Any dict -> a complete, valid settings dict."""
    d = d if isinstance(d, dict) else {}
    out = copy.deepcopy(DEFAULTS)
    for k, v in d.items():                      # keep unknown keys (newer / older versions)
        if k not in out:
            out[k] = v
    ts = _num(d.get("text_scale"), 0.5, 3.0, 1.0)
    out["text_scale"] = min(TEXT_SCALES, key=lambda s: abs(s - ts))
    out["high_contrast"] = _bool(d.get("high_contrast"), False)
    out["show_tour"] = _bool(d.get("show_tour"), True)
    out["details_open"] = _bool(d.get("details_open"), False)
    out["speed_cap"] = _num(d.get("speed_cap"), 0.25, 4.0, 4.0)
    out["playback_speed"] = min(out["speed_cap"], _num(d.get("playback_speed"), 0.25, 4.0, 1.0))
    out["show_limits"] = _bool(d.get("show_limits"), True)
    vp = d.get("viewport")
    out["viewport"] = ([int(vp[0]), int(vp[1])] if isinstance(vp, (list, tuple)) and len(vp) == 2
                       and all(isinstance(x, (int, float)) and 600 <= x <= 8000 for x in vp) else None)
    for k, dv in (("beep", True), ("preview", True), ("auto_retry", False)):
        out[k] = _bool(d.get(k), dv)
    v = d.get("voice") if isinstance(d.get("voice"), dict) else {}
    out["voice"] = {"speak_replies": _bool(v.get("speak_replies"), True)}
    b = d.get("belt") if isinstance(d.get("belt"), dict) else {}
    out["belt"] = {"speed_cm_s": _num(b.get("speed_cm_s"), 0.0, 6.0, 3.0),
                   "feed_cube": int(_num(b.get("feed_cube"), 0, 9, 1)),
                   "feed_pos_cm": _num(b.get("feed_pos_cm"), 3.0, 100.0, 4.0),
                   "auto_feed_s": _num(b.get("auto_feed_s"), 3.0, 600.0, 10.0),
                   "auto_catch": _bool(b.get("auto_catch"), False),
                   "catch_kind": b.get("catch_kind") if b.get("catch_kind") in ("zone", "cube") else "zone",
                   "catch_zone": int(_num(b.get("catch_zone"), 1, 9, 1)),
                   "catch_cube": int(_num(b.get("catch_cube"), 1, 9, 3))}
    sl = d.get("start_layout")
    out["start_layout"] = None
    if isinstance(sl, dict):
        good = {}
        for k, t in sl.items():
            try:
                good[str(int(k))] = [float(t[0]), float(t[1]), float(t[2])]
            except (TypeError, ValueError, IndexError, KeyError):
                pass
        out["start_layout"] = good or None
    out["auto_confirm_demo"] = _bool(d.get("auto_confirm_demo"), False)
    out["rec_max_s"] = int(_num(d.get("rec_max_s"), 5, 600, 60))
    mb, good = d.get("mission_best"), {}
    if isinstance(mb, dict):
        for k, v in mb.items():
            if isinstance(v, dict):
                sc, ts = _num(v.get("score"), 0, 1e6, None), _num(v.get("time_s"), 0, 1e6, None)
                if sc is not None and ts is not None:
                    good[str(k)] = {"score": int(sc), "time_s": ts, "stamp": str(v.get("stamp", ""))[:32]}
    out["mission_best"] = good
    from sim import realism as realism_mod
    out["realism"] = realism_mod.clean(d.get("realism"))
    bk = d.get("backends") if isinstance(d.get("backends"), dict) else {}
    out["backends"] = {"camera": bk.get("camera") if bk.get("camera") in ("sim", "webcam") else "sim",
                       "robot": bk.get("robot") if bk.get("robot") in ("sim", "xarm_dry_run") else "sim"}
    out["version"] = VERSION
    return out


def step_text_scale(cur, direction):
    """A- (-1) / A+ (+1): next value of TEXT_SCALES (stays at the ends)."""
    i = min(range(len(TEXT_SCALES)), key=lambda k: abs(TEXT_SCALES[k] - cur))
    return TEXT_SCALES[max(0, min(len(TEXT_SCALES) - 1, i + direction))]


def load(path=PATH):
    try:
        with open(path, encoding="utf-8") as f:
            return clean(json.load(f))
    except (OSError, ValueError):
        return clean({})


def save(d, path=PATH):
    """Atomic write; returns True on success (a failing disk never breaks the app)."""
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(clean(d), f, indent=2)
        os.replace(tmp, path)
        return True
    except OSError:
        return False
