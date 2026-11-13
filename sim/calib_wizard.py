"""Calibration wizard words + result interpretation (pure, no GUI imports).  SIMULATION ONLY.

    v = interpret(intr, ext)         # intr {"rms", "views"}, ext {"cam_pos_mm", "cam_rot_deg", "poses"}  (the cache / result dicts)
    v.level                          # "good" | "ok" | "bad" (the worst of the three numbers)
    v.headline, v.lines              # plain words for the popup / Details panel

The limits below are PLACEHOLDERS (to be tuned with the real camera). Each value is (good_up_to, ok_up_to): at or below
the first = good, at or below the second = ok, above = bad. Put a JSON file with the same keys in
config/calib_thresholds.json to override them without touching code.
"""
import json
import os
from dataclasses import dataclass, field

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
THRESHOLD_FILE = os.path.join(ROOT, "config", "calib_thresholds.json")
THRESHOLDS = {
    "rms_px": (0.5, 1.0),            # how well the lens model fits the board photos
    "cam_pos_mm": (3.0, 8.0),        # camera position error versus the robot
    "cam_rot_deg": (0.5, 1.5),       # camera angle error versus the robot
}
RANK = {"good": 0, "ok": 1, "bad": 2}

WHAT_IS = ("Calibration teaches the robot how its camera sees the table. It has two parts: the lens (how the picture is "
           "bent) and the camera position (where the camera sits compared with the robot base). Without it the robot "
           "cannot turn a pixel in the picture into a place to grab.")
NUMBERS = (
    ("RMS (px)", "How far, on average, the lens model misses the board corners it was fitted to. Smaller is better."),
    ("Position (mm)", "How far off the camera position is when checked against the arm's own pose. Smaller is better."),
    ("Angle (deg)", "The same check for the camera's direction. Smaller is better."),
)
WHEN = ("The camera was moved or bumped.", "The tags or the board were changed.", "The result says Poor, or picks start to miss.")
VERDICT_WORDS = {
    "good": "Good. Calibration is accurate. You can work as normal.",
    "ok": "OK. Fine for a demo. Recalibrate if the arm starts to miss.",
    "bad": "Poor. Recalibrate before you pick anything.",
}


def load_thresholds(path=THRESHOLD_FILE):
    """THRESHOLDS with any valid override from the JSON file (bad / missing file = the defaults)."""
    out = dict(THRESHOLDS)
    try:
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        for k in out:
            v = d.get(k)
            if isinstance(v, (list, tuple)) and len(v) == 2 and 0 <= float(v[0]) <= float(v[1]):
                out[k] = (float(v[0]), float(v[1]))
    except (OSError, ValueError, TypeError):
        pass
    return out


def grade(value, limits):
    """value + (good_up_to, ok_up_to) -> "good" | "ok" | "bad"."""
    if value is None or value != value:
        return "bad"
    good, ok = limits
    return "good" if value <= good else ("ok" if value <= ok else "bad")


@dataclass
class Verdict:
    level: str
    headline: str
    lines: list = field(default_factory=list)      # [(text, level)] one per number
    numbers: dict = field(default_factory=dict)


def interpret(intr, ext, thresholds=None):
    """Result dicts -> Verdict in words. Missing numbers count as bad (we cannot vouch for them)."""
    th = thresholds or THRESHOLDS
    vals = {"rms_px": (intr or {}).get("rms"), "cam_pos_mm": (ext or {}).get("cam_pos_mm"),
            "cam_rot_deg": (ext or {}).get("cam_rot_deg")}
    lv = {k: grade(v, th[k]) for k, v in vals.items()}
    level = max(lv.values(), key=lambda s: RANK[s])
    word = {"good": "good", "ok": "OK", "bad": "poor"}

    def f(v, fmt):
        return "-" if v is None or v != v else fmt % v
    lines = [
        ("Lens fit (RMS): %s px - %s (good up to %g)" % (f(vals["rms_px"], "%.2f"), word[lv["rms_px"]], th["rms_px"][0]), lv["rms_px"]),
        ("Camera position: %s mm - %s (good up to %g)" % (f(vals["cam_pos_mm"], "%.1f"), word[lv["cam_pos_mm"]], th["cam_pos_mm"][0]), lv["cam_pos_mm"]),
        ("Camera angle: %s deg - %s (good up to %g)" % (f(vals["cam_rot_deg"], "%.2f"), word[lv["cam_rot_deg"]], th["cam_rot_deg"][0]), lv["cam_rot_deg"]),
    ]
    return Verdict(level, VERDICT_WORDS[level], lines, vals)
