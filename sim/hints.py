"""Smart hints for the status area: app state -> one short tip (pure, no GUI imports).  SIMULATION ONLY.

    h = pick(state, k)          # Hint(id, text, level) or None; k rotates through several tips when more than one fits

state keys (all optional): calibrated, calib_running, calib_level ("good" | "ok" | "bad" | ""), cubes {n: {"name", "where"}},
belt {"present", "running", "auto_catch"}, commands_run (int).  `where` is the place text of sim/ui_scene.where()
("in zone 2", "in the pick zone", "on the belt", "on the table", "on the green cube" ...) or None when the cube is not in the scene.
The app shows a hint only while it is idle and has no error or progress to show (see App.update_banner), so a hint can
never hide a problem. Words are plain and friendly; a hint says what to do next, in quotes when it can be spoken.
"""
import re
from dataclasses import dataclass

LEVELS = ("info", "warn")


@dataclass(frozen=True)
class Hint:
    id: str
    text: str
    level: str = "info"


def _zone(where):
    m = re.match(r"in zone (\d+)", where or "")
    return int(m.group(1)) if m else None


def candidates(state):
    """All tips that fit the state, most important first."""
    out = []
    if not state.get("calibrated"):
        if state.get("calib_running"):
            return out                                           # the banner already shows the calibration progress
        return [Hint("not_calibrated", "Not calibrated - open Details > Calibration.", "warn")]
    if state.get("calib_level") == "bad":
        out.append(Hint("calib_bad", "Calibration error is high - open Details > Calibration and recalibrate.", "warn"))
    cubes = state.get("cubes") or {}
    present = {n: c for n, c in cubes.items() if c.get("where")}
    if not present:
        out.append(Hint("no_cubes", "No cubes in the scene - tick one under Cubes.", "warn"))
        return out
    belt = state.get("belt") or {}
    on_belt = [c["name"] for c in present.values() if c.get("where") == "on the belt"]
    if belt.get("present"):
        if on_belt and not belt.get("running"):
            out.append(Hint("belt_off_cube", "A cube is on the belt but the belt is off - say 'start the belt'.", "info"))
        elif on_belt and belt.get("running") and not belt.get("auto_catch"):
            out.append(Hint("belt_catch", "Say 'pick the cube on the conveyor and place it in zone 1' to catch it.", "info"))
    if not state.get("commands_run"):
        out.append(Hint("first_cmd", "Try typing 'put the red cube in zone 1', or hold SPACE and say it.", "info"))
    for n in sorted(present):
        c = present[n]
        z = _zone(c.get("where"))
        if z is not None:
            others = [o["name"] for k, o in sorted(present.items()) if k != n]
            tail = (" Try 'stack %s on %s'." % (others[0], c["name"])) if others else ""
            out.append(Hint("in_zone_%d" % n, "%s is already in zone %d.%s" % (c["name"].title(), z, tail), "info"))
            break
    if belt.get("present") and not belt.get("running") and not on_belt and state.get("commands_run"):
        out.append(Hint("belt_off", "Belt is off - say 'start the belt' to try catching.", "info"))
    if state.get("commands_run") and not out:
        out.append(Hint("reset_tip", "Say 'reset the cubes' (or press R) to start over.", "info"))
    return out


def pick(state, k=0):
    c = candidates(state)
    return c[k % len(c)] if c else None
