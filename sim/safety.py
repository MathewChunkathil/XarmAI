"""Safety: hard-abort exception for STOP NOW + the safety box (workspace limits).  SIMULATION ONLY.

EmergencyStop derives from BaseException on purpose: the many `except Exception` blocks of the pipeline must not
swallow it. It is raised from the SimWorld step hook (sim_app.App.on_step) and caught once, in the app's command loop.

Safety box (GUI v2 phase 4, item D). Pure Python, no GUI / PyBullet imports.

    lim = load_limits(ws)                                  # from workspace.yaml `safety:` (defaults when missing)
    refusals = check_plan(tasks, lim, positions, zones, start_pos, names)     # [] = every pick and place is inside
    problem(lim, 0.64, 0.0) -> "20 mm too far from the robot (the safe area ends at x = 620 mm)"

A point is safe when it lies inside the x / y box AND between min_reach and max_reach from the robot base axis. Every pick
point (where the cube is now) and every place point (zone target, the cube it goes on, its start spot) of every task is
tested BEFORE the plan card; a task with a point outside is refused with a plain-language reason (no Yes button).
All numbers are PLACEHOLDER sim values until measured in the lab.
"""
import math
from dataclasses import dataclass


class EmergencyStop(BaseException):
    """STOP NOW pressed: unwind the running task immediately (the arm stays where it is)."""


DEFAULT_BOX = {"x_m": (0.12, 0.62), "y_m": (-0.40, 0.42)}
DEFAULT_REACH = (0.14, 0.72)             # min / max distance from the base axis (m)
SPEED_CAP_RANGE = (0.25, 4.0)            # playback speed cap (x real time)


@dataclass(frozen=True)
class Limits:
    x_m: tuple
    y_m: tuple
    min_reach_m: float
    max_reach_m: float

    def contains(self, x, y):
        return problem(self, x, y) is None


def load_limits(ws):
    """Limits from workspace.yaml `safety:` (x_m, y_m, min_reach_m, max_reach_m); missing keys use the defaults."""
    s = (ws or {}).get("safety") or {}
    return Limits(tuple(float(v) for v in s.get("x_m", DEFAULT_BOX["x_m"])), tuple(float(v) for v in s.get("y_m", DEFAULT_BOX["y_m"])),
                  float(s.get("min_reach_m", DEFAULT_REACH[0])), float(s.get("max_reach_m", DEFAULT_REACH[1])))


def clamp_speed(speed, cap):
    """Playback speed limited by the speed cap (and the app's own range)."""
    lo, hi = SPEED_CAP_RANGE
    cap = min(hi, max(lo, float(cap)))
    return min(cap, max(lo, float(speed)))


def problem(lim, x, y):
    """None when (x, y) metres is inside the safety box, else a plain-words reason."""
    mm = lambda v: int(round(1000 * v))          # noqa: E731
    if x > lim.x_m[1]:
        return "%d mm too far from the robot (the safe area ends at x = %d mm)" % (mm(x - lim.x_m[1]), mm(lim.x_m[1]))
    if x < lim.x_m[0]:
        return "%d mm too close to the robot (the safe area starts at x = %d mm)" % (mm(lim.x_m[0] - x), mm(lim.x_m[0]))
    if y > lim.y_m[1]:
        return "%d mm too far to the left (the safe area ends at y = %d mm)" % (mm(y - lim.y_m[1]), mm(lim.y_m[1]))
    if y < lim.y_m[0]:
        return "%d mm too far to the right (the safe area ends at y = %d mm)" % (mm(lim.y_m[0] - y), mm(lim.y_m[0]))
    r = math.hypot(x, y)
    if r > lim.max_reach_m:
        return "beyond the arm's reach (%d mm from the base, the limit is %d mm)" % (mm(r), mm(lim.max_reach_m))
    if r < lim.min_reach_m:
        return "too close to the robot base (%d mm from it, the minimum is %d mm)" % (mm(r), mm(lim.min_reach_m))
    return None


@dataclass
class Refusal:
    step: int            # 1-based index in the plan
    task: object
    text: str            # plain-language reason + what to do
    point: tuple         # (x, y) metres of the offending pick / place point
    role: str            # "pick" | "place"


def _pt(x, y):
    return "x %d mm, y %d mm" % (round(1000 * x), round(1000 * y))


def check_plan(tasks, lim, positions, zones, start_pos=None, names=None, belt_cfg=None):
    """Test every pick / place point of the plan. positions {cube: (x, y)} are the cube spots NOW; they are updated as the
    plan would move the cubes, so a later step sees where an earlier step leaves a cube. zones = sim.zones.place_zones(ws).
    -> [Refusal] (empty = the plan stays inside the safety box). Reset (teleport), belt and settings tasks move no cube with the arm: not tested."""
    names = names or {}
    pos = {int(k): (float(v[0]), float(v[1])) for k, v in (positions or {}).items()}
    start_pos = start_pos or {}
    ztarget = {z["number"]: (float(z["target"]["x_m"]), float(z["target"]["y_m"])) for z in zones}
    out = []

    def nm(c):
        return "the %s cube" % names.get(c, "cube %s" % c)

    def test(i, t, c, role, xy, what):
        p = problem(lim, xy[0], xy[1])
        if p is None:
            return True
        if role == "pick":
            txt = "Step %d (%s): %s is at %s, which is %s. Move it with the X / Y sliders, or say 'reset the cubes'." % (
                i, t.describe(names), nm(c), _pt(*xy), p)
        else:
            txt = "Step %d (%s): %s is at %s, which is %s. Choose a place inside the dashed SAFETY BOX on the map." % (
                i, t.describe(names), what, _pt(*xy), p)
        out.append(Refusal(i, t, txt, (xy[0], xy[1]), role))
        return False

    for i, t in enumerate(tasks, 1):
        a = t.action
        if a == "reset":                    # a reset teleports the cubes (no arm motion): never refused, only tracked
            for c in ([t.cube] if t.cube else sorted(pos)):
                if c in start_pos:
                    pos[c] = (float(start_pos[c][0]), float(start_pos[c][1]))
        elif a in ("place", "stack", "pick_belt", "catch_all", "moveto"):
            cubes = [t.cube] if t.cube else []
            for c in cubes:
                if c in pos and a != "catch_all":
                    if not test(i, t, c, "pick", pos[c], ""):
                        continue
                dest, what = None, ""
                if a == "place" or (a in ("pick_belt", "catch_all") and t.zone is not None and not t.onto):
                    dest, what = ztarget.get(t.zone), "the target in zone %s" % t.zone
                elif a in ("stack", "pick_belt", "catch_all") and t.onto:
                    dest, what = pos.get(t.onto), "the spot on top of %s" % nm(t.onto)
                elif a == "moveto" and t.pose:
                    dest, what = (t.pose[0], t.pose[1]), "the spot to move it back to"
                if dest is not None and test(i, t, c, "place", dest, what):
                    pos[c] = (float(dest[0]), float(dest[1]))
            if not cubes and a in ("pick_belt", "catch_all"):          # "the cube on the belt": only the target can be tested
                dest, what = None, ""
                if t.onto:
                    dest, what = pos.get(t.onto), "the spot on top of %s" % nm(t.onto)
                elif t.zone is not None:
                    dest, what = ztarget.get(t.zone), "the target in zone %s" % t.zone
                if dest is not None:
                    test(i, t, None, "place", dest, what)
        elif a == "feed" and belt_cfg is not None and t.cube:
            pos[t.cube] = tuple(belt_cfg.to_world(belt_cfg.feed_s, 0.0))
    return out


def refusal_message(refusals):
    """One chat text for a list of refusals."""
    return "\n".join(r.text for r in refusals)
