"""Conveyor control state: panel settings, auto-feed / continuous-catch scheduling, live readout.  SIMULATION ONLY (no PyBullet).

One BeltCtl lives in BeltOps (sim/belt_task.py), so the panel, the typed / spoken tasks ("feed a cube every 10 seconds",
"catch everything from the belt into zone 3", "slow the belt down" ...) and the app scheduler all change the same state.
Everything here is pure Python and unit tested: the app only calls due_feed() / due_catch() when it is idle and queues the
tasks it returns through the normal task queue (so the banner, STOP NOW, the confirm rules and the logs all apply).

Honesty: positions used here (cubes on the belt) are the simulation's TRUE poses, because this is scheduling / UI state
("is there a cube on the belt to catch?"), never perception. The catch itself (sim/belt_task.py) uses only the camera.
"""
import math
from typing import Dict, Iterable, List, Optional, Tuple

from sim import commands as cm

STEP_CM_S = cm.BELT_STEP_CM_S
FEED_CLEAR_M = 0.09              # a cube still this close to the feed point blocks the next auto-feed


def step_speed_cm_s(cur, direction, vmax=cm.BELT_MAX_CM_S):
    """'slow the belt down' (direction -1) / 'speed up the belt' (+1): one step of STEP_CM_S, kept in [MIN_SLOW, vmax].
    Slowing never goes below BELT_MIN_SLOW_CM_S (use 'stop the belt' for 0); speeding up from a stopped belt starts at the step."""
    cur = float(cur)
    if direction < 0:
        return max(min(cur, cm.BELT_MIN_SLOW_CM_S), cur - STEP_CM_S)
    return min(vmax, cur + STEP_CM_S)


def belt_cubes(cfg, poses, edge):
    """{n: (x, y, z)} true poses -> {n: (s, c)} for the cubes resting on the belt (lane coords, metres)."""
    out = {}
    for n, (x, y, z) in poses.items():
        s, c = cfg.from_world(x, y)
        if -0.03 <= s <= cfg.length + 0.03 and abs(c) <= cfg.width / 2.0 + 0.01 and abs(z - cfg.rest_z) < 0.3 * edge:
            out[n] = (s, c)
    return out


def time_to_stop(cfg, s, v, edge):
    """Seconds until a cube at s [m] reaches the end stop at belt speed v [m/s] (None when the belt is stopped)."""
    s_stop = cfg.length - edge / 2 - 0.0005
    if s >= s_stop - 1e-4:
        return 0.0
    return None if v <= 1e-9 else (s_stop - s) / v


class BeltCtl:
    FEED_ANY = 0                                 # feed_cube value: "next free cube"

    def __init__(self):
        self.feed_cube = 1                       # cube number, FEED_ANY = next free cube
        self.feed_pos_cm: Optional[float] = None  # start point on the belt (cm from the feed end); None = config default
        self.auto_feed_s = 10.0                  # interval setting [s of simulated time]
        self.auto_feed_on = False
        self.next_feed_t: Optional[float] = None
        self.auto_catch = False                  # continuous catch
        self.catch_kind = "zone"                 # "zone" | "cube"
        self.catch_zone = 1
        self.catch_cube = 3
        self.last_fed = 0
        self.serial = 0                          # increments at every feed
        self.fed: Dict[int, int] = {}            # cube -> serial of its last feed
        self.tried: Dict[int, int] = {}          # cube -> serial a catch was already queued for
        self.live: dict = {}                     # readout of the catch in progress (planned point, t*, fit ...)
        self.last_fit: Optional[dict] = None     # camera speed estimate of the last catch (kept after it ends)
        self.notes: List[str] = []               # short messages for the app (consumed by pop_notes)

    # ------------------------------------------------------------------ settings
    def note(self, msg):
        self.notes.append(msg)

    def pop_notes(self):
        n, self.notes = self.notes, []
        return n

    def catch_label(self, names=None):
        names = names or cm.DEFAULT_CUBES
        return ("zone %d" % self.catch_zone) if self.catch_kind == "zone" else ("on the %s cube" % names.get(self.catch_cube, self.catch_cube))

    def set_catch(self, zone=None, onto=None):
        if onto is not None:
            self.catch_kind, self.catch_cube = "cube", int(onto)
        elif zone is not None:
            self.catch_kind, self.catch_zone = "zone", int(zone)

    def stop_all(self):
        """STOP NOW: the continuous modes go off (otherwise the scheduler would start the next catch at once)."""
        was = self.auto_catch or self.auto_feed_on
        self.auto_catch = False
        self.auto_feed_on = False
        self.next_feed_t = None
        self.live = {}
        return was

    def start_auto_feed(self, seconds, cube=None, sim_t=0.0):
        self.auto_feed_s = float(seconds)
        self.feed_cube = int(cube) if cube is not None else self.FEED_ANY       # "a cube" = the next free one
        self.auto_feed_on = True
        self.next_feed_t = sim_t                  # the first cube comes right away

    def mark_fed(self, n, sim_t=None):
        self.serial += 1
        self.fed[n] = self.serial
        self.last_fed = n
        self.tried.pop(n, None)
        if sim_t is not None and self.auto_feed_on:
            self.next_feed_t = sim_t + self.auto_feed_s

    # ------------------------------------------------------------------ scheduler (pure: the app calls these when idle)
    def pick_feed_cube(self, on_belt: Iterable[int], in_scene: Iterable[int], all_cubes: Iterable[int], blocked: Iterable[int] = (),
                       want: Optional[int] = None):
        """Which cube an auto-feed puts on the belt. feed_cube = a number: that cube (None while it is on the belt / blocked).
        FEED_ANY: the next free cube after the last fed one (not on the belt, not under / on another cube)."""
        on_belt, blocked = set(on_belt), set(blocked)
        order = sorted(all_cubes)
        want = self.feed_cube if want is None else want
        if want != self.FEED_ANY:
            n = want
            return n if (n in order and n not in on_belt and n not in blocked) else None
        if not order:
            return None
        start = (order.index(self.last_fed) + 1) if self.last_fed in order else 0
        for k in range(len(order)):
            n = order[(start + k) % len(order)]
            if n not in on_belt and n not in blocked:
                return n
        return None

    def due_feed(self, sim_t, belt_s: Dict[int, float], cfg, in_scene, all_cubes, blocked=()):
        """-> cube number to feed now, or None. belt_s = {cube: s on the belt}."""
        if not self.auto_feed_on:
            return None
        if self.next_feed_t is None:
            self.next_feed_t = sim_t
        if sim_t < self.next_feed_t:
            return None
        start_s = (self.feed_pos_cm / 100.0) if self.feed_pos_cm else cfg.feed_s
        if any(s < start_s + FEED_CLEAR_M for s in belt_s.values()):
            return None                           # the start of the belt is still occupied: wait
        return self.pick_feed_cube(belt_s.keys(), in_scene, all_cubes, blocked)

    def catch_task(self, n):
        t = cm.Task("pick_belt", n, text="Auto-catch")
        if self.catch_kind == "cube":
            t.onto = self.catch_cube
        else:
            t.zone = self.catch_zone
        return t

    def due_catch(self, belt_s: Dict[int, float], window_end, in_scene) -> Optional[cm.Task]:
        """-> a pick_belt Task for the cube that should be caught next, or None. Every fed cube is tried once."""
        if not self.auto_catch:
            return None
        if self.catch_kind == "cube" and self.catch_cube not in set(in_scene):
            return None
        cand = [(s, n) for n, s in belt_s.items() if s <= window_end and self.tried.get(n) != self.fed.get(n, -1)
                and not (self.catch_kind == "cube" and n == self.catch_cube)]
        if not cand:
            return None
        n = max(cand)[1]                          # the cube furthest along the belt is the most urgent
        self.tried[n] = self.fed.get(n, -1)
        return self.catch_task(n)

    # ------------------------------------------------------------------ live readout
    def readout(self, cfg, belt_s: Dict[int, float], v_true, names, edge):
        """-> dict for the panel / map: per-cube lines, speed line, planned catch line (all plain strings or None)."""
        cubes = []
        for n, s in sorted(belt_s.items(), key=lambda kv: -kv[1]):
            tl = time_to_stop(cfg, s, v_true, edge)
            cubes.append({"n": n, "name": names.get(n, str(n)), "s_cm": 100 * s, "t_left": tl,
                          "in_window": cfg.window[0] <= s <= cfg.window[1], "at_stop": tl == 0.0})
        return {"cubes": cubes, "fit": self.last_fit, "live": self.live, "v_true_cm_s": 100 * v_true}


def fmt_cube_line(c):
    """'Red  12.4 cm from the start - 8 s to the end stop' (plain words)."""
    if c["at_stop"]:
        return "%s  %.1f cm - at the end stop" % (c["name"].title(), c["s_cm"])
    tl = c["t_left"]
    return "%s  %.1f cm - %s" % (c["name"].title(), c["s_cm"], ("%.0f s to the end stop" % tl) if tl is not None else "belt stopped")


def fmt_speed_line(fit, v_true_cm_s):
    if not fit:
        return "Camera speed: measured at the start of each catch. True belt speed %.1f cm/s." % v_true_cm_s
    return "Camera speed %.1f +- %.1f mm/s, true %.1f mm/s" % (10 * fit["v_est_cm_s"], 10 * fit["sigma_cm_s"], 10 * fit["v_true_cm_s"])


def fmt_plan_line(live):
    if not live or live.get("s_star_cm") is None:
        return "Planned catch: none yet"
    return "Planned catch at %.1f cm, in %.1f s" % (live["s_star_cm"], live.get("t_star_s", 0.0))
