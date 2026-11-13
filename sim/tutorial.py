"""Walkthrough tour + hands-on missions: pure state machines and box placement (no GUI imports).  SIMULATION ONLY.

    tour = Tour();  tour.start();  tour.next();  tour.back();  tour.skip()
    tour.current.target      # "status" | "talk" | "map" | "cubes" | "conveyor" | "details" | "" (final card, no spotlight)

    tut = Tutorial();  tut.start({"belt_running": False})
    tut.feed("proposal", actions=["place"])               # app events, never polled text
    tut.feed("confirmed");  tut.feed("task_done", action="place", ok=True);  tut.feed("run_done", ok=True)
    tut.rows()   # [(title, "done" | "current" | "todo" | "skipped")]

Events the app sends: proposal(actions), confirmed, run_started(actions), task_done(action, ok), run_done(ok), belt_on, belt_off.
task_done is turned into the derived events belt_on (belt_start), catch_done (pick_belt) and reset_done (reset).
place_box() picks where the text box goes so it never hides the spotlighted panel and never leaves the window.
All the words the user reads are in TOUR_STEPS / MISSIONS (plain, short, friendly).
"""
from dataclasses import dataclass


# ------------------------------------------------------------------------------------------------ tour
@dataclass(frozen=True)
class TourStep:
    id: str
    target: str          # which panel to light up ("" = nothing: the final card)
    title: str
    body: str


TOUR_STEPS = (
    TourStep("status", "status", "Status",
             "This bar tells you what the robot is doing, step by step. Green means ready, amber means it waits for you, "
             "red means a problem. The chips below show calibration, voice, brain and belt. "
             "The red STOP NOW button (or the Esc key) halts the arm at once."),
    TourStep("talk", "talk", "Talk to the robot",
             "Type, or hold SPACE and speak: for example 'put the red cube in zone 1'. The robot shows its plan and a "
             "see-through ghost arm, then waits for your Yes. The small buttons under the chat fill the box for you."),
    TourStep("map", "map", "Scene map",
             "A live view from above. Cubes are drawn where they really are. Click a cube to get a menu: place it, "
             "stack it or feed it to the belt. The dashed red line is the safety box. Outside it, the arm says no."),
    TourStep("cubes", "cubes", "Cubes",
             "Pick which cubes are in the scene and move them with the sliders. 'Reset all cubes' (or the R key) puts "
             "every cube back on its start spot."),
    TourStep("conveyor", "conveyor", "Conveyor",
             "Start the belt, feed a cube onto it and tick Auto-catch. The arm follows each cube and grabs it. "
             "Everything here also works by voice."),
    TourStep("details", "details", "Details and help",
             "'Show details' opens the numbers: joint angles, calibration, safety and the log. "
             "Help (?) shows this tour again at any time."),
    TourStep("end", "", "You are ready",
             "Want to try three short missions? The robot waits for you to do each one, and ticks it when it is done."),
)


class Tour:
    """Step counter for the walkthrough. result is None while it runs, then "skipped" | "done" | "missions"."""

    def __init__(self, steps=TOUR_STEPS):
        self.steps = list(steps)
        self.i = 0
        self.active = False
        self.result = None

    @property
    def total(self):
        """Number of spotlight steps (the final card is not counted)."""
        return sum(1 for s in self.steps if s.target)

    @property
    def current(self):
        return self.steps[self.i] if self.active else None

    @property
    def at_end(self):
        s = self.current
        return s is not None and not s.target

    @property
    def label(self):
        s = self.current
        if s is None:
            return ""
        return "All done" if not s.target else "Step %d of %d" % (self.i + 1, self.total)

    def start(self):
        self.i, self.active, self.result = 0, True, None

    def next(self):
        if not self.active:
            return
        if self.i < len(self.steps) - 1:
            self.i += 1
        else:
            self.finish("done")

    def back(self):
        if self.active and self.i > 0:
            self.i -= 1

    def skip(self):
        self.finish("skipped")

    def finish(self, result="done"):
        self.active, self.result = False, result


# ------------------------------------------------------------------------------------------------ missions
def _moves(d):
    return any(a in ("place", "stack") for a in d.get("actions", ()))


def _ok(d):
    return bool(d.get("ok", True))


@dataclass(frozen=True)
class MStep:
    text: str
    events: tuple                    # ((event name, filter(data) -> bool | None), ...)
    already: str = ""                # state key that makes the step true at once (e.g. "belt_running")


@dataclass(frozen=True)
class Mission:
    id: str
    title: str
    steps: tuple
    done_text: str


MISSIONS = (
    Mission("move", "Move a cube", (
        MStep("Type 'put red in zone 1' in the Talk box and press Run. You can also hold SPACE and say it.",
              (("proposal", _moves), ("run_started", _moves))),
        MStep("Read the plan card. Press 'Yes, do it' (or the Y key).",
              (("confirmed", None), ("run_started", None))),
        MStep("Watch the arm. This step is done when it finishes.",
              (("run_done", _ok),)),
    ), "Nice. The arm moved the cube."),
    Mission("belt", "Catch from the belt", (
        MStep("Press 'Start belt'.", (("belt_on", None),), already="belt_running"),
        MStep("Press 'Feed now' and tick 'Auto-catch'. The arm grabs the cube when it arrives.",
              (("catch_done", None),)),
    ), "Caught it. The arm followed the cube and grabbed it."),
    Mission("reset", "Reset the cubes", (
        MStep("Press 'Reset all cubes' (or the R key).", (("reset_done", None),)),
    ), "All cubes are back on their start spots."),
)


class Tutorial:
    """The three missions, one after the other. Moves on only when an app event says the user did the step."""

    def __init__(self, missions=MISSIONS):
        self.missions = list(missions)
        self.active = False
        self.status = ["todo"] * len(self.missions)         # todo | done | skipped
        self.cur = 0
        self.step = 0
        self.version = 0                                    # bumps on every change (the panel redraws then)
        self.note = ""                                      # one line: last mission finished / run failed
        self.state = {}                                     # facts the app keeps fresh (e.g. belt_running) for steps that may be true already

    # -------------------------------------------------------------- control
    def start(self, state=None):
        self.active = True
        self.status = ["todo"] * len(self.missions)
        self.cur, self.step, self.note = 0, 0, ""
        self.state = state if state is not None else {}
        self._settle(self.state)
        self.version += 1

    def exit(self):
        self.active = False
        self.version += 1

    def skip_mission(self, state=None):
        if not self.active or self.finished:
            return
        self.status[self.cur] = "skipped"
        self._next_mission(self.state)
        self.version += 1

    @property
    def finished(self):
        return all(s != "todo" for s in self.status)

    @property
    def mission(self):
        return None if self.finished else self.missions[self.cur]

    @property
    def current_step(self):
        m = self.mission
        return None if m is None else m.steps[self.step]

    def rows(self):
        out = []
        for i, m in enumerate(self.missions):
            st = self.status[i]
            out.append((m.title, st if st != "todo" else ("current" if (i == self.cur and not self.finished) else "todo")))
        return out

    def step_label(self):
        m = self.mission
        return "" if m is None else "Step %d of %d" % (self.step + 1, len(m.steps))

    # -------------------------------------------------------------- events
    @staticmethod
    def derive(name, data):
        """task_done -> the events a mission step waits for."""
        if name != "task_done" or not data.get("ok", True):
            return []
        return {"belt_start": ["belt_on"], "pick_belt": ["catch_done"], "reset": ["reset_done"]}.get(data.get("action"), [])

    def feed(self, name, **data):
        """One app event. -> True when the tutorial moved (a step or a mission completed)."""
        if not self.active or self.finished:
            return False
        moved = False
        for ev in [name] + self.derive(name, data):
            while self.active and not self.finished and self._matches(self.current_step, ev, data):
                self._advance(self.state)
                moved = True
                if ev not in ("run_started",):         # only a run start can satisfy two steps in a row
                    break
            if (ev == "run_done" and not _ok(data) and not moved and self.mission is not None
                    and self.mission.id == "move" and self.step == len(self.mission.steps) - 1):
                self.note = "That run did not finish. Try the command again."
                self.version += 1
        if moved:
            self.version += 1
        return moved

    @staticmethod
    def _matches(step, ev, data):
        for n, flt in step.events:
            if n == ev and (flt is None or flt(data)):
                return True
        return False

    def _advance(self, state):
        m = self.missions[self.cur]
        self.note = ""
        if self.step + 1 < len(m.steps):
            self.step += 1
            if m.steps[self.step].already and state.get(m.steps[self.step].already):
                self._advance(state)
        else:
            self.status[self.cur] = "done"
            self.note = m.done_text
            self._next_mission(state)

    def _next_mission(self, state):
        nxt = next((i for i, s in enumerate(self.status) if s == "todo"), None)
        if nxt is not None:
            self.cur, self.step = nxt, 0
            self._settle(state)

    def _settle(self, state):
        """Steps that are already true when the mission starts (belt already running) are ticked at once."""
        st = self.current_step
        while st is not None and st.already and state.get(st.already):
            self.step += 1
            if self.step >= len(self.mission.steps):
                self.status[self.cur] = "done"
                self._next_mission(state)
                return
            st = self.current_step


# ------------------------------------------------------------------------------------------------ box placement
def place_box(target, box_w, box_h, vw, vh, gap=14, margin=10):
    """Top-left (x, y) for the tour text box. target = (x, y, w, h) of the lit panel or None (centre the box).
    Tries the side that suits the panel's shape, never overlaps the panel when a side has room, always stays in the window."""
    def clamp(x, y):
        return (int(max(margin, min(x, vw - box_w - margin))), int(max(margin, min(y, vh - box_h - margin))))
    if not target or target[2] <= 0 or target[3] <= 0:
        return clamp((vw - box_w) / 2, (vh - box_h) / 2)
    tx, ty, tw, th = target
    room = {"right": vw - (tx + tw) - gap - margin, "left": tx - gap - margin,
            "below": vh - (ty + th) - gap - margin, "above": ty - gap - margin}
    need = {"right": box_w, "left": box_w, "below": box_h, "above": box_h}
    order = ["right", "left", "below", "above"] if th >= tw else ["below", "above", "right", "left"]
    side = next((s for s in order if room[s] >= need[s]), None)
    if side is None:                                      # no side fits: take the roomiest one and let it overlap a little
        side = max(order, key=lambda s: room[s] - need[s])
    cx, cy = tx + tw / 2 - box_w / 2, ty + th / 2 - box_h / 2
    if side == "right":
        return clamp(tx + tw + gap, cy)
    if side == "left":
        return clamp(tx - gap - box_w, cy)
    if side == "below":
        return clamp(cx, ty + th + gap)
    return clamp(cx, ty - gap - box_h)


def dim_rects(vw, vh, holes):
    """The window minus some 'holes' -> a list of (x0, y0, x1, y1) rectangles that cover exactly what is left (to dim it).
    holes = [(x, y, w, h), ...] (overlap and off-screen parts are fine, None entries are ignored)."""
    hs = []
    for h in holes:
        if not h or h[2] <= 0 or h[3] <= 0:
            continue
        x0, y0 = max(0, h[0]), max(0, h[1])
        x1, y1 = min(vw, h[0] + h[2]), min(vh, h[1] + h[3])
        if x1 > x0 and y1 > y0:
            hs.append((x0, y0, x1, y1))
    ys = sorted({0, vh} | {v for h in hs for v in (h[1], h[3])})
    out = []
    for ya, yb in zip(ys, ys[1:]):
        spans = sorted((h[0], h[2]) for h in hs if h[1] <= ya and h[3] >= yb)
        x = 0
        for a, b in spans:
            if a > x:
                out.append((x, ya, a, yb))
            x = max(x, b)
        if x < vw:
            out.append((x, ya, vw, yb))
    return out
