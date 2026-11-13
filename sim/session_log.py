"""Session event log + session files (no GUI imports).  SIMULATION ONLY.

    log = SessionLog()
    log.add("command", text="put red in zone 1", source="text")
    log.add("understood", source="rules", echo="1) place red ...")
    ...
    story = build_story(log.events)          # one entry per command, for the PDF "session story" pages
    save_session(path, log, records, catches, scene0)   # results/sessions/<stamp>.json
    d = load_session(path); d["commands"]    # replay list (see replay_items)

The log is append-only: a list of plain dicts (JSON-serialisable, numpy values are converted). Event kinds:
  command {text, source}                      what was said / typed / clicked  (source: text | voice | click | button | mission | replay)
  question {text, qkind, answer}              answered without moving the arm
  understood {text, by, echo, errors, say}    by: rules | ollama | fuzzy | click | none
  proposal {question, rows, by}               the plan card
  confirm {kept, total, auto}  /  cancel {reason}
  run_start {text, source, tasks, tasks_data} confirmed plan goes to the arm
  task {idx, text, outcome, detail, place_err_mm, cycle_s, action}
  run_done {ok, n_ok, n_total, dt_s}
  error / stop / reset / mission_start / mission_end / record / screenshot / report / replay  (system events)
"""
import dataclasses
import datetime
import json
import math
import os
import time

import numpy as np

VERSION = 1
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SESSION_DIR = os.path.join(ROOT, "results", "sessions")
SYSTEM_KINDS = ("stop", "reset", "mission_start", "mission_end", "record", "screenshot", "report", "replay", "error", "session_start")
BY_LABEL = {"replay": "replay of a saved session", "rules": "rules (fixed grammar)", "ollama": "AI guess (local LLM)", "fuzzy": "spelling fix", "click": "click menu",
            "button": "button", "none": "not understood", "": "-"}
SOURCE_LABEL = {"text": "typed", "voice": "voice", "click": "clicked", "button": "button", "mission": "scenario", "replay": "replay",
                "retry": "retry", "auto": "auto"}


def clean(o):
    """Any value -> plain JSON data (numpy -> Python, tuples / sets -> lists, NaN / inf -> None, objects -> str)."""
    if isinstance(o, dict):
        return {str(k): clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple, set)):
        return [clean(v) for v in o]
    if isinstance(o, np.ndarray):
        return clean(o.tolist())
    if isinstance(o, np.generic):
        return clean(o.item())
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if o is None or isinstance(o, (bool, int, str)):
        return o
    if dataclasses.is_dataclass(o) and not isinstance(o, type):
        return clean(dataclasses.asdict(o))
    return str(o)


def task_to_dict(t):
    """commands.Task -> dict (kept in run_start events, so a session can be replayed exactly)."""
    return clean(dataclasses.asdict(t))


def task_from_dict(d):
    from sim import commands as cm
    d = dict(d)
    if d.get("pose") is not None:
        d["pose"] = tuple(d["pose"])
    ok = {f.name for f in dataclasses.fields(cm.Task)}
    return cm.Task(**{k: v for k, v in d.items() if k in ok})


class SessionLog:
    """Append-only list of event dicts with wall-clock stamps."""

    def __init__(self, clock=time.time):
        self.clock = clock
        self.t0 = clock()
        self.started = datetime.datetime.fromtimestamp(self.t0).isoformat(timespec="seconds")
        self.events = []
        self.scene0 = None           # cube layout + belt state when the first command came in (replay starts from it)

    def add(self, kind, **data):
        now = self.clock()
        ev = {"i": len(self.events), "t": datetime.datetime.fromtimestamp(now).isoformat(timespec="milliseconds"),
              "dt": round(now - self.t0, 3), "kind": kind}
        ev.update(clean(data))
        self.events.append(ev)
        return ev

    def last(self, kind):
        for ev in reversed(self.events):
            if ev["kind"] == kind:
                return ev
        return None

    def __len__(self):
        return len(self.events)


# ---------------------------------------------------------------------------------------------- story (PDF pages)
def build_story(events):
    """events -> list of entries, one per command / question / system event:
    {n, dt, t, kind: 'command'|'question'|'system', text, source, by, echo, proposal, decision, tasks[], outcome, ok, notes[], dur_s}"""
    entries, cur = [], None

    def new(kind, ev, **kw):
        e = {"n": len(entries) + 1, "dt": ev.get("dt", 0.0), "t": ev.get("t", ""), "kind": kind, "text": ev.get("text", ""),
             "source": ev.get("source", ""), "by": "", "echo": "", "proposal": [], "decision": "", "tasks": [], "outcome": "",
             "ok": None, "notes": [], "dur_s": None}
        e.update(kw)
        entries.append(e)
        return e

    for ev in events:
        k = ev.get("kind")
        if k == "command":
            cur = new("command", ev)
        elif k == "question":
            new("question", ev, outcome=ev.get("answer", ""), ok=True, by="question")     # cur stays: a plan card may still wait
        elif k == "error" and cur is not None and cur["kind"] == "command":
            cur["notes"].append(str(ev.get("text", "")))
        elif k == "session_start":
            continue
        elif k in SYSTEM_KINDS:
            txt = {"stop": "STOP NOW", "reset": "Reset cubes", "mission_start": "Scenario started", "mission_end": "Scenario finished",
                   "record": "Recording", "screenshot": "Screenshot", "report": "PDF report", "replay": "Replay",
                   "error": "Error", "session_start": "Session started"}.get(k, k)
            e = new("system", ev, text=txt, outcome=ev.get("text", "") or ev.get("detail", ""), ok=(False if k in ("error", "stop") else None))
            if k == "stop" and cur is not None and not cur["outcome"]:
                cur["outcome"], cur["ok"] = "stopped by STOP NOW", False          # the run never reached run_done
        elif cur is None:
            continue
        elif k == "understood":
            cur["by"], cur["echo"] = ev.get("by", ""), ev.get("echo", "")
            if ev.get("errors"):
                cur["notes"] += [str(x) for x in ev["errors"]]
                cur["ok"] = False
                cur["outcome"] = "not understood"
            if ev.get("say"):
                cur["outcome"] = cur["outcome"] or ev["say"]
        elif k == "proposal":
            cur["proposal"] = list(ev.get("rows", []))
            cur["by"] = cur["by"] or ev.get("by", "")
            cur["decision"] = "asked"
        elif k == "confirm":
            kept, total = ev.get("kept"), ev.get("total")
            cur["decision"] = "Yes (automatic)" if ev.get("auto") else "Yes"
            if kept is not None and total is not None and kept != total:
                cur["decision"] += ", %d of %d steps kept" % (kept, total)
        elif k == "cancel":
            cur["decision"] = "No - cancelled"
            cur["outcome"] = ev.get("reason", "cancelled") or "cancelled"
            cur["ok"] = None
        elif k == "run_start":
            if not cur["decision"]:
                cur["decision"] = "not asked (plain command)"
            cur["tasks"] = []
            cur["_t_run"] = ev.get("dt", 0.0)
            if not cur["echo"]:
                cur["echo"] = "; ".join(ev.get("tasks", []))
        elif k == "task":
            cur["tasks"].append({"idx": ev.get("idx"), "text": ev.get("text", ""), "outcome": ev.get("outcome", ""),
                                 "detail": ev.get("detail", ""), "place_err_mm": ev.get("place_err_mm"),
                                 "cycle_s": ev.get("cycle_s")})
        elif k == "run_done":
            cur["ok"] = bool(ev.get("ok"))
            cur["outcome"] = "%d of %d steps worked" % (ev.get("n_ok", 0), ev.get("n_total", 0))
            cur["dur_s"] = ev.get("dt_s")
        elif k == "error":
            cur["notes"].append(str(ev.get("text", "")))
    for e in entries:
        e.pop("_t_run", None)
        if e["kind"] == "command" and not e["outcome"]:
            e["outcome"] = "no result (cancelled or still waiting)" if e["decision"] in ("asked", "No - cancelled", "") else "no result"
    return entries


def replay_items(events):
    """events -> what to feed back through the normal flow: [{type: 'run', text, tasks: [task dict]} | {type: 'ask', text}].
    Runs started by auto-catch / retry are left out (auto mode re-creates them, a retry is not a new command)."""
    out = []
    for ev in events:
        if ev.get("kind") == "run_start" and ev.get("source") not in ("auto", "retry") and ev.get("tasks_data"):
            out.append({"type": "run", "text": ev.get("text", ""), "tasks": ev["tasks_data"], "source": ev.get("source", "text")})
        elif ev.get("kind") == "question" and ev.get("text"):
            out.append({"type": "ask", "text": ev["text"]})
    return out


# ---------------------------------------------------------------------------------------------- session files
def session_path(stamp=None, folder=SESSION_DIR):
    stamp = stamp or datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    return os.path.join(folder, "%s.json" % stamp)


def save_session(path, log, records=(), catches=(), stats=None, scene0=None):
    """Atomic JSON write -> path (None on a disk error)."""
    doc = {"version": VERSION, "app": "XarmAI simulation (SIMULATION ONLY)", "started": log.started,
           "saved": datetime.datetime.now().isoformat(timespec="seconds"), "scene0": clean(scene0 if scene0 is not None else log.scene0),
           "commands": replay_items(log.events), "events": log.events, "records": clean(list(records)),
           "catches": clean(list(catches)), "stats": clean(stats or {})}
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(doc, f, indent=1)
        os.replace(tmp, path)
        return path
    except OSError:
        return None


def load_session(path):
    """-> session dict; raises ValueError for a file that is not a session."""
    try:
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError) as e:
        raise ValueError("cannot read session file: %s" % e)
    if not isinstance(d, dict) or not isinstance(d.get("events"), list) or not isinstance(d.get("commands"), list):
        raise ValueError("not a session file")
    d.setdefault("records", [])
    d.setdefault("catches", [])
    d.setdefault("stats", {})
    return d


def list_sessions(folder=SESSION_DIR):
    """Newest first: [(path, label)]."""
    try:
        names = sorted((n for n in os.listdir(folder) if n.endswith(".json")), reverse=True)
    except OSError:
        return []
    out = []
    for n in names:
        p = os.path.join(folder, n)
        try:
            d = load_session(p)
            out.append((p, "%s  (%d commands)" % (n[:-5], len(d["commands"]))))
        except ValueError:
            continue
    return out
