"""Questions with no motion: where / what is on the belt / what can you do / why did it fail / undo.  SIMULATION ONLY.

Rule based (no LLM, no PyBullet). The app calls classify() BEFORE the command parser, so a question never moves the arm:

    it = classify("where is the red cube?", names)      -> Intent("where", cube=1)
    answer(it, snap)                                    -> "The red cube is in zone 2 (x 320, y -290 mm)."

snap (built by the app, plain data):
    {"names": {1: "red", ...},
     "where": {1: "in zone 2" | None (not in scene), ...},      # place words, see ui_scene.where()
     "xy_mm": {1: (x, y), ...},
     "belt": {"present": bool, "running": bool, "speed_cm_s": float, "cubes": [1, ...]}}
"explain" and "undo" are handled by the app (they need the last error / the undo stack): answer() only covers the rest.
"""
import re
from dataclasses import dataclass
from typing import Dict, List, Optional

from sim import commands as cm

HELP_TEXT = ("I can move cubes to zone 1-3 ('put red in zone 2'), stack them ('stack red on blue'), reset them, "
             "and go home. I can run the conveyor, feed cubes onto it and catch them from it ('start the belt', "
             "'catch everything from the belt into zone 3'). "
             "Ask me where a cube is, what is on the belt, or why something failed. Say 'undo' to move the last cube back.")

_UNDO = {"undo", "undo that", "undo it", "undo this", "undo the last move", "undo the last one", "undo the last task",
         "undo the last step", "undo the last action", "undo last move", "undo last task", "undo last", "undo last step",
         "undo the move", "take that back", "take it back", "revert", "revert that", "revert it", "revert the last move",
         "put it back", "put that back", "move it back", "move that back", "put it back where it was",
         "put that back where it was", "go back one step", "step back", "one step back"}
_EXPLAIN = (r"\bwhy\b.*\b(fail|failed|failing|wrong|work|worked|stop|stopped|miss|missed|error)\b",
            r"\bwhat\b.*\b(went wrong|happened|was the (error|problem|issue)|is the (error|problem|issue))\b",
            r"\bexplain\b.*\b(error|failure|problem|that|it)\b",
            r"\bwhat\b.*\bwrong\b", r"\bwhy did (it|that|you)\b")
_HELP = (r"^(please )?(help|help me|show help|help please)$", r"\bwhat (can|could|do) you (do|know)\b",
         r"\bwhat are you (able|capable)\b", r"\bwhat (are )?(your|the) (commands|abilities|options|skills)\b",
         r"\bhow (do|does|can) (i|we) (use|control|talk)\b", r"\bhow does (this|it) work\b", r"^what can i (say|do|ask)\b",
         r"^what (should|do) i (say|do|ask)\b")
_QWORDS = {"where", "what", "which", "is", "are", "how", "any", "does", "do", "whats", "show", "list", "tell", "find", "locate", "can"}


def _norm(text: str) -> str:
    t = (text or "").lower().replace("’", "'")
    t = re.sub(r"'s\b", " is", t)
    t = re.sub(r"[^a-z0-9 ]", " ", t)
    return re.sub(r"\s+", " ", t).strip()


@dataclass
class Intent:
    kind: str                       # where | belt | beltstate | scene | help | explain | undo
    cube: Optional[int] = None      # where: None = every cube


def _cubes_in(toks: List[str], names: Dict[int, str]) -> List[int]:
    """Cube numbers named in the tokens (colour words incl. the parser's mishearings, 'cube 2', 'second cube')."""
    out: List[int] = []
    byname = {nm.lower(): n for n, nm in names.items()}
    for i, t in enumerate(toks):
        n = byname.get(t) or (cm.COLOR_ALIASES.get(t) if t not in cm.AMBIGUOUS_COLORS else None)
        if n is None and t in cm.CUBE_WORDS and i + 1 < len(toks) and toks[i + 1] in ("1", "2", "3", "one", "two", "three"):
            n = cm.NUM_WORDS[toks[i + 1]]
        if n is None and t in cm.ORDINALS and i + 1 < len(toks) and toks[i + 1] in cm.CUBE_WORDS:
            n = cm.ORDINALS[t]
        if n is not None and n in names and n not in out:
            out.append(n)
    return out


def classify(text: str, names: Optional[Dict[int, str]] = None) -> Optional[Intent]:
    """Question / meta request -> Intent, or None when it is a normal command."""
    names = names or cm.DEFAULT_CUBES
    t = _norm(text)
    if not t:
        return None
    t = re.sub(r"^(please|hey robot|robot|ok|okay|hey)\s+", "", t)
    t = re.sub(r"\s+please$", "", t)
    if t in _UNDO:
        return Intent("undo")
    toks = t.split()
    if len(toks) > 14:
        return None
    if any(re.search(p, t) for p in _EXPLAIN):
        return Intent("explain")
    if any(re.search(p, t) for p in _HELP):
        if not re.search(r"\b(zone|stack|place|put|move)\b", t.replace("what can you do", "")):
            return Intent("help")
    first = toks[0]
    cubes = _cubes_in(toks, names)
    belt = any(w in cm.BELT_WORDS for w in toks)
    if first not in _QWORDS and not t.startswith("is there"):
        return None
    if re.search(r"\b(set|change|make|adjust|turn|switch|start|stop|feed|pick|catch|grab|place|put|stack)\b", t) and first not in ("what", "which", "where"):
        return None
    if belt:
        if re.search(r"\b(speed|fast|slow|running|moving|on|off|stopped|working|going)\b", t) and re.search(
                r"\b(is the (conveyor|conveyer|belt|convoyer)|how fast|speed|belt (speed|running|on))\b", t) and "on the" not in t:
            return Intent("beltstate")
        if re.search(r"\b(on|riding|in|carrying|moving|there)\b", t) or first in ("what", "which", "any"):
            return Intent("belt")
        return Intent("beltstate")
    if first == "where" or re.match(r"^(find|locate|show) ", t) and cubes:
        if cubes:
            return Intent("where", cubes[0])
        if re.search(r"\b(cubes|blocks|everything|all|they|them)\b", t):
            return Intent("where")
        return None
    if re.search(r"\b(which|what|how many|list|show|any)\b.*\b(cubes|blocks)\b.*\b(scene|table|there|here|see|have|available|present|workspace)\b", t) \
            or re.search(r"\bwhat (do you|can you) see\b", t) or re.search(r"\bwhat is (in the scene|on the table)\b", t) \
            or re.search(r"\b(list|show) (the |all )?(cubes|blocks)\b", t) or re.search(r"\bhow many (cubes|blocks)\b", t) \
            or re.search(r"\bwhich (cubes|blocks) are\b", t):
        return Intent("scene")
    return None


def _join(words: List[str]) -> str:
    if not words:
        return ""
    if len(words) == 1:
        return words[0]
    return ", ".join(words[:-1]) + " and " + words[-1]


def answer(it: Intent, snap: dict) -> str:
    """Plain-words answer for where / belt / beltstate / scene / help."""
    names = snap["names"]
    where = snap.get("where", {})
    xy = snap.get("xy_mm", {})
    belt = snap.get("belt") or {"present": False}

    def nm(n):
        return "the %s cube" % names.get(n, "cube %s" % n)
    if it.kind == "help":
        return HELP_TEXT
    if it.kind == "where":
        if it.cube is not None:
            w = where.get(it.cube)
            if w is None:
                return "%s is not in the scene." % nm(it.cube).capitalize()
            x, y = xy.get(it.cube, (None, None))
            pos = " (x %.0f, y %.0f mm)" % (x, y) if x is not None else ""
            return "%s is %s%s." % (nm(it.cube).capitalize(), w, pos)
        lines = []
        for n in sorted(names):
            w = where.get(n)
            lines.append("%s: %s" % (names[n].capitalize(), w if w else "not in the scene"))
        return "; ".join(lines) + "."
    if it.kind == "scene":
        here = [names[n] for n in sorted(names) if where.get(n)]
        if not here:
            return "No cubes are in the scene."
        gone = [names[n] for n in sorted(names) if not where.get(n)]
        s = "%s %s in the scene." % (_join([h.capitalize() for h in here]), "is" if len(here) == 1 else "are")
        return s + ((" Not in the scene: %s." % _join(gone)) if gone else "")
    if it.kind == "belt":
        if not belt.get("present"):
            return "There is no conveyor in this scene."
        on = [names[n] for n in belt.get("cubes", [])]
        if not on:
            return "Nothing is on the belt. Say 'feed the red cube' to put one on it."
        return "The %s cube%s %s on the belt." % (_join(on), "" if len(on) == 1 else "s", "is" if len(on) == 1 else "are")
    if it.kind == "beltstate":
        if not belt.get("present"):
            return "There is no conveyor in this scene."
        return ("The belt is running at %.1f cm/s." % belt["speed_cm_s"]) if belt.get("running") else "The belt is stopped."
    return ""
