"""Plain-words explanation of a failed task (rule based, no PyBullet).  SIMULATION ONLY.

    e = explain("NO_FEASIBLE", "no feasible grasp (OUT_OF_WORKSPACE)", cube="red")
    e.summary   "I could not find a safe way to pick up the red cube."
    e.reason    "It is outside the area the arm can pick from."
    e.fix       "Move the cube into the pick zone, then try again."
    e.text()    all three in one paragraph

Input = the task record fields `outcome` and `detail` written by sim/task_runner.py / sim/belt_task.py.
"""
import re
from dataclasses import dataclass

# candidate_evaluator rejection reasons -> words (reason, advice)
REASONS = {
    "OUT_OF_WORKSPACE": ("it is outside the area the arm can pick from", "move the cube into the pick zone"),
    "NO_IK": ("the arm cannot reach that position", "move the cube closer to the robot"),
    "JOINT_LIMIT": ("a joint of the arm would go past its limit", "move the cube or turn it a little"),
    "NEIGHBOR_COLLISION": ("the fingers would hit a cube next to it", "move the cubes at least 11 cm apart"),
    "COLLISION": ("the arm would hit the table or another object", "move the cube away from the edge"),
    "GRIPPER_WIDTH": ("the cube does not fit between the open fingers", "turn the cube a little"),
}


@dataclass
class Explanation:
    summary: str
    reason: str = ""
    fix: str = ""
    retry_helps: bool = True            # False: the same try would fail again until something changes

    def text(self) -> str:
        return " ".join(s for s in (self.summary, self.reason, self.fix) if s)


def _cap(s: str) -> str:
    return s[:1].upper() + s[1:] if s else s


def _reasons(detail: str):
    found = [k for k in REASONS if k in detail]
    if not found:
        return "", ""
    why = REASONS[found[0]]
    return "Reason: %s." % why[0], "%s, then try again." % _cap(why[1])


def explain(outcome: str, detail: str = "", cube: str = "") -> Explanation:
    oc, d = (outcome or "").upper(), (detail or "").strip()
    the = ("the %s cube" % cube) if cube else "the cube"
    if oc == "SUCCESS":
        return Explanation("Nothing failed. That step worked.", retry_helps=False)
    if oc == "STOPPED":
        return Explanation("You pressed STOP NOW, so the arm stopped.", "", "Press Retry when you are ready.")
    if oc == "SKIPPED":
        return Explanation("I skipped this step.", "An earlier step for the same cube failed.", "Fix the first failure, then retry.")
    if oc == "PERCEPTION_FAIL":
        m = re.search(r"seen \(valid\) in (\d+) of (\d+) frames", d)
        if m:
            return Explanation("The camera lost %s while it moved." % the,
                               "It saw the cube clearly in only %s of the %s pictures I need." % (m.group(1), m.group(2)),
                               "Slow the belt down, or feed the cube again.")
        return Explanation("The camera could not see %s." % the,
                           "No tag was found and I have no earlier position for it.",
                           "Put the cube on the table inside the camera view, tags facing up, then try again.")
    if oc == "NO_FEASIBLE":
        reason, fix = _reasons(d)
        if "no candidate can place" in d:
            r2, f2 = _reasons(d)
            return Explanation("I can pick up %s but not put it down there." % the,
                               r2 or "The arm cannot reach the target spot.",
                               f2 or "Choose another zone, or move the cubes apart.")
        return Explanation("I could not find a safe way to pick up %s." % the, reason or "No grasp was reachable.",
                           fix or "Move the cube and try again.")
    if oc == "MISSED":
        if "end stop" in d or "beyond" in d or "window" in d:
            return Explanation("The arm was too late for %s on the belt." % the,
                               "The cube would pass the catch window before the gripper closed.",
                               "Slow the belt down, or feed the cube from further back.")
        return Explanation("The arm could not reach %s in time." % the, "The planned catch was impossible at this belt speed.",
                           "Slow the belt down and try again.")
    if oc == "GRASP_MISS":
        return Explanation("The fingers closed beside %s." % the, "It moved on the belt while the gripper closed.",
                           "Slow the belt down and try again.")
    if oc == "PLACE_FAIL":
        return Explanation("I picked up %s but it did not land well." % the,
                           "It ended too far from the target, or fell over.",
                           "Check the zone is free, then retry.")
    if oc == "PRECONDITION_FAIL" or oc == "ERROR":
        return _precondition(d, the)
    return Explanation("That step did not work (%s)." % (oc.lower().replace("_", " ") or "unknown"), d[:120], "Look at Details > Log, then retry.")


def _precondition(d: str, the: str) -> Explanation:
    dl = d.lower()
    if "not in the scene" in dl:
        return Explanation("%s is not in the scene." % _cap(the), "I cannot pick up a cube that is not there.",
                           "Tick 'in scene' for it, or press Reset all cubes.")
    if "on top: it cannot be picked" in dl or "has " in dl and " on top" in dl:
        return Explanation("Something is stacked on top.", d[:100], "Move the top cube first.", retry_helps=False)
    if "zone" in dl and "full" in dl:
        return Explanation("That zone is full.", "There is no free slot left in it.", "Pick another zone, or clear it first.", retry_helps=False)
    if "stack would be" in dl:
        return Explanation("That stack would be too tall.", "The most I can stack is 3 cubes.", "Stack fewer cubes.", retry_helps=False)
    if "no cube on the conveyor" in dl:
        return Explanation("There is no cube on the belt.", "", "Feed one first: 'feed the red cube'.")
    if "no free cube to feed" in dl:
        return Explanation("Every cube is already on the belt or in a stack.", "", "Catch or reset a cube first.", retry_helps=False)
    if "start of the belt is busy" in dl:
        return Explanation("The start of the belt is busy.", "Another cube is still there.", "Wait until it moves on, then retry.")
    if "not seen and no recorded pose" in dl:
        return Explanation("The camera could not see a cube I need.", "", "Put it inside the camera view and try again.")
    if "itself" in dl:
        return Explanation("A cube cannot be stacked on itself.", "", "Name two different cubes.", retry_helps=False)
    return Explanation("I could not start that step.", d[:140], "Fix that, then retry.")
