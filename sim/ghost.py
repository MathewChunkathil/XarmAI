"""Ghost preview: a see-through arm plays the planned motion BEFORE the user says yes.  SIMULATION ONLY.

    prev = plan_preview(runner, tasks)            # fast waypoint plan (no camera, no physics): grasp / place IK per task
    ghost = GhostArm(world)                       # second URDF body in the visible 3D world: alpha 0.35, collision OFF
    q, g, xy = prev.pose_at(t)                    # joint angles / gripper / TCP xy (map hint) at time t of the loop
    ghost.set(q, g)

Safety design: the ghost has no collision (filter group/mask 0), is never stepped as a dynamic body, lives only in the
visible world (the hidden camera world never sees it) and is removed on yes / no, so it cannot touch the real arm or cubes.
The plan is APPROXIMATE (joint-space legs between the real grasp / place waypoints, true cube poses at preview time, later
steps use the cube poses the earlier steps would leave): the real run looks again with the camera and re-plans.
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

from sim import commands as cmd
from sim import explain as ex

ALPHA = 0.35
TINT = (60 / 255, 220 / 255, 1.0)                       # = ui_theme NORMAL["ghost"]
PREVIEW_ACTIONS = ("place", "stack", "moveto", "home")          # tasks the arm moves for and that can be previewed
JOINT_SPEED = 1.6                                               # rad/s of the preview legs (not the real limits: a preview)
MIN_LEG_S, GRIP_LEG_S, PAUSE_S = 0.35, 0.4, 1.2


def needs_preview(tasks) -> bool:
    return any(t.action in PREVIEW_ACTIONS for t in tasks)


@dataclass
class Wp:
    q: List[float]
    g: float
    label: str = ""


@dataclass
class Preview:
    wps: List[Wp] = field(default_factory=list)
    xy: List[Tuple[float, float]] = field(default_factory=list)          # TCP xy of every waypoint (scene map hint)
    marks: List[dict] = field(default_factory=list)                      # per planned task: {"i", "cube", "pick": (x, y)|None, "place": (x, y)}
    warnings: List[str] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)
    status: List[str] = field(default_factory=list)                      # per task: "ok" | "warn" | "none" (no preview for this kind)
    times: List[float] = field(default_factory=list)                     # arrival time of every waypoint

    @property
    def ok(self) -> bool:
        return len(self.wps) >= 2

    @property
    def duration(self) -> float:
        return (self.times[-1] if self.times else 0.0) + PAUSE_S

    def _finish(self):
        t, self.times = 0.0, [0.0]
        for a, b in zip(self.wps[:-1], self.wps[1:]):
            dq = float(np.max(np.abs(np.array(b.q) - np.array(a.q))))
            t += max(MIN_LEG_S, dq / JOINT_SPEED) if dq > 1e-6 else (GRIP_LEG_S if abs(b.g - a.g) > 1e-6 else 0.05)
            self.times.append(t)

    def pose_at(self, t: float):
        """t seconds into the loop -> (q5, gripper angle, (x, y) of the TCP). Holds the last pose for PAUSE_S, then wraps."""
        if not self.ok:
            return None
        T = self.duration
        t = t % T if T > 0 else 0.0
        if t >= self.times[-1]:
            w = self.wps[-1]
            return list(w.q), w.g, self.xy[-1]
        i = max(0, int(np.searchsorted(self.times, t, side="right")) - 1)
        i = min(i, len(self.wps) - 2)
        t0, t1 = self.times[i], self.times[i + 1]
        u = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
        s = u * u * (3 - 2 * u)                              # smoothstep
        a, b = self.wps[i], self.wps[i + 1]
        q = [float(x + s * (y - x)) for x, y in zip(a.q, b.q)]
        g = float(a.g + s * (b.g - a.g))
        xy = (self.xy[i][0] + s * (self.xy[i + 1][0] - self.xy[i][0]), self.xy[i][1] + s * (self.xy[i + 1][1] - self.xy[i][1]))
        return q, g, xy


# ------------------------------------------------------------------------------------------------ planning
def _ests(vp):
    return {n: dict(v, ids=[], valid=0, T_cc=None) for n, v in vp.items()}


def plan_preview(R, tasks, pump=None, numbers=None) -> Preview:
    """Waypoint plan for the arm moves of `tasks` (see module doc). Never raises for a bad task: it becomes a warning.
    numbers: the step number each task has on the plan card (default 1..n), used in warnings and map marks."""
    from candidate_evaluator import evaluate, generate, rank
    from candidate_evaluator.generate import pose_to_matrix
    from sim.task_runner import M, T_of, rz
    P, w, edge = R.P, R.w, R.edge
    names = R.names
    pv = Preview()
    q_now, g_now = list(w.arm_q()), float(w.p.getJointState(w.robot, w.grip_j[0])[0])
    close = float(P.close_ang) if getattr(P, "close_ang", None) is not None else 0.5
    pv.wps.append(Wp(q_now, g_now, "start"))
    vp = {}
    for n in w.cubes:                                         # virtual cube poses: where each cube would be after the earlier steps
        T = w.cube_pose_true(n)
        vp[n] = {"x": float(T[0, 3]), "y": float(T[1, 3]), "z": float(T[2, 3]), "yaw": float(np.arctan2(T[1, 0], T[0, 0]))}
    cur_q, cur_g = list(q_now), g_now

    def add(q, g, label):
        nonlocal cur_q, cur_g
        pv.wps.append(Wp([float(v) for v in q], float(g), label))
        cur_q, cur_g = list(q), g

    for k_, t in enumerate(tasks):
        i = numbers[k_] if numbers else k_ + 1
        if pump:
            pump()
        if t.action == "home":
            add(P.q_park, 0.0, "home")
            pv.status.append("ok")
            continue
        if t.action not in ("place", "stack", "moveto"):
            pv.status.append("none")
            if t.action in ("pick_belt", "catch_all"):
                pv.notes.append("Step %d (conveyor catch): no preview, its timing depends on the belt." % i)
            continue
        A = t.cube
        if A not in vp:
            pv.warnings.append("Step %d: the %s cube is not in the scene." % (i, names.get(A, A)))
            pv.status.append("warn")
            continue
        ests = _ests(vp)
        a = vp[A]
        # ---- target
        try:
            if t.action == "moveto":
                px, py, pyaw = t.pose
                tgt = {"x": px, "y": py, "z": R.table_z + edge / 2 + 0.002, "yaw": pyaw}
                tz_rest = R.table_z + edge / 2
            elif t.action == "place":
                sx, sy, zone = R.pick_slot(t.zone, A, ests)
                tgt = {"x": sx, "y": sy, "z": R.table_z + edge / 2 + 0.002, "yaw": zone["target"]["yaw_rad"]}
                tz_rest = R.table_z + edge / 2
            else:
                b = vp.get(t.onto)
                if b is None:
                    raise ValueError("the %s cube (stack target) is not in the scene" % names.get(t.onto, t.onto))
                lvl = R.level_of(b["z"])
                if lvl + 1 > M["max_level"]:
                    raise ValueError("that stack would be too tall")
                zb = R.table_z + edge / 2 + lvl * edge
                tgt = {"x": b["x"], "y": b["y"], "z": zb + edge + R.gap, "yaw": b["yaw"]}
                tz_rest = zb + edge
        except Exception as e:                                 # noqa: BLE001  (TaskError, ValueError)
            pv.warnings.append("Step %d: %s." % (i, str(e).rstrip(".")))
            pv.status.append("warn")
            continue
        # ---- grasp candidates (same generator / IK / ranking as the real run)
        obs_pick = R.obstacles(ests, {A}, a["z"])
        cands = generate((a["x"], a["y"], a["z"], a["yaw"]), P.cfg["gripper"], P.cfg["planning"], P.ws, "pv%02d" % i, edge,
                         obstacles=obs_pick, extra_boxes=R.zone_boxes)
        evaluate(cands, P.ik, P.q_ready)
        res = rank(cands, P.cfg["ranking"])
        if not res.ranked or res.selected_id is None:
            why = sorted({c.rejection_reason for c in cands if c.rejection_reason})
            e = ex.explain("NO_FEASIBLE", "no feasible grasp (%s)" % ", ".join(why), cube=names.get(A, ""))
            pv.warnings.append("Step %d: %s %s" % (i, e.summary, e.reason))
            pv.status.append("warn")
            continue
        T_est = T_of(rz(a["yaw"]), [a["x"], a["y"], a["z"]])
        obs_place = R.obstacles(ests, {A}, tgt["z"])
        order = [c for c in res.ranked if c.candidate_id == res.selected_id] + [c for c in res.ranked if c.candidate_id != res.selected_id]
        chosen, plan, fails = None, None, {}
        for c in order:
            pl, why = R.plan_place(c, T_est, a["yaw"], tgt, obs_place)
            if pl is not None:
                chosen, plan = c, pl
                break
            fails[why] = fails.get(why, 0) + 1
        if chosen is None:
            e = ex.explain("NO_FEASIBLE", "no candidate can place: " + ", ".join("%s x%d" % kv for kv in fails.items()), cube=names.get(A, ""))
            pv.warnings.append("Step %d: %s %s" % (i, e.summary, e.reason))
            pv.status.append("warn")
            continue
        c = chosen
        add(P.q_ready, 0.0, "ready")
        add(c.q_pregrasp, 0.0, "above cube")
        add(c.q_grasp, 0.0, "down")
        add(c.q_grasp, close, "grip")
        add(c.q_lift, close, "lift")
        add(plan["q_pre"], close, "above target")
        add(plan["q_place"], close, "down")
        add(plan["q_place"], 0.0, "release")
        add(plan["q_pre"], 0.0, "up")
        add(P.q_ready, 0.0, "ready")
        pv.marks.append({"i": i, "cube": A, "pick": (a["x"], a["y"]), "place": (float(plan["T_place"][0, 3]), float(plan["T_place"][1, 3]))})
        vp[A] = {"x": tgt["x"], "y": tgt["y"], "z": tz_rest, "yaw": tgt["yaw"]}
        pv.status.append("ok")
    if pv.ok:
        add(P.q_park, 0.0, "park")
    pv.xy = [(float(P.aux.fk_tcp(wp.q)[0, 3]), float(P.aux.fk_tcp(wp.q)[1, 3])) for wp in pv.wps]
    pv._finish()
    return pv


# ------------------------------------------------------------------------------------------------ ghost body
class GhostArm:
    """A transparent second copy of the arm in the VISIBLE world. Collision off, no dynamics, removed with remove()."""

    def __init__(self, world, alpha=ALPHA, tint=TINT):
        from sim.pyb_world import URDF
        self.w, p = world, world.p
        self.body = p.loadURDF(URDF, [0, 0, world.table_top_z], useFixedBase=True)
        self.arm_j, self.grip_j = world.arm_j, world.grip_j
        for link in range(-1, p.getNumJoints(self.body)):
            p.setCollisionFilterGroupMask(self.body, link, 0, 0)
            p.changeVisualShape(self.body, link, rgbaColor=[tint[0], tint[1], tint[2], alpha])
        self.alive = True
        self.set(world.arm_q(), 0.0)

    def set(self, q5, grip=0.0):
        if not self.alive:
            return
        p = self.w.p
        for j, q in zip(self.arm_j, q5):                                # reset + hold (position motor), like SimWorld.set_arm:
            p.resetJointState(self.body, j, float(q))                   # the physics step then cannot make the ghost sag
            p.setJointMotorControl2(self.body, j, 2, float(q), force=500)       # 2 = POSITION_CONTROL
        for j in self.grip_j:
            p.resetJointState(self.body, j, float(grip))
            p.setJointMotorControl2(self.body, j, 2, float(grip), force=50)

    def remove(self):
        if self.alive:
            self.alive = False
            try:
                self.w.p.removeBody(self.body)
            except Exception:                                           # noqa: BLE001  (window closed)
                pass
