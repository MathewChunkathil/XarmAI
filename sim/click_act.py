"""Click to act: hit-testing, cube menu, task building (pure Python, no GUI / PyBullet imports).  SIMULATION ONLY.

    c = hit_map(view, {n: (x, y, z)}, u, v, edge)            # scene-map click -> cube number or None
    px = project_cubes(K, T_world_cam, {n: (x, y, z)}, W, H, shown_w, shown_h)      # cube -> pixel in the shown camera image
    c = hit_cam(px, u, v, radius_px)                         # camera click -> cube number or None
    items = menu_items(n, names, in_scene, zone_numbers, where, belt_present)       # what the popup menu offers
    tasks, text = build_tasks(items[0], n, names)            # the SAME Task list the typed command would give

The menu choice goes through the same confirm flow as a typed command (plan card + ghost arm), and through the same safety
box check. Disabled items stay in the menu with the reason written next to them (never colour only).
"""
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from sim.commands import Task

MIN_HIT_PX = 16.0                      # a click within this many pixels of a cube centre always counts (>= 32 px target)


@dataclass
class MenuItem:
    label: str                          # shown on the button: "Place in zone 2"
    kind: str                           # "place" | "stack" | "feed" | "back"
    arg: Optional[int] = None           # zone number (place) / cube number (stack)
    enabled: bool = True
    why: str = ""                       # when disabled: the reason, shown next to the label

    def shown(self):
        return self.label if self.enabled else "%s  (%s)" % (self.label, self.why)


# ------------------------------------------------------------------------------------------------ hit tests
def hit_map(view, cubes, u, v, edge, min_px=MIN_HIT_PX):
    """cubes {n: (x, y, z)} in world metres. Returns the cube under pixel (u, v) of the scene map, or None.
    A cube counts when the click is within max(min_px, 0.62 x edge on the map) of its centre; when several overlap
    (a stack), the highest one wins, then the nearest."""
    best = None
    r_cube = 0.62 * edge * view.s
    r = max(min_px, r_cube)
    for n, (x, y, z) in cubes.items():
        cu, cv = view.to_px(x, y)
        d = math.hypot(u - cu, v - cv)
        if d <= r:
            key = (-round(z, 3), d)
            if best is None or key < best[0]:
                best = (key, n)
    return None if best is None else best[1]


def project_point(K, T_world_cam, p):
    """World point -> (u, v, depth) in camera pixels (pinhole, no distortion), or None when behind the camera."""
    import numpy as np
    pw = np.array([p[0], p[1], p[2], 1.0])
    pc = np.linalg.inv(T_world_cam) @ pw
    if pc[2] <= 1e-6:
        return None
    return (float(K[0][0] * pc[0] / pc[2] + K[0][2]), float(K[1][1] * pc[1] / pc[2] + K[1][2]), float(pc[2]))


def project_cubes(K, T_world_cam, cubes, W, H, shown_w, shown_h, edge=0.025):
    """cubes {n: (x, y, z)} -> {n: (u, v, radius_px, depth)} in the SHOWN camera image (shown_w x shown_h pixels; the camera
    frame is W x H). Cubes outside the frame are left out."""
    out = {}
    sx, sy = shown_w / float(W), shown_h / float(H)
    for n, p in cubes.items():
        q = project_point(K, T_world_cam, p)
        if q is None:
            continue
        u, v, d = q
        if not (0 <= u <= W and 0 <= v <= H):
            continue
        rad = 0.62 * edge * K[0][0] / d * sx                 # half the cube's apparent diagonal
        out[n] = (u * sx, v * sy, rad, d)
    return out


def hit_cam(px, u, v, min_px=MIN_HIT_PX):
    """px = project_cubes(...). Cube whose image is under shown-image pixel (u, v): within max(min_px, apparent size) of the
    centre. Several: the one nearest to the camera, then the nearest on screen."""
    best = None
    for n, (cu, cv, rad, depth) in px.items():
        d = math.hypot(u - cu, v - cv)
        if d <= max(min_px, rad):
            key = (round(depth, 3), d)
            if best is None or key < best[0]:
                best = (key, n)
    return None if best is None else best[1]


# ------------------------------------------------------------------------------------------------ menu
def _cube(names, n):
    return names.get(n, "cube %d" % n).title()


def menu_title(n, names, where=None):
    return "%s cube (cube %d)%s" % (_cube(names, n), n, (" - " + where) if where else "")


def menu_items(n, names, in_scene, zone_numbers, where=None, belt_present=True):
    """Menu entries for cube n. where {cube: plain-words place} (ui_scene.where) lets the menu say 'already there' instead of
    offering a pointless move. Stack targets are the OTHER cubes in the scene only."""
    where = where or {}
    mine = where.get(n) or ""
    items: List[MenuItem] = []
    for z in zone_numbers:
        here = mine == "in zone %d" % z
        items.append(MenuItem("Place in zone %d" % z, "place", z, not here, "already there"))
    for o in sorted(in_scene):
        if o == n:
            continue
        on_it = mine == "on the %s cube" % names.get(o, "?")
        under_me = (where.get(o) or "") == "on the %s cube" % names.get(n, "?")
        why = "already on it" if on_it else ("it is on top of this cube" if under_me else "")
        items.append(MenuItem("Stack on %s" % _cube(names, o), "stack", o, not why, why))
    if belt_present:
        on_belt = mine == "on the belt"
        items.append(MenuItem("Feed to belt", "feed", None, not on_belt, "already on the belt"))
    items.append(MenuItem("Back to start", "back", None, True))
    return items


def build_tasks(item: MenuItem, n: int, names: Dict[int, str]) -> Tuple[List[Task], str]:
    """Menu item -> (Task list, the chat text). The tasks are exactly what the typed command would give."""
    c = "the %s cube" % names.get(n, "cube %d" % n)
    if item.kind == "place":
        text = "put %s in zone %d" % (c, item.arg)
        return [Task("place", cube=n, zone=item.arg, text=text)], text
    if item.kind == "stack":
        text = "stack %s on the %s cube" % (c, names.get(item.arg, "cube %d" % item.arg))
        return [Task("stack", cube=n, onto=item.arg, text=text)], text
    if item.kind == "feed":
        text = "feed %s onto the conveyor" % c
        return [Task("feed", cube=n, text=text)], text
    text = "put %s back to its start spot" % c
    return [Task("reset", cube=n, text=text)], text
