"""Top-view scene map: geometry (pure) + Dear PyGui painter.  SIMULATION ONLY.

Top view, robot base at the bottom centre, +x up (away from the robot), +y to the LEFT (like looking down at the table from
behind the robot). MapView converts world metres <-> map pixels; where() names the place a cube is in; ScenePainter draws
the static scene (pick zone, 3 place zones, belt, robot base) once per layout and the cubes + gripper each time they move.
"""
import math

X_RNG = (-0.05, 0.68)           # world x shown (vertical axis, up = +x)
Y_RNG = (-0.42, 0.56)           # world y shown (horizontal axis, left = +y); the arm parks at y ~ 0.5
ASPECT = (Y_RNG[1] - Y_RNG[0]) / (X_RNG[1] - X_RNG[0])      # width / height of the map


class MapView:
    def __init__(self, w, h):
        self.w, self.h = float(w), float(h)
        self.s = min(self.w / (Y_RNG[1] - Y_RNG[0]), self.h / (X_RNG[1] - X_RNG[0]))      # px per metre
        self.ox = 0.5 * (self.w - self.s * (Y_RNG[1] - Y_RNG[0]))
        self.oy = 0.5 * (self.h - self.s * (X_RNG[1] - X_RNG[0]))

    def to_px(self, x, y):
        return (self.ox + (Y_RNG[1] - y) * self.s, self.oy + (X_RNG[1] - x) * self.s)

    def to_world(self, u, v):
        return (X_RNG[1] - (v - self.oy) / self.s, Y_RNG[1] - (u - self.ox) / self.s)

    def box_px(self, x_rng, y_rng):
        """World box -> (u0, v0, u1, v1) with u0 < u1, v0 < v1."""
        (u0, v1), (u1, v0) = self.to_px(x_rng[0], y_rng[1]), self.to_px(x_rng[1], y_rng[0])
        return (u0, v0, u1, v1)

    def square_px(self, x, y, yaw, edge):
        """Corner pixels of a cube footprint (edge metres, yaw rad)."""
        c, s = math.cos(yaw), math.sin(yaw)
        h = edge / 2.0
        return [self.to_px(x + c * a - s * b, y + s * a + c * b) for a, b in ((-h, -h), (h, -h), (h, h), (-h, h))]


def where(x, y, z, edge, table_z, ws, belt_cfg=None, others=(), attached=False, names=None):
    """Plain-words place of a cube. others = [(n, x, y, z)] of the other cubes. -> str."""
    from sim import zones as zn
    names = names or {}
    if attached:
        return "in the gripper"
    level = int(round((z - (table_z + edge / 2.0)) / edge))
    if level >= 1:
        under = [(math.hypot(x - ox, y - oy), n) for n, ox, oy, oz in others if abs(oz - (z - edge)) < 0.6 * edge]
        near = min(under) if under else None
        if near and near[0] < 0.6 * edge:
            return "on the %s cube" % names.get(near[1], "cube %s" % near[1])
        return "stacked"
    if belt_cfg is not None:
        s, c = belt_cfg.from_world(x, y)
        if -0.03 <= s <= belt_cfg.length + 0.03 and abs(c) <= belt_cfg.width / 2.0 + 0.01 and z < belt_cfg.rest_z + 0.3 * edge and z > belt_cfg.rest_z - 0.3 * edge:
            return "on the belt"
    zn_no = zn.zone_of_point(ws, x, y, tol=0.0)
    if zn_no is not None:
        return "in zone %d" % zn_no
    box = ws["cube_workspace_box"]
    if box["x_m"][0] <= x <= box["x_m"][1] and box["y_m"][0] <= y <= box["y_m"][1]:
        return "in the pick zone"
    return "on the table"


class ScenePainter:
    """Draws into a dpg drawlist. `pal` is the colour palette dict (see ui_theme)."""

    def __init__(self, dpg, drawlist, ws, belt_cfg, zone_list, edge, names):
        self.dpg, self.dl, self.ws, self.bcfg, self.zones, self.edge, self.names = dpg, drawlist, ws, belt_cfg, zone_list, edge, names
        self.view = None
        self.bg = self.layer_static = self.layer_dyn = None
        self._dyn_key = None

    def rebuild(self, w, h, pal):
        """(Re)draw the static scene for a w x h pixel map."""
        d = self.dpg
        self.pal = pal
        d.configure_item(self.dl, width=int(w), height=int(h))
        d.delete_item(self.dl, children_only=True)
        self.view = v = MapView(w, h)
        self.layer_static = d.add_draw_layer(parent=self.dl)
        self.layer_dyn = d.add_draw_layer(parent=self.dl)
        self._dyn_key = None
        P, L = pal, self.layer_static
        d.draw_rectangle((0, 0), (w, h), color=P["border"], fill=P["map_bg"], parent=L)
        u0, v0, u1, v1 = v.box_px(X_RNG, Y_RNG)
        for xm in (0.1, 0.2, 0.3, 0.4, 0.5, 0.6):                    # faint 10 cm grid
            (a, b), (c, e) = v.to_px(xm, Y_RNG[0]), v.to_px(xm, Y_RNG[1])
            d.draw_line((a, b), (c, e), color=P["grid"], thickness=1, parent=L)
        for ym in (-0.4, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5):
            (a, b), (c, e) = v.to_px(X_RNG[0], ym), v.to_px(X_RNG[1], ym)
            d.draw_line((a, b), (c, e), color=P["grid"], thickness=1, parent=L)
        fs = max(12, int(0.04 * w))
        box = self.ws["cube_workspace_box"]
        self._zone(L, box["x_m"], box["y_m"], P["zone_pick"], "PICK ZONE", fs, dash=True)
        for z in self.zones:
            self._zone(L, z["x_m"], z["y_m"], z["color_rgb"], "ZONE %d" % z["number"], fs)
        if self.bcfg is not None:
            bx = self.bcfg.box
            a = v.box_px(bx["x_m"], bx["y_m"])
            d.draw_rectangle((a[0], a[1]), (a[2], a[3]), color=P["belt_edge"], fill=P["belt"], parent=L)
            wb = self.bcfg.window_box()
            b = v.box_px(wb["x_m"], wb["y_m"])
            d.draw_rectangle((b[0], b[1]), (b[2], b[3]), color=P["amber"], fill=(0, 0, 0, 0), parent=L)
            n = 4                                                      # flow arrows
            for k in range(n):
                s = self.bcfg.length * (k + 0.5) / n
                p0 = v.to_px(*self.bcfg.to_world(s - 0.025, 0.0))
                p1 = v.to_px(*self.bcfg.to_world(s + 0.025, 0.0))
                d.draw_arrow(p1, p0, color=P["belt_arrow"], size=max(5, int(0.016 * w)), thickness=1.5, parent=L)
            tp = v.to_px(*self.bcfg.to_world(self.bcfg.length * 0.5, 0.0))
            d.draw_text((a[0] + 4, a[3] + 1), "BELT", size=fs, color=P["muted"], parent=L)
        bx_, by_ = v.to_px(0.0, 0.0)                                   # robot base
        d.draw_circle((bx_, by_), max(6, 0.045 * v.s), color=P["accent"], fill=(64, 150, 255, 90), thickness=2, parent=L)
        d.draw_text((bx_ + 0.055 * v.s, by_ - 0.03 * v.s), "ROBOT", size=fs, color=P["accent"], parent=L)

    def _zone(self, layer, x_rng, y_rng, rgb, label, fs, dash=False):
        d, v = self.dpg, self.view
        u0, v0, u1, v1 = v.box_px(x_rng, y_rng)
        d.draw_rectangle((u0, v0), (u1, v1), color=tuple(rgb) + (230,), fill=tuple(rgb) + ((18,) if dash else (46,)),
                         thickness=1.5, parent=layer)
        d.draw_text((u0 + 4, v0 + 2), label, size=fs, color=tuple(rgb) + (255,), parent=layer)

    def paint_dynamic(self, cubes, tcp=None):
        """cubes: [(n, x, y, yaw, z, rgb, attached)]; tcp: (x, y, z) or None. Redraws only when something changed."""
        key = (tuple((c[0], round(c[1], 3), round(c[2], 3), round(c[3], 2), round(c[4], 3), c[6]) for c in cubes),
               None if tcp is None else (round(tcp[0], 3), round(tcp[1], 3), round(tcp[2], 2)))
        if key == self._dyn_key or self.view is None:
            return
        self._dyn_key = key
        d, v, L = self.dpg, self.view, self.layer_dyn
        d.delete_item(L, children_only=True)
        if tcp is not None:                                            # arm: line base -> gripper
            b = v.to_px(0.0, 0.0)
            t = v.to_px(tcp[0], tcp[1])
            d.draw_line(b, t, color=(64, 150, 255, 150), thickness=max(2.0, 0.012 * v.s), parent=L)
            d.draw_circle(t, max(5, 0.028 * v.s), color=(255, 255, 255, 230), fill=(64, 150, 255, 120), thickness=2, parent=L)
        fs = max(11, int(0.045 * v.s * 0.5 + 8))
        for n, x, y, yaw, z, rgb, att in sorted(cubes, key=lambda c: c[4]):       # low cubes first, stacked on top
            pts = v.square_px(x, y, yaw, self.edge)
            d.draw_polygon(pts + [pts[0]], color=tuple(self.pal["cube_edge"]) + (235,), fill=tuple(rgb) + (235,), thickness=2 if att else 1.5, parent=L)
            cx, cy = v.to_px(x, y)
            d.draw_text((cx - 0.3 * fs, cy - 0.55 * fs), str(n), size=fs, color=(255, 255, 255, 255), parent=L)
