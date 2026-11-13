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

    def __init__(self, dpg, drawlist, ws, belt_cfg, zone_list, edge, names, limits=None):
        self.dpg, self.dl, self.ws, self.bcfg, self.zones, self.edge, self.names = dpg, drawlist, ws, belt_cfg, zone_list, edge, names
        self.limits = limits             # sim.safety.Limits or None: the dashed SAFETY BOX
        self.show_limits = True
        self.refused = None              # [(x, y, role)] points a refused plan wanted to reach (red X on the map)
        self.view = None
        self.bg = self.layer_static = self.layer_dyn = self.layer_hint = self.layer_ref = None
        self._dyn_key = None
        self.hint = None                 # ghost preview: (marks, ghost_tcp_xy) or None
        self._hint_key = None

    def rebuild(self, w, h, pal):
        """(Re)draw the static scene for a w x h pixel map."""
        d = self.dpg
        self.pal = pal
        d.configure_item(self.dl, width=int(w), height=int(h))
        d.delete_item(self.dl, children_only=True)
        self.view = v = MapView(w, h)
        self.layer_static = d.add_draw_layer(parent=self.dl)
        self.layer_hint = d.add_draw_layer(parent=self.dl)
        self.layer_dyn = d.add_draw_layer(parent=self.dl)
        self.layer_ref = d.add_draw_layer(parent=self.dl)
        self._dyn_key = None
        self._hint_key = None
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
            # flow arrows are drawn in the dynamic layer (they move with the belt); static labels here
            lfs = max(11, int(0.032 * w))
            tw = 5 * lfs * 0.62
            yc = 0.5 * (b[1] + b[3])                                              # label left of the window, with a short leader
            d.draw_rectangle((b[0] - tw - 9, yc - lfs * 0.7), (b[0] - 3, yc + lfs * 0.7), color=(0, 0, 0, 0), fill=tuple(P["map_bg"]) + (225,), parent=L)
            d.draw_text((b[0] - tw - 6, yc - lfs * 0.55), "CATCH", size=lfs, color=P["amber"], parent=L)
            d.draw_line((b[0] - 3, yc), (b[0] + 1, yc), color=P["amber"], thickness=1.5, parent=L)
            fx, fy = v.to_px(*self.bcfg.to_world(0.0, 0.0))                      # feed end (s = 0)
            ex, ey = v.to_px(*self.bcfg.to_world(self.bcfg.length, 0.0))         # end stop (s = L)
            d.draw_text((fx - 4 * lfs * 0.42, fy - lfs - 2), "FEED", size=lfs, color=P["muted"], parent=L)
            d.draw_line((ex - 0.5 * self.bcfg.width * v.s, ey), (ex + 0.5 * self.bcfg.width * v.s, ey), color=tuple(P["endstop"]) + (255,),
                        thickness=3, parent=L)
            d.draw_text((ex - 8 * lfs * 0.29, ey + 3), "END STOP", size=lfs, color=tuple(P["endstop"]) + (255,), parent=L)
        bx_, by_ = v.to_px(0.0, 0.0)                                   # robot base
        d.draw_circle((bx_, by_), max(6, 0.045 * v.s), color=P["accent"], fill=(64, 150, 255, 90), thickness=2, parent=L)
        d.draw_text((bx_ + 0.055 * v.s, by_ - 0.03 * v.s), "ROBOT", size=fs, color=P["accent"], parent=L)
        if self.limits is not None and self.show_limits:
            self._limits(L, max(11, int(0.032 * w)))
        self.paint_refused(self.refused, force=True)

    def _dashed(self, layer, a, b, col, thickness=2.0, dash=9.0, gap=6.0):
        d = self.dpg
        ln = math.hypot(b[0] - a[0], b[1] - a[1])
        if ln < 1:
            return
        ux, uy = (b[0] - a[0]) / ln, (b[1] - a[1]) / ln
        t = 0.0
        while t < ln:
            e = min(ln, t + dash)
            d.draw_line((a[0] + ux * t, a[1] + uy * t), (a[0] + ux * e, a[1] + uy * e), color=col, thickness=thickness, parent=layer)
            t += dash + gap

    def _limits(self, L, lfs):
        """Safety box: dashed rectangle (x / y limits) + dashed reach arcs, labelled SAFETY BOX (a label, not colour only)."""
        v, lim = self.view, self.limits
        col = tuple(self.pal["limit"]) + (255,)
        c = [v.to_px(lim.x_m[1], lim.y_m[1]), v.to_px(lim.x_m[1], lim.y_m[0]), v.to_px(lim.x_m[0], lim.y_m[0]), v.to_px(lim.x_m[0], lim.y_m[1])]
        for i in range(4):
            self._dashed(L, c[i], c[(i + 1) % 4], col)
        for r in (lim.max_reach_m, lim.min_reach_m):                 # reach arcs, dashed (only the part inside the map)
            run = []
            for k in range(0, 181):
                a = math.radians(-90 + k)
                x, y = r * math.cos(a), r * math.sin(a)
                if lim.x_m[0] <= x <= lim.x_m[1] and lim.y_m[0] <= y <= lim.y_m[1]:          # arcs only inside the box
                    run.append(v.to_px(x, y))
                elif run:
                    run.append(None)
            seg = []
            for p in run + [None]:
                if p is None:
                    for i in range(0, len(seg) - 3, 6):
                        self.dpg.draw_line(seg[i], seg[i + 3], color=col[:3] + (170,), thickness=1.5, parent=L)
                    seg = []
                else:
                    seg.append(p)
        tx, ty = c[3]
        self.dpg.draw_text((tx + 4, ty + 2), "SAFETY BOX", size=lfs, color=col, parent=L)

    def paint_refused(self, marks, force=False):
        """Red X + ring at every point a refused plan wanted to reach. marks = [(x, y, role)] or None (clears)."""
        self.refused = marks
        if self.view is None or self.layer_ref is None:
            return
        d, v, L = self.dpg, self.view, self.layer_ref
        d.delete_item(L, children_only=True)
        if not marks:
            return
        col = tuple(self.pal["red"]) + (255,)
        r = max(8, 0.035 * v.s)
        fs = max(11, int(0.034 * v.w))
        for x, y, role in marks:
            u, w_ = v.to_px(x, y)
            d.draw_circle((u, w_), r, color=col, thickness=2.5, parent=L)
            d.draw_line((u - 0.7 * r, w_ - 0.7 * r), (u + 0.7 * r, w_ + 0.7 * r), color=col, thickness=3, parent=L)
            d.draw_line((u - 0.7 * r, w_ + 0.7 * r), (u + 0.7 * r, w_ - 0.7 * r), color=col, thickness=3, parent=L)
            lab = "REFUSED" if role == "place" else "REFUSED (cube here)"
            tw = 0.58 * fs * len(lab)
            tx = u + 1.2 * r if u + 1.2 * r + tw <= v.w - 2 else u - 1.2 * r - tw        # keep the label inside the map
            ty = min(max(2.0, w_ - 0.5 * fs), v.h - fs - 2)
            d.draw_text((max(2.0, tx), ty), lab, size=fs, color=col, parent=L)

    def paint_hint(self, hint):
        """Ghost preview path on the map. hint = None | {"marks": [{"i", "cube", "pick": (x, y), "place": (x, y)}],
        "tcp": (x, y) | None}: a dashed arrow pick -> place per step (numbered) and a ring where the ghost gripper is."""
        self.hint = hint
        if self.view is None or self.layer_hint is None:
            return
        key = None if not hint else (tuple((m["i"], round(m["pick"][0], 3), round(m["pick"][1], 3), round(m["place"][0], 3),
                                            round(m["place"][1], 3)) for m in hint["marks"]),
                                     None if not hint.get("tcp") else (round(hint["tcp"][0], 3), round(hint["tcp"][1], 3)))
        if key == self._hint_key:
            return
        self._hint_key = key
        d, v, L = self.dpg, self.view, self.layer_hint
        d.delete_item(L, children_only=True)
        if not hint:
            return
        col = tuple(self.pal["ghost"])           # token: ghost preview colour (same hue as the 3D ghost arm)
        fs = max(11, int(0.04 * v.w))
        for m in hint["marks"]:
            a, b = v.to_px(*m["pick"]), v.to_px(*m["place"])
            ln = math.hypot(b[0] - a[0], b[1] - a[1])
            if ln > 1:
                n = max(2, int(ln / 9))
                for k in range(0, n, 2):                                          # dashes
                    p0 = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
                    p1 = (a[0] + (b[0] - a[0]) * min(n, k + 1) / n, a[1] + (b[1] - a[1]) * min(n, k + 1) / n)
                    d.draw_line(p0, p1, color=col + (235,), thickness=2.2, parent=L)
                ux, uy = (b[0] - a[0]) / ln, (b[1] - a[1]) / ln
                s = max(5.0, 0.02 * v.s)
                d.draw_triangle((b[0], b[1]), (b[0] - s * ux - 0.6 * s * uy, b[1] - s * uy + 0.6 * s * ux),
                                (b[0] - s * ux + 0.6 * s * uy, b[1] - s * uy - 0.6 * s * ux), color=col + (255,), fill=col + (255,), parent=L)
            d.draw_circle(a, max(4, 0.014 * v.s), color=col + (255,), thickness=2, parent=L)
            d.draw_text((b[0] + 5, b[1] - fs - 2), str(m["i"]), size=fs, color=col + (255,), parent=L)
        t = hint.get("tcp")
        if t:
            u = v.to_px(*t)
            d.draw_circle(u, max(6, 0.03 * v.s), color=col + (255,), fill=col + (70,), thickness=2.5, parent=L)

    def _zone(self, layer, x_rng, y_rng, rgb, label, fs, dash=False):
        d, v = self.dpg, self.view
        u0, v0, u1, v1 = v.box_px(x_rng, y_rng)
        d.draw_rectangle((u0, v0), (u1, v1), color=tuple(rgb) + (230,), fill=tuple(rgb) + ((18,) if dash else (46,)),
                         thickness=1.5, parent=layer)
        d.draw_text((u0 + 4, v0 + 2), label, size=fs, color=tuple(rgb) + (255,), parent=layer)

    def paint_dynamic(self, cubes, tcp=None, belt=None, sel=None):
        """cubes: [(n, x, y, yaw, z, rgb, attached)]; tcp: (x, y, z) or None. belt: None or dict(running, speed_cm_s, phase,
        grab=(x, y) | None, tags={cube: "8 s"}) = flow arrows, speed label, predicted grab point, time-left labels.
        Redraws only when something changed."""
        bkey = None if belt is None else (bool(belt["running"]), round(belt["speed_cm_s"], 1), round(belt["phase"] / 0.003),
                                          None if not belt.get("grab") else (round(belt["grab"][0], 3), round(belt["grab"][1], 3)),
                                          tuple(sorted((belt.get("tags") or {}).items())))
        key = (tuple((c[0], round(c[1], 3), round(c[2], 3), round(c[3], 2), round(c[4], 3), c[6]) for c in cubes),
               None if tcp is None else (round(tcp[0], 3), round(tcp[1], 3), round(tcp[2], 2)), bkey, sel)
        if key == self._dyn_key or self.view is None:
            return
        self._dyn_key = key
        d, v, L = self.dpg, self.view, self.layer_dyn
        d.delete_item(L, children_only=True)
        if belt is not None and self.bcfg is not None:
            self._belt_dynamic(L, belt)
        if tcp is not None:                                            # arm: line base -> gripper
            b = v.to_px(0.0, 0.0)
            t = v.to_px(tcp[0], tcp[1])
            d.draw_line(b, t, color=(64, 150, 255, 150), thickness=max(2.0, 0.012 * v.s), parent=L)
            d.draw_circle(t, max(5, 0.028 * v.s), color=(255, 255, 255, 230), fill=(64, 150, 255, 120), thickness=2, parent=L)
        fs = max(11, int(0.045 * v.s * 0.5 + 8))
        tags = (belt or {}).get("tags") or {}
        for n, x, y, yaw, z, rgb, att in sorted(cubes, key=lambda c: c[4]):       # low cubes first, stacked on top
            pts = v.square_px(x, y, yaw, self.edge)
            d.draw_polygon(pts + [pts[0]], color=tuple(self.pal["cube_edge"]) + (235,), fill=tuple(rgb) + (235,), thickness=2 if att else 1.5, parent=L)
            cx, cy = v.to_px(x, y)
            d.draw_text((cx - 0.3 * fs, cy - 0.55 * fs), str(n), size=fs, color=(255, 255, 255, 255), parent=L)
            if sel == n:                                                   # clicked cube: thick ring + corner ticks (not colour only)
                self._selected(L, cx, cy)
            if n in tags:                                                  # time left before the end stop
                d.draw_text((cx + 0.045 * v.s, cy - 0.3 * fs), tags[n], size=max(11, int(fs * 0.8)), color=tuple(self.pal["amber"]) + (255,), parent=L)

    def _selected(self, L, cx, cy):
        d, v = self.dpg, self.view
        r = max(14.0, 0.062 * v.s * 0.62 * 2.2)
        col = tuple(self.pal["select"]) + (255,)
        d.draw_circle((cx, cy), r, color=col, thickness=3.5, parent=L)
        for k in range(4):
            a = math.radians(45 + 90 * k)
            d.draw_line((cx + math.cos(a) * r, cy + math.sin(a) * r), (cx + math.cos(a) * (r + 6), cy + math.sin(a) * (r + 6)),
                        color=col, thickness=3, parent=L)

    def _belt_dynamic(self, L, belt):
        """Flow arrows (move with the belt, dim when stopped), speed label, predicted grab point."""
        d, v, c = self.dpg, self.view, self.bcfg
        P = self.pal
        run = bool(belt["running"])
        col = tuple(P["belt_arrow"]) + ((235,) if run else (90,))
        pitch = 0.0725
        k = 0
        s = (belt["phase"] % pitch) if run else 0.5 * pitch
        while s < c.length:
            s0, s1 = max(0.0, s - 0.022), min(c.length, s + 0.022)
            if s1 - s0 > 0.02:
                p0, p1 = v.to_px(*c.to_world(s0, 0.0)), v.to_px(*c.to_world(s1, 0.0))
                d.draw_arrow(p1, p0, color=col, size=max(5, int(0.016 * v.w)), thickness=1.5, parent=L)
            s += pitch
            k += 1
        lfs = max(11, int(0.032 * v.w))
        u0, v0, u1, v1 = v.box_px(c.box["x_m"], c.box["y_m"])
        txt = ("BELT %.1f cm/s" % belt["speed_cm_s"]) if run else "BELT stopped"
        d.draw_text(((u0 + u1) / 2 - len(txt) * lfs * 0.29, v1 + lfs + 5), txt, size=lfs,
                    color=tuple(P["text"] if run else P["muted"]) + (255,), parent=L)
        g = belt.get("grab")
        if g:                                                              # predicted grab point: ring + cross + label
            gx, gy = v.to_px(g[0], g[1])
            r = max(7, 0.03 * v.s)
            gc = tuple(P["grab"]) + (255,)
            d.draw_circle((gx, gy), r, color=gc, thickness=2.5, parent=L)
            d.draw_line((gx - 1.5 * r, gy), (gx + 1.5 * r, gy), color=gc, thickness=1.5, parent=L)
            d.draw_line((gx, gy - 1.5 * r), (gx, gy + 1.5 * r), color=gc, thickness=1.5, parent=L)
            d.draw_text((gx - 1.7 * r, gy + 1.3 * r), "GRAB", size=max(11, int(0.034 * v.w)), color=gc, parent=L)
