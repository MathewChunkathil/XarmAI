"""3D hints for the conveyor in the visible PyBullet window: flow arrows, labels, predicted grab point.  SIMULATION ONLY.

Debug lines / text only (no bodies, no collision, never in the hidden camera world), created once; the grab marker is
replaced only when the plan changes and the arrow colour only when the belt starts / stops, so the app stays fast.
"""
import math

ARROW_RUN = (1.0, 0.90, 0.25)
ARROW_OFF = (0.45, 0.46, 0.50)
LABEL = (1.0, 0.85, 0.2)
GRAB = (1.0, 0.31, 0.78)


class BeltHints:
    def __init__(self, p, cfg):
        self.p, self.cfg = p, cfg
        self._arrows = []          # [(line ids)] one tuple of 3 ids per arrow
        self._grab = []
        self._grab_key = None
        self._running = None
        self._texts = []
        self._build()

    def _line(self, a, b, rgb, width=3.0, replace=None):
        kw = dict(lineColorRGB=list(rgb), lineWidth=width, lifeTime=0)
        if replace is not None:
            kw["replaceItemUniqueId"] = replace
        return self.p.addUserDebugLine(list(a), list(b), **kw)

    def _arrow_pts(self, s_mid):
        c = self.cfg
        z = c.top_z + 0.003
        h = 0.014                                   # half arrow length along the flow
        tail = c.to_world(s_mid - h, 0.0)
        head = c.to_world(s_mid + h, 0.0)
        w1 = c.to_world(s_mid + h - 0.012, 0.010)
        w2 = c.to_world(s_mid + h - 0.012, -0.010)
        return [((*tail, z), (*head, z)), ((*head, z), (*w1, z)), ((*head, z), (*w2, z))]

    def _build(self):
        c = self.cfg
        for k in range(4):
            s = c.length * (k + 0.5) / 4
            self._arrows.append(tuple(self._line(a, b, ARROW_OFF) for a, b in self._arrow_pts(s)))
        self._running = False
        lab = [("FEED", 0.0, 0.0), ("END STOP", c.length, 0.0), ("CATCH WINDOW", 0.5 * (c.window[0] + c.window[1]), c.width / 2 + 0.03)]
        for text, s, cc in lab:
            x, y = c.to_world(s, cc)
            self._texts.append(self.p.addUserDebugText(text, [x, y, c.top_z + 0.06], textColorRGB=list(LABEL), textSize=1.1, lifeTime=0))

    def set_running(self, running):
        running = bool(running)
        if running == self._running:
            return
        self._running = running
        col = ARROW_RUN if running else ARROW_OFF
        c = self.cfg
        for k, ids in enumerate(self._arrows):
            s = c.length * (k + 0.5) / 4
            for i, (a, b) in zip(ids, self._arrow_pts(s)):
                self._line(a, b, col, replace=i)

    def set_grab(self, xy):
        """Predicted grab point (world x, y) or None: ring on the belt + a pole + 'GRAB' label."""
        key = None if xy is None else (round(xy[0], 3), round(xy[1], 3))
        if key == self._grab_key:
            return
        self._grab_key = key
        for i in self._grab:
            try:
                self.p.removeUserDebugItem(i)
            except Exception:
                pass
        self._grab = []
        if xy is None:
            return
        z = self.cfg.top_z + 0.004
        x, y = xy
        r = 0.022
        pts = [(x + r * math.cos(a), y + r * math.sin(a)) for a in [2 * math.pi * k / 16 for k in range(17)]]
        for a, b in zip(pts[:-1], pts[1:]):
            self._grab.append(self._line((a[0], a[1], z), (b[0], b[1], z), GRAB, 3.0))
        self._grab.append(self._line((x - 1.6 * r, y, z), (x + 1.6 * r, y, z), GRAB, 2.0))
        self._grab.append(self._line((x, y - 1.6 * r, z), (x, y + 1.6 * r, z), GRAB, 2.0))
        self._grab.append(self._line((x, y, z), (x, y, z + 0.10), GRAB, 2.0))
        self._grab.append(self.p.addUserDebugText("GRAB", [x, y, z + 0.11], textColorRGB=list(GRAB), textSize=1.3, lifeTime=0))

    def update(self, running, grab_xy):
        self.set_running(running)
        self.set_grab(grab_xy)

    def clear(self):
        for ids in self._arrows:
            for i in ids:
                try:
                    self.p.removeUserDebugItem(i)
                except Exception:
                    pass
        for i in self._texts:
            try:
                self.p.removeUserDebugItem(i)
            except Exception:
                pass
        self.set_grab(None)
        self._arrows, self._texts = [], []
