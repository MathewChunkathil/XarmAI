"""Learn UI (Dear PyGui): walkthrough overlay, mission panel, calibration guide popup.  SIMULATION ONLY.

    learn = Learn(app, dpg)       # after ui_build.build_all (needs the panel tags); learn.update(now) runs every frame
    learn.open_calib()            # the calibration guide (Details > Calibration > Guide, health-check fix button)

Tour: a front viewport drawlist draws dim rectangles around two holes (the lit panel and the text box), so both stay bright,
plus an accent frame. A viewport-sized window without background swallows mouse clicks, so nothing behind it can be pressed
(it is raised by a click, so the text box is re-focused every frame it loses the top). The text box
(Back / Next / Skip, step counter, "show at start" box) sits beside the panel (tutorial.place_box). Rects come from the real
widgets (dpg.get_item_rect_*), so the light always matches the layout, at any window size or text size.
Missions: a panel laid over the "What is where" block. Calibration guide: a popup with the result in words first.
Rules: callbacks only put requests into app.ui_req (dpg callbacks run on their own thread); all drawing is on the main thread.
"""
from sim import calib_wizard as cw
from sim import tutorial
from sim import ui_build
from sim import ui_theme

TARGETS = {"status": ("p_banner", "b_estop", "g_chips"), "talk": ("p_talk",), "map": ("p_map",), "cubes": ("p_cubes",),
           "conveyor": ("p_belt",), "details": ("b_details", "b_report", "b_help", "b_3d")}
LEVEL_ROLE = {"good": "green", "ok": "amber", "bad": "red"}


class Learn:
    def __init__(self, app, dpg):
        self.app, self.dpg = app, dpg
        self.th = {}
        self.tour_shown = False
        self.dirty_tour = True
        self.tut_ver = -1
        self.tut_key = None
        self.draw_key = None
        self.box_pos = None
        self.t_slow = 0.0
        self.make_themes()
        self._build()

    # ------------------------------------------------------------------ themes
    def make_themes(self):
        dpg, P, app = self.dpg, self.app.pal, self.app
        old = list(self.th.values())

        def win(bg, border, bw, rounding, pad):
            with dpg.theme() as th:
                with dpg.theme_component(dpg.mvWindowAppItem):
                    dpg.add_theme_color(dpg.mvThemeCol_WindowBg, bg, category=dpg.mvThemeCat_Core)
                    dpg.add_theme_color(dpg.mvThemeCol_Border, border, category=dpg.mvThemeCat_Core)
                    dpg.add_theme_style(dpg.mvStyleVar_WindowBorderSize, bw, category=dpg.mvThemeCat_Core)
                    dpg.add_theme_style(dpg.mvStyleVar_WindowRounding, rounding, category=dpg.mvThemeCat_Core)
                    dpg.add_theme_style(dpg.mvStyleVar_WindowPadding, pad, pad, category=dpg.mvThemeCat_Core)
            return th
        hc = bool(app.cfg["high_contrast"])
        self.th = {"block": win(P["bg"], P["bg"], 0, 0, 0),
                   "box": win(P["panel2"], P["accent"], 3 if hc else 2, app.scu(6), app.scu(14)),
                   "tut": win(P["panel"], P["accent"], 3 if hc else 2, app.scu(10), app.scu(12))}
        if dpg.does_item_exist("tour_block"):
            self._bind()
        for t in old:
            dpg.delete_item(t)

    def _bind(self):
        for tag, k in (("tour_block", "block"), ("tour_box", "box"), ("tut_win", "tut")):
            self.dpg.bind_item_theme(tag, self.th[k])

    def on_palette(self):
        """Contrast / UI scale changed: new themes, redraw everything on the next frame."""
        self.make_themes()
        self.dirty_tour = True
        self.tut_ver = -1
        self.draw_key = None
        self.box_pos = None

    def dirty(self):
        self.dirty_tour = True
        self.draw_key = None

    # ------------------------------------------------------------------ build (once)
    def _build(self):
        dpg, app = self.dpg, self.app
        vw, vh = dpg.get_viewport_client_width(), dpg.get_viewport_client_height()
        with dpg.window(tag="tour_block", no_title_bar=True, no_move=True, no_resize=True, no_scrollbar=True, no_collapse=True,
                        no_background=True, no_saved_settings=True, show=False, pos=[0, 0], width=vw, height=vh):
            pass
        with dpg.viewport_drawlist(front=True, tag="tour_dl"):
            pass
        with dpg.window(tag="tour_box", no_title_bar=True, no_move=True, no_resize=True, no_scrollbar=True, no_collapse=True,
                        autosize=True, no_saved_settings=True, show=False, pos=[0, 0]):
            pass
        with dpg.window(tag="tut_win", no_title_bar=True, no_move=True, no_resize=True, no_scrollbar=True, no_collapse=True,
                        no_saved_settings=True, show=False, pos=[0, 0], width=300, height=300):
            pass
        self._calib_window()
        self._bind()

    def _calib_window(self):
        dpg, app = self.dpg, self.app
        T = ui_build.text
        with dpg.window(tag="calib_win", label="Calibration guide", no_collapse=True, show=False, no_saved_settings=True,
                        width=560, height=600, pos=[100, 60]):
            T(app, dpg, "YOUR RESULT", "accent")
            T(app, dpg, "-", "text", tag="w_head", wrap=0)
            for i in range(3):
                T(app, dpg, "", "soft", tag="w_l%d" % i, wrap=0)
            dpg.add_progress_bar(tag="w_bar", width=-1, height=16, default_value=0.0, overlay="")
            ui_build.size(app, "w_bar", -1, 16)
            with dpg.group(horizontal=True):
                dpg.add_button(label="Recalibrate", tag="w_recal", callback=lambda: app.req.append("recal"), width=130, height=30)
                dpg.add_button(label="Close", tag="w_close", callback=lambda: dpg.configure_item("calib_win", show=False),
                               width=100, height=30)
                ui_build.size(app, "w_recal", 130, 30)
                ui_build.size(app, "w_close", 100, 30)
                T(app, dpg, "", "muted", tag="w_state")
            dpg.add_separator()
            T(app, dpg, "WHAT IS CALIBRATION?", "accent")
            T(app, dpg, cw.WHAT_IS, "soft", wrap=0)
            dpg.add_spacer(height=4)
            T(app, dpg, "WHAT THE NUMBERS MEAN", "accent")
            for name, txt in cw.NUMBERS:
                T(app, dpg, name, "text")
                T(app, dpg, txt, "muted", wrap=0)
            dpg.add_spacer(height=4)
            T(app, dpg, "WHEN TO RECALIBRATE", "accent")
            for w in cw.WHEN:
                T(app, dpg, "- " + w, "soft", wrap=0)
            dpg.add_spacer(height=4)
            T(app, dpg, "Recalibrating takes about a minute. The arm cannot move while it runs.", "muted", wrap=0)

    def open_calib(self):
        dpg, app = self.dpg, self.app
        vw, vh = dpg.get_viewport_client_width(), dpg.get_viewport_client_height()
        w, h = int(560 * app.U), min(int(640 * app.U), vh - 20)
        dpg.configure_item("calib_win", show=True, width=w, height=h, pos=[max(0, (vw - w) // 2), max(10, (vh - h) // 2)])
        dpg.focus_item("calib_win")

    # ------------------------------------------------------------------ frame
    def update(self, now):
        app = self.app
        if app.tour.active:
            self._tour()
        elif self.tour_shown:
            self.dpg.configure_item("tour_block", show=False)
            self.dpg.configure_item("tour_box", show=False)
            self.dpg.delete_item("tour_dl", children_only=True)
            self.tour_shown = False
        self._missions()
        if now - self.t_slow > 0.25:
            self.t_slow = now
            self._calib(now)

    # ------------------------------------------------------------------ tour
    def target_rect(self, key):
        """Union of the real item rects of a tour target -> (x, y, w, h) in viewport px, or None."""
        dpg = self.dpg
        xs = []
        for tag in TARGETS.get(key, ()):
            try:
                if not dpg.does_item_exist(tag) or not dpg.get_item_configuration(tag).get("show", True):
                    continue                                      # (is_item_visible has no state for child windows)
                try:
                    x, y = dpg.get_item_rect_min(tag)
                    w, h = dpg.get_item_rect_size(tag)
                except KeyError:                              # child windows (the panels) have no rect state: use pos + size
                    (x, y), (w, h) = dpg.get_item_pos(tag), (dpg.get_item_width(tag), dpg.get_item_height(tag))
                if w > 2 and h > 2:
                    xs.append((x, y, x + w, y + h))
            except Exception:                                 # noqa: BLE001
                pass
        if not xs:
            return None
        x0, y0 = min(a[0] for a in xs), min(a[1] for a in xs)
        x1, y1 = max(a[2] for a in xs), max(a[3] for a in xs)
        return (x0, y0, x1 - x0, y1 - y0)

    def _tour(self):
        dpg, app = self.dpg, self.app
        t = app.tour
        vw, vh = dpg.get_viewport_client_width(), dpg.get_viewport_client_height()
        if not self.tour_shown:
            self.tour_shown = True
            self.dirty_tour = True
            dpg.configure_item("tour_block", show=True)
            dpg.configure_item("tour_box", show=True)
        if self.dirty_tour:
            self.dirty_tour = False
            self._rebuild_box()
            dpg.focus_item("tour_box")
            self.box_pos = None
        s = t.current
        tr = self.target_rect(s.target) if s.target else None
        pad = int(7 * app.U)
        lit = None
        if tr is not None:
            x0, y0 = max(2, tr[0] - pad), max(2, tr[1] - pad)
            x1, y1 = min(vw - 2, tr[0] + tr[2] + pad), min(vh - 2, tr[1] + tr[3] + pad)
            lit = (int(x0), int(y0), int(x1 - x0), int(y1 - y0))
        bw, bh = dpg.get_item_rect_size("tour_box")
        if bw < 60:
            bw, bh = int(392 * app.U), int(250 * app.U)
        pos = tutorial.place_box(lit, bw, bh, vw, vh, gap=int(14 * app.U), margin=int(10 * app.U))
        if (pos, bw, bh) != self.box_pos:
            self.box_pos = (pos, bw, bh)
            dpg.configure_item("tour_box", pos=list(pos))
        key = (vw, vh, lit, pos, bw, bh, s.id, app.U, app.cfg["high_contrast"])
        if key != self.draw_key:
            self.draw_key = key
            self._draw(vw, vh, lit, (pos[0], pos[1], bw, bh))
        if dpg.is_item_focused("tour_block"):                  # a click on the dim area raised the blocker: put the box back on top
            dpg.focus_item("tour_box")

    def _draw(self, vw, vh, lit, box):
        dpg, app = self.dpg, self.app
        P = app.pal
        dpg.configure_item("tour_block", width=vw, height=vh, pos=[0, 0])
        dpg.delete_item("tour_dl", children_only=True)
        fill = tuple(P["scrim"]) + (ui_theme.SCRIM_ALPHA[bool(app.cfg["high_contrast"])],)
        for x0, y0, x1, y1 in tutorial.dim_rects(vw, vh, [lit, box]):
            dpg.draw_rectangle((x0, y0), (x1, y1), color=(0, 0, 0, 0), fill=fill, parent="tour_dl")
        if lit is None:
            return
        x0, y0, w, h = lit
        x1, y1 = x0 + w, y0 + h
        dpg.draw_rectangle((x0, y0), (x1, y1), color=tuple(P["accent"]) + (255,), thickness=3 * app.U, rounding=app.scu(8),
                           parent="tour_dl")

    def _rebuild_box(self):
        dpg, app = self.dpg, self.app
        t, P, U = app.tour, app.pal, app.U
        s = t.current
        if s is None:
            return
        dpg.delete_item("tour_box", children_only=True)
        bw = int(360 * U)
        dpg.add_text(t.label.upper(), color=P["muted"], parent="tour_box")
        ti = dpg.add_text(s.title, color=P["accent"], parent="tour_box")
        if app.big:
            dpg.bind_item_font(ti, app.big)
        dpg.add_text(s.body, wrap=bw, color=P["text"], parent="tour_box")
        dpg.add_spacer(height=app.scu(4), parent="tour_box")
        dpg.add_checkbox(label="Show this tour when the app starts", tag="tour_ck", default_value=bool(app.cfg["show_tour"]),
                         callback=app.on_tour_opt, parent="tour_box")
        dpg.add_spacer(height=app.scu(2), parent="tour_box")
        h = app.scu(34)
        with dpg.group(horizontal=True, parent="tour_box"):
            if t.i > 0:
                dpg.add_button(label="Back", tag="tour_back", width=app.scu(70), height=h, callback=app.on_tour_btn, user_data="back")
            if t.at_end:
                b = dpg.add_button(label="Try 3 missions", tag="tour_next", width=app.scu(140), height=h, callback=app.on_tour_btn,
                                   user_data="missions")
                dpg.add_button(label="Not now", tag="tour_skip", width=app.scu(96), height=h, callback=app.on_tour_btn, user_data="done")
            else:
                b = dpg.add_button(label="Next", tag="tour_next", width=app.scu(90), height=h, callback=app.on_tour_btn, user_data="next")
                dpg.add_button(label="Skip tour", tag="tour_skip", width=app.scu(100), height=h, callback=app.on_tour_btn, user_data="skip")
            dpg.bind_item_theme(b, app.th["primary"])
        dpg.add_text("Keys: Enter = try missions, Left = back, Esc = not now" if t.at_end else
                     "Keys: Enter = next, Left = back, Esc = skip", color=P["muted"], parent="tour_box")

    # ------------------------------------------------------------------ missions
    def _missions(self):
        dpg, app = self.dpg, self.app
        tut = app.tut
        if not tut.active:
            if self.tut_key is not None:
                dpg.configure_item("tut_win", show=False)
                self.tut_key = None
            return
        r = app.L["info"] if app.L else None
        if r is None:
            return
        key = (r.x, r.y, r.w, r.h, app.U, tut.version)
        if key != self.tut_key or self.tut_ver != tut.version:
            first = self.tut_key is None
            self.tut_key, self.tut_ver = key, tut.version
            dpg.configure_item("tut_win", pos=[r.x, r.y], width=max(120, r.w), height=max(120, r.h), show=True)
            self._rebuild_tut(max(120, r.w))
            if first:
                dpg.focus_item("tut_win")

    def _tick(self, parent, state):
        """A small drawn icon: green filled circle + tick = done, accent ring = now, grey ring = later, amber dash = skipped."""
        dpg, app = self.dpg, self.app
        P, s = app.pal, app.scu(24)
        d = dpg.add_drawlist(width=s, height=s, parent=parent)
        c = s / 2
        if state == "done":
            dpg.draw_circle((c, c), 0.46 * s, color=tuple(P["green"]) + (255,), fill=tuple(P["green"]) + (255,), parent=d)
            dpg.draw_polyline([(0.27 * s, 0.52 * s), (0.44 * s, 0.68 * s), (0.74 * s, 0.32 * s)], color=(12, 16, 20, 255),
                              thickness=max(2.0, 0.1 * s), parent=d)
        elif state == "current":
            dpg.draw_circle((c, c), 0.42 * s, color=tuple(P["accent"]) + (255,), thickness=max(2.0, 0.1 * s), parent=d)
            dpg.draw_circle((c, c), 0.16 * s, color=tuple(P["accent"]) + (255,), fill=tuple(P["accent"]) + (255,), parent=d)
        elif state == "skipped":
            dpg.draw_circle((c, c), 0.42 * s, color=tuple(P["amber"]) + (255,), thickness=max(2.0, 0.08 * s), parent=d)
            dpg.draw_line((0.3 * s, c), (0.7 * s, c), color=tuple(P["amber"]) + (255,), thickness=max(2.0, 0.1 * s), parent=d)
        else:
            dpg.draw_circle((c, c), 0.42 * s, color=tuple(P["muted"]) + (255,), thickness=max(1.5, 0.07 * s), parent=d)

    def _rebuild_tut(self, w):
        dpg, app = self.dpg, self.app
        tut, P, U = app.tut, app.pal, app.U
        dpg.delete_item("tut_win", children_only=True)
        wrap = max(80, int(w - app.scu(48)))
        dpg.add_text("MISSIONS", color=P["accent"], parent="tut_win")
        dpg.add_separator(parent="tut_win")
        col = {"done": P["green"], "current": P["text"], "todo": P["muted"], "skipped": P["amber"]}
        for title, st in tut.rows():
            with dpg.group(horizontal=True, parent="tut_win"):
                self._tick(dpg.last_container(), st)
                dpg.add_text(title + ("  (skipped)" if st == "skipped" else ""), color=col[st])
            if st == "current":
                step = tut.current_step
                dpg.add_text(tut.step_label(), color=P["muted"], parent="tut_win", indent=app.scu(30))
                dpg.add_text(step.text, wrap=wrap - app.scu(30), color=P["text"], parent="tut_win", indent=app.scu(30))
        dpg.add_spacer(height=app.scu(6), parent="tut_win")
        if tut.note:
            dpg.add_text(tut.note, wrap=wrap, color=P["green"] if not tut.note.startswith("That run") else P["amber"], parent="tut_win")
            dpg.add_spacer(height=app.scu(4), parent="tut_win")
        if tut.finished:
            n = sum(1 for _, s in tut.rows() if s == "done")
            dpg.add_text("All done: %d of %d missions finished. You know the basics." % (n, len(tut.rows())), wrap=wrap,
                         color=P["text"], parent="tut_win")
        h = app.scu(32)
        with dpg.group(horizontal=True, parent="tut_win"):
            if not tut.finished:
                dpg.add_button(label="Skip mission", tag="tut_skip", width=app.scu(120), height=h, callback=app.on_tut_btn, user_data="skip")
            b = dpg.add_button(label="Close" if tut.finished else "Exit", tag="tut_exit", width=app.scu(90), height=h,
                               callback=app.on_tut_btn, user_data="exit")
            if tut.finished:
                dpg.bind_item_theme(b, app.th["primary"])

    # ------------------------------------------------------------------ calibration guide + Details line
    def _calib(self, now):
        app, dpg = self.app, self.dpg
        v, c, P = app.calib_verdict, app.calib, app.pal
        if v is not None:
            app._val("c_verdict", cw.VERDICT_WORDS[v.level].split(".")[0] + ".  Open the guide for what it means.")
            app._cfg("c_verdict", color=P[LEVEL_ROLE[v.level]])
        else:
            app._val("c_verdict", "No result yet. The guide explains calibration.")
            app._cfg("c_verdict", color=P["muted"])
        if not dpg.get_item_configuration("calib_win").get("show", False):
            return
        if c["state"] == "running":
            head, role = "Calibrating ... please wait.", "amber"
            lines = [("", "")] * 3
            frac, ov = min(1.0, c["done"] / max(1, c["total"])), "%s  %d/%d" % (c["stage"], c["done"], c["total"])
        elif v is not None:
            head, role = v.headline, LEVEL_ROLE[v.level]
            lines = [(t, LEVEL_ROLE[lv]) for t, lv in v.lines]
            frac, ov = 1.0, "calibrated"
        elif c["state"] in ("failed", "error"):
            head, role = "Calibration failed: %s" % str(c["error"])[:80], "red"
            lines, frac, ov = [("", "")] * 3, 0.0, "failed"
        else:
            head, role = "Not calibrated yet. Press Recalibrate.", "amber"
            lines, frac, ov = [("", "")] * 3, 0.0, ""
        app._val("w_head", head)
        app._cfg("w_head", color=P[role])
        for i, (t, r) in enumerate(lines):
            app._val("w_l%d" % i, t)
            if r:
                app._cfg("w_l%d" % i, color=P[r])
        app._val("w_bar", float(frac))
        app._cfg("w_bar", overlay=ov)
        app._cfg("w_recal", enabled=(not app.busy) and c["state"] != "running")
        app._val("w_state", "The arm is busy." if app.busy else "")
