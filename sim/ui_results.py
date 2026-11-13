"""Results window for the control app: scenarios (missions + score), session save / replay.  SIMULATION ONLY.

Widgets only (Dear PyGui); the logic lives in sim_app.App (start_mission, start_replay, save_session ...) and in the pure
modules sim/missions.py + sim/session_log.py. Callbacks may run on the dpg thread: they only queue app.ui_req entries.
"""
from sim import missions as ms
from sim import session_log as sl
from sim import ui_build

WIN_W, WIN_H = 620, 790          # logical px (scaled by the UI scale)

COPY = {
    "intro": "Pick a scenario. I set the cubes up, then type its commands for you. You answer each plan card with Yes, "
             "or tick the box below and I answer for you.",
    "score": "Score: 1000 per finished step, plus an accuracy bonus, minus 2 points per second over par (config/missions.yaml).",
    "auto": "Answer the plan cards for me (demo mode)",
    "auto_tip": "Off: you press Yes on every plan card, as in normal use. On: I press Yes after the ghost arm has played, so a demo runs by itself.",
    "session": "Save the commands and results of this session. Replay runs them again later, for a demo, through the same plan cards.",
}


class Results:
    def __init__(self, app, dpg):
        self.app, self.dpg = app, dpg
        self.files = []              # [(path, label)] of the saved sessions in the combo
        self.t_slow = 0.0
        self._build()

    # ------------------------------------------------------------------ build
    def _build(self):
        dpg, app = self.dpg, self.app
        T = ui_build.text
        with dpg.window(tag="scn_win", label="Scenarios and sessions", no_collapse=True, show=False, no_saved_settings=True,
                        width=WIN_W, height=WIN_H, pos=[100, 40]):
            T(app, dpg, "SCENARIOS", "accent")
            T(app, dpg, COPY["intro"], "soft", wrap=0)
            for mid in ms.ORDER:
                m = ms.MISSIONS[mid]
                with dpg.group(horizontal=True):
                    ui_build.btn(app, dpg, m.title, "s_btn_" + mid, lambda s, a, u: app.ui_req.append(("mission", u)), 190, 34,
                                 app.th["primary"], user=mid)
                    with dpg.group():
                        T(app, dpg, m.blurb, "text", wrap=int(330 * app.U))
                        T(app, dpg, ms.best_text(app.cfg["mission_best"], mid), "muted", tag="s_best_" + mid)
            dpg.add_spacer(height=2)
            dpg.add_checkbox(label=COPY["auto"], tag="ck_autoconfirm", default_value=app.cfg["auto_confirm_demo"],
                             callback=lambda s, a: app.ui_req.append(("autoconfirm", bool(a))))
            with dpg.tooltip("ck_autoconfirm"):
                dpg.add_text(COPY["auto_tip"], wrap=int(app.U * 340))
            with dpg.group(horizontal=True):
                ui_build.btn(app, dpg, "Pause", "s_pause", lambda: app.ui_req.append(("pause",)), 110, 30, app.th["ghost"], show=False)
                ui_build.btn(app, dpg, "Cancel scenario", "s_cancel", lambda: app.ui_req.append(("drv_cancel",)), 150, 30, app.th["ghost"],
                             show=False)
                T(app, dpg, "", "muted", tag="s_status", wrap=0)
            dpg.add_separator()
            T(app, dpg, "LAST RESULT", "accent")
            for i in range(6):
                T(app, dpg, "", "soft" if i else "text", tag="s_res%d" % i, wrap=0, show=False)
            T(app, dpg, "No scenario played yet.", "muted", tag="s_res_none", wrap=0)
            T(app, dpg, COPY["score"], "muted", wrap=0)
            dpg.add_separator()
            T(app, dpg, "SESSION", "accent")
            T(app, dpg, COPY["session"], "soft", wrap=0)
            with dpg.group(horizontal=True):
                ui_build.btn(app, dpg, "Save session", "s_save", lambda: app.ui_req.append(("save_session",)), 130, 30, app.th["primary"])
                T(app, dpg, "", "muted", tag="s_ses_status", wrap=0)
            with dpg.group(horizontal=True):
                dpg.add_combo([], tag="s_files", width=300, default_value="")
                ui_build.size(app, "s_files", 300, None)
                ui_build.btn(app, dpg, "Replay", "s_replay", lambda: app.ui_req.append(("replay",)), 100, 30, app.th["ghost"])
            dpg.add_spacer(height=4)
            ui_build.btn(app, dpg, "Close", "s_close", lambda: dpg.configure_item("scn_win", show=False), 100, 30, app.th["ghost"])
        with dpg.tooltip("s_replay"):
            dpg.add_text("Replay the chosen saved session: same commands, same plan cards.", wrap=int(app.U * 300))

    # ------------------------------------------------------------------ open / refresh
    def refresh_files(self):
        dpg = self.dpg
        self.files = sl.list_sessions(self.app.session_dir)
        labels = [lab for _, lab in self.files]
        dpg.configure_item("s_files", items=labels)
        cur = dpg.get_value("s_files")
        if labels and cur not in labels:
            dpg.set_value("s_files", labels[0])
        elif not labels:
            dpg.set_value("s_files", "")

    def chosen_path(self):
        cur = self.dpg.get_value("s_files")
        return next((p for p, lab in self.files if lab == cur), None)

    def open(self):
        dpg, app = self.dpg, self.app
        vw, vh = dpg.get_viewport_client_width(), dpg.get_viewport_client_height()
        w, h = min(int(WIN_W * app.U), vw - 20), min(int(WIN_H * app.U), vh - 20)
        self.refresh_files()
        for mid in ms.ORDER:
            dpg.set_value("s_best_" + mid, ms.best_text(app.cfg["mission_best"], mid))
        dpg.configure_item("scn_win", show=True, width=w, height=h, pos=[max(0, (vw - w) // 2), max(10, (vh - h) // 2)])
        dpg.focus_item("scn_win")

    def set_result(self, lines):
        dpg = self.dpg
        for i in range(6):
            dpg.set_value("s_res%d" % i, lines[i] if i < len(lines) else "")
            dpg.configure_item("s_res%d" % i, show=i < len(lines))
        dpg.configure_item("s_res_none", show=not lines)

    def set_best(self, mid):
        self.dpg.set_value("s_best_" + mid, ms.best_text(self.app.cfg["mission_best"], mid))

    # ------------------------------------------------------------------ per frame (cheap, throttled)
    def update(self, now):
        if now - self.t_slow < 0.2:
            return
        self.t_slow = now
        dpg, app = self.dpg, self.app
        if not dpg.get_item_configuration("scn_win").get("show", False):
            return
        idle = (not app.busy) and app.calibrated() and app.driver is None
        for mid in ms.ORDER:
            app._cfg("s_btn_" + mid, enabled=idle)
        app._cfg("s_replay", enabled=idle and bool(self.files))
        app._cfg("s_save", enabled=len(app.slog) > 1)
        run = app.driver is not None
        app._cfg("s_pause", show=run, label="Continue" if app.driver_paused else "Pause")
        app._cfg("s_cancel", show=run)
        app._val("s_status", app.drv_status_text())
