"""Widget builders + layout application for the control app (Dear PyGui).  SIMULATION ONLY.

build_all(app) creates every widget once (tags are stable: sim_app.py reads / writes them). apply_layout(app) places and
sizes every block from the real viewport (sim/ui_layout.py) and re-applies fixed widths after a text-size change.
`app` supplies: names, cs, R, w, belt, th (button themes), pal, U (UI scale), big / emoji_font (fonts), callbacks (on_*).
"""
import math

import numpy as np

from sim import backends as bk_mod
from sim import realism as rl_mod
from sim import ui_layout as ul
from sim.ui_theme import CHIP

DEG = "°"
MIC_IDLE = "\U0001F3A4 Hold to talk / SPACE"
CHIP_W, CHIP_HW_W = 160, 244                  # logical px: the four state chips / the hardware chip (the dry-run text is long)
HEALTH_KEYS = ("mic", "gpu", "ollama", "calib", "voice")
HEALTH_LABELS = {"mic": "Microphone", "gpu": "GPU (voice)", "ollama": "Brain (Ollama)", "calib": "Calibration",
                 "voice": "Voice model"}
HELP_TEXT = (
    "KEYS\n"
    "  SPACE   hold to talk (release to send)\n"
    "  ESC     STOP NOW - halts the arm at once\n"
    "  Enter   run the typed command\n"
    "  Y / N   answer the plan card (Yes / No)\n"
    "  R       reset all cubes to their start spots\n"
    "  P       pause / continue a running scenario or replay\n"
    "  ?       this help\n"
    "\n"
    "TALK\n"
    "  Type or say: put the green cube in zone 2, stack red on blue,\n"
    "  start the conveyor, reset the cubes. Before the arm moves, a card\n"
    "  shows the plan and a see-through ghost arm plays it in the 3D\n"
    "  window. Untick a step to leave it out, then Yes / No (Y / N).\n"
    "  Ask: where is the red cube? / what is on the belt? / what can you do?\n"
    "  why did it fail?   undo (moves the last cube back, with a card).\n"
    "  A failed step gets a card: Retry / Skip / Reset cube.\n"
    "\n"
    "CONVEYOR (every control also works by voice)\n"
    "  start the belt / slow the belt down / set belt speed to 4\n"
    "  feed the red cube [at 12 cm] / feed a cube every 10 seconds\n"
    "  pick the cube on the conveyor and place it on the blue cube\n"
    "  catch everything from the belt into zone 3 / stop catching\n"
    "\n"
    "CLICK TO ACT\n"
    "  Click a cube on the scene map or in the camera view (or its colour\n"
    "  square in 'What is where'): a menu offers Place in zone, Stack on,\n"
    "  Feed to belt, Back to start. The choice shows the same plan card.\n"
    "  The dashed SAFETY BOX on the map is the limit: a pick or place\n"
    "  outside it is refused, with the reason. Number keys 1-9 pick a\n"
    "  menu entry, Esc closes the menu.\n"
    "\n"
    "STATUS COLOURS\n"
    "  green = OK   amber = waiting / warning   red = problem\n"
    "  The bar under the status line shows a Tip when the robot is idle.\n"
    "\n"
    "RESULTS\n"
    "  Make PDF report: session story (what you said, how it was understood,\n"
    "    the confirmation, the outcome), a calculation sheet per task and per\n"
    "    belt catch, then the kinematics pages. It opens when it is ready.\n"
    "  Scenarios: sort by colour, build a tower, catch 3 from the belt, mixed.\n"
    "    You get a score and a best score. The same window saves a session\n"
    "    and replays it later. 'Answer the plan cards for me' = demo mode.\n"
    "  Screenshot and Record save pictures and a short MP4 clip of the 3D view\n"
    "    and the camera to results/recordings.\n"
    "\n"
    "HARDWARE PREP (Details > Backends)\n"
    "  Camera realism: sliders for noise, light, blur and a hidden top tag.\n"
    "    Run check = picks at five camera levels in a hidden simulation.\n"
    "  Camera menu: simulated or webcam (preview + tags only).\n"
    "  Robot menu: simulated or xArm dry-run. Dry-run only writes the\n"
    "    commands it would send to results/dry_run. Nothing moves, nothing\n"
    "    is sent. The chip row says DRY-RUN while it is on.\n"
    "\n"
    "LEARN\n"
    "  Tour: six stops (status, talk, map, cubes, conveyor, details).\n"
    "    Enter = next, Left = back, Esc = skip. Replay it with the button above.\n"
    "  Missions: three short hands-on tasks. The robot waits for you and\n"
    "    ticks each one: 1 move a cube, 2 catch from the belt, 3 reset the cubes.\n"
    "  Calibration: Details > Calibration > Guide explains the numbers\n"
    "    and when to recalibrate.")


# ------------------------------------------------------------------------------------------------ helpers
def text(app, dpg, label, role=None, **kw):
    """add_text whose colour follows the palette role (restyled when contrast changes)."""
    col = app.pal[role] if role else None
    if col is not None:
        kw["color"] = col
    item = dpg.add_text(label, **kw)
    if role:
        app.roles.append((item, role))
    return item


def title(app, dpg, label, **kw):
    t = text(app, dpg, label.upper(), "accent", **kw)
    dpg.add_separator()
    return t


def size(app, tag, w=None, h=None):
    """Remember a logical size (or a callable L -> logical size) for a widget; apply_sizes() applies it."""
    app.sizes[tag] = (w, h)
    return tag


def panel(app, dpg, tag, border=True, **kw):
    size(app, tag)
    return dpg.child_window(tag=tag, width=200, height=100, border=border, no_scrollbar=kw.pop("no_scrollbar", True), **kw)


def btn(app, dpg, label, tag, cb=None, w=None, h=28, theme=None, user=None, **kw):
    b = dpg.add_button(label=label, tag=tag, callback=cb, user_data=user, width=100, height=20, **kw)
    size(app, tag, w, h)
    if theme is not None:
        dpg.bind_item_theme(b, theme)
    return b


# ------------------------------------------------------------------------------------------------ build
def build_all(app):
    dpg = app.dpg
    with dpg.window(tag="main", no_title_bar=True, no_move=True, no_resize=True, no_scrollbar=True, no_collapse=True):
        _banner(app, dpg)
        _chips(app, dpg)
        _talk(app, dpg)
        _map(app, dpg)
        _cam(app, dpg)
        _info(app, dpg)
        _cubes(app, dpg)
        _belt(app, dpg)
        _last(app, dpg)
        _bottom(app, dpg)
    _details(app, dpg)
    _realism_popup(app, dpg)
    _tips(app, dpg)
    _health_popup(app, dpg)
    _help_popup(app, dpg)
    _menu_popup(app, dpg)


def _banner(app, dpg):
    with panel(app, dpg, "p_banner"):
        t = text(app, dpg, "Starting ...", "text", tag="b_text")
        if app.big:
            dpg.bind_item_font(t, app.big)
        dpg.add_progress_bar(tag="b_bar", width=-1, height=16, default_value=0.0, overlay="")
        size(app, "b_bar", -1, 16)
    btn(app, dpg, "STOP NOW   (Esc)", "b_estop", app.on_estop, ul.STOP_W, ul.BANNER_H, app.th["stop"])
    if app.big:
        dpg.bind_item_font("b_estop", app.big)


def _chips(app, dpg):
    with dpg.group(horizontal=True, tag="g_chips"):
        for tag in ("chip_cal", "chip_voice", "chip_brain", "chip_belt"):
            btn(app, dpg, "...", tag, app.on_chip, CHIP_W, 28, app.th["chip_wait"])
        btn(app, dpg, "Hardware: simulated", "chip_hw", app.on_chip_hw, CHIP_HW_W, 28, app.th["chip_off"])
    text(app, dpg, "SIMULATION ONLY", "amber", tag="t_sim")
    text(app, dpg, "", "soft", tag="t_stats")                     # live session numbers (sim/stats.py), full text in the tooltip
    with dpg.tooltip("t_stats"):
        text(app, dpg, "", "text", tag="t_stats_tip")


def _talk(app, dpg):
    import sim.tts as tts
    with panel(app, dpg, "p_talk"):
        title(app, dpg, "Talk")
        dpg.add_child_window(tag="chat_win", width=-1, height=200, border=True)         # you / robot messages + cards (sim/ui_chat.py)
        dpg.bind_item_theme("chat_win", app.chat_th["chat"])
        size(app, "chat_win", -1, lambda L: ul.chat_height(L["left"].h, app.U))
        ex = (("Red to 1", "put the red cube in zone 1"), ("Stack red", "stack red on green"),
              ("All to 3", "put all cubes in zone 3"), ("Reset", "reset the cubes"),
              ("Belt on", "start the conveyor"), ("Where red?", "where is the red cube?"))
        for row in range(0, len(ex), 3):                      # example chips: a click fills the text box (hover shows the full text)
            with dpg.group(horizontal=True):
                for k, (lab, cmdtxt) in enumerate(ex[row:row + 3]):
                    tg = "ex_%d" % (row + k)
                    btn(app, dpg, lab, tg, app.on_example, lambda L: (L["left"].w / app.U - 24 - 16) / 3, 26, app.th["ghost"], user=cmdtxt)
                    with dpg.tooltip(tg):
                        dpg.add_text("Fills the box with: " + cmdtxt)
        with dpg.group(horizontal=True):
            dpg.add_input_text(tag="cmd_in", hint="type a command or a question", width=100, on_enter=True, callback=app.on_cmd_enter)
            size(app, "cmd_in", lambda L: L["left"].w / app.U - 24 - 64 - 8, None)
            btn(app, dpg, "Run", "b_run", lambda: app.req.append(("run_text",)), 64, 26, app.th["primary"])
        with dpg.group(horizontal=True):
            btn(app, dpg, MIC_IDLE, "b_mic", None, lambda L: 0.55 * L["left"].w / app.U - 20, 28, app.th["ghost"], enabled=False)
            if app.emoji_font:
                dpg.bind_item_font("b_mic", app.emoji_font)
            with dpg.tooltip("b_mic"):
                dpg.add_text("Voice: loading...", tag="mic_tip")
            btn(app, dpg, "Stop after task", "b_stop", app.on_stop, -1, 28, app.th["ghost"], enabled=False)
        dpg.add_progress_bar(tag="v_level", width=-1, height=16, default_value=0.0, overlay="Voice: loading...")
        size(app, "v_level", -1, 16)
        text(app, dpg, "", "soft", tag="v_heard", wrap=0, show=False)
        text(app, dpg, "", "muted", tag="brain_line", show=False)
        with dpg.group(horizontal=True):
            dpg.add_checkbox(label="Speak", tag="ck_speak", default_value=app.cfg["voice"]["speak_replies"] and tts.available(),
                             callback=app.on_speak)
            dpg.add_checkbox(label="Beep", tag="ck_beep", default_value=app.cfg["beep"], callback=app.on_beep_opt)
            dpg.add_checkbox(label="Preview", tag="ck_preview", default_value=app.cfg["preview"], callback=app.on_preview_opt)
            dpg.add_checkbox(label="Auto-retry", tag="ck_retry", default_value=app.cfg["auto_retry"], callback=app.on_retry_opt)


def _map(app, dpg):
    with panel(app, dpg, "p_map"):
        title(app, dpg, "Scene map - click a cube")
        dpg.add_drawlist(width=100, height=100, tag="dl_map")


def _cam(app, dpg):
    with panel(app, dpg, "p_cam"):
        text(app, dpg, "CAMERA (SIMULATED) - CLICK A CUBE", "accent", tag="t_cam_title")
        dpg.add_separator()
        dpg.add_image("tex_cam", tag="img_cam", width=100, height=56)


def _info(app, dpg):
    with panel(app, dpg, "p_info", no_scrollbar=False):
        title(app, dpg, "What is where")
        for n in app.names:
            with dpg.group(horizontal=True):
                r_, g_, b_ = app.R.cube_set[n].rgb
                dpg.add_button(label=" ", tag="i_sw_%d" % n, width=22, height=22, callback=app.on_swatch, user_data=n)
                size(app, "i_sw_%d" % n, 22, 22)
                dpg.bind_item_theme("i_sw_%d" % n, app.th["cube"][n][True])
                text(app, dpg, "%s (cube %d)" % (app.names[n].title(), n), "text", tag="i_name_%d" % n)
            text(app, dpg, "-", "muted", tag="i_where_%d" % n, wrap=0)
        dpg.add_spacer(height=4)
        title(app, dpg, "Key")
        for n, z in enumerate(app.R.zones):
            c = z["color_rgb"]
            dpg.add_text("ZONE %d  place zone" % z["number"], color=tuple(c))
        text(app, dpg, "PICK ZONE  where cubes start", "muted")
        text(app, dpg, "BELT  amber frame = catch window, arrows = flow", "muted", wrap=0)
        text(app, dpg, "PINK RING  where the arm will grab", "muted", wrap=0)
        dpg.add_spacer(height=4)
        title(app, dpg, "Last command")
        text(app, dpg, "-", "soft", tag="i_last", wrap=0)
        dpg.add_spacer(height=4)
        title(app, dpg, "This session")
        text(app, dpg, "No arm task yet.", "soft", tag="i_stats", wrap=0)


def _cubes(app, dpg):
    with panel(app, dpg, "p_cubes", no_scrollbar=False):
        with dpg.group(horizontal=True):
            text(app, dpg, "CUBES", "accent")
            text(app, dpg, "sliders move: red", "muted", tag="t_sel")
        dpg.add_separator()
        with dpg.group(horizontal=True):
            for n in app.names:
                with dpg.group():
                    b = btn(app, dpg, "%s (%d)" % (app.names[n].title(), n), "cb_%d" % n, app.on_select,
                            lambda L: (L["cubes"].w / app.U - 40) / 3, 28, user=n)
                    dpg.bind_item_theme(b, app.th["cube"][n][n == app.sel])
                    dpg.add_checkbox(label="in scene", tag="ck_%d" % n, default_value=app.cs[n]["on"], callback=app.on_toggle,
                                     user_data=n)
        for lab, tag, rng, dv, fmt in (("X", "sl_x", app.bx, 0.5 * sum(app.bx), "%.0f mm"),
                                       ("Y", "sl_y", app.by, 0.5 * sum(app.by), "%.0f mm"),
                                       ("Yaw", "sl_w", (-180, 180), 0.0, "%.0f " + DEG)):
            with dpg.group(horizontal=True):
                text(app, dpg, lab, "muted")
                dpg.add_spacer(width=10, tag="sp_" + tag)
                size(app, "sp_" + tag, 14 if lab == "Yaw" else 30, None)
                dpg.add_slider_float(tag=tag, min_value=rng[0], max_value=rng[1], default_value=dv, format=fmt, width=-1,
                                     callback=app.on_slider)
        third = lambda L: (L["cubes"].w / app.U - 40) / 3      # noqa: E731
        with dpg.group(horizontal=True):
            for lab, tag, r in (("Random pose", "b_rand", "random"), ("Centre", "b_centre", "centre"),
                                ("Random layout", "b_layout", "layout")):
                btn(app, dpg, lab, tag, lambda s_, a_, u: app.req.append(u), third, 30, app.th["ghost"], user=r)
        with dpg.group(horizontal=True):
            btn(app, dpg, "Reset all cubes  (R)", "b_reset", app.on_reset_all, lambda L: 0.5 * L["cubes"].w / app.U - 16, 32,
                app.th["primary"])
            btn(app, dpg, "Save as start", "b_savestart", app.on_save_start, -1, 32, app.th["ghost"])


FEED_ANY_LABEL = "Next free"


def feed_labels(names):
    return [FEED_ANY_LABEL] + [names[n].title() for n in names]


def catch_labels(zone_numbers, names):
    return ["Zone %d" % z for z in zone_numbers] + ["On top of %s" % names[n].title() for n in names]


def _belt(app, dpg):
    """Conveyor panel. Every setting here is also a voice / text command (see the help text); the readout is live."""
    b = app.cfg["belt"]
    with panel(app, dpg, "p_belt", no_scrollbar=False):
        with dpg.group(horizontal=True):
            text(app, dpg, "CONVEYOR", "accent")
            text(app, dpg, "stopped", "muted", tag="belt_state")
            text(app, dpg, "(?)", "amber", tag="belt_help")
            with dpg.tooltip("belt_help"):
                dpg.add_text(app.BELT_HELP, wrap=int(app.U * 340))
        dpg.add_separator()
        with dpg.group(horizontal=True):
            btn(app, dpg, "Start belt", "b_belt", app.on_belt_toggle, 96, 28, app.th["primary"])
            dpg.add_slider_float(tag="sl_belt", min_value=0.0, max_value=6.0, format="%.1f cm/s", width=-1,
                                 default_value=b["speed_cm_s"], callback=app.on_belt_speed)
        with dpg.group(horizontal=True):
            text(app, dpg, "Feed", "muted")
            dpg.add_combo(feed_labels(app.names), default_value=FEED_ANY_LABEL if b["feed_cube"] == 0 else app.names.get(b["feed_cube"], app.names[1]).title(),
                          tag="cb_feed", width=84, callback=app.on_belt_opts)
            size(app, "cb_feed", 84, None)
            btn(app, dpg, "Feed now", "b_feed", app.on_feed, -1, 28, app.th["ghost"])
        with dpg.group(horizontal=True):
            text(app, dpg, "Start at", "muted")
            dpg.add_slider_float(tag="sl_feedpos", min_value=3.0, max_value=24.0, format="%.0f cm from the feed end", width=-1,
                                 default_value=b["feed_pos_cm"], callback=app.on_belt_opts)
        with dpg.group(horizontal=True):
            dpg.add_checkbox(label="Auto-feed every", tag="ck_autofeed", default_value=False, callback=app.on_belt_opts)
            dpg.add_input_int(tag="in_feedevery", default_value=int(round(b["auto_feed_s"])), min_value=3, max_value=600, min_clamped=True,
                              max_clamped=True, step=0, width=48, callback=app.on_belt_opts)
            size(app, "in_feedevery", 48, None)
            text(app, dpg, "s", "muted")
        with dpg.group(horizontal=True):
            dpg.add_checkbox(label="Auto-catch", tag="ck_autocatch", default_value=b["auto_catch"], callback=app.on_belt_opts)
            dpg.add_combo(catch_labels(app.R.zone_numbers, app.names), default_value="Zone 1", tag="cb_catch", width=-1,
                          callback=app.on_belt_opts)
        dpg.add_separator()
        text(app, dpg, "-", "soft", tag="belt_cubes", wrap=0)
        text(app, dpg, "-", "soft", tag="belt_speed", wrap=0)
        text(app, dpg, "-", "muted", tag="belt_plan", wrap=0)


def _last(app, dpg):
    with panel(app, dpg, "p_last"):
        with dpg.group(horizontal=True):
            text(app, dpg, "LAST RUN", "accent")
            t = text(app, dpg, "-", "muted", tag="lr_outcome")
        dpg.add_separator()
        text(app, dpg, "Nothing has run yet.", "soft", tag="lr_text", wrap=0)


def _bottom(app, dpg):
    with dpg.group(horizontal=True, tag="g_bot_l"):
        btn(app, dpg, "Show details", "b_details", app.on_details, 120, 36, app.th["ghost"])
        btn(app, dpg, "Make PDF report", "b_report", app.on_report, 150, 36, app.th["primary"])
        btn(app, dpg, "Help  (?)", "b_help", app.on_help, 86, 36, app.th["ghost"])
        btn(app, dpg, "3D window", "b_3d", app.on_3d, 100, 36, app.th["ghost"])
        btn(app, dpg, "Scenarios", "b_scn", app.on_scn, 110, 36, app.th["ghost"])
        btn(app, dpg, "Screenshot", "b_shot", app.on_shot, 104, 36, app.th["ghost"])
        btn(app, dpg, "Record", "b_rec", app.on_rec, 112, 36, app.th["ghost"])
        text(app, dpg, "", "muted", tag="t_report", show=False)        # report messages go to the chat now (bottom bar is full)
    with dpg.group(horizontal=True, tag="g_bot_r"):
        text(app, dpg, "Speed", "muted")
        dpg.add_slider_float(tag="sl_speed", min_value=0.25, max_value=app.cfg["speed_cap"], default_value=app.cfg["playback_speed"], format="%.2fx",
                             width=120, callback=app.on_speed)
        size(app, "sl_speed", 120, None)
        text(app, dpg, "Text size", "muted")
        btn(app, dpg, "A-", "b_ad", app.on_scale, 40, 36, app.th["ghost"], user=-1)
        btn(app, dpg, "A+", "b_au", app.on_scale, 40, 36, app.th["ghost"], user=+1)
        btn(app, dpg, "High contrast", "b_hc", app.on_contrast, 112, 36, app.th["ghost"])


TIPS = {"ck_speak": "Read the robot's answers and questions aloud.",
        "ck_beep": "Short beep when listening starts and when it ends.",
        "ck_preview": "Before the arm moves, show a see-through ghost arm that plays the plan, and ask first. Untick to run typed commands at once.",
        "ck_retry": "If a step fails, try it once more by itself (looks again and re-plans). Off: the failure card asks you.",
        "b_stop": "Finish the task that is running, skip the rest.",
        "b_estop": "Halts the arm right now and clears the queue. Same as the Esc key.",
        "b_reset": "Put every cube back on its start spot (key: R).",
        "b_savestart": "Remember where the cubes are now as the start layout.",
        "b_details": "Kinematics, joint plot, calibration, startup check, log.",
        "b_3d": "Bring the 3D window to the front, or send it behind.",
        "b_calguide": "What calibration is, what the numbers mean, when to recalibrate, and the Recalibrate button.",
        "b_report": "Build a PDF of this session: what you said, how I understood it, the calculation sheets, the kinematics. Then open it.",
        "b_scn": "Scenarios (sort, tower, catch from the belt) with a score, and save / replay a session. While one runs this button pauses it.",
        "b_shot": "Save a picture of the app, the 3D view and the camera view to results/recordings.",
        "b_rec": "Record a short clip of the 3D view and the camera view (MP4) to results/recordings. Click again to stop.",
        "t_stats": "Arm tasks of this session: share that worked, mean place error, mean simulated time per task.",
        "b_hc": "Switch between the normal and the high-contrast colours.",
        "chip_voice": "Click for the startup check.", "chip_brain": "Click for the startup check.",
        "chip_cal": "Click for the startup check.", "chip_belt": "Conveyor state. The controls are on the right.",
        "b_belt": "Start or stop the belt. Voice: 'start the belt', 'stop the belt'.",
        "sl_belt": "Belt speed 0-6 cm/s. Voice: 'set belt speed to 4', 'slow the belt down', 'speed up the belt'.",
        "cb_feed": "Which cube Feed now and Auto-feed put on the belt. 'Next free' takes the next cube that is not on the belt.",
        "b_feed": "Put the chosen cube on the belt now. Voice: 'feed the red cube'.",
        "sl_feedpos": "Where on the belt a fed cube starts. Voice: 'feed the red cube at 12 cm'.",
        "ck_autofeed": "Feed a cube again and again. Voice: 'feed a cube every 10 seconds', 'stop feeding'.",
        "ck_autocatch": "The arm catches every cube that arrives on the belt. Voice: 'catch everything from the belt into zone 3', 'stop catching'.",
        "cb_catch": "Where caught cubes go: a place zone, or on top of another cube.",
        "sl_cap": "The playback Speed slider can never go above this. Lower it for a slower, safer demo.",
        "ck_limits": "Draw the dashed SAFETY BOX (the arm refuses picks and places outside it).",
        "sl_speed": "Playback speed of the arm (capped by Details > Safety > Speed cap).",
        "chip_hw": "Which camera and robot are in use. Simulated = nothing real is connected. DRY-RUN = the commands for the real xArm are only written to a log file. Click to open Details > Backends.",
        "cb_camera": "Where the camera picture comes from. Webcam = live preview and tag detection only (no calibration, picks still use the simulated camera). No webcam found: stays on the simulation.",
        "cb_robot": "Which robot gets the commands. xArm dry-run writes every command it WOULD send to a log file and sends nothing; the simulated arm still moves.",
        "b_dry_log": "Open the folder with the dry-run command logs (one JSON line per command).",
        "b_rl_open": "Camera realism sliders (noise, light, blur, hidden tag) and the robustness check.",
        "sl_rl_noise": "Sensor noise in times the placeholder amount. 1.0x = the normal simulated camera.",
        "sl_rl_light": "Scene brightness. 100 % = normal. A dim room makes the tags harder to find.",
        "sl_rl_blur": "Extra blur in pixels (out of focus, motion) on top of the normal blur.",
        "sl_rl_hidden": "How much of every cube top tag a dark patch (finger, shadow) hides. The side tags stay visible.",
        "b_rl_reset": "Put all four sliders back to the normal simulated camera.",
        "in_rb_n": "Pick attempts per level. More = a better number, but slower (about 6 s per pick).",
        "b_rb_run": "Run picks at five camera levels in a hidden simulation and show how many worked. The visible arm does not move.",
        "i_sw_1": "Click for actions on this cube.", "i_sw_2": "Click for actions on this cube.", "i_sw_3": "Click for actions on this cube."}


def _tips(app, dpg):
    for tag, msg in TIPS.items():
        with dpg.tooltip(tag):
            dpg.add_text(msg)


def _details(app, dpg):
    with dpg.window(tag="details_win", no_title_bar=True, no_move=True, no_resize=True, no_scrollbar=True, no_collapse=True,
                    show=False, pos=[0, 0], width=400, height=300):
        with dpg.group(horizontal=True):
            with panel(app, dpg, "d_kin", no_scrollbar=False):
                with dpg.group(horizontal=True):
                    text(app, dpg, "KINEMATICS", "accent")
                    text(app, dpg, "Phase:", "muted")
                    text(app, dpg, "idle", "text", tag="k_phase")
                dpg.add_separator()
                with dpg.table(tag="t_kin", header_row=True, row_background=True, borders_innerH=True,
                               policy=dpg.mvTable_SizingStretchProp):
                    for c_ in ("Joint", "Angle", "deg/s", "Limits"):
                        dpg.add_table_column(label=c_)
                    for i in range(5):
                        with dpg.table_row():
                            text(app, dpg, "J%d" % (i + 1), "muted")
                            dpg.add_text("-", tag="k_a%d" % i)
                            dpg.add_text("-", tag="k_v%d" % i)
                            lo, hi = np.degrees(app.w.arm_lo[i]), np.degrees(app.w.arm_hi[i])
                            text(app, dpg, "%.0f..%.0f" % (lo, hi), "muted")
                with dpg.group(horizontal=True):
                    for col in ((("TCP x", "k_x"), ("TCP y", "k_y"), ("TCP z", "k_z"), ("Gripper", "k_g")),
                                (("Roll", "k_r"), ("Pitch", "k_p"), ("Yaw", "k_yaw"))):
                        with dpg.group():
                            for lab, tag in col:
                                with dpg.group(horizontal=True):
                                    text(app, dpg, lab, "muted")
                                    dpg.add_text("-", tag=tag)
            with panel(app, dpg, "d_plot"):
                text(app, dpg, "JOINT ANGLES", "accent")
                dpg.add_separator()
                with dpg.plot(height=-1, width=-1, no_menus=True, no_box_select=True, no_mouse_pos=True):
                    dpg.add_plot_legend(location=dpg.mvPlot_Location_NorthEast, outside=True)
                    dpg.add_plot_axis(dpg.mvXAxis, label="s", tag="ax_x")
                    dpg.add_plot_axis(dpg.mvYAxis, label="deg", tag="ax_y")
                    for i, col in enumerate(((255, 110, 110), (255, 180, 80), (120, 220, 120), (90, 170, 255), (190, 130, 255))):
                        s = dpg.add_line_series([], [], label="J%d" % (i + 1), parent="ax_y", tag="ser%d" % i)
                        with dpg.theme() as lt:
                            with dpg.theme_component(dpg.mvLineSeries):
                                dpg.add_theme_color(dpg.mvPlotCol_Line, col, category=dpg.mvThemeCat_Plots)
                                dpg.add_theme_style(dpg.mvPlotStyleVar_LineWeight, 2.0 * app.S, category=dpg.mvThemeCat_Plots)
                        dpg.bind_item_theme(s, lt)
                    dpg.set_axis_limits("ax_x", -10, 0)
            with panel(app, dpg, "d_calib", no_scrollbar=False):
                text(app, dpg, "CALIBRATION", "accent")
                dpg.add_separator()
                dpg.add_progress_bar(tag="c_bar", width=-1, height=16, overlay="")
                size(app, "c_bar", -1, 16)
                text(app, dpg, "-", "text", tag="c_src", wrap=0)
                text(app, dpg, "", "muted", tag="c_rms", wrap=0)
                text(app, dpg, "", "muted", tag="c_ext", wrap=0)
                text(app, dpg, "-", "muted", tag="c_verdict", wrap=0)
                with dpg.group(horizontal=True):
                    btn(app, dpg, "Recalibrate", "b_recal", lambda s, a, u: app.req.append(u), 104, 28, app.th["ghost"], user="recal")
                    btn(app, dpg, "Guide", "b_calguide", app.on_calib_guide, -1, 28, app.th["ghost"])
                with dpg.group(horizontal=True):
                    btn(app, dpg, "Pick & Place", "b_pick", lambda: app.req.append("pick"), 104, 28, app.th["primary"])
                    text(app, dpg, "selected cube to zone", "muted")
                    dpg.add_combo(("1", "2", "3"), default_value="1", tag="cb_zone", width=48)
                    size(app, "cb_zone", 48, None)
                dpg.add_spacer(height=2)
                text(app, dpg, "STARTUP CHECK", "accent")
                dpg.add_separator()
                _health_rows(app, dpg, "d", compact=True)

            with panel(app, dpg, "d_last", no_scrollbar=False):
                text(app, dpg, "LAST RUN", "accent")
                dpg.add_separator()
                t = text(app, dpg, "-", "muted", tag="r_outcome")
                if app.big:
                    dpg.bind_item_font(t, app.big)
                text(app, dpg, "", "muted", tag="r_grasp", wrap=0)
                for lab, tag in (("True pose", "r_true"), ("Estimated", "r_est"), ("Pose error", "r_err"), ("Place error", "r_place")):
                    text(app, dpg, lab, "muted")
                    dpg.add_text("-", tag=tag)
                text(app, dpg, "", "soft", tag="belt_info", wrap=0)

            with panel(app, dpg, "d_safe", no_scrollbar=False):
                text(app, dpg, "SAFETY", "accent")
                dpg.add_separator()
                text(app, dpg, app.limits_text(), "soft", tag="t_limits", wrap=0)
                dpg.add_spacer(height=4)
                text(app, dpg, "Speed cap", "muted")
                dpg.add_slider_float(tag="sl_cap", min_value=0.25, max_value=4.0, default_value=app.cfg["speed_cap"], format="%.2fx",
                                     width=-1, callback=app.on_cap)
                dpg.add_spacer(height=4)
                dpg.add_checkbox(label="Show safety box", tag="ck_limits", default_value=app.cfg["show_limits"],
                                 callback=app.on_limits)
            with panel(app, dpg, "d_hw", no_scrollbar=False):
                _backends(app, dpg)
            with panel(app, dpg, "log_win", no_scrollbar=False):
                with dpg.group(horizontal=True):
                    text(app, dpg, "LOG", "accent")
                    text(app, dpg, "", "muted", tag="t_fps")
                dpg.add_separator()


def _backends(app, dpg):
    """Details > Backends: which camera / robot is in use (inside the d_hw panel)."""
    text(app, dpg, "BACKENDS", "accent")
    dpg.add_separator()
    text(app, dpg, "Camera", "muted")
    dpg.add_combo([bk_mod.CAMERA_LABELS[k] for k in bk_mod.CAMERA_KINDS], tag="cb_camera", width=-1, callback=app.on_backend_cam,
                  default_value=bk_mod.CAMERA_LABELS["sim"])
    text(app, dpg, "Robot", "muted")
    dpg.add_combo([bk_mod.ROBOT_LABELS[k] for k in bk_mod.ROBOT_KINDS], tag="cb_robot", width=-1, callback=app.on_backend_robot,
                  default_value=bk_mod.ROBOT_LABELS["sim"])
    dpg.add_spacer(height=2)
    btn(app, dpg, "Camera realism ...", "b_rl_open", app.on_rl_open, -1, 28, app.th["ghost"])
    btn(app, dpg, "Open dry-run logs", "b_dry_log", app.on_dry_log, -1, 28, app.th["ghost"])
    text(app, dpg, "Everything is simulated.", "soft", tag="hw_status", wrap=0)
    text(app, dpg, "", "muted", tag="hw_last", wrap=0)


def _realism_popup(app, dpg):
    """Realism sliders + robustness check (a small window; Details > Backends opens it)."""
    r = app.cfg["realism"]
    with dpg.window(tag="rl_win", label="Camera realism", no_collapse=True, show=False, width=520, height=520, pos=[200, 100],
                    on_close=app.on_rl_close):
        text(app, dpg, "Make the simulated camera worse, like a real C270 on a bad day. Picks use this picture.", "soft", wrap=0)
        with dpg.table(tag="t_rl", header_row=False, policy=dpg.mvTable_SizingFixedFit):
            dpg.add_table_column(width_fixed=True, init_width_or_weight=int(80 * app.U))
            dpg.add_table_column(width_stretch=True, init_width_or_weight=1.0)
            for key, (lab, dv, lo, hi, fmt, tip) in rl_mod.FIELDS.items():
                with dpg.table_row():
                    text(app, dpg, lab, "text")
                    dpg.add_slider_float(tag="sl_rl_" + key, min_value=lo, max_value=hi, default_value=r[key], format=fmt, width=-1,
                                         callback=app.on_realism, user_data=key)
        with dpg.group(horizontal=True):
            btn(app, dpg, "Reset to default", "b_rl_reset", app.on_rl_reset, 140, 28, app.th["ghost"])
            text(app, dpg, rl_mod.describe(r), "muted", tag="rl_state")
        text(app, dpg, rl_mod.WHAT_IT_TESTS, "soft", wrap=0)
        dpg.add_separator()
        text(app, dpg, "ROBUSTNESS CHECK", "accent")
        text(app, dpg, "Runs real picks in a hidden simulation at five camera levels. The arm you see does not move.", "soft", wrap=0)
        with dpg.group(horizontal=True):
            text(app, dpg, "Picks per level", "muted")
            dpg.add_input_int(tag="in_rb_n", default_value=2, min_value=1, max_value=5, min_clamped=True, max_clamped=True, step=1,
                              step_fast=1, width=90)
            size(app, "in_rb_n", 90, None)
            btn(app, dpg, "Run check (about 1 min)", "b_rb_run", app.on_rb_run, 190, 28, app.th["primary"])
            btn(app, dpg, "Cancel", "b_rb_cancel", app.on_rb_cancel, 80, 28, app.th["ghost"], show=False)
        text(app, dpg, "", "muted", tag="rb_msg", wrap=0)
        with dpg.table(tag="t_rb", header_row=True, row_background=True, borders_innerH=True, policy=dpg.mvTable_SizingStretchProp):
            for c_ in ("Camera level", "Picks ok", "Rate", "Place error"):
                dpg.add_table_column(label=c_)
            for i, (lab, _o) in enumerate(rl_mod.LEVELS):
                with dpg.table_row():
                    text(app, dpg, lab, "text")
                    for j in range(3):
                        dpg.add_text("-", tag="rb_%d_%d" % (i, j))
        text(app, dpg, "", "text", tag="rb_hint", wrap=0)
        dpg.add_separator()
        btn(app, dpg, "Close", "b_rl_close", app.on_rl_close, 100, 28, app.th["ghost"])


def _health_rows(app, dpg, pre, compact=False):
    """One row per check: [status] label [fix button]; the detail text is under the row (popup) or in a tooltip (Details)."""
    for k in HEALTH_KEYS:
        dot = "%s_%s_dot" % (pre, k)
        with dpg.group(horizontal=True):
            dpg.add_button(label="...", tag=dot, width=52, height=20)
            size(app, dot, 52, 20)
            text(app, dpg, HEALTH_LABELS[k], "text", tag="%s_%s_lab" % (pre, k))
            dpg.add_button(label="fix", tag="%s_%s_fix" % (pre, k), height=22, show=False, callback=app.on_health_fix, user_data=k)
            size(app, "%s_%s_fix" % (pre, k), None, 22)
        if compact:
            with dpg.tooltip(dot):
                text(app, dpg, "", "muted", tag="%s_%s_txt" % (pre, k))
        else:
            text(app, dpg, "", "muted", tag="%s_%s_txt" % (pre, k), wrap=0)


def _health_popup(app, dpg):
    with dpg.window(tag="health_win", label="Startup check", no_move=True, no_resize=True, no_collapse=True, show=False,
                    width=520, height=400, pos=[100, 100], on_close=app.on_health_close):
        text(app, dpg, "Startup check. Green means ready. For amber or red, press the fix button.", "soft", wrap=0)
        dpg.add_separator()
        _health_rows(app, dpg, "p")
        dpg.add_separator()
        with dpg.group(horizontal=True):
            dpg.add_button(label="Check again", tag="p_recheck", callback=app.on_health_recheck, width=120, height=28)
            dpg.add_button(label="Close", tag="p_close", callback=app.on_health_close, width=100, height=28)
            size(app, "p_recheck", 120, 28)
            size(app, "p_close", 100, 28)
            text(app, dpg, "", "muted", tag="p_msg")


def _menu_popup(app, dpg):
    """Click-a-cube menu (content is rebuilt by App.open_menu each time)."""
    with dpg.window(tag="menu_win", no_title_bar=True, no_move=True, no_resize=True, no_scrollbar=True, no_collapse=True,
                    no_saved_settings=True, show=False, width=300, height=300, pos=[0, 0]):
        pass


def _help_popup(app, dpg):
    with dpg.window(tag="help_win", label="Help", no_collapse=True, show=False, width=520, height=470, pos=[200, 120]):
        with dpg.group(horizontal=True):                      # buttons first: they stay visible without scrolling
            btn(app, dpg, "Replay tour", "h_tour", lambda: app.on_replay_tour(), 120, 30, app.th["primary"])
            btn(app, dpg, "Start missions", "h_missions", lambda: app.on_start_missions(), 140, 30, app.th["ghost"])
            btn(app, dpg, "Close", "h_close", lambda: dpg.configure_item("help_win", show=False), 90, 30, app.th["ghost"])
        dpg.add_separator()
        dpg.add_text(HELP_TEXT, tag="help_text")


# ------------------------------------------------------------------------------------------------ layout
def _res(v, L, U):
    """size spec -> pixels: None = leave, -1 = fill, number = logical px, callable(L) = logical px."""
    if v is None:
        return None
    if callable(v):
        v = v(L)
    return -1 if v == -1 else max(1, int(round(v * U)))


def apply_layout(app, vw, vh):
    """Place and size every block for a vw x vh (physical px) viewport at the app's UI scale."""
    dpg, U = app.dpg, app.U
    L = ul.compute(vw, vh, U, app.details_open)
    app.L = L
    place = {"p_banner": "banner", "p_talk": "left", "p_map": "map", "p_cam": "cam", "p_info": "info", "p_cubes": "cubes",
             "p_belt": "belt", "p_last": "last"}
    for tag, key in place.items():
        r = L[key]
        dpg.configure_item(tag, pos=[r.x, r.y], width=max(1, r.w), height=max(1, r.h), show=r.h > 0)
    r = L["stop"]
    dpg.configure_item("b_estop", pos=[r.x, r.y], width=r.w, height=r.h)
    dpg.configure_item("g_chips", pos=[L["chips"].x, L["chips"].y])
    dpg.configure_item("t_sim", pos=[L["chips"].x + L["chips"].w - int(130 * U), L["chips"].y + int(6 * U)])
    dpg.configure_item("t_stats", pos=[L["chips"].x + int((4 * (CHIP_W + 8) + CHIP_HW_W + 8 + 10) * U), L["chips"].y + int(6 * U)])
    b = L["bottom"]
    dpg.configure_item("g_bot_l", pos=[b.x, b.y + int(2 * U)])
    right_w = int(U * (46 + 120 + 62 + 40 + 40 + 112 + 8 * 7))
    dpg.configure_item("g_bot_r", pos=[b.x + b.w - right_w, b.y + int(2 * U)])
    # drawing areas
    md, cd = L["map_draw"], L["cam_draw"]
    dpg.configure_item("img_cam", width=cd.w, height=cd.h)
    app.map_size = (md.w, md.h)
    dpg.configure_item("dl_map", width=md.w, height=md.h)
    # details window
    d = L["details"]
    dpg.configure_item("details_win", pos=[d.x, d.y], width=d.w, height=d.h, show=app.details_open)
    inner_w = d.w - int(24 * U)
    fr = (("d_kin", 0.16), ("d_plot", 0.13), ("d_calib", 0.19), ("d_last", 0.12), ("d_safe", 0.12), ("d_hw", 0.16), ("log_win", 0.12))
    for tag, f in fr:
        dpg.configure_item(tag, width=int(inner_w * f) - int(8 * U), height=d.h - int(18 * U))
    # fixed widths / heights (after a scale change)
    for tag, (w, h) in app.sizes.items():
        kw = {}
        rw, rh = _res(w, L, U), _res(h, L, U)
        if rw is not None and tag not in place:
            kw["width"] = rw
        if rh is not None and tag not in place:
            kw["height"] = rh
        if kw and dpg.does_item_exist(tag) and tag not in ("p_banner", "p_talk", "p_map", "p_cam", "p_info", "p_cubes", "p_belt", "p_last",
                                                            "d_kin", "d_plot", "d_calib", "d_last", "d_safe", "d_hw", "log_win"):
            dpg.configure_item(tag, **kw)
    # health popup centred
    pw_, ph_ = int(520 * U), int(405 * U)
    dpg.configure_item("health_win", width=pw_, height=ph_, pos=[max(0, (vw - pw_) // 2), max(0, int(vh * 0.2))])
    hh = min(int(700 * U), vh - int(30 * U))
    dpg.configure_item("help_win", width=int(560 * U), height=hh, pos=[max(0, (vw - int(560 * U)) // 2), max(int(8 * U), (vh - hh) // 2)])
    rw_, rh_ = int(520 * U), min(int(700 * U), vh - int(20 * U))
    dpg.configure_item("rl_win", width=rw_, height=rh_, pos=[max(0, (vw - rw_) // 2), max(int(8 * U), (vh - rh_) // 2)])
    app.layout_key = (vw, vh, app.f, app.details_open)
    return L
