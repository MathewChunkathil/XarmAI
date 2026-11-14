"""XarmAI simulation control app (Dear PyGui + clean PyBullet 3D window).  SIMULATION ONLY.

    .venv/Scripts/python -I scripts/sim_app.py

GUI v2: one screen, no tabs. Top: status banner + STOP NOW + chips. Left: TALK. Middle: scene map + camera + what-is-where.
Right: cubes + conveyor. Bottom bar: Details (kinematics, calibration, health, log), PDF report, help, text size.
The PyBullet 3D window docks beside it (or sits behind it on a small screen: "3D view" button).
Layout maths: sim/ui_layout.py, widgets: sim/ui_build.py, map: sim/ui_scene.py, settings: sim/settings.py,
startup check: sim/health.py. Calibration is cached in results/sim_calib/sim_calib.json ("Recalibrate" reruns it in a
background thread). Pick & Place = perceive (C270 sim camera + AprilTags) -> candidates -> IK -> pick -> place.
Scored headless batch stays in scripts/sim_demo.py.

Threading: PyBullet GUI client and Dear PyGui both live in the MAIN thread. During a (blocking) pick-and-place the
UI is pumped from the SimWorld.on_step hook, so the window never freezes. STOP NOW / ESC sets a flag that raises
sim.safety.EmergencyStop from that hook (hard abort, caught in the main loop). Calibration runs in a worker thread
with its own headless SimWorld (separate DIRECT client).
Test hooks: XARM_APP_TEST=1 (set sliders, press Pick & Place, save screenshots to XARM_APP_SHOTS, exit),
XARM_APP_VIEWPORT=1366x768 (force the control window size), XARM_APP_SCALE=1.0 (force the UI scale),
XARM_APP_ESTOP_PHASE=place (press STOP NOW when the run reaches that phase), XARM_APP_SETTINGS=<file>,
XARM_APP_SCENARIO=<file> (scripted run: lines `cmd <text>`, `shot <name>`, `watch <phase> <name> [steps]`, `wait <s>`,
`waitidle`, `waitfor <python expr on self>`, `set <python stmt on self>`, `click feed|belt|yes|no|retry|skip|resetcube`, `end`;
`camshot <name>` / `fullcam <name>` (camera picture files), `mapclick <n>` / `camclick <n>` / `realclick map|cam <n>` (real mouse) click cube n, `menu <label text>` picks a menu entry;
`cmd` returns when a plan card + ghost preview is waiting; set self.cfg['preview']=False to run typed commands at once).
Talk (phase 3): chat + plan card (sim/ui_chat.py), ghost arm preview (sim/ghost.py), questions (sim/qa.py), failure words
(sim/explain.py), undo stack (TaskRunner.undo_stack), beeps (sim/beep.py).
Click to act + safety box (phase 4): sim/click_act.py (hit tests, menu, tasks), sim/safety.py (limits, refusals, speed cap).
Results (phase 6): session event log (sim/session_log.py) -> PDF story + calculation sheets (sim/report_pages.py), live stats
(sim/stats.py), scenarios with score (sim/missions.py, window sim/ui_results.py), clip / screenshot recorder (sim/recorder.py),
session save / replay (results/sessions). Scenarios and replay run as a generator (self.driver) that types commands through the
normal confirm flow; XARM_APP_REC_DIR / XARM_APP_SESSION_DIR redirect the output folders. Scenario hooks: self.start_mission("sort"),
self.start_replay(path), self.save_session(), self.toggle_rec(), self.save_screenshots(), self.results.open(); `waitfor self.driver is None`.
Hardware prep (phase 7): camera realism sliders + robustness check (sim/realism.py, sim/robustness.py, popup "Camera realism"),
backend switch camera sim | webcam and robot sim | xArm dry-run (sim/backends.py, Details > Backends; the chip row shows DRY-RUN).
Dry-run logs every command it would send to results/dry_run and sends nothing. Env: XARM_WEBCAM_INDEX (device number, default 0),
XARM_APP_DRYRUN_DIR (log folder). Scenario helpers: self.set_realism({"noise": 3}), self.set_camera_backend("webcam"),
self.set_robot_backend("xarm_dry_run"), self.rb_start(); `waitfor self.hw_idle()`, `waitfor self.rb["state"] == "done"`.
Learn (phase 5): walkthrough + missions (sim/tutorial.py state machines, sim/ui_learn.py overlay), smart hints (sim/hints.py, shown in
the status bar while idle), calibration guide (sim/calib_wizard.py). The tour starts at launch when "show at start" is on; test runs
skip it unless XARM_APP_TOUR=1. Scenario `set` helpers: self.tour_start(), self.tour_action("next"), self.tut_start(), self.hint_k = n.
"""
import time as _t0mod
_T_IMPORT0 = _t0mod.perf_counter()
import argparse
import collections
import ctypes
import datetime
import glob
import math
import os
import re
import sys
import threading
import time
import traceback
from ctypes import wintypes

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import sim_demo as sd  # noqa: E402  (adds ROOT + src/* to sys.path)
from sim import belt_ctl as belt_ctl_mod  # noqa: E402
from sim import backends as bk_mod  # noqa: E402
from sim import beep  # noqa: E402
from sim import belt_hints  # noqa: E402
from sim import calib_cache as cc  # noqa: E402
from sim import calib_wizard as cw  # noqa: E402
from sim import click_act  # noqa: E402
from sim import commands as cmd_mod  # noqa: E402
from sim import explain as explain_mod  # noqa: E402
from sim import ghost as ghost_mod  # noqa: E402
from sim import health as health_mod  # noqa: E402
from sim import hints as hints_mod  # noqa: E402
from sim import intent as intent_mod  # noqa: E402
from sim import qa as qa_mod  # noqa: E402
from sim import realism as realism_mod  # noqa: E402
from sim import robustness as rb_mod  # noqa: E402
from sim import safety as safety_mod  # noqa: E402
from sim import settings as settings_mod  # noqa: E402
from sim import tts  # noqa: E402
from sim import tutorial as tut_mod  # noqa: E402
from sim import ui_build  # noqa: E402
from sim import ui_chat  # noqa: E402
from sim import ui_layout as ul  # noqa: E402
from sim import missions as missions_mod  # noqa: E402
from sim import recorder as recorder_mod  # noqa: E402
from sim import session_log as slog_mod  # noqa: E402
from sim import stats as stats_mod  # noqa: E402
from sim import ui_learn  # noqa: E402
from sim import ui_results  # noqa: E402
from sim import ui_scene  # noqa: E402
from sim import ui_theme  # noqa: E402
from sim import zones as zn  # noqa: E402
from sim.safety import EmergencyStop  # noqa: E402
from sim.task_runner import TaskRunner, M as TM  # noqa: E402
from sim.voice import VoiceInput, read_wav_16k, model_present, MAX_RECORD_S  # noqa: E402

import dearpygui.dearpygui as dpg  # noqa: E402
import pybullet as pb  # noqa: E402

# ------------------------------------------------------------------ look (tokens live in sim/ui_theme.py)
MUTED = ui_theme.NORMAL["muted"]
ACCENT = ui_theme.NORMAL["accent"]
GREEN = ui_theme.NORMAL["green"]
RED = ui_theme.NORMAL["red"]
AMBER = ui_theme.NORMAL["amber"]
TEXT = ui_theme.NORMAL["text"]
TASK_COL = {k: ui_theme.NORMAL[v] for k, v in ui_theme.TASK_COL.items()}
DEFAULT_POS = {1: (0.375, 0.05), 2: (0.30, -0.03), 3: (0.45, 0.13)}        # start spots (x, y m), >= 0.11 m apart
PHASE_FRAC = {"perceive": 0.10, "plan": 0.20, "intercept": 0.30, "pregrasp": 0.35, "track": 0.45, "grasp": 0.55,
              "lift": 0.65, "place": 0.80, "retreat": 0.92, "home": 0.50}

try:        # crisp rendering: work in physical pixels, scale the design (made at 96 dpi) by S
    ctypes.windll.user32.SetProcessDPIAware()
    S = max(1.0, ctypes.windll.user32.GetDpiForSystem() / 96.0)
    SCR_W, SCR_H = ctypes.windll.user32.GetSystemMetrics(0), ctypes.windll.user32.GetSystemMetrics(1)
    _wa = wintypes.RECT()
    ctypes.windll.user32.SystemParametersInfoW(0x0030, 0, ctypes.byref(_wa), 0)          # SPI_GETWORKAREA
    WORK_H = _wa.bottom - _wa.top
except Exception:
    S, SCR_W, SCR_H, WORK_H = 1.0, 1920, 1080, 1040
if os.environ.get("XARM_APP_SCALE"):
    S = float(os.environ["XARM_APP_SCALE"])
FORCED_VP = tuple(int(v) for v in os.environ["XARM_APP_VIEWPORT"].lower().split("x")) if os.environ.get("XARM_APP_VIEWPORT") else None


def sc(v):
    return int(round(v * S))


WIN = ul.plan_windows(SCR_W, SCR_H, S, work_h=WORK_H, forced=FORCED_VP)
VP_X, VP_Y, VP_W, VP_H = WIN["vp"]
PB_X, PB_Y, PB_W, PB_H = WIN["pb"]
CAM_W, CAM_H = 400, 225          # camera texture size (shown scaled)
FONT_RASTER = int(round(16 * 1.6 * max(1.0, S)))      # fonts are rasterised at this size and scaled by 16*U/FONT_RASTER
PREV_W, PREV_H = 400, 225        # idle preview render size (aux TinyRenderer)
PROFILE = float(os.environ.get("XARM_APP_PROFILE", "0") or 0)     # seconds of idle profiling, then exit
PROFILE_AFTER = 4.0                                              # seconds after Ready before measuring
PROFILE_CUBES = [int(v) for v in os.environ.get("XARM_APP_START_CUBES", "1").split(",")]    # cubes enabled at start
DEG = "°"
MIC_IDLE = ui_build.MIC_IDLE
BELT_HELP = ("CONVEYOR\n"
             "1. Start belt, set the speed (0-6 cm/s).\n"
             "2. Feed now puts the chosen cube at 'Start at' on the belt; it rides along.\n"
             "3. Auto-catch: the arm tracks every cube that arrives, grasps it and puts it in the zone, or on top of the cube, you chose.\n"
             "4. Auto-feed puts a new cube on the belt every N seconds.\n"
             "Everything also works by voice or text: 'start the conveyor', 'slow the belt down', 'feed a cube every 10 seconds', "
             "'catch everything from the belt into zone 3', 'stop catching'.")


class Cancel(Exception):
    """Raised inside the calibration worker to stop it on app exit."""


def _pb_hwnds():
    u = ctypes.windll.user32
    pid, found = os.getpid(), []

    @ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
    def cb(hwnd, _):
        p = wintypes.DWORD()
        u.GetWindowThreadProcessId(hwnd, ctypes.byref(p))
        if p.value == pid and u.IsWindowVisible(hwnd):
            n = u.GetWindowTextLengthW(hwnd)
            buf = ctypes.create_unicode_buffer(n + 1)
            u.GetWindowTextW(hwnd, buf, n + 1)
            if "Bullet" in buf.value or "3D View" in buf.value:
                found.append(hwnd)
        return True
    u.EnumWindows(cb, 0)
    return found


def place_pybullet_window(x, y, w=None, h=None, z=None):
    """Best effort: move / size / z-order the PyBullet GUI window (own process id, title contains 'Bullet').
    z: "top" | "bottom" | None."""
    try:
        u = ctypes.windll.user32
        found = _pb_hwnds()
        for hw in found:
            flags = 0x0004 | (0x0001 if w is None else 0)                  # NOZORDER, NOSIZE
            after = 0
            if z is not None:
                flags = (flags & ~0x0004) | 0x0010                          # keep z unless asked, NOACTIVATE
                after = 0 if z == "top" else 1                              # HWND_TOP / HWND_BOTTOM
            u.SetWindowPos(hw, after, int(x), int(y), int(w or 0), int(h or 0), flags)
            u.SetWindowTextW(hw, "XarmAI — 3D View (Simulation)")
        return bool(found)
    except Exception:
        return False


def f1(v, fmt="%.1f"):
    return "-" if v in ("", None) else fmt % v



class App:
    def __init__(self, test=False):
        self.t_start = time.perf_counter()
        self.rb_thread = None                              # robustness worker thread (its log lines are dropped by tee)
        self.test = test
        self.dpg, self.S = dpg, S
        self.settings_path = os.environ.get("XARM_APP_SETTINGS") or (None if test else settings_mod.PATH)
        self.cfg = settings_mod.load(self.settings_path) if self.settings_path else settings_mod.clean({})
        self.f = self.cfg["text_scale"]                    # text size factor (A- / A+)
        self.U = ul.ui_scale(VP_W, VP_H, self.f)           # UI scale: design is 1366x768, scaled to the window (x text size)
        self.pal = ui_theme.palette(self.cfg["high_contrast"])
        self.roles, self.sizes = [], {}                    # palette-coloured texts / fixed widget sizes (ui_build)
        self.L, self.map_size, self.layout_key, self.painter = None, (100, 100), None, None
        self.details_open = self.cfg["details_open"]
        self.BELT_HELP = BELT_HELP
        self.abort = False                                 # STOP NOW pressed: raise EmergencyStop from the step hook
        self.ui_req = collections.deque()                  # UI actions from callback threads, drained in pump()
        self.run_i = self.run_n = 0
        self.last_msg = None                               # (text, colour) summary of the last command / stop
        self.health_q, self.health_ext = collections.deque(), {}
        self.health_msg, self.health_recheck_at, self.health_ok_since, self.health_touched, self.t_health = "", 0.0, None, False, 0.0
        self.report_msg, self.report_busy, self.report_path = "", False, None
        self.slog = slog_mod.SessionLog()                  # append-only event log of this session (story page of the PDF, session files)
        self.slog.add("session_start")
        self.session_dir = os.environ.get("XARM_APP_SESSION_DIR") or slog_mod.SESSION_DIR
        self.rec_dir = os.environ.get("XARM_APP_REC_DIR") or os.path.join(ROOT, "results", "recordings")
        self.rec = recorder_mod.Recorder(self.rec_dir, fps=8, max_s=self.cfg["rec_max_s"])
        self.results, self.stats_n = None, -1
        self.driver, self.driver_paused, self.drv_label, self.drv_info, self.drv_frac, self.drv_abort = None, False, "", "", 0.0, ""
        self.mission_cfg = missions_mod.load_config()
        self.session_stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.t_scene, self.t_key, self._estop_done, self.pb_front = 0.0, {}, False, False
        self.tour, self.tut, self.learn = tut_mod.Tour(), tut_mod.Tutorial(), None      # walkthrough / missions (phase 5)
        self.calib_verdict = None                          # calib_wizard.Verdict of the installed calibration
        self.where_cache, self.hint_k, self.t_hint, self.n_cmds = {}, 0, 0.0, 0         # smart hints: place text per cube, rotation, runs so far
        self.shots = os.environ.get("XARM_APP_SHOTS", os.path.join(ROOT, "results", "sim_app", "shots"))
        self.req = collections.deque()
        self.logq = collections.deque()
        self.log_lines = 0
        self.busy = False
        self.status = "Calibrating"
        self.k = 0
        self.hist = []
        self.t_pump = self.t_live = self.t_plot = self.t_cam = 0.0
        self.cam_frozen = False
        self.fps = 0.0
        self.voice = None                               # VoiceInput, created once self.tee exists (below)
        self.voice_state = "idle"                       # idle | listening | transcribing
        self.voice_q = collections.deque()              # (text, info, error) from the transcription worker thread
        self.mic_src = ""                               # "button" | "key"
        self.voice_heard = ""
        self.intent = intent_mod.IntentEngine(intent_mod.load_config())      # rules -> Ollama proposal -> fuzzy; user confirms
        self.pending = None                             # (Proposal, text, source) waiting for yes / no
        self.chat = None                                # ui_chat.Chat (created in build_ui)
        self.card, self.fail, self.run_card = None, None, None       # inline chat cards: plan / failure / running list
        self.card_keep = []                             # tick box states of the plan card (True = do this step)
        self.ghost, self.pv, self.replan, self.preview_busy = None, None, False, False
        self.ghost_t0, self.t_ghost = 0.0, 0.0
        self.last_fail, self.last_cmd_ok = None, None   # last failed command (for "why did it fail?", Retry / Skip / Reset cube)
        self.think_q = collections.deque()              # (Proposal, text, source) from the understanding worker thread
        self.thinking = 0                               # running worker threads
        self.brain = ("", AMBER)                        # status line text, colour
        self._shot_pending = False
        self.autoconfirm = bool(os.environ.get("XARM_APP_AUTOCONFIRM"))
        self._ui_cache = {}                             # tag -> last value / config (skip redundant dpg calls)
        self.prof = collections.defaultdict(float)       # XARM_APP_PROFILE=<s>: idle time per frame part
        self._fps_t, self._fps_n = time.perf_counter(), 0
        self.step_n = 0
        self.t_render = self.t_live_cost = 0.0
        self.run_t0 = self.run_s0 = 0.0
        self.ready_t = self.ready_abs = None
        self.hist_q = collections.deque(maxlen=240)      # (t, [5 deg])
        self.calib = {"state": "none", "done": 0, "total": 1, "stage": "", "result": None, "error": None}
        self.cancel = False
        self.worker = None
        self.test_stage = 0
        self.cam_ms = 0.0
        self.cam_dirty = True
        self.shot0 = False
        self._shot_start = False
        self.test_t = 0.0
        self.test_mid = False
        self.test_result = None

        sd.log = self.tee                                   # Pipeline log() -> app log (thread-safe deque)
        self.voice = VoiceInput(log=self.tee)
        a = argparse.Namespace(gui=True, auto=True, app=True, seed=0, runs=1, calib_poses=20, board_poses=20,
                               out=os.path.join(ROOT, "results", "sim_app"), use_calib_cache=False, hold=False, window=(PB_W, PB_H))
        self.args = a
        self.P = sd.Pipeline(a)
        self.w = self.P.world
        realism_mod.apply(self.P.cam, self.cfg["realism"])    # remembered camera realism (image effects only: the calibration stays valid)
        self.bk = bk_mod.BackendSwitch(self.w, self.P.grab, log_dir=os.environ.get("XARM_APP_DRYRUN_DIR") or bk_mod.DRY_RUN_DIR,
                                       webcam_index=int(os.environ.get("XARM_WEBCAM_INDEX", "0") or 0),
                                       on_line=lambda t: self.tee("[dry-run] " + t))
        self.bk_q, self.bk_probe, self.dry_mark, self.t_webcam, self.webcam_miss, self.webcam_tags = collections.deque(), None, 0, 0.0, 0, ""
        self.rb = {"state": "idle", "msg": "", "rows": [], "cancel": False, "progress": (0, 1, 0, 1, ""), "ui_rows": -1}
        self.rb_thread, self.calib_d = None, None
        self.limits = safety_mod.load_limits(self.P.ws)      # safety box: picks / places outside are refused (sim/safety.py)
        self.w.speed = safety_mod.clamp_speed(self.cfg["playback_speed"], self.cfg["speed_cap"])
        self.click_sel = None                               # cube number clicked on the map / camera (highlighted until its plan is done)
        self.menu = None                                    # open click menu: {"cube", "items", "t"}
        self.refuse_c = None                                # chat card of the last refusal
        self.limit_lines = []                               # 3D debug lines of the safety box
        self.R = TaskRunner(self.P)
        self.names = self.R.names
        self.sel = 1
        self.cmd_stop = False
        self.task_rows = []                                 # [(text, state, err)] of the running / last command
        sl = self.cfg.get("start_layout") or {}
        self.start_mm = {n: tuple(sl.get(str(n), (1000 * DEFAULT_POS[n][0], 1000 * DEFAULT_POS[n][1], 0.0))) for n in self.names}
        self.cs = {n: {"on": n in PROFILE_CUBES, "x": self.start_mm[n][0], "y": self.start_mm[n][1], "yaw": self.start_mm[n][2]}
                   for n in self.names}
        self.sync_start_pos()
        self.P.on_frame = self.on_frame
        self.w.on_step = self.on_step
        self.zones = self.w.add_zone_overlays()
        self.belt = self.w.add_conveyor()                   # conveyor (visible world; the hidden camera world gets a copy on sync)
        if self.belt is not None:
            self.zones += self.belt.add_window_overlay()
            self.belt.set_speed(self.cfg["belt"]["speed_cm_s"] / 100.0)
        self.t_belt, self.belt_acc, self.track_steps, self.test_track = time.perf_counter(), 0.0, 0, False
        self.ctl = self.R.belt.ctl                          # conveyor settings / auto-feed / auto-catch state (sim/belt_ctl.py)
        self.load_ctl()
        self.hints = None                                   # 3D flow arrows / labels / grab marker (visible world only)
        if self.belt is not None:
            try:
                self.hints = belt_hints.BeltHints(self.w.p, self.belt.cfg)
            except Exception as e:                           # noqa: BLE001  (the hints are cosmetic)
                self.tee("[belt] 3D hints off: %s" % e)
        self.t_sched, self.scn, self.watch = 0.0, None, []
        self.pump_hook_ik()
        self.chash = self.P.calib_hash()
        box, m = self.P.ws["cube_workspace_box"], sd.S["cube_margin_m"]
        self.bx = (1000 * (box["x_m"][0] + m), 1000 * (box["x_m"][1] - m))
        self.by = (1000 * (box["y_m"][0] + m), 1000 * (box["y_m"][1] - m))
        self.build_ui()
        self.voice.start_loading()                          # background thread: the UI never blocks on the model
        if os.environ.get("XARM_APP_TEST"):
            tts.enabled = False                             # silent test runs
            beep.enabled = False
        else:
            tts.enabled = bool(self.cfg["voice"]["speak_replies"]) and tts.available()
            beep.enabled = bool(self.cfg["beep"])
        self.start_brain_check()
        self.start_health_check()
        self.apply_saved_backends()
        self.applied = {}
        self.sync_cube_widgets()
        for n, c in self.cs.items():
            if c["on"]:
                self.R.put_cube(n, c["x"] / 1000, c["y"] / 1000, math.radians(c["yaw"]))
                self.applied[n] = self.state_tuple(n)
        self.w.set_arm(sd.S["park_q"])
        place_pybullet_window(PB_X, PB_Y, PB_W, PB_H, z="bottom" if WIN["mode"] == "behind" else None)
        d = cc.load(self.chash)
        if d is not None:
            self.install_calib(d, "cache")
        else:
            self.start_calibration()
        self.set_status("Ready" if d is not None else "Calibrating")

    # ------------------------------------------------------------ plumbing
    def tee(self, *a):
        s = " ".join(str(x) for x in a)
        if self.rb_thread is not None and threading.current_thread() is self.rb_thread:      # hidden picks: no log flood
            return
        print(s, flush=True)
        for ln in s.split("\n"):
            if ln.strip() and not (ln.startswith(("id ", "----")) or re.match(r"run\d+-c\d+", ln)):
                self.logq.append(ln[:150])

    def pump_hook_ik(self):
        """IK/candidate evaluation can take seconds with no sim steps: keep the window alive from IK calls."""
        orig = self.P.ik.solve

        def solve(*a, **k):
            self.pump()
            return orig(*a, **k)
        self.P.ik.solve = solve
        ref = self.P.aux.ik_refine          # per-step IK of the pre-computed straight lines (hidden aux world)

        def refine(*a, **k):
            self.pump()
            return ref(*a, **k)
        self.P.aux.ik_refine = refine
        self.P.kin_pump = self.pump         # keep the UI alive while the per-run kin log is computed

    def pump(self, force=False):
        """Render one Dear PyGui frame (throttled). Raises UserStop when either window is closed."""
        now = time.perf_counter()
        if not force and now - self.t_pump < 0.014:
            return
        self.t_pump = now
        if not dpg.is_dearpygui_running() or not self.w.is_connected():
            raise sd.UserStop("window closed")
        self.drain_ui()
        self.update_live(now)
        self.update_voice_ui()
        self.update_ui(now)
        self.flush_log()
        t1 = time.perf_counter()
        dpg.render_dearpygui_frame()
        if self.abort and self.busy:
            raise EmergencyStop()
        self.t_render += time.perf_counter() - t1
        self.t_live_cost += t1 - now
        self.prof["live+log"] += t1 - now
        self.prof["dpg_render"] += time.perf_counter() - t1
        self._fps_n += 1
        if now - self._fps_t > 1.0:
            self.fps = self._fps_n / (now - self._fps_t)
            self._fps_n, self._fps_t = 0, now
            dpg.set_value("t_fps", "UI %.0f fps" % self.fps)

    def update_ui(self, now):
        """Banner, chips, scene map, what-is-where, startup check, layout (each part throttled / cached)."""
        self.update_banner()
        self.update_chips()
        self.update_scene(now)
        self.update_health(now)
        self.update_ghost(now)
        if self.chat is not None:
            self.chat.tick()
        if self.learn is not None:
            self.learn.update(now)
        self.update_results(now)
        self.update_hw(now)
        vw, vh = dpg.get_viewport_client_width(), dpg.get_viewport_client_height()
        if (vw, vh, self.f, self.details_open) != self.layout_key:
            self.relayout(vw, vh)

    def on_step(self):
        if self.abort and self.busy:
            raise EmergencyStop()
        self.step_n += 1
        self.pump()
        ep = os.environ.get("XARM_APP_ESTOP_PHASE")          # test hook: press STOP NOW at this phase
        if self.test and ep and not self._estop_done and self.busy and self.P.phase == ep and self.step_n > 30:
            self._estop_done = True
            self.take_shots("02_before_stop")
            self.tee("[test] pressing STOP NOW in phase %s" % ep)
            self.on_estop()
        close = os.environ.get("XARM_APP_TEST_CLOSE")        # test hook: simulate closing a window mid-run
        if close and self.busy and self.P.phase == "place":
            if close == "dpg":
                dpg.stop_dearpygui()
            else:
                self.w.p.disconnect()
        if self.scn is not None and self.busy:
            for wt in list(self.watch):
                if self.P.phase == wt[0]:
                    wt[3] += 1
                    if wt[3] >= wt[2]:
                        self.watch.remove(wt)
                        self.take_shots(wt[1])
        if self.P.phase == "track":
            self.track_steps += 1
        if self.test and not self.test_track and self.busy and self.P.phase == "track" and self.track_steps >= 150:
            self.test_track = True
            self.take_shots("02a_mid_tracking")
        if self.test and not self.test_mid and self.busy and self.P.phase in ("place",):
            self.test_mid = True
            self.take_shots("02_mid_motion")

    def on_frame(self, img, dets, T):
        out = img.copy()
        for tid, c in (dets or {}).items():
            cv2.polylines(out, [c.astype(np.int32).reshape(-1, 1, 2)], True, (90, 255, 140), 3)
            cv2.putText(out, "id%d" % tid, (int(c[0, 0]), int(c[0, 1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 1.1,
                        (90, 255, 140), 3)
        if T is not None and self.P.K is not None:
            rv, _ = cv2.Rodrigues(T[:3, :3])
            cv2.drawFrameAxes(out, self.P.K, self.P.dist, rv, T[:3, 3], 0.05, 5)
        if self.bk.camera_kind == "sim":                       # webcam preview stays on screen: picks run on the simulated camera
            self.set_cam(out)
        self.pump()

    def preview(self):
        """Cheap idle preview of the C270 view: same view/projection, 640x360, no distortion/noise/JPEG
        (the full camera model is used for perception and after each run)."""
        cam = self.P.cam
        self.P.sync_aux()
        w, h = PREV_W, PREV_H           # TinyRenderer cost ~ pixels: 400x225 ~ 35 ms vs 640x360 ~ 95 ms
        img = self.P.aux.p.getCameraImage(w, h, cam.view, cam.proj, renderer=pb.ER_TINY_RENDERER, shadow=0)[2]
        out = cv2.cvtColor(np.asarray(img, np.uint8).reshape(h, w, 4)[:, :, :3], cv2.COLOR_RGB2BGR)
        if not realism_mod.is_default(self.cfg["realism"]):        # same slider effects as the full camera model (cheap version)
            out = realism_mod.degrade_preview(out, self.cfg["realism"], self.P.cam.rng, self.P.tag_patches(), scale=w / float(cam.W))
        return out

    def cam_ring(self, img):
        """Highlight the clicked cube in the camera image: dark outline + yellow ring (shape, not colour only)."""
        n = self.click_sel
        if n is None:
            return
        try:
            T = self.w.cube_pose_true(n)
            cam = self.P.cam
            px = click_act.project_cubes(cam.K_true, cam.T_world_cam_true, {n: (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]))},
                                         cam.W, cam.H, CAM_W, CAM_H, self.P.edge)
        except (pb.error, KeyError):
            return
        if n in px:
            u, v, rad, _ = px[n]
            rr = int(max(9, 1.5 * rad))
            cv2.circle(img, (int(u), int(v)), rr, (20, 20, 20), 5, cv2.LINE_AA)
            cv2.circle(img, (int(u), int(v)), rr, (90, 235, 255), 2, cv2.LINE_AA)

    def set_cam(self, bgr):
        r = bgr if bgr.shape[:2] == (CAM_H, CAM_W) else cv2.resize(
            bgr, (CAM_W, CAM_H), interpolation=cv2.INTER_AREA if bgr.shape[1] > CAM_W else cv2.INTER_LINEAR)
        if self.click_sel is not None:
            r = r.copy() if r is bgr else r
            self.cam_ring(r)
        np.multiply(r[..., ::-1], np.float32(1 / 255.0), out=self.cam_view[..., :3])

    # ------------------------------------------------------------ UI
    def build_ui(self):
        dpg.create_context()
        dpg.configure_app(manual_callback_management=False)
        font_ok = False
        for path in ("C:/Windows/Fonts/segoeui.ttf", "C:/Windows/Fonts/arial.ttf"):
            if os.path.exists(path):
                try:
                    with dpg.font_registry():
                        with dpg.font(path, FONT_RASTER) as f:             # rasterised large, scaled down: crisp at any U
                            dpg.add_font_range_hint(dpg.mvFontRangeHint_Default)
                            dpg.add_font_range(0x2010, 0x2030)
                        big = dpg.add_font(path, round(FONT_RASTER * 22 / 16))
                    dpg.bind_font(f)
                    font_ok = True
                    break
                except Exception:
                    pass
        self.big = big if font_ok else None
        self.emoji_font = None
        try:
            if os.path.exists("C:/Windows/Fonts/seguiemj.ttf"):
                with dpg.font_registry():
                    with dpg.font("C:/Windows/Fonts/seguiemj.ttf", round(FONT_RASTER * 13 / 16)) as ef:
                        dpg.add_font_range_hint(dpg.mvFontRangeHint_Default)
                        dpg.add_font_range(0x1F3A4, 0x1F3A4)
                self.emoji_font = ef
        except Exception:
            self.emoji_font = None
        dpg.set_global_font_scale(16.0 * self.U / FONT_RASTER)
        self.theme = ui_theme.make_theme(dpg, self.pal, self.scu, self.cfg["high_contrast"])
        dpg.bind_theme(self.theme)
        self.chat_th = ui_chat.make_themes(dpg, self.pal, self.scu)
        P = self.pal

        def mk(base, hover, active, text=(255, 255, 255), r=8):
            return ui_theme.button_theme(dpg, sc, base, hover, active, text, r)
        dark = (20, 22, 28)
        self.th = {"ghost": None,                       # ghost buttons use the global (palette) theme
                   "primary": mk(P["primary"], P["primary_hover"], P["primary_active"]),
                   "stop": mk((196, 38, 38), (228, 64, 64), (160, 28, 28), r=10),
                   "chip_ok": mk(ui_theme.NORMAL["green"], ui_theme.NORMAL["green"], ui_theme.NORMAL["green"], dark, 14),
                   "chip_warn": mk(ui_theme.NORMAL["amber"], ui_theme.NORMAL["amber"], ui_theme.NORMAL["amber"], dark, 14),
                   "chip_bad": mk(ui_theme.NORMAL["red"], ui_theme.NORMAL["red"], ui_theme.NORMAL["red"], dark, 14),
                   "chip_wait": mk(ui_theme.NORMAL["accent"], ui_theme.NORMAL["accent"], ui_theme.NORMAL["accent"], dark, 14),
                   "chip_off": mk((88, 96, 112), (88, 96, 112), (88, 96, 112), (255, 255, 255), 14), "cube": {}}
        for n in self.names:        # swatch buttons: dim = not selected, full colour + white text = selected
            r_, g_, b_ = self.R.cube_set[n].rgb
            dim = (int(r_ * 0.38) + 14, int(g_ * 0.38) + 14, int(b_ * 0.38) + 14)
            self.th["cube"][n] = {False: mk(dim, (r_ // 2, g_ // 2, b_ // 2), (r_, g_, b_), text=(200, 205, 215)),
                                  True: mk((r_, g_, b_), (min(255, r_ + 25), min(255, g_ + 25), min(255, b_ + 25)),
                                           (r_, g_, b_), text=(255, 255, 255))}
        flat = np.zeros(CAM_W * CAM_H * 4, np.float32)
        self.cam_view = flat.reshape(CAM_H, CAM_W, 4)
        self.cam_view[..., 3] = 1.0
        self.cam_view[..., :3] = 0.07
        with dpg.texture_registry():
            dpg.add_raw_texture(CAM_W, CAM_H, flat, format=dpg.mvFormat_Float_rgba, tag="tex_cam")
        self._flat = flat
        ui_build.build_all(self)
        self.chat = ui_chat.Chat(self, dpg)
        self.chat.msg("robot", "Hi. Type or say a command, or ask me something (try 'what can you do?'). "
                               "Before the arm moves I show a plan and a ghost arm, and wait for your Yes.")
        with dpg.item_handler_registry(tag="mic_handlers"):
            dpg.add_item_activated_handler(callback=lambda: self.mic_press("button"))
            dpg.add_item_deactivated_handler(callback=lambda: self.mic_release("button"))
        dpg.bind_item_handler_registry("b_mic", "mic_handlers")
        with dpg.handler_registry():
            dpg.add_mouse_click_handler(button=0, callback=lambda: self.ui_req.append(("mclick",)))
            dpg.add_key_down_handler(dpg.mvKey_Spacebar, callback=lambda: self.mic_press("key"))
            dpg.add_key_release_handler(dpg.mvKey_Spacebar, callback=lambda: self.mic_release("key"))
            for i_ in range(1, 10):                       # menu items by number key (keyboard access to the click menu)
                dpg.add_key_press_handler(getattr(dpg, "mvKey_%d" % i_), callback=self.on_key, user_data="d%d" % i_)
            for key, name in ((dpg.mvKey_Escape, "esc"), (dpg.mvKey_Return, "enter"), (dpg.mvKey_Y, "y"), (dpg.mvKey_N, "n"),
                              (dpg.mvKey_R, "r"), (dpg.mvKey_P, "p"), (dpg.mvKey_Slash, "slash"), (dpg.mvKey_F1, "help"),
                              (dpg.mvKey_Right, "right"), (dpg.mvKey_Left, "left")):
                dpg.add_key_press_handler(key, callback=self.on_key, user_data=name)
        vw, vh = (self.cfg["viewport"] if (self.cfg["viewport"] and not FORCED_VP and self.cfg["viewport"][0] <= SCR_W
                                           and self.cfg["viewport"][1] <= SCR_H) else (VP_W, VP_H))
        dpg.create_viewport(title="XarmAI - Pick & Place (Simulation)", width=vw, height=vh, x_pos=VP_X, y_pos=VP_Y,
                            vsync=False, min_width=sc(1000), min_height=sc(600))
        dpg.setup_dearpygui()
        dpg.show_viewport()
        dpg.set_primary_window("main", True)
        self.painter = ui_scene.ScenePainter(dpg, "dl_map", self.P.ws, self.belt.cfg if self.belt else None, self.R.zones,
                                             self.P.edge, self.names, self.limits)
        self.painter.show_limits = bool(self.cfg["show_limits"])
        self.draw_limits_3d()
        self.learn = ui_learn.Learn(self, dpg)
        self.results = ui_results.Results(self, dpg)
        self.relayout(dpg.get_viewport_client_width(), dpg.get_viewport_client_height())
        dpg.configure_item("health_win", show=True)
        if self.tour_wanted():
            self.tour_start()

    def scu(self, v):
        """Logical px -> physical px at the current UI scale (theme paddings / roundings)."""
        return int(round(v * self.U))

    def rebuild_theme(self):
        old = self.theme
        self.theme = ui_theme.make_theme(dpg, self.pal, self.scu, self.cfg["high_contrast"])
        dpg.bind_theme(self.theme)
        dpg.delete_item(old)
        old_c = self.chat_th
        self.chat_th = ui_chat.make_themes(dpg, self.pal, self.scu)
        dpg.bind_item_theme("chat_win", self.chat_th["chat"])
        for card, th in ((self.card, "card"), (self.fail, "card_fail"), (self.run_card, "card_run")):
            if card and dpg.does_item_exist(card["card"]):
                dpg.bind_item_theme(card["card"], self.chat_th[th])
        for t in old_c.values():
            dpg.delete_item(t)
        if self.learn is not None:
            self.learn.on_palette()

    def relayout(self, vw, vh):
        if vw < 600 or vh < 400:                          # minimised
            return
        U = ul.ui_scale(vw, vh, self.f)
        if abs(U - self.U) > 1e-3:
            self.U = U
            dpg.set_global_font_scale(16.0 * U / FONT_RASTER)
            self.rebuild_theme()
        ui_build.apply_layout(self, vw, vh)
        self.painter.rebuild(self.map_size[0], self.map_size[1], self.pal)
        self.painter.paint_hint(self.painter.hint)
        self._ui_cache = {k: v for k, v in self._ui_cache.items() if k[0] != "p"}
        dpg.configure_item("b_details", label="Hide details" if self.details_open else "Show details")


    # ------------------------------------------------------------ settings / start layout
    def save_cfg(self):
        if self.settings_path:
            settings_mod.save(self.cfg, self.settings_path)

    def sync_start_pos(self):
        self.R.start_pos = {n: (x / 1000.0, y / 1000.0, math.radians(yaw)) for n, (x, y, yaw) in self.start_mm.items()}

    def on_save_start(self):
        for n in self.names:
            c = self.cs[n]
            if c["on"]:
                self.start_mm[n] = (c["x"], c["y"], c["yaw"])
        self.sync_start_pos()
        self.cfg["start_layout"] = {str(n): list(v) for n, v in self.start_mm.items()}
        self.save_cfg()
        self.last_msg = ("Start layout saved. Reset all cubes returns here.", GREEN)
        self.tee("[layout] start layout saved")

    def queue_reset(self, numbers=None, source="button"):
        """Reset all cubes (or just `numbers`) to their start spots through the normal task queue."""
        self.log_command("Reset all cubes" if not numbers else "Reset " + ", ".join(self.names[n] for n in numbers), source)
        tasks = ([cmd_mod.Task("reset", n, text="Reset button") for n in numbers] if numbers
                 else [cmd_mod.Task("reset", text="Reset button")])
        self.show_parse(cmd_mod.ParseResult(tasks=tasks, echo="; ".join("%d) %s" % (i + 1, t.describe(self.names))
                                                                        for i, t in enumerate(tasks))))
        self.queue_tasks(tasks, "Reset button", source)

    def cube_back_to_start(self, n):
        """One cube back to its start spot (used by the click menu in a later phase)."""
        self.queue_reset([n])


    # ------------------------------------------------------------ click to act (scene map / camera / colour squares) + safety box
    def cube_poses(self):
        """{cube: (x, y, z)} true poses of the cubes in the scene (metres)."""
        out = {}
        try:
            for n in list(self.w.cubes):
                T = self.w.cube_pose_true(n)
                out[n] = (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]))
        except pb.error:
            pass
        return out

    def cam_pixels(self, cubes=None):
        """{cube: (u, v, radius, depth)} where each cube is in the SHOWN camera image (same camera as the preview)."""
        cam = self.P.cam
        try:
            sw, sh = dpg.get_item_rect_size("img_cam")
        except Exception:                                   # noqa: BLE001
            sw, sh = CAM_W, CAM_H
        if sw < 8:
            sw, sh = CAM_W, CAM_H
        return click_act.project_cubes(cam.K_true, cam.T_world_cam_true, cubes if cubes is not None else self.cube_poses(),
                                       cam.W, cam.H, sw, sh, self.P.edge)

    def limits_text(self):
        L = self.limits
        return ("Safe area: x %d to %d mm, y %d to %d mm, and %d to %d mm from the base. A pick or place outside is refused."
                % (round(1000 * L.x_m[0]), round(1000 * L.x_m[1]), round(1000 * L.y_m[0]), round(1000 * L.y_m[1]),
                   round(1000 * L.min_reach_m), round(1000 * L.max_reach_m)))

    def draw_limits_3d(self):
        """Safety box as debug lines on the table in the 3D window (rectangle + reach arcs inside it)."""
        p = self.w.p
        for i in self.limit_lines:
            try:
                p.removeUserDebugItem(i)
            except Exception:                               # noqa: BLE001
                pass
        self.limit_lines = []
        if not self.cfg["show_limits"]:
            return
        L, z, col = self.limits, self.P.table_z + 0.004, [0.93, 0.38, 0.38]

        def line(a, b):
            try:
                self.limit_lines.append(p.addUserDebugLine([a[0], a[1], z], [b[0], b[1], z], col, 2.0))
            except Exception:                               # noqa: BLE001
                pass
        c = [(L.x_m[1], L.y_m[1]), (L.x_m[1], L.y_m[0]), (L.x_m[0], L.y_m[0]), (L.x_m[0], L.y_m[1])]
        for i in range(4):
            line(c[i], c[(i + 1) % 4])
        for r in (L.max_reach_m, L.min_reach_m):
            prev = None
            for k in range(-90, 91, 3):
                pt = (r * math.cos(math.radians(k)), r * math.sin(math.radians(k)))
                inside = L.x_m[0] <= pt[0] <= L.x_m[1] and L.y_m[0] <= pt[1] <= L.y_m[1]
                if prev is not None and inside and k % 6 == 0:
                    line(prev, pt)
                prev = pt if inside else None

    def unsafe(self, tasks):
        """True (and a refusal card in the chat, red X on the map) when a pick or place point of the plan is outside the safety box."""
        refs = safety_mod.check_plan(tasks, self.limits, {n: (p[0], p[1]) for n, p in self.cube_poses().items()}, self.R.zones,
                                     self.R.start_pos, self.names, self.belt.cfg if self.belt is not None else None)
        if not refs:
            return False
        self.drop_fail_card()
        self.refuse_c = self.chat.refuse_card("Can't do that: outside the safety box", [r.text for r in refs])
        self.painter.paint_refused([(r.point[0], r.point[1], r.role) for r in refs])
        self.say("I cannot do that. %s" % refs[0].text.split(":", 1)[-1].strip())
        self.tee("[safety] refused %d step(s): %s" % (len(refs), "; ".join(r.text for r in refs)))
        self.slog.add("cancel", reason="Refused: outside the safety box (%s)" % "; ".join(r.text for r in refs)[:160])
        self.last_msg = ("Can't do that: outside the safety box. The chat says how to fix it.", RED)
        self.click_sel = None
        self.cam_dirty = True
        return True

    def on_mclick(self):
        """Any left click (main thread). A click on the scene map or the camera image opens the cube menu; a click outside an
        open menu closes it."""
        if self.tour.active:
            return
        mx, my = dpg.get_mouse_pos(local=False)

        def inside(tag):
            try:
                if not dpg.is_item_visible(tag):
                    return False
                x0, y0 = dpg.get_item_rect_min(tag)
                w, h = dpg.get_item_rect_size(tag)
                return x0 <= mx <= x0 + w and y0 <= my <= y0 + h
            except Exception:                               # noqa: BLE001
                return False
        if self.menu is not None:
            if inside("menu_win"):
                return
            if time.perf_counter() - self.menu["t"] < 0.25:
                return
            self.close_menu(clear=True)
        if any(inside(t) for t in ("health_win", "help_win", "details_win", "calib_win", "tut_win", "rl_win")):
            return
        for src, tag in (("map", "dl_map"), ("cam", "img_cam")):
            if inside(tag):
                x0, y0 = dpg.get_item_rect_min(tag)
                self.click_at(src, mx - x0, my - y0, (mx, my))
                return

    def click_at(self, src, u, v, screen):
        """Pixel (u, v) of the scene map / camera image was clicked: which cube is there? -> menu."""
        if self.map_blocked():
            return None
        if src == "cam" and self.bk.camera_kind != "sim":
            self.chat_say("robot", "The camera view shows the webcam, not the simulation. Click the scene map instead.", "amber")
            return None
        cubes = self.cube_poses()
        if src == "map":
            n = click_act.hit_map(self.painter.view, cubes, u, v, self.P.edge)
        else:
            n = click_act.hit_cam(self.cam_pixels(cubes), u, v)
        if n is None:
            return None
        if self.busy:
            self.chat_say("robot", "The arm is busy. Click the cube again when it has stopped.", "amber")
            return None
        self.tee("[click] %s (%.0f, %.0f) -> cube %d" % (src, u, v, n))
        self.open_menu(n, screen)
        return n

    def map_blocked(self):
        return not self.calibrated() or self.calib["state"] == "running"

    def on_swatch(self, sender, app_data, user_data):
        self.ui_req.append(("swatch", int(user_data)))

    def open_menu(self, n, screen):
        """Popup menu for cube n at screen position (viewport px)."""
        self.close_menu(clear=False)
        qa = self.qa_snapshot()
        scene = self.R.in_scene()
        items = click_act.menu_items(n, self.names, scene, self.R.zone_numbers, qa["where"], self.belt is not None)
        U = self.U
        bw, bh = int(300 * U), int(32 * U)
        dpg.delete_item("menu_win", children_only=True)
        dpg.add_text(click_act.menu_title(n, self.names, qa["where"].get(n)), parent="menu_win", color=self.pal["accent"], wrap=bw)
        dpg.add_separator(parent="menu_win")
        for i, it in enumerate(items):
            dpg.add_button(label=("%d   %s" % (i + 1, it.shown())) if i < 9 else it.shown(), tag="mi_%d" % i, width=bw, height=bh, parent="menu_win", callback=self.on_menu_btn,
                           user_data=i, enabled=it.enabled)
        dpg.add_button(label="Cancel   (Esc)", tag="mi_cancel", width=bw, height=bh, parent="menu_win", callback=self.on_menu_btn, user_data=-1)
        h = int((len(items) + 1) * (bh + 6 * U) + 64 * U)
        w = bw + int(28 * U)
        vw, vh = dpg.get_viewport_client_width(), dpg.get_viewport_client_height()
        x = int(min(max(0, screen[0] + 10), max(0, vw - w - 6)))
        y = int(min(max(0, screen[1] - 10), max(0, vh - h - 6)))
        dpg.configure_item("menu_win", pos=[x, y], width=w, height=h, show=True)
        dpg.focus_item("menu_win")
        self.menu = {"cube": n, "items": items, "t": time.perf_counter()}
        self.click_sel = n
        self.cam_frozen, self.cam_dirty = False, True

    def close_menu(self, clear=True):
        if self.menu is not None or dpg.is_item_visible("menu_win"):
            dpg.configure_item("menu_win", show=False)
        self.menu = None
        if clear:
            self.click_sel = None
            self.cam_dirty = True

    def on_menu_btn(self, sender, app_data, user_data):
        self.ui_req.append(("menu", int(user_data)))

    def pick_menu(self, idx):
        """Menu choice -> same Task list as the typed command -> same safety check + plan card + ghost."""
        m = self.menu
        if m is None:
            return
        if idx < 0 or idx >= len(m["items"]) or not m["items"][idx].enabled:
            self.close_menu(clear=idx < 0)
            return
        item, n = m["items"][idx], m["cube"]
        self.close_menu(clear=False)
        tasks, text = click_act.build_tasks(item, n, self.names)
        self.propose_click(n, tasks, text, item.label)

    def propose_click(self, n, tasks, text, label=""):
        self.drop_fail_card()
        self.painter.paint_refused(None)
        self.chat_say("you", "(clicked the %s cube) %s" % (self.names[n], label or text))
        res = cmd_mod.finalize(list(tasks), self.names, tuple(self.R.zone_numbers), set(self.R.in_scene()))
        if res.errors:
            for e in res.errors:
                self.chat_say("robot", e[:1].upper() + e[1:], "red")
            self.click_sel = None
            return
        if self.unsafe(res.tasks):
            return
        prop = intent_mod.Proposal(res.tasks, res.echo, "Here is my plan. Shall I do it?", "click", [], True)
        self.log_command("(clicked the %s cube) %s" % (self.names[n], label or text), "click")
        self.slog.add("understood", text=text, by="click", echo=res.echo, errors=[], say="")
        self.tee("[click] %r -> %s" % (text, prop.echo))
        self.show_proposal(prop, text, "click")
        self.click_sel = n
        self.cam_dirty = True

    # ------------------------------------------------------------ UI callbacks (may run on the dpg callback thread: only flags / queues)
    def on_estop(self):
        busy = self.busy
        self.abort = True
        self.req.clear()
        if not busy:
            self.ui_req.append(("stopnow",))

    def on_scale(self, sender, app_data, user_data):
        self.ui_req.append(("scale", int(user_data)))

    def on_contrast(self):
        self.ui_req.append(("contrast",))

    def on_details(self):
        self.ui_req.append(("details",))

    def on_help(self):
        self.ui_req.append(("help",))

    def on_3d(self):
        self.ui_req.append(("3d",))

    def on_scn(self):
        self.ui_req.append(("scn",))

    def on_shot(self):
        self.ui_req.append(("shot",))

    def on_rec(self):
        self.ui_req.append(("rec",))

    # ------------------------------------------------------------ learn: walkthrough, missions, calibration guide (phase 5)
    def on_tour_btn(self, sender, app_data, user_data):
        self.ui_req.append(("tour", user_data))

    def on_tour_opt(self, sender, app_data):
        self.ui_req.append(("touropt", bool(app_data)))

    def on_tut_btn(self, sender, app_data, user_data):
        self.ui_req.append(("tut", user_data))

    def on_replay_tour(self):
        self.ui_req.append(("tour", "start"))

    def on_start_missions(self):
        self.ui_req.append(("tour", "missions"))

    def on_calib_guide(self):
        self.ui_req.append(("calibwin",))

    def tour_wanted(self):
        env = os.environ.get("XARM_APP_TOUR")
        if env is not None:
            return env == "1"
        return bool(self.cfg["show_tour"]) and not self.test

    def tour_start(self):
        self.close_menu(clear=True)
        dpg.configure_item("help_win", show=False)
        dpg.configure_item("health_win", show=False)
        dpg.configure_item("calib_win", show=False)
        self.tour.start()
        self.learn.dirty()

    def tour_action(self, a):
        t = self.tour
        if a == "start":
            return self.tour_start()
        if a == "missions" and not t.active:                  # Help > Start missions (no tour running)
            dpg.configure_item("help_win", show=False)
            return self.tut_start()
        if not t.active:
            return
        if a == "next":
            t.next()
        elif a == "back":
            t.back()
        elif a == "skip":
            t.skip()
        elif a == "missions":
            t.finish("missions")
        elif a == "done":
            t.finish("done")
        if t.active:
            self.learn.dirty()
            return
        self.learn.draw_key = None
        if not self.health_touched:                           # the startup check was waiting behind the tour
            dpg.configure_item("health_win", show=True)
        self.tee("[tour] %s" % t.result)
        if t.result == "missions":
            self.tut_start()

    def tut_state(self):
        return {"belt_running": bool(self.belt is not None and self.belt.running)}

    def tut_start(self):
        self.tut.start(self.tut_state())
        self.tee("[tutorial] missions started")

    def tut_action(self, a):
        if a == "exit":
            self.tut.exit()
        elif a == "skip":
            self.tut.state = self.tut_state()
            self.tut.skip_mission()

    def tut_event(self, name, **data):
        """An app event for the missions (never polled text): proposal, confirmed, run_started, task_done, run_done, belt_on."""
        if self.tut.active:
            self.tut.state = self.tut_state()
            if self.tut.feed(name, **data):
                self.tee("[tutorial] %s -> mission %d step %d" % (name, self.tut.cur + 1, self.tut.step + 1))

    def hint_state(self):
        b = self.belt
        names = self.names
        return {"calibrated": self.calibrated(), "calib_running": self.calib["state"] == "running",
                "calib_level": self.calib_verdict.level if self.calib_verdict is not None else "",
                "cubes": {n: {"name": names[n], "where": self.where_cache.get(n)} for n in names},
                "belt": {"present": b is not None, "running": bool(b and b.running), "auto_catch": bool(self.ctl.auto_catch)},
                "commands_run": self.n_cmds}

    def current_hint(self, now):
        """One tip for the status bar, or None (rotates every 12 s; hints.py decides what fits the state)."""
        if now - self.t_hint > 12.0:
            self.t_hint = now
            self.hint_k += 1
        return hints_mod.pick(self.hint_state(), self.hint_k)

    def on_chip(self):
        self.ui_req.append(("health",))

    def on_speak(self, sender, app_data):
        tts.enabled = bool(app_data)
        self.cfg["voice"]["speak_replies"] = bool(app_data)
        self.save_cfg()

    def on_beep_opt(self, sender, app_data):
        beep.enabled = bool(app_data) and not os.environ.get("XARM_APP_TEST")
        self.cfg["beep"] = bool(app_data)
        self.save_cfg()
        if app_data:
            beep.beep("start")

    def on_preview_opt(self, sender, app_data):
        self.cfg["preview"] = bool(app_data)
        self.save_cfg()

    def on_retry_opt(self, sender, app_data):
        self.cfg["auto_retry"] = bool(app_data)
        self.save_cfg()

    def on_card_tick(self, sender, app_data, user_data):
        """A step tick box of the plan card (dpg thread: flags only). Unticked = leave the step out; the ghost is re-planned."""
        i = int(user_data)
        if 0 <= i < len(self.card_keep):
            self.card_keep[i] = bool(app_data)
            self.replan = True

    def on_card_btn(self, sender, app_data, user_data):
        self.req.append(("card", user_data))

    def on_example(self, sender, app_data, user_data):
        dpg.set_value("cmd_in", user_data)
        dpg.focus_item("cmd_in")

    def on_reset_all(self):
        self.req.append("reset")

    def on_belt_opts(self, *a):
        """Any conveyor setting widget changed (dpg callback thread: plain attribute writes only)."""
        ctl = self.ctl
        lab = dpg.get_value("cb_feed")
        ctl.feed_cube = ctl.FEED_ANY if lab == ui_build.FEED_ANY_LABEL else next((n for n, nm in self.names.items() if nm.title() == lab), 1)
        ctl.feed_pos_cm = float(dpg.get_value("sl_feedpos"))
        on = bool(dpg.get_value("ck_autofeed"))
        if on and not ctl.auto_feed_on:
            ctl.next_feed_t = None                           # the first cube comes right away
        ctl.auto_feed_on = on
        ctl.auto_feed_s = float(max(3, int(dpg.get_value("in_feedevery") or 3)))
        ctl.auto_catch = bool(dpg.get_value("ck_autocatch"))
        cl = dpg.get_value("cb_catch")
        zone_labels = {"Zone %d" % z: z for z in self.R.zone_numbers}
        if cl in zone_labels:
            ctl.set_catch(zone=zone_labels[cl])
        else:
            ctl.set_catch(onto=next((n for n, nm in self.names.items() if cl == "On top of %s" % nm.title()), ctl.catch_cube))
        self.sync_belt_cfg()

    def load_ctl(self):
        """Remembered conveyor settings -> BeltCtl (the auto-feed ON state is never remembered)."""
        b, c = self.cfg["belt"], self.ctl
        c.feed_cube = b["feed_cube"] if (b["feed_cube"] == 0 or b["feed_cube"] in self.names) else 1
        c.feed_pos_cm, c.auto_feed_s, c.auto_catch = b["feed_pos_cm"], b["auto_feed_s"], b["auto_catch"]
        c.catch_zone = b["catch_zone"] if b["catch_zone"] in self.R.zone_numbers else 1
        c.catch_cube = b["catch_cube"] if b["catch_cube"] in self.names else 3
        c.catch_kind = b["catch_kind"]

    def sync_belt_cfg(self):
        """BeltCtl + belt speed -> settings file."""
        c, b = self.ctl, self.cfg["belt"]
        b.update(feed_cube=c.feed_cube, feed_pos_cm=round(c.feed_pos_cm or 4.0, 1), auto_feed_s=c.auto_feed_s, auto_catch=c.auto_catch,
                 catch_kind=c.catch_kind, catch_zone=c.catch_zone, catch_cube=c.catch_cube)
        if self.belt is not None:
            b["speed_cm_s"] = round(100 * self.belt.speed, 2)
        self.save_cfg()

    def typing(self):
        return dpg.is_item_focused("cmd_in") or dpg.is_item_active("cmd_in")

    def on_key(self, sender, app_data, user_data):
        now = time.perf_counter()
        if now - self.t_key.get(user_data, 0.0) < 0.35:           # debounce held keys
            return
        self.t_key[user_data] = now
        k = user_data
        if self.tour.active:                                          # the walkthrough owns the keyboard
            if k in ("enter", "right"):
                self.ui_req.append(("tour", "next" if not self.tour.at_end else "missions"))
            elif k == "left":
                self.ui_req.append(("tour", "back"))
            elif k == "esc":
                self.ui_req.append(("tour", "skip"))
                if self.busy:
                    self.on_estop()
            return
        if k == "esc":
            self.ui_req.append(("menuclose",))
            if dpg.is_item_shown("rl_win"):
                dpg.configure_item("rl_win", show=False)
            self.on_estop()
        elif k in ("slash", "help"):
            shift = dpg.is_key_down(dpg.mvKey_LShift) or (hasattr(dpg, "mvKey_RShift") and dpg.is_key_down(dpg.mvKey_RShift))
            if k == "help" or (shift and not self.typing()):
                self.ui_req.append(("help",))
        elif self.typing():
            return
        elif k[0] == "d" and k[1:].isdigit():
            if self.menu is not None:
                self.ui_req.append(("menu", int(k[1:]) - 1))
        elif k == "enter":
            self.req.append(("run_text",))
        elif k in ("y", "n") and self.pending is not None:
            self.req.append(("confirm", "yes" if k == "y" else "no"))
        elif k in ("y", "n") and self.fail is not None:                  # failure card: Y = Retry, N = Skip
            self.req.append(("card", "retry" if k == "y" else "skip"))
        elif k == "r":
            self.req.append("reset")
        elif k == "p" and self.driver is not None:                   # pause / continue a scenario or replay
            self.driver_paused = not self.driver_paused

    def drain_ui(self):
        while self.ui_req:
            r = self.ui_req.popleft()
            if r[0] == "scale":
                new = settings_mod.step_text_scale(self.f, r[1])
                if new != self.f:
                    self.f = new
                    self.cfg["text_scale"] = new
                    self.save_cfg()
                    self.layout_key = None
            elif r[0] == "note":
                self.chat_say("robot", r[1], r[2] if len(r) > 2 else "amber")
            elif r[0] == "scn":
                if self.driver is not None:
                    self.driver_paused = not self.driver_paused
                else:
                    self.results.open()
            elif r[0] == "mission":
                self.start_mission(r[1])
            elif r[0] == "autoconfirm":
                self.cfg["auto_confirm_demo"] = bool(r[1])
                self.save_cfg()
            elif r[0] == "pause":
                self.driver_paused = not self.driver_paused and self.driver is not None
            elif r[0] == "drv_cancel":
                self.drv_cancel("Scenario cancelled.")
            elif r[0] == "save_session":
                self.save_session()
            elif r[0] == "replay":
                p = self.results.chosen_path()
                if p:
                    self.start_replay(p)
            elif r[0] == "rec":
                self.toggle_rec()
            elif r[0] == "shot":
                self.save_screenshots()
            elif r[0] == "contrast":
                self.cfg["high_contrast"] = not self.cfg["high_contrast"]
                self.pal = ui_theme.palette(self.cfg["high_contrast"])
                self.rebuild_theme()
                self.roles[:] = [(i, r_) for i, r_ in self.roles if dpg.does_item_exist(i)]
                for item, role in self.roles:
                    dpg.configure_item(item, color=self.pal[role])
                self.save_cfg()
                self.layout_key = None
            elif r[0] == "details":
                self.details_open = not self.details_open
                self.cfg["details_open"] = self.details_open
                self.save_cfg()
                self.layout_key = None
            elif r[0] == "help":
                dpg.configure_item("help_win", show=True)
            elif r[0] == "tour":
                self.tour_action(r[1])
            elif r[0] == "tut":
                self.tut_action(r[1])
            elif r[0] == "touropt":
                self.cfg["show_tour"] = bool(r[1])
                self.save_cfg()
            elif r[0] == "calibwin":
                self.learn.open_calib()
            elif r[0] == "health":
                dpg.configure_item("health_win", show=True)
            elif r[0] == "3d":
                self.pb_front = not self.pb_front
                place_pybullet_window(PB_X, PB_Y, None, None, z="top" if self.pb_front else "bottom")
            elif r[0] == "stopnow":
                if not self.busy:
                    self.stop_now_idle()
            elif r[0] == "mclick":
                self.on_mclick()
            elif r[0] == "menu":
                self.pick_menu(r[1])
            elif r[0] == "menuclose":
                if self.menu is not None:
                    self.close_menu(clear=True)
            elif r[0] == "swatch":
                if not self.busy and not self.map_blocked() and r[1] in self.w.cubes:
                    x0, y0 = dpg.get_item_rect_min("i_sw_%d" % r[1])
                    self.open_menu(r[1], (x0, y0 + 24 * self.U))
            elif r[0] == "cap":
                cap = safety_mod.clamp_speed(r[1], 4.0)
                self.cfg["speed_cap"] = cap
                dpg.configure_item("sl_speed", max_value=cap)
                if self.w.speed > cap:
                    self.w.speed = cap
                    dpg.set_value("sl_speed", cap)
                    self.cfg["playback_speed"] = cap
                self.save_cfg()
            elif r[0] == "realism":
                self.set_realism({r[1]: r[2]})
            elif r[0] == "rl_reset":
                self.set_realism(dict(realism_mod.DEFAULTS), widgets=True)
            elif r[0] == "rl_open":
                dpg.configure_item("rl_win", show=True)
            elif r[0] == "hw_chip":
                if not self.details_open:
                    self.details_open, self.cfg["details_open"], self.layout_key = True, True, None
                    self.save_cfg()
            elif r[0] == "cam_backend":
                self.set_camera_backend(r[1])
            elif r[0] == "robot_backend":
                self.set_robot_backend(r[1])
            elif r[0] == "rb_run":
                self.rb_start()
            elif r[0] == "limits":
                self.cfg["show_limits"] = bool(r[1])
                self.painter.show_limits = bool(r[1])
                self.draw_limits_3d()
                self.save_cfg()
                self.layout_key = None

    # ------------------------------------------------------------ STOP NOW
    def stop_now_idle(self):
        """STOP NOW while nothing is running: clear the queue / confirm card / listening, stop the belt."""
        self.abort = False
        self.req.clear()
        self.clear_pending()
        if self.voice_state == "listening":
            self.voice.stop_recording()
            self.voice_state = "idle"
        self.cmd_stop = False
        if self.belt is not None and self.belt.running:
            self.belt.running = False
            self.tee("[belt] stopped by STOP NOW")
        auto = self.ctl.stop_all()
        if self.calibrated():
            self.set_status("Ready")
        self.last_msg = (("Stopped. Queue cleared, belt and auto modes off. Ready." if auto else "Stopped. Queue cleared. Ready."), AMBER)
        self.chat_say("robot", self.last_msg[0], "amber")
        self.slog.add("stop", where="idle")
        if self.bk.dry_run:
            self.bk.robot.stop("STOP NOW (idle)")
        self.drv_cancel("Scenario stopped by STOP NOW.")
        self.tee("[stop] STOP NOW (idle): queue cleared")

    def after_estop(self):
        """Caught EmergencyStop: the arm stays where it is, the queue is cleared, the app is Ready again."""
        self.abort = False
        self.req.clear()
        self.ui_req = collections.deque(r for r in self.ui_req if r[0] != "stopnow")
        self.clear_pending()
        self.cmd_stop = False
        w = self.w
        w.qd = np.zeros(5)
        try:
            w.detach_cube()                                  # a cube in the gripper is dropped (physics settles it)
            if self.belt is not None:
                self.belt.running = False
            self.ctl.stop_all()
            w.advance_fast(240)
        except pb.error:
            raise
        except Exception as e:                               # noqa: BLE001
            self.tee("[stop] cleanup: %s" % e)
        self.P.phase = "idle"
        self.P.task_meta = None
        dpg.set_value("k_phase", "idle")
        for r in self.task_rows:
            if r[1] in ("queued", "running"):
                r[1] = "stopped"
        self.refresh_tasks()
        self.after_motion()
        self.set_busy(False)
        self.set_status("Ready")
        self.last_msg = ("STOPPED. Arm halted, queue cleared, belt and auto modes off. Ready.", AMBER)
        self.run_card = None
        self.chat_say("robot", "Stopped. The arm halted where it was, the queue is cleared and the belt and auto modes are off.", "amber")
        self.tee("[stop] STOP NOW: motion aborted, queue cleared")
        self.slog.add("stop", where="moving")
        if self.bk.dry_run:
            self.bk.robot.stop("STOP NOW (moving)")
        self.drv_cancel("Scenario stopped by STOP NOW.")
        self.test_result = "STOPPED"

    # ------------------------------------------------------------ banner / chips / scene
    def banner_state(self):
        """-> (text, colour, progress 0..1, bar overlay)."""
        c, v = self.calib, self.voice
        if self.busy:
            i, n = max(1, self.run_i), max(1, self.run_n)
            row = self.task_rows[i - 1][0] if 1 <= i <= len(self.task_rows) else "working"
            frac = min(1.0, ((i - 1) + PHASE_FRAC.get(self.P.phase, 0.0)) / n)
            return "Running: " + row, ACCENT, frac, "step %d/%d  -  %s  -  %d%%" % (i, n, self.P.phase, round(100 * frac))
        if c["state"] == "running":
            return ("Calibrating the camera ...", AMBER, min(1.0, c["done"] / max(1, c["total"])),
                    "%s  %d/%d" % (c["stage"], c["done"], c["total"]))
        if self.voice_state == "listening":
            return "Listening ...  release to send", AMBER, float(v.level), "%.1f / %.0f s" % (v.rec_seconds(), MAX_RECORD_S)
        if self.voice_state == "transcribing":
            return "Understanding your voice ...", ACCENT, 0.0, ""
        if self.thinking > 0:
            return "Understanding your command ...", ACCENT, 0.0, ""
        if self.pending is not None:
            return ("Please answer: " + self.pending[0].question.replace("Did you mean: ", "") + "   (Y / N)", AMBER, 0.0,
                    "waiting for you")
        if self.driver is not None:
            return (("Paused: " if self.driver_paused else "") + self.drv_label), (AMBER if self.driver_paused else ACCENT), self.drv_frac, \
                self.drv_info
        if self.last_msg is not None:
            return self.last_msg[0], self.last_msg[1], (1.0 if self.last_msg[1] == GREEN else 0.0), ""
        if not self.calibrated():
            return ("Camera calibration failed - see Details" if c["state"] in ("failed", "error") else "Not calibrated yet"), RED, 0.0, ""
        auto = self.auto_text()
        if auto:
            return "Auto mode: " + auto + ". Waiting for the next cube.", ACCENT, 0.0, "auto mode on"
        return "Ready - type or say a command (hold SPACE to talk)", GREEN, 0.0, "ready"

    def hint_ok(self):
        """A tip may use the bar only when nothing else needs it: idle, no progress, no error, no waiting card, no tour."""
        if (self.busy or self.thinking or self.pending is not None or self.voice_state != "idle" or self.tour.active
                or self.fail is not None or self.refuse_c is not None or self.calib["state"] == "running"):
            return False
        return not (self.last_msg is not None and self.last_msg[1] == RED)

    def auto_text(self):
        """'catching into zone 3, feeding a cube every 10 s' while the auto modes are on, else ''."""
        c = self.ctl
        parts = []
        if c.auto_catch:
            parts.append("catching into " + c.catch_label(self.names).replace("on the", "on top of the"))
        if c.auto_feed_on:
            parts.append("feeding %s every %g s" % ("a cube" if c.feed_cube == c.FEED_ANY else "the %s cube" % self.names.get(c.feed_cube, "?"), c.auto_feed_s))
        return ", ".join(parts)

    def update_banner(self):
        txt, col, frac, ov = self.banner_state()
        if ov in ("", "ready", "auto mode on") and self.hint_ok():
            h = self.current_hint(time.perf_counter())
            if h is not None:
                ov, frac = "Tip: " + h.text, 0.0            # empty bar: the tip sits on the dark track (readable), not on a blue fill
        self._val("b_text", txt)
        self._cfg("b_text", color=self.tok(col))
        self._val("b_bar", float(frac))
        self._cfg("b_bar", overlay=ov)

    def tok(self, rgb):
        """A normal-palette colour constant -> the same token in the active palette (high contrast aware)."""
        for k, v in ui_theme.NORMAL.items():
            if v == rgb:
                return self.pal[k]
        return rgb

    def _theme(self, tag, name):
        k = ("t", tag)
        if self._ui_cache.get(k) != name:
            self._ui_cache[k] = name
            dpg.bind_item_theme(tag, self.th[name])

    def update_chips(self):
        c, v = self.calib, self.voice
        if self.calibrated():
            cal = ("Calibrated", "ok")
        elif c["state"] == "running":
            cal = ("Calibrating %d/%d" % (c["done"], c["total"]), "wait")
        elif c["state"] in ("failed", "error"):
            cal = ("Calibration failed", "bad")
        else:
            cal = ("Not calibrated", "warn")
        if not v.mic_ok:
            voice = ("No microphone", "bad")
        elif v.status == "error":
            voice = ("Voice failed", "bad")
        elif v.ready:
            voice = ("Voice ready (%s)" % (v.device.split()[0] if v.device else "?"), "ok")
        else:
            voice = ("Voice loading ...", "wait")
        txt, col = self.brain
        brain = ("Brain: checking ...", "wait") if not txt else (
            ("Brain: Ollama", "ok") if col == GREEN else ("Brain: rules only", "warn"))
        b = self.belt
        belt = (("Belt: none", "off") if b is None else
                (("Belt: %.1f cm/s  ON%s" % (100 * b.speed, "  auto" if self.auto_text() else ""), "ok") if b.running
                 else ("Belt: OFF%s" % ("  auto" if self.auto_text() else ""), "off")))
        hw = ("Camera: opening webcam ...", "wait") if self.bk_probe is not None else self.bk.chip()
        for tag, (label, lvl) in (("chip_cal", cal), ("chip_voice", voice), ("chip_brain", brain), ("chip_belt", belt), ("chip_hw", hw)):
            self._cfg(tag, label=label)
            self._theme(tag, "chip_" + lvl)

    def update_scene(self, now):
        if now - self.t_scene < 0.1 or getattr(self, "painter", None) is None:
            return
        self.t_scene = now
        w = self.w
        poses = {}
        try:
            for n in list(w.cubes):
                T = w.cube_pose_true(n)
                poses[n] = (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), float(sd.cube_yaw(T)))
            tcp = w.tcp_T()[:3, 3]
        except pb.error:
            return
        att = None
        if w.cube_attached is not None:
            att = next((n for n, body in w.cubes.items() if body == w.cube), None)
        bcfg = self.belt.cfg if self.belt is not None else None
        bdraw, bro = None, None
        if bcfg is not None:
            bc = belt_ctl_mod.belt_cubes(bcfg, {n: (p[0], p[1], p[2]) for n, p in poses.items()}, self.P.edge)
            belt_s = {n: sc[0] for n, sc in bc.items()}
            bro = self.ctl.readout(bcfg, belt_s, self.belt.v, self.names, self.P.edge)
            live = self.ctl.live
            grab = live.get("grab_xy") if live else None
            tags = {c["n"]: ("%.0f s" % c["t_left"]) for c in bro["cubes"] if c["t_left"] is not None and 0 < c["t_left"] < 99}
            bdraw = {"running": self.belt.running, "speed_cm_s": 100 * self.belt.speed, "phase": self.belt.phase, "grab": grab, "tags": tags}
            if self.hints is not None:
                self.hints.update(self.belt.running, grab)
        self.painter.paint_dynamic([(n, p[0], p[1], p[3], p[2], self.R.cube_set[n].rgb, n == att) for n, p in poses.items()],
                                   (float(tcp[0]), float(tcp[1]), float(tcp[2])), bdraw, self.click_sel)
        for n in self.names:
            if n not in poses:
                self._val("i_where_%d" % n, "not in the scene")
                self.where_cache[n] = None
                continue
            x, y, z = poses[n][0], poses[n][1], poses[n][2]
            others = [(k, p[0], p[1], p[2]) for k, p in poses.items() if k != n]
            wh = ui_scene.where(x, y, z, self.P.edge, self.P.table_z, self.P.ws, bcfg, others, n == att, self.names)
            self.where_cache[n] = wh
            self._val("i_where_%d" % n, "%s   (x %.0f, y %.0f mm)" % (wh, 1000 * x, 1000 * y))
        if bcfg is not None:
            self.update_belt_readout(bro)
        self._val("i_last", self.last_msg[0] if self.last_msg else "-")

    # ------------------------------------------------------------ startup health check
    def start_health_check(self, recheck_mic=False):
        def work():
            if recheck_mic:
                self.voice.check_mic()
            cfg = self.intent.cfg
            res = {"mic": health_mod.check_mic(self.voice.mic_name, self.voice.mic_error), "gpu": health_mod.check_gpu(),
                   "ollama": health_mod.check_ollama(cfg["url"], cfg["model"])}
            self.health_q.append(res)
        threading.Thread(target=work, daemon=True).start()

    def health_checks(self):
        v = self.voice
        out = dict(self.health_ext)
        out["calib"] = health_mod.check_calibration(self.calibrated(), self.calib["state"], self.calib["error"])
        out["voice"] = health_mod.check_voice_model(v.status, v.error, present=model_present(v.model_size),
                                                    device=v.device.split()[0] if v.device else "")
        return out

    def update_health(self, now):
        if now - self.t_health < 0.4:
            return
        self.t_health = now
        while self.health_q:
            self.health_ext.update(self.health_q.popleft())
        if self.health_recheck_at and now > self.health_recheck_at:
            self.health_recheck_at = 0.0
            self.start_health_check()
        checks = self.health_checks()
        lab = {"ok": "OK", "warn": "WARN", "bad": "FAIL", "wait": "..."}
        for k in ui_build.HEALTH_KEYS:
            c = checks.get(k) or health_mod.Check(k, ui_build.HEALTH_LABELS[k], "wait", "checking ...")
            for pre in ("d", "p"):
                self._cfg("%s_%s_dot" % (pre, k), label=lab[c.level])
                self._theme("%s_%s_dot" % (pre, k), "chip_" + c.level)
                self._val("%s_%s_txt" % (pre, k), c.detail)
                self._cfg("%s_%s_fix" % (pre, k), show=bool(c.fix), label=c.fix_label)
        self._val("p_msg", self.health_msg)
        worst = health_mod.worst(list(checks.values())) if len(checks) == len(ui_build.HEALTH_KEYS) else "wait"
        if worst == "ok" and not self.health_touched:                    # all green: the popup closes itself after a moment
            self.health_ok_since = self.health_ok_since or now
            if now - self.health_ok_since > 6.0 and not self.test:
                dpg.configure_item("health_win", show=False)
                self.health_touched = True
        else:
            self.health_ok_since = None

    def on_health_close(self):
        self.health_touched = True
        dpg.configure_item("health_win", show=False)

    def on_health_recheck(self):
        self.health_msg = "checking ..."
        self.start_health_check(recheck_mic=True)

    def on_health_fix(self, sender, app_data, user_data):
        c = self.health_checks().get(user_data)
        if c is None or not c.fix:
            return
        self.health_touched = True

        def work():
            f = c.fix
            if f == "start_ollama":
                ok, msg = health_mod.start_ollama()
                self.health_recheck_at = time.perf_counter() + 4.0
            elif f == "pull_model":
                ok, msg = health_mod.pull_model(self.intent.cfg["model"])
                self.health_recheck_at = time.perf_counter() + 20.0
            elif f == "recheck":
                self.voice.check_mic()
                ok, msg = True, "checked the microphone again"
                self.start_health_check()
            elif f == "recalibrate":
                self.ui_req.append(("calibwin",))                  # the guide explains it first; Recalibrate is inside
                ok, msg = True, "opened the calibration guide"
            elif f == "load_voice":
                self.voice.start_loading()
                ok, msg = True, "loading the voice model ..."
            else:
                ok, msg = False, "no fix"
            self.health_msg = msg
            self.tee("[health] %s -> %s" % (f, msg))
        threading.Thread(target=work, daemon=True).start()

    # ------------------------------------------------------------ session log, stats, PDF report (phase 6)
    def log_command(self, text, source):
        """One 'command' event (what was said / typed / clicked). The first one also snapshots the scene (replay starts from it)."""
        if self.slog.scene0 is None:
            self.slog.scene0 = self.scene_snapshot()
        self.slog.add("command", text=text, source=source)

    def scene_snapshot(self):
        b = self.belt
        return {"cubes": {str(n): [c["x"], c["y"], c["yaw"], bool(c["on"])] for n, c in self.cs.items()},
                "belt": {"speed_cm_s": 100.0 * b.speed if b is not None else 0.0, "running": bool(b is not None and b.running)}}

    def apply_scene(self, sc):
        """Put the cubes (and the belt speed) where a saved session started."""
        for k, v in (sc.get("cubes") or {}).items():
            try:
                n = int(k)
                x, y, yaw, on = v
            except (TypeError, ValueError):
                continue
            if n not in self.cs:
                continue
            self.set_cube_state(n, x / 1000.0, y / 1000.0, yaw)
            if bool(on) != self.cs[n]["on"]:
                self.req.append(("toggle", n, bool(on)))
        bs = sc.get("belt") or {}
        if self.belt is not None and isinstance(bs.get("speed_cm_s"), (int, float)):
            self.belt.set_speed(max(0.0, min(6.0, float(bs["speed_cm_s"]))) / 100.0)
            dpg.set_value("sl_belt", 100.0 * self.belt.speed)
            self.belt.running = bool(bs.get("running"))

    def session_snapshot(self):
        """Plain-data copy of everything the PDF needs (taken on the main thread, used by the report thread)."""
        recs = slog_mod.clean(list(self.R.records))
        return {"events": list(self.slog.events), "records": recs, "catches": slog_mod.clean(list(self.R.belt.catches)),
                "stats": stats_mod.summarize(self.R.records), "started": self.slog.started}

    def update_results(self, now):
        """Stats strip, scenario / record button labels, results window (cheap, cached)."""
        if self.results is not None:
            self.results.update(now)
        n = len(self.R.records)
        if n != self.stats_n:
            self.stats_n = n
            st = stats_mod.summarize(self.R.records)
            self._val("t_stats", stats_mod.format_short(st))
            self._val("t_stats_tip", stats_mod.format_lines(st))
            self._val("i_stats", stats_mod.format_lines(st))
        if self.driver is not None:
            self._cfg("b_scn", label="Continue" if self.driver_paused else "Pause scenario")
        else:
            self._cfg("b_scn", label="Scenarios")
        if self.rec.active:
            if self.rec.expired():
                self.stop_rec(auto=True)
            elif self.rec.due():
                self.rec.add(recorder_mod.compose(self.grab_3d(640), self.grab_cam(), "t=%.0f s" % self.w.sim_t))
        if self.rec.active:
            e = int(self.rec.elapsed)
            self._cfg("b_rec", label="Stop  %d:%02d" % (e // 60, e % 60))
            if self._ui_cache.get(("t", "b_rec")) != "stop":
                self._ui_cache[("t", "b_rec")] = "stop"
                dpg.bind_item_theme("b_rec", self.th["stop"])
        elif self._ui_cache.get(("t", "b_rec")) == "stop":
            self._ui_cache[("t", "b_rec")] = "ghost"
            self._cfg("b_rec", label="Record")
            dpg.bind_item_theme("b_rec", 0)

    # ---- PDF report
    def on_report(self):
        if self.report_busy:
            return
        self.report_busy = True
        self.report_msg = "Making the report ..."
        self.ui_req.append(("note", "Making the PDF report ... (about a minute for a long session)", "muted"))
        snap = self.session_snapshot()
        threading.Thread(target=self.report_worker, args=(snap,), daemon=True).start()

    def report_worker(self, snap=None):
        try:
            from sim.report_pdf import build_report
            snap = snap or self.session_snapshot()
            logs = sorted(glob.glob(os.path.join(ROOT, "results", "kin_logs", "*.txt")))
            logs = [p for p in logs if os.path.basename(p)[:15] >= self.session_stamp]
            n_cmd = sum(1 for e in snap["events"] if e.get("kind") == "command")
            if not logs and not n_cmd:
                self.report_msg = "No runs yet. Run a task first, then make the report."
                self.ui_req.append(("note", self.report_msg, "amber"))
                return
            self.report_msg = "Making the report from %d command(s), %d run log(s) ..." % (n_cmd, len(logs))
            path = build_report(logs, os.path.join(ROOT, "results", "reports"), session=snap)
            self.report_msg = "Report saved: " + os.path.basename(path)
            self.report_path = path
            self.slog.add("report", text=os.path.basename(path))
            self.tee("[report] " + path)
            self.ui_req.append(("note", "PDF report saved (results/reports/%s). Opening it now." % os.path.basename(path), "green"))
            if not self.test:
                os.startfile(path)
        except Exception as e:                                   # noqa: BLE001
            self.report_msg = "Report failed: %s" % str(e)[:60]
            self.ui_req.append(("note", "The PDF report failed: %s" % str(e)[:100], "red"))
            self.tee("[report] ERROR %s: %s" % (type(e).__name__, e))
            self.tee(traceback.format_exc().splitlines()[-2][:150])
        finally:
            self.report_busy = False

    # ---- session save
    def save_session(self):
        path = slog_mod.session_path(folder=self.session_dir)
        out = slog_mod.save_session(path, self.slog, self.R.records, self.R.belt.catches, stats_mod.summarize(self.R.records))
        if out is None:
            msg, role = "Could not save the session (disk error).", "red"
        else:
            n = len(slog_mod.replay_items(self.slog.events))
            msg, role = "Session saved: results/sessions/%s  (%d command%s to replay)." % (os.path.basename(out), n, "" if n == 1 else "s"), "green"
            self.tee("[session] saved " + out)
        self.chat_say("robot", msg, role)
        if self.results is not None:
            self.results.refresh_files()
            dpg.set_value("s_ses_status", os.path.basename(out) if out else "failed")

    # ---- scenarios + replay: a generator (self.driver) that types commands through the normal confirm flow
    def drv_status_text(self):
        if self.driver is None:
            return ""
        return ("PAUSED  -  " if self.driver_paused else "") + self.drv_info

    def drv_start(self, gen, label):
        self.driver, self.driver_paused, self.drv_label, self.drv_info, self.drv_frac, self.drv_abort = gen, False, label, "starting", 0.0, ""

    def drv_cancel(self, why="Cancelled."):
        if self.driver is None:
            return
        try:
            self.driver.close()
        except Exception:                                      # noqa: BLE001
            pass
        self.driver, self.driver_paused = None, False
        self.last_msg = (why, AMBER)
        self.chat_say("robot", why, "amber")
        self.slog.add("mission_end", text=why)

    def tick_driver(self):
        try:
            next(self.driver)
        except StopIteration:
            self.driver, self.driver_paused = None, False
        except (sd.UserStop, pb.error, EmergencyStop):
            raise
        except Exception as e:                                  # noqa: BLE001
            self.tee("[driver] ERROR %s: %s" % (type(e).__name__, e))
            self.tee(traceback.format_exc())
            self.driver, self.driver_paused = None, False
            self.chat_say("robot", "The scenario stopped because of an error: %s" % str(e)[:100], "red")
            self.slog.add("error", text="driver: %s: %s" % (type(e).__name__, e))

    def drv_wait(self, card_ok=False):
        while not self.scn_settled(card_ok):
            yield

    def replay_proposal(self, it):
        """A saved run -> chat message + plan card (same checks as a click: names, zones, scene, safety box)."""
        tasks = [slog_mod.task_from_dict(t) for t in it["tasks"]]
        text = it.get("text") or "; ".join(t.describe(self.names) for t in tasks)
        self.log_command(text, "replay")
        self.chat_say("you", text + "   (replay)")
        if any(t.action in cmd_mod.INTERNAL_ACTIONS for t in tasks):          # undo moves are made by the app, not parsed
            echo = "; ".join("%d) %s" % (i + 1, self.task_row(t, self.names)) for i, t in enumerate(tasks))
            errors, final = [], tasks
        else:
            res = cmd_mod.finalize(list(tasks), self.names, tuple(self.R.zone_numbers), set(self.R.in_scene()))
            errors, final, echo = res.errors, res.tasks, res.echo
        if errors:
            for e in errors:
                self.chat_say("robot", "Replay step skipped: " + e, "red")
            self.slog.add("cancel", reason="; ".join(errors)[:160])
            return
        if self.unsafe(final):
            return
        self.slog.add("understood", text=text, by="replay", echo=echo, errors=[], say="")
        self.show_proposal(intent_mod.Proposal(final, echo, "Replay: here is the plan. Shall I do it?", "replay", [], True), text, "replay")

    def drv_commands(self, items, auto, label):
        """Feed items [{type: cmd|run|ask, text, tasks}] one by one. auto: press Yes by itself after the ghost arm played; else wait for
        the user's Yes / No. A No or a refusal ends the run (self.drv_abort says why). Pause is honoured between steps."""
        n = len(items)
        for k, it in enumerate(items, 1):
            while self.driver_paused:
                yield
            self.drv_frac = (k - 1) / max(1, n)
            self.drv_info = "step %d of %d" % (k, n)
            yield from self.drv_wait()
            i0 = len(self.slog)
            if it["type"] == "run":
                self.replay_proposal(it)
            elif it["type"] == "ask":
                self.submit_command(it["text"], "replay")
            else:
                self.submit_command(it["text"], "mission")
            yield
            yield from self.drv_wait(card_ok=True)
            if self.pending is not None:
                if auto:
                    t_end = time.perf_counter() + 1.6                      # let the ghost arm play a moment, as in a demo
                    while time.perf_counter() < t_end or self.driver_paused:
                        yield
                    if self.pending is not None:
                        self.confirm_pending(auto=True)
                else:
                    self.drv_info = "step %d of %d  -  answer the plan card (Yes / No)" % (k, n)
                    while self.pending is not None:
                        yield
            yield
            yield from self.drv_wait()
            cancels = [e for e in self.slog.events[i0:] if e["kind"] == "cancel"]
            if cancels:
                self.drv_abort = "Stopped at step %d: %s" % (k, str(cancels[-1].get("reason", "not run")).rstrip("."))
                return
            bad = [e for e in self.slog.events[i0:] if e["kind"] == "understood" and e.get("errors")]
            if bad:
                self.drv_abort = "Stopped at step %d: %s" % (k, "; ".join(map(str, bad[-1]["errors"]))[:120])
                return
        self.drv_frac = 1.0

    def start_mission(self, mid):
        if self.driver is not None or self.busy or not self.calibrated() or self.calib["state"] == "running" or mid not in missions_mod.MISSIONS:
            return False
        self.clear_pending()
        self.drop_fail_card()
        dpg.configure_item("scn_win", show=False)
        self.drv_start(self.mission_gen(mid), missions_mod.MISSIONS[mid].title)
        return True

    def mission_gen(self, mid):
        m = missions_mod.MISSIONS[mid]
        auto = bool(self.cfg["auto_confirm_demo"])
        self.slog.add("mission_start", text="Scenario: %s" % m.title, mid=mid, auto=auto)
        self.chat_say("robot", "Scenario '%s': %s I set the cubes up first." % (m.title, m.blurb), "accent")
        self.drv_info = "setting up the cubes"
        for n in self.names:
            if not self.cs[n]["on"]:
                self.req.append(("toggle", n, True))
        yield from self.drv_wait()
        if self.belt is not None:
            self.belt.running = False
        self.ctl.stop_all()
        self.queue_reset(source="mission")
        yield
        yield from self.drv_wait()
        rec0 = len(self.R.records)
        yield from self.drv_commands([{"type": "cmd", "text": t} for t in m.commands], auto, m.title)
        if self.drv_abort:
            self.chat_say("robot", self.drv_abort + " No score for this run.", "amber")
            self.slog.add("mission_end", text=m.title + ": " + self.drv_abort)
            self.last_msg = (self.drv_abort, AMBER)
            return
        res = missions_mod.evaluate(m, list(self.R.records[rec0:]), self.mission_cfg)
        prev = dict(self.cfg["mission_best"].get(mid) or {}) or None
        new_best = missions_mod.update_best(self.cfg["mission_best"], mid, res)
        if new_best:
            self.save_cfg()
        lines = missions_mod.card_lines(res, new_best, prev)
        self.results.set_result(lines)
        self.results.set_best(mid)
        for i, ln in enumerate(lines):
            self.chat_say("robot", ln, ("green" if res["ok"] == res["total"] else "amber") if i == 0 else "soft")
        self.slog.add("mission_end", text="%s: %d points" % (m.title, res["score"]), mid=mid, score=res["score"], ok=res["ok"], total=res["total"],
                      time_s=round(res["time_s"], 1), new_best=new_best)
        self.last_msg = (lines[0], GREEN if res["ok"] == res["total"] else AMBER)
        self.results.open()

    def start_replay(self, path):
        try:
            d = slog_mod.load_session(path)
        except ValueError as e:
            self.chat_say("robot", "Cannot replay: %s" % e, "red")
            return False
        if self.driver is not None or self.busy or not self.calibrated() or not d["commands"]:
            if not d["commands"]:
                self.chat_say("robot", "That session has no commands to replay.", "amber")
            return False
        self.clear_pending()
        self.drop_fail_card()
        dpg.configure_item("scn_win", show=False)
        self.drv_start(self.replay_gen(d, os.path.basename(path)), "Replay")
        return True

    def replay_gen(self, d, name):
        auto = bool(self.cfg["auto_confirm_demo"])
        self.slog.add("replay", text="Replay of %s: %d command%s" % (name, len(d["commands"]), "" if len(d["commands"]) == 1 else "s"))
        self.chat_say("robot", "Replaying %s (%d commands). Same plan cards as before%s." % (
            name, len(d["commands"]), ", answered for you" if auto else ": you answer them"), "accent")
        if d.get("scene0"):
            self.drv_info = "putting the cubes where the session started"
            self.apply_scene(d["scene0"])
            for _ in range(30):
                yield
            yield from self.drv_wait()
        yield from self.drv_commands(d["commands"], auto, "Replay")
        msg = self.drv_abort or "Replay finished."
        self.chat_say("robot", msg, "amber" if self.drv_abort else "green")
        self.slog.add("replay", text=msg)
        self.last_msg = (msg, AMBER if self.drv_abort else GREEN)

    # ---- screenshots + clips
    def grab_3d(self, width=None):
        """3D window picture (BGR) from the debug camera; width: scale down to this width (clips)."""
        try:
            wd, ht, view, proj = self.w.p.getDebugVisualizerCamera()[:4]
            if width:
                ht, wd = max(2, int(width * ht / wd)), int(width)
            img = self.w.p.getCameraImage(wd, ht, view, proj, renderer=pb.ER_BULLET_HARDWARE_OPENGL, shadow=1)[2]
            return cv2.cvtColor(np.asarray(img, np.uint8).reshape(ht, wd, 4)[:, :, :3], cv2.COLOR_RGB2BGR)
        except Exception:                                      # noqa: BLE001  (window closed / no GL: the clip just shows 'no image')
            return None

    def grab_cam(self):
        return np.ascontiguousarray((self.cam_view[:, :, :3][:, :, ::-1] * 255.0).astype(np.uint8))

    def save_screenshots(self):
        """Three PNGs in results/recordings: the app window, the 3D view and the camera view."""
        os.makedirs(self.rec_dir, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        base = os.path.join(self.rec_dir, "shot_" + stamp)
        dpg.output_frame_buffer(file=base + "_app.png")
        img = self.grab_3d()
        if img is not None:
            cv2.imwrite(base + "_3d.png", img)
        cv2.imwrite(base + "_camera.png", cv2.resize(self.grab_cam(), (2 * CAM_W, 2 * CAM_H), interpolation=cv2.INTER_CUBIC))
        self.slog.add("screenshot", text="shot_" + stamp)
        self.chat_say("robot", "Screenshots saved: results/recordings/shot_%s_app / _3d / _camera.png" % stamp, "green")
        self.tee("[shot] saved " + base)
        return base

    def toggle_rec(self):
        if self.rec.active:
            return self.stop_rec()
        self.rec.max_s = float(self.cfg["rec_max_s"])
        path = self.rec.start("clip")
        self.slog.add("record", text="started")
        self.chat_say("robot", "Recording the 3D view and the camera (up to %d s). Press Stop to finish." % self.cfg["rec_max_s"], "accent")
        self.tee("[rec] started " + path)

    def stop_rec(self, auto=False):
        n = self.rec.n
        path = self.rec.stop()
        self.slog.add("record", text="stopped")
        if path:
            self.chat_say("robot", "%s: results/recordings/%s  (%d frames)" % ("Recording stopped by itself (time limit)" if auto else "Clip saved",
                                                                               os.path.basename(path), n), "green")
            self.tee("[rec] saved %s (%d frames)" % (path, n))
        else:
            self.chat_say("robot", "The clip is empty, nothing saved." + ((" " + self.rec.error) if self.rec.error else ""), "amber")
        return path

    def set_status(self, st):
        self.status = st

    def set_busy(self, busy):
        self.busy = busy
        can_calib = self.calib["state"] != "running"
        ok = (not busy) and self.calibrated() and can_calib
        dpg.configure_item("b_pick", enabled=ok)
        dpg.configure_item("b_run", enabled=ok)
        for t in ("b_belt", "sl_belt", "b_feed", "cb_feed", "sl_feedpos"):          # manual belt controls: only while the arm is idle
            dpg.configure_item(t, enabled=(not busy) and (self.belt is not None) and (ok or t in ("b_belt", "sl_belt")))
        for t in ("ck_autofeed", "in_feedevery", "ck_autocatch", "cb_catch"):         # the auto modes can always be switched (stop catching)
            dpg.configure_item(t, enabled=self.belt is not None)
        dpg.configure_item("b_recal", enabled=(not busy) and can_calib)
        for t in ("b_rand", "b_centre", "b_layout", "b_savestart"):
            dpg.configure_item(t, enabled=not busy)
        if not busy:
            dpg.configure_item("b_stop", enabled=False)

    def calibrated(self):
        return self.P.K is not None

    def state_tuple(self, n):
        c = self.cs[n]
        return (c["x"] / 1000.0, c["y"] / 1000.0, math.radians(c["yaw"]))

    def on_slider(self):
        """Sliders act on the selected cube."""
        c = self.cs[self.sel]
        c["x"], c["y"], c["yaw"] = float(dpg.get_value("sl_x")), float(dpg.get_value("sl_y")), float(dpg.get_value("sl_w"))

    def sync_cube_widgets(self):
        """Selected cube -> sliders, swatch highlight, label; enabled flags -> checkboxes."""
        c = self.cs[self.sel]
        dpg.set_value("sl_x", float(np.clip(c["x"], *self.bx)))
        dpg.set_value("sl_y", float(np.clip(c["y"], *self.by)))
        dpg.set_value("sl_w", float(c["yaw"]))
        dpg.set_value("t_sel", "sliders move: %s%s" % (self.names[self.sel], "" if c["on"] else " (not in scene)"))
        for n in self.names:
            dpg.bind_item_theme("cb_%d" % n, self.th["cube"][n][n == self.sel])
            dpg.set_value("ck_%d" % n, self.cs[n]["on"])

    def on_select(self, sender, app_data, user_data):
        self.sel = int(user_data)
        self.sync_cube_widgets()

    def on_toggle(self, sender, app_data, user_data):
        self.req.append(("toggle", int(user_data), bool(app_data)))

    def set_cube_state(self, n, x_m, y_m, yaw_deg):
        c = self.cs[n]
        c["x"], c["y"], c["yaw"] = 1000 * x_m, 1000 * y_m, float(yaw_deg)
        if n == self.sel:
            self.sync_cube_widgets()

    def cubes_from_world(self):
        """After robot motion: copy the (physics) cube poses into the slider state so nothing snaps back."""
        for n, body in self.w.cubes.items():
            T = self.w.cube_pose_true(n)
            c = self.cs[n]
            c["x"], c["y"], c["yaw"] = 1000 * T[0, 3], 1000 * T[1, 3], math.degrees(sd.cube_yaw(T))
            self.applied[n] = self.state_tuple(n)

    def on_cap(self, sender, app_data):
        self.ui_req.append(("cap", float(app_data)))

    def on_limits(self, sender, app_data):
        self.ui_req.append(("limits", bool(app_data)))

    def on_speed(self):
        self.w.speed = safety_mod.clamp_speed(float(dpg.get_value("sl_speed")), self.cfg["speed_cap"])
        self.cfg["playback_speed"] = self.w.speed
        self.save_cfg()

    # ------------------------------------------------------------ conveyor
    def on_belt_toggle(self):
        if self.belt is None or self.busy:
            return
        self.belt.running = not self.belt.running
        self.tut_event("belt_on" if self.belt.running else "belt_off")
        self.t_belt = time.perf_counter()
        self.tee("[belt] %s at %.1f cm/s" % ("running" if self.belt.running else "stopped", 100 * self.belt.speed))

    def on_belt_speed(self):
        if self.belt is None or self.busy:
            return
        self.belt.set_speed(float(dpg.get_value("sl_belt")) / 100.0)
        self.sync_belt_cfg()

    def on_feed(self):
        if self.belt is None or self.busy:
            return
        self.req.append(("feed", None if self.ctl.feed_cube == self.ctl.FEED_ANY else self.ctl.feed_cube))

    def do_feed(self, n, auto=False, zone=None):
        """Feed button: one feed task (n None = next free cube). Catching is the auto-catch mode's job, not this button's."""
        tasks = [cmd_mod.Task("feed", n, text="Feed button")]
        self.show_parse(cmd_mod.ParseResult(tasks=tasks, echo="; ".join("%d) %s" % (i + 1, t.describe(self.names)) for i, t in enumerate(tasks))))
        self.queue_tasks(tasks, "Feed button", "button")

    def belt_sched(self, now):
        """Idle scheduler for the auto modes: catch a cube that arrived, else feed the next one when it is due. Everything
        goes through queue_tasks (banner, STOP NOW and logs behave as for typed commands)."""
        if now - self.t_sched < 0.4:
            return
        self.t_sched = now
        c = self.ctl
        if self.belt is None or not (c.auto_catch or c.auto_feed_on):
            return
        if self.tour.active or self.busy or not self.calibrated() or self.calib["state"] == "running" or self.pending is not None or self.thinking \
                or self.req or self.voice_state != "idle" or self.ui_req:
            return
        ops = self.R.belt
        ops.ensure()
        belt_s = {n: sc[0] for n, sc in ops.on_belt().items()}
        task = c.due_catch(belt_s, ops.cfg.window[1], self.R.in_scene())
        if task is None:
            n = c.due_feed(self.w.sim_t, belt_s, ops.cfg, self.R.in_scene(), self.names, ops.blocked_cubes())
            if n is None:
                return
            task = cmd_mod.Task("feed", n, text="Auto-feed")
        self.tee("[auto] %s" % task.describe(self.names))
        self.show_parse(cmd_mod.ParseResult(tasks=[task], echo="Auto: " + task.describe(self.names)))
        self.queue_tasks([task], task.text, "auto")

    def update_belt_readout(self, ro):
        """Panel widgets that mirror the conveyor state (voice / text / scheduler changes show up here)."""
        b, c = self.belt, self.ctl
        self._val("belt_state", ("ON %.1f cm/s" % (100 * b.speed)) if b.running else "stopped")
        self._cfg("belt_state", color=self.tok(GREEN if b.running else MUTED))
        self._cfg("b_belt", label="Stop belt" if b.running else "Start belt")
        self._val("sl_belt", 100 * b.speed)
        self._val("cb_feed", ui_build.FEED_ANY_LABEL if c.feed_cube == c.FEED_ANY else self.names.get(c.feed_cube, "?").title())
        self._val("sl_feedpos", float(c.feed_pos_cm or b.cfg.feed_s * 100))
        self._val("ck_autofeed", bool(c.auto_feed_on))
        self._val("in_feedevery", int(round(c.auto_feed_s)))
        self._val("ck_autocatch", bool(c.auto_catch))
        self._val("cb_catch", ("Zone %d" % c.catch_zone) if c.catch_kind == "zone" else "On top of %s" % self.names.get(c.catch_cube, "?").title())
        if ro["cubes"]:
            self._val("belt_cubes", "On the belt:  " + "   |   ".join(belt_ctl_mod.fmt_cube_line(x) for x in ro["cubes"][:2]) +
                      (("   (+%d more)" % (len(ro["cubes"]) - 2)) if len(ro["cubes"]) > 2 else ""))
        else:
            self._val("belt_cubes", "Nothing on the belt. Press Feed now to put a cube on it.")
        self._val("belt_speed", belt_ctl_mod.fmt_speed_line(ro["fit"], ro["v_true_cm_s"]))
        live = ro["live"]
        if live and live.get("stage") == "tracking":
            plan = "Camera is tracking the %s cube ..." % live.get("name", "")
        elif live and live.get("s_star_cm") is not None:
            left = max(0.0, live["t_abs"] - self.w.sim_t)
            plan = "Planned catch at %.1f cm, grab in %.1f s" % (live["s_star_cm"], left)
        else:
            plan = "Planned catch: shown when the arm starts a catch"
        self._val("belt_plan", plan)
        self._cfg("belt_plan", color=self.pal["accent"] if live else self.pal["muted"])

    def belt_idle_advance(self, now):
        """Idle belt animation: sim time follows wall time (x playback speed) while nothing else moves."""
        b = self.belt
        dt_wall = min(now - self.t_belt, 0.1)
        self.t_belt = now
        if b is None or not b.running or b.v <= 0.0:
            return
        self.belt_acc += dt_wall * 240.0 * self.w.speed
        k = int(self.belt_acc)
        if k <= 0:
            return
        self.belt_acc -= k
        self.w.advance_fast(k)
        self.cubes_from_world()
        sel = self.cs[self.sel]
        if self.sel in self.w.cubes and b.cfg.from_world(sel["x"] / 1000, sel["y"] / 1000)[0] > -0.02 and abs(
                b.cfg.from_world(sel["x"] / 1000, sel["y"] / 1000)[1]) < b.cfg.width:
            self.sync_cube_widgets()
        self.cam_frozen = False
        self.cam_dirty = True

    # ------------------------------------------------------------ live widgets
    def update_live(self, now):
        if now - self.t_live < 0.07:
            return
        self.t_live = now
        w = self.w
        try:
            q, qd = np.degrees(w.arm_q()), np.degrees(w.qd)
            T = w.tcp_T()
            g = math.degrees(w.p.getJointState(w.robot, w.grip_j[0])[0])
        except pb.error:
            return
        R = T[:3, :3]
        roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
        pitch = math.degrees(math.atan2(-R[2, 0], math.hypot(R[2, 1], R[2, 2])))
        yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        for i in range(5):
            dpg.set_value("k_a%d" % i, "%7.1f" % q[i])
            dpg.set_value("k_v%d" % i, "%6.1f" % qd[i])
        for tag, v in (("k_x", "%.0f mm" % (1000 * T[0, 3])), ("k_y", "%.0f mm" % (1000 * T[1, 3])),
                       ("k_z", "%.0f mm" % (1000 * T[2, 3])), ("k_r", "%.1f%s" % (roll, DEG)),
                       ("k_p", "%.1f%s" % (pitch, DEG)), ("k_yaw", "%.1f%s" % (yaw, DEG)),
                       ("k_g", "%.1f%s" % (g, DEG))):
            dpg.set_value(tag, v)
        dpg.set_value("k_phase", self.P.phase)
        self.hist_q.append((now, list(q)))
        if now - self.t_plot > 0.2:
            self.t_plot = now
            ts = [t - now for t, _ in self.hist_q]
            for i in range(5):
                dpg.set_value("ser%d" % i, [ts, [v[i] for _, v in self.hist_q]])
            dpg.fit_axis_data("ax_y")
            dpg.set_axis_limits("ax_x", -10, 0)
        # calibration progress
        c = self.calib
        if c["state"] == "running":
            dpg.set_value("c_bar", min(1.0, c["done"] / max(1, c["total"])))
            dpg.configure_item("c_bar", overlay="%s  %d/%d" % (c["stage"], c["done"], c["total"]))

    def flush_log(self):
        n = 0
        while self.logq and n < 40:
            ln = self.logq.popleft()
            dpg.add_text(ln, parent="log_win", color=(190, 198, 214), wrap=0)
            self.log_lines += 1
            n += 1
            if self.log_lines > 200:
                kids = dpg.get_item_children("log_win", 1)
                dpg.delete_item(kids[2])        # keep the header group + separator
                self.log_lines -= 1
        if n:
            dpg.set_y_scroll("log_win", -1.0)

    # ------------------------------------------------------------ calibration
    def install_calib(self, d, source):
        self.calib_d = d
        self.P.apply_calib(d)
        self.P.calib_info = {"source": source, "timestamp": d["timestamp"]}
        self.w.set_arm(sd.S["park_q"])       # apply_calib leaves the arm at ready; idle pose = park
        intr, ext = d["intr"], d["ext"]
        dpg.set_value("c_src", "cache, %s" % d["timestamp"] if source == "cache" else "fresh, %s" % d["timestamp"])
        dpg.set_value("c_rms", "| RMS %.3f px (%d views)" % (intr["rms"], intr["views"]))
        dpg.set_value("c_ext", "| T_base_cam err %.1f mm / %.2f%s (%d poses)" % (ext["cam_pos_mm"], ext["cam_rot_deg"], DEG,
                                                                                ext["poses"]))
        dpg.set_value("c_bar", 1.0)
        dpg.configure_item("c_bar", overlay="calibrated")
        self.calib_verdict = cw.interpret(intr, ext, cw.load_thresholds())
        self.ready_t = time.perf_counter() - _T_IMPORT0
        self.ready_abs = time.perf_counter()
        self.tee("[app] calibration %s ready (%s)" % (source, d["timestamp"]))
        self.set_busy(False)

    def start_calibration(self):
        c = self.calib
        c.update(state="running", done=0, total=self.args.board_poses + self.args.calib_poses, stage="starting",
                 result=None, error=None)
        self.calib_verdict = None
        dpg.set_value("c_src", "calibrating in background ...")
        dpg.set_value("c_bar", 0.0)
        self.set_status("Calibrating")
        self.set_busy(False)
        self.worker = threading.Thread(target=self.calib_worker, daemon=True)
        self.worker.start()
        self.set_busy(self.busy)

    def calib_worker(self):
        c = self.calib
        hp = None
        try:
            hargs = argparse.Namespace(**vars(self.args))
            hargs.gui, hargs.app = False, False
            hp = sd.Pipeline(hargs)         # headless SimWorld (pb.DIRECT), its own client
            nb, off = hargs.board_poses, {"intrinsics": 0, "extrinsics": hargs.board_poses}

            def prog(stage, done, total):
                if self.cancel:
                    raise Cancel()
                c["stage"] = "Intrinsics" if stage == "intrinsics" else "Extrinsics"
                c["done"] = off[stage] + done
            hp.on_progress = prog
            intr = hp.calibrate_intrinsics()
            ext = hp.calibrate_extrinsics()
            hp.world.set_arm(hp.q_ready)
            close = hp.closed_angle()
            d = cc.save(intr, ext, close, self.chash)
            c["result"] = {"intr": intr, "ext": ext, "K": hp.K, "dist": hp.dist, "T_base_cam": hp.T_base_cam,
                           "close_ang": close, "timestamp": d["timestamp"]}
            c["state"] = "done"
        except Cancel:
            c["state"] = "cancelled"
        except Exception as e:
            c["error"] = "%s: %s" % (type(e).__name__, e)
            c["state"] = "error"
            self.tee("[calib] ERROR " + c["error"])
            self.tee(traceback.format_exc().splitlines()[-3])
        finally:
            if hp is not None:
                hp.world.close()

    def poll_calibration(self):
        c = self.calib
        if c["state"] == "done":
            c["state"] = "applied"
            self.install_calib(c["result"], "fresh")
            self.set_status("Ready")
        elif c["state"] == "error":
            c["state"] = "failed"
            dpg.set_value("c_src", "FAILED: " + str(c["error"])[:60])
            dpg.configure_item("c_bar", overlay="failed")
            self.set_status("Failed")
            self.set_busy(False)

    # ------------------------------------------------------------ actions
    def cube_follow(self):
        moved = False
        for n, c in self.cs.items():
            if not c["on"] or n not in self.w.cubes:
                continue
            cur = self.state_tuple(n)
            if cur != self.applied.get(n):
                self.R.put_cube(n, cur[0], cur[1], cur[2], settle=0)
                self.applied[n] = cur
                moved = True
        if moved:
            self.cam_frozen = False
            self.cam_dirty = True
            if self.status in ("Done", "Failed") and self.calibrated():
                self.set_status("Ready")

    def enabled(self):
        return [n for n, c in self.cs.items() if c["on"]]

    def toggle_cube(self, n, on):
        self.cs[n]["on"] = on
        if on:
            self.R.put_cube(n, *self.state_tuple(n))
            self.applied[n] = self.state_tuple(n)
        else:
            self.R.remove_cube(n)
            self.applied.pop(n, None)
        self.sync_cube_widgets()
        self.cam_frozen = False
        self.cam_dirty = True

    def random_pose_for(self, n):
        """Random pose for cube n keeping the minimum centre spacing to the other cubes in the scene."""
        others = [(self.cs[k]["x"] / 1000, self.cs[k]["y"] / 1000) for k in self.enabled() if k != n]
        for _ in range(200):
            x, y, yaw = self.P.sample_cube()
            if all(math.hypot(x - ox, y - oy) >= TM["cube_min_spacing_m"] for ox, oy in others):
                return x, y, yaw
        return x, y, yaw

    def handle(self, r):
        if self.busy:
            return
        if isinstance(r, tuple):
            if r[0] == "run_text":
                self.submit_command(dpg.get_value("cmd_in"), "text")
            elif r[0] == "confirm":
                self.submit_command(r[1], "text")
            elif r[0] == "toggle":
                self.toggle_cube(r[1], r[2])
            elif r[0] == "cmd":
                if self.calibrated() and self.calib["state"] != "running":
                    self.do_command(*r[1:])
            elif r[0] == "feed":
                if self.calibrated() and self.calib["state"] != "running":
                    self.do_feed(*r[1:])
            elif r[0] == "card":
                self.card_action(r[1])
            elif r[0] == "retry":
                self.do_retry(auto=True)
            elif r[0] == "scn":
                self.scn_action(r[1:])
            return
        if r == "random":
            x, y, yaw = self.random_pose_for(self.sel)
            self.set_cube_state(self.sel, x, y, math.degrees(yaw))
        elif r == "centre":
            self.set_cube_state(self.sel, 0.5 * sum(self.bx) / 1000, 0.5 * sum(self.by) / 1000, 0.0)
        elif r == "layout":
            lay = self.R.random_layout(self.enabled(), self.P.rng)
            if lay is None:
                self.tee("[layout] the enabled cubes do not fit with the %.0f mm minimum spacing" % (1000 * TM["cube_min_spacing_m"]))
            else:
                for n, (x, y, yaw) in lay.items():
                    self.set_cube_state(n, x, y, math.degrees(yaw))
        elif r == "reset":
            self.queue_reset()
        elif r == "home":
            self.do_home()
        elif r == "recal":
            if self.calib["state"] != "running":
                self.start_calibration()
        elif r == "pick":
            if self.calibrated() and self.calib["state"] != "running":
                self.do_pick()

    def do_home(self):
        self.set_busy(True)
        self.set_status("Running")
        self.P.phase = "home"
        try:
            self.w.detach_cube()
            self.w.move_gripper(0.0, name="home_open")
            self.w.move_joints(self.w.arm_q(), sd.S["park_q"], name="home")
        finally:
            self.P.phase = "idle"
            self.set_busy(False)
        self.set_status("Ready")
        self.cam_frozen = False
        self.cam_dirty = True

    def after_motion(self):
        self.P.phase = "idle"
        dpg.set_value("k_phase", "idle")
        for n in self.names:                                  # cubes fed / removed by the conveyor tasks
            self.cs[n]["on"] = n in self.w.cubes
        self.cubes_from_world()
        self.sync_cube_widgets()
        self.cam_frozen = True

    def do_pick(self):
        """Pick the selected cube and place it in the zone chosen next to the button (default zone 1)."""
        n = self.sel
        if n not in self.w.cubes:
            self.tee("[pick] %s cube is not in the scene (tick 'in scene')" % self.names[n])
            return
        zone = int(dpg.get_value("cb_zone"))
        self.set_busy(True)
        self.set_status("Running")
        self.last_msg = None
        self.run_i = self.run_n = 1
        self.task_rows = [["place %s (cube %d) in zone %d" % (self.names[n], n, zone), "running", ""]]
        self.refresh_tasks()
        cur = self.state_tuple(n)
        self.k += 1
        self.tee("--- run %d: %s cube x=%.0f y=%.0f mm yaw=%.0f%s -> zone %d ---" % (
            self.k, self.names[n], 1000 * cur[0], 1000 * cur[1], math.degrees(cur[2]), DEG, zone))
        self.step_n, self.run_t0 = 0, time.perf_counter()
        self.t_render = self.t_live_cost = 0.0
        rec = None
        ptask = cmd_mod.Task("place", n, zone=zone, text="Pick & Place")
        self.log_command("Pick & Place: %s to zone %d" % (self.names[n], zone), "button")
        self.slog.add("run_start", text="Pick & Place", source="button", tasks=[self.task_rows[0][0]], tasks_data=[slog_mod.task_to_dict(ptask)])
        try:
            rec = self.R.run_task(ptask, self.k, "Pick & Place button")
        except (sd.UserStop, pb.error):
            self.P.phase = "idle"
            dpg.set_value("k_phase", "idle")
            raise
        except Exception as e:
            self.tee("[run] ERROR %s: %s" % (type(e).__name__, e))
            self.tee(traceback.format_exc().splitlines()[-2][:150])
            try:
                self.w.detach_cube()
            except Exception:
                pass
        dt = time.perf_counter() - self.run_t0
        self.tee("[perf] run %.1fs, %d sim steps (%.0f steps/s), UI %.0f fps, dpg render %.1fs, widget upd %.1fs" % (
            dt, self.step_n, self.step_n / max(dt, 1e-6), self.fps, self.t_render, self.t_live_cost))
        self.after_motion()
        self.show_result(rec)
        self.set_busy(False)
        ok = bool(rec) and rec["outcome"] == "SUCCESS"
        self.task_rows[0][1] = "done" if ok else "failed"
        self.refresh_tasks()
        self.last_msg = (("Done - %s placed in zone %d (%.1f mm error)" % (self.names[n], zone, rec["place_err_mm"]) if ok and rec.get("place_err_mm") not in ("", None)
                          else ("Done - pick and place OK" if ok else "Failed - %s. Open Details > Log to see why." % (rec.get("outcome", "error") if rec else "error"))),
                         GREEN if ok else RED)
        self.slog.add("task", idx=1, text=self.task_rows[0][0], outcome=rec["outcome"] if rec else "ERROR", detail=(rec or {}).get("detail", ""),
                      place_err_mm=(rec or {}).get("place_err_mm"), cycle_s=(rec or {}).get("cycle_s"), action="place")
        self.slog.add("run_done", ok=ok, n_ok=int(ok), n_total=1, dt_s=round(dt, 1))
        self.test_result = rec["outcome"] if rec else "ERROR"

    # ------------------------------------------------------------ commands (text now, voice later)
    def on_cmd_enter(self):
        if self.busy:
            self.ui_req.append(("note", "The arm is busy. Wait for it to finish, or press STOP NOW."))
        else:
            self.req.append(("run_text",))

    def on_stop(self):
        self.cmd_stop = True
        dpg.configure_item("b_stop", enabled=False)
        self.tee("[command] stop requested: the current task finishes, the rest is skipped")

    def intent_context(self):
        b = self.belt
        return intent_mod.Context(dict(self.names), tuple(self.R.zone_numbers), set(self.R.in_scene()),
                                  bool(b and b.running), 100.0 * (b.speed if b else 0.0))

    def start_brain_check(self):
        def work():
            try:
                ok, txt = self.intent.status()
            except Exception as e:
                ok, txt = False, "Brain check failed (%s) - rules only" % type(e).__name__
            self.brain = (txt, GREEN if ok else AMBER)
            self.tee("[brain] " + txt)
            if ok:
                self.intent.warm()                            # load the model now so the first command is fast
        threading.Thread(target=work, daemon=True).start()

    def say(self, text):
        """Speak (if 'Speak replies' is ticked); never blocks."""
        if text:
            tts.speak(text)

    # ------------------------------------------------------------ chat helpers
    def chat_say(self, who, text, role=None):
        if self.chat is not None:
            self.chat.msg(who, text, role)

    def reply(self, text, role=None, speak=True):
        """Robot message in the chat (+ spoken when 'Speak' is on)."""
        self.chat_say("robot", text, role)
        if speak:
            self.say(text)

    @staticmethod
    def task_row(t, names):
        d = t.describe(names)
        return ("Undo: " + d) if t.undo else d

    def qa_snapshot(self):
        """Plain data for sim/qa.py: where every cube is (place words), what is on the belt."""
        w = self.w
        poses = {}
        try:
            for n in list(w.cubes):
                T = w.cube_pose_true(n)
                poses[n] = (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]))
        except pb.error:
            poses = {}
        att = None
        if w.cube_attached is not None:
            att = next((n for n, body in w.cubes.items() if body == w.cube), None)
        bcfg = self.belt.cfg if self.belt is not None else None
        where, xy = {}, {}
        for n in self.names:
            if n not in poses:
                where[n] = None
                continue
            x, y, z = poses[n]
            others = [(k, p[0], p[1], p[2]) for k, p in poses.items() if k != n]
            where[n] = ui_scene.where(x, y, z, self.P.edge, self.P.table_z, self.P.ws, bcfg, others, n == att, self.names)
            xy[n] = (1000 * x, 1000 * y)
        b = self.belt
        belt = {"present": b is not None, "running": bool(b and b.running), "speed_cm_s": 100.0 * (b.speed if b else 0.0),
                "cubes": [n for n in self.names if where.get(n) == "on the belt"]}
        return {"names": dict(self.names), "where": where, "xy_mm": xy, "belt": belt}

    def explain_last(self):
        f = self.last_fail
        if f is None:
            return "Nothing has failed yet." if self.last_cmd_ok is None else "The last command worked, so there is nothing to explain."
        i, t, rec = f["failed"][0]
        e = explain_mod.explain(rec.get("outcome"), rec.get("detail"), self.names.get(t.cube, ""))
        return "Step %d (%s) failed. %s" % (i + 1, t.describe(self.names), e.text())

    def answer_question(self, it, said=""):
        """Questions never move the arm. explain / undo need app state, the rest is sim/qa.py."""
        self.tee("[question] %s" % it.kind)
        if it.kind == "undo":
            self.log_command(said or "undo", "text")
            return self.start_undo()
        text = self.explain_last() if it.kind == "explain" else qa_mod.answer(it, self.qa_snapshot())
        self.reply(text)
        self.slog.add("question", text=said, qkind=it.kind, answer=text)

    def start_undo(self):
        t = self.R.undo_task()
        if t is None:
            return self.reply("There is nothing to undo yet.")
        desc = t.describe(self.names)
        prop = intent_mod.Proposal([t], "1) " + desc, "Undo the last move?", "undo", [], True)
        self.slog.add("understood", text="undo", by="rules", echo=prop.echo, errors=[], say="")
        self.show_proposal(prop, "undo", "text")

    # ------------------------------------------------------------ commands: understand -> plan card (+ ghost) -> run
    def submit_command(self, text, source="text"):
        """Entry point for typed AND spoken commands. Questions ('where is red?', 'why did it fail?', 'undo') are answered first
        and never move the arm. While a plan card waits, a yes / no reply answers it; anything else is a new command.
        Understanding (rules, then the optional local LLM) runs in a worker thread; the result comes back through poll_think().
        Nothing moves until the tasks are queued: after Yes on the plan card, or at once for a typed command the rules fully
        understood when 'Preview' is off (and for commands that move no arm: belt, reset, feed)."""
        text = (text or "").strip()
        if self.pending is not None:
            r = intent_mod.classify_reply(text)
            if r == "yes":
                self.tee("[command/%s] %r -> confirmed" % (source, text))
                self.chat_say("you", "Yes")
                self.confirm_pending()
                return True
            if r == "no":
                self.tee("[command/%s] %r -> cancelled" % (source, text))
                self.chat_say("you", "No")
                self.cancel_pending("OK, cancelled.")
                return False
            it = qa_mod.classify(text, self.names)
            if it is not None and it.kind != "undo":                # a question does not replace the plan
                self.chat_say("you", text)
                dpg.set_value("cmd_in", "")
                self.answer_question(it, text)
                return True
            self.slog.add("cancel", reason="replaced by a new command")
            self.clear_pending()                                  # a new / corrected command replaces the old proposal
        if not text:
            return False
        self.chat_say("you", text)
        dpg.set_value("cmd_in", "")
        self.drop_fail_card()
        it = qa_mod.classify(text, self.names)
        if it is not None:
            self.answer_question(it, text)
            return True
        self.log_command(text, source)
        self.thinking += 1
        ctx = self.intent_context()

        def work():
            try:
                prop = self.intent.understand(text, ctx, from_voice=(source == "voice"))
            except Exception as e:                                # never let a worker bug kill the app
                prop = intent_mod.Proposal(errors=["understanding failed: %s: %s" % (type(e).__name__, e)])
            self.think_q.append((prop, text, source))
        threading.Thread(target=work, daemon=True).start()
        return True

    def poll_think(self):
        while self.think_q:
            prop, text, source = self.think_q.popleft()
            self.thinking = max(0, self.thinking - 1)
            self.tee("[command/%s] %r -> %s [%s]%s%s" % (
                source, text, prop.echo or "-", prop.source, ("  SAY: " + prop.say) if prop.say else "",
                ("  ERRORS: " + "; ".join(prop.errors)) if prop.errors else ""))
            self.slog.add("understood", text=text, by=prop.source, echo=prop.echo, errors=prop.errors, say=prop.say)
            if prop.raw is not None:
                self.tee("[ai] raw %s" % prop.raw)
            if self.thinking > 0:
                continue                                          # a newer command is already being understood
            if not prop.ok:
                if prop.say:
                    self.reply(prop.say)
                errs = prop.errors or ([] if prop.say else ["did not understand '%s'" % text])
                for e in errs:
                    self.chat_say("robot", e[:1].upper() + e[1:] if e[:1].islower() else e, "red")
                if errs and not prop.say and any("understand" in e for e in errs):
                    self.chat_say("robot", "Try 'what can you do?' to see what I know.", "muted")
                if self.test and prop.errors and self.scn is None:
                    self.test_result = "NOPARSE"
                continue
            if self.unsafe(prop.tasks):
                continue
            if prop.needs_confirm or (self.cfg["preview"] and self.calibrated() and ghost_mod.needs_preview(prop.tasks)):
                self.show_proposal(prop, text, source)
                continue
            self.start_run(prop.tasks, text, source)

    def show_proposal(self, prop, text, source):
        """Plan card in the chat (tick boxes, Yes / No) and the ghost arm preview in the 3D window."""
        self.drop_fail_card()
        self.clear_pending()
        prop.question = prop.question or "Here is my plan. Shall I do it?"
        self.pending = (prop, text, source)
        self.tut_event("proposal", actions=[t.action for t in prop.tasks])
        tag = {"ollama": "  [AI guess]", "fuzzy": "  [spelling fix]"}.get(prop.source, "")
        rows = [self.task_row(t, self.names) for t in prop.tasks]
        self.slog.add("proposal", question=prop.question, rows=rows, by=prop.source)
        self.card = self.chat.confirm_card(prop.question + tag, rows)
        self.card_keep = [True] * len(rows)
        self.say(prop.question)
        self.replan = bool(self.cfg["preview"]) and ghost_mod.needs_preview(prop.tasks) and self.calibrated()
        if not self.replan:
            self.chat.set_card_note(self.card, "", "muted")

    def clear_pending(self):
        self.pending = None
        self.click_sel = None
        self.end_ghost()
        if self.card is not None:
            self.chat.drop(self.card["card"])
            self.card = None
        self.card_keep = []
        self.replan = False

    def cancel_pending(self, msg="OK, cancelled."):
        self.slog.add("cancel", reason=msg)
        self.clear_pending()
        self.reply(msg)

    def confirm_pending(self, auto=False):
        prop, text, source = self.pending
        keep = list(self.card_keep) if len(self.card_keep) == len(prop.tasks) else [True] * len(prop.tasks)
        tasks = [t for t, k in zip(prop.tasks, keep) if k]
        if not tasks:
            return self.cancel_pending("Every step was unticked, so I did nothing.")
        if len(tasks) != len(prop.tasks):                          # the user removed steps: same checks as for a new command
            res = cmd_mod.finalize(list(tasks), self.names, tuple(self.R.zone_numbers), set(self.R.in_scene()))
            if res.errors:
                for e in res.errors:
                    self.chat_say("robot", "That plan does not work without the removed step: " + e, "red")
                return
            tasks = res.tasks
        keep_sel = self.click_sel
        self.slog.add("confirm", kept=len(tasks), total=len(prop.tasks), auto=auto)
        self.clear_pending()
        self.click_sel = keep_sel
        self.tut_event("confirmed")
        self.reply("OK, running %d step%s." % (len(tasks), "" if len(tasks) == 1 else "s"), speak=False)
        self.start_run(tasks, text, source)

    def start_run(self, tasks, text, source):
        self.queue_tasks(tasks, text, source)

    def queue_tasks(self, tasks, text, source):
        if self.busy or not self.calibrated() or self.calib["state"] == "running":
            self.chat_say("robot", "I cannot start yet: wait for the arm to finish, or for the calibration.", "amber")
            return False
        if source != "auto" and self.unsafe(tasks):                  # last gate: the cubes may have moved since the plan card
            return False
        if source != "click":
            self.click_sel = None
        self.task_rows = [[t.describe(self.names), "queued", ""] for t in tasks]
        self.run_card = None if source == "auto" else self.chat.run_card()
        self.refresh_tasks()
        self.req.append(("cmd", tasks, text, source))
        return True

    # ------------------------------------------------------------ ghost preview
    def run_preview(self):
        """Plan the ghost motion for the plan card (main thread; IK calls keep the window alive through pump())."""
        self.replan = False
        if self.pending is None or self.card is None or self.busy:
            return
        token, prop = self.pending, self.pending[0]
        keep = self.card_keep if len(self.card_keep) == len(prop.tasks) else [True] * len(prop.tasks)
        tasks = [t for t, k in zip(prop.tasks, keep) if k]
        nums = [i + 1 for i, k in enumerate(keep) if k]
        self.end_ghost()
        self.chat.set_card_note(self.card, "Checking the motion ...", "muted")
        self.preview_busy = True
        t0 = time.perf_counter()
        pv = None
        try:
            pv = ghost_mod.plan_preview(self.R, tasks, pump=self.pump, numbers=nums)
        except (sd.UserStop, pb.error):
            raise
        except Exception as e:                                       # noqa: BLE001  (the preview must never block the real run)
            self.tee("[preview] failed %s: %s" % (type(e).__name__, e))
        finally:
            self.preview_busy = False
        if self.pending is not token or self.card is None:           # answered / replaced while planning
            return
        self.tee("[preview] planned in %.1f s: %s" % (time.perf_counter() - t0, "ok" if pv is not None and pv.ok else "no motion"))
        lines = []
        if pv is not None and pv.ok:
            self.pv = pv
            self.ghost = ghost_mod.GhostArm(self.w)
            self.ghost_t0 = time.perf_counter()
            lines.append("Ghost preview: watch the see-through arm in the 3D window (blue path on the map).")
        else:
            lines.append("No motion preview for this plan.")
        if pv is not None:
            lines += pv.warnings + pv.notes
        if pv is not None and pv.warnings and dpg.does_item_exist(self.card["yes"]):
            dpg.configure_item(self.card["yes"], label="Yes, try anyway  (Y)")           # a warned plan gets no silent confidence
        self.chat.set_card_note(self.card, "\n".join(lines), "amber" if (pv is not None and pv.warnings) or pv is None else "muted")

    def update_ghost(self, now):
        if self.ghost is None or self.pv is None or self.busy or now - self.t_ghost < 0.03:
            return
        self.t_ghost = now
        out = self.pv.pose_at((now - self.ghost_t0) * max(0.25, self.w.speed))
        if out is None:
            return
        q, g, xy = out
        try:
            self.ghost.set(q, g)
        except pb.error:
            self.ghost = None
            return
        if self.painter is not None:
            self.painter.paint_hint({"marks": self.pv.marks, "tcp": xy})

    def end_ghost(self):
        """Remove the ghost arm and the path hint (Yes / No / new command / STOP NOW)."""
        if self.ghost is not None:
            self.ghost.remove()
        self.ghost, self.pv = None, None
        if getattr(self, "painter", None) is not None:
            self.painter.paint_hint(None)

    # ------------------------------------------------------------ failure card (Retry / Skip / Reset cube)
    def drop_fail_card(self):
        if self.refuse_c is not None:
            self.chat.drop(self.refuse_c["card"])
            self.refuse_c = None
            self.painter.paint_refused(None)
        if self.fail is not None:
            self.chat.drop(self.fail["card"])
            self.fail = None

    def card_action(self, a):
        if a in ("yes", "no"):
            if self.pending is not None:
                self.submit_command(a, "text")
        elif a == "retry":
            self.do_retry()
        elif a == "resetall":
            self.drop_fail_card()
            self.chat_say("you", "Reset all cubes")
            self.queue_reset()
        elif a == "skip":
            if self.fail is not None:
                self.drop_fail_card()
                self.chat_say("you", "Skip")
                self.reply("OK, skipped. Nothing else was changed.", speak=False)
        elif a == "resetcube":
            f = self.last_fail
            if self.fail is not None and f:
                cubes = sorted({t.cube for _, t, _ in f["failed"] if t.cube})
                self.drop_fail_card()
                self.chat_say("you", "Reset cube")
                if cubes:
                    self.queue_reset(cubes)

    def do_retry(self, auto=False):
        f = self.last_fail
        if not f or not f["retry"]:
            return
        self.drop_fail_card()
        if not auto:
            self.chat_say("you", "Retry")
        self.reply("Looking again and re-planning %d step%s ..." % (len(f["retry"]), "" if len(f["retry"]) == 1 else "s"), speak=False)
        self.queue_tasks(f["retry"], f["text"], "retry")

    def finish_command(self, tasks, recs, text, source, ok, n_ok, dt):
        """Chat summary of a command + failure card (or one automatic retry)."""
        stopped = self.cmd_stop
        self.dry_summary()
        if self.click_sel is not None:
            self.click_sel, self.cam_dirty = None, True
        failed = [(i, tasks[i], r) for i, r in enumerate(recs) if r.get("outcome") not in ("SUCCESS", "SKIPPED")]
        if ok:
            self.last_fail, self.last_cmd_ok = None, True
            if source != "auto":
                self.reply("Done. %d of %d step%s worked (%.1f s)." % (n_ok, len(tasks), "" if len(tasks) == 1 else "s", dt), "green", speak=False)
            return
        self.last_cmd_ok = False
        if stopped and not failed:
            self.reply("Stopped after the current step. %d of %d done." % (n_ok, len(tasks)), "amber", speak=False)
            return
        remaining = [t for j, t in enumerate(tasks) if j >= len(recs) or recs[j].get("outcome") != "SUCCESS"]
        if not failed:                                               # nothing to explain (e.g. an exception ended the run)
            self.reply("The command ended early. %d of %d done. See Details > Log." % (n_ok, len(tasks)), "red", speak=False)
            return
        self.last_fail = {"failed": failed, "retry": remaining, "text": text, "source": source}
        i, t, rec = failed[0]
        e = explain_mod.explain(rec.get("outcome"), rec.get("detail"), self.names.get(t.cube, ""))
        if self.cfg["auto_retry"] and source not in ("retry", "auto") and e.retry_helps and not stopped:
            self.reply("Step %d failed. %s Trying once more by myself." % (i + 1, e.summary), "amber", speak=False)
            self.req.append(("retry",))
            return
        extra = len(failed) - 1
        head = "Step %d failed: %s" % (i + 1, t.describe(self.names))
        body = e.text() + (("  (%d more step%s also failed.)" % (extra, "" if extra == 1 else "s")) if extra else "")
        self.fail = self.chat.fail_card(head, body, can_reset=any(tt.cube for _, tt, _ in failed))
        self.say("Step %d failed. %s" % (i + 1, e.summary))

    # ------------------------------------------------------------ voice (push-to-talk)
    def _cfg(self, tag, **kw):
        """configure_item only when something changed (skips redundant dpg calls: fps)."""
        key = tuple(sorted(kw.items()))
        if self._ui_cache.get(("c", tag, tuple(sorted(kw)))) != key:
            self._ui_cache[("c", tag, tuple(sorted(kw)))] = key
            dpg.configure_item(tag, **kw)

    def _val(self, tag, v):
        k = ("v", tag)
        if self._ui_cache.get(k) != v:
            self._ui_cache[k] = v
            dpg.set_value(tag, v)

    def mic_can_record(self):
        v = self.voice
        return v.mic_ok and v.ready and not self.busy and self.calibrated() and self.calib["state"] != "running"

    def mic_press(self, src):
        if self.voice_state != "idle" or not self.mic_can_record() or self.tour.active:
            return
        if src == "key" and (dpg.is_item_active("cmd_in") or dpg.is_item_focused("cmd_in")):
            return                                         # typing a space in the text box
        if self.voice.start_recording():
            self.voice_state, self.mic_src = "listening", src
            beep.beep("start")
            self.tee("[voice] listening (%s) ..." % src)

    def mic_release(self, src):
        if self.voice_state != "listening" or src != self.mic_src:
            return
        self.finish_recording(self.voice.stop_recording())

    def finish_recording(self, audio):
        """audio (float32 mono 16 kHz) -> worker-thread transcription; the result comes back through self.voice_q."""
        beep.beep("end")
        if len(audio) < 0.3 * 16000:
            self.voice_state = "idle"
            self.voice_heard = "Too short - hold the button while you speak"
            return
        self.voice_state = "transcribing"
        self.voice.transcribe_async(audio, lambda text, info, err: self.voice_q.append((text, info, err)))

    def poll_voice(self):
        while self.voice_q:
            text, info, err = self.voice_q.popleft()
            self.voice_state = "idle"
            if err:
                self.voice_heard = "Voice error: %s" % err[:80]
                continue
            if not text:
                self.voice_heard = "Heard: (nothing recognised)"
                self.tee("[voice] heard nothing")
                continue
            self.voice_heard = 'Heard: "%s"   (%.2f s, %s)' % (text, info.get("seconds", 0.0), self.voice.device.split()[0])
            self.tee("[voice] heard %r (%.2f s for %.1f s audio, %s)" % (text, info.get("seconds", 0), info.get("audio_s", 0),
                                                                     info.get("device", "")))
            self.submit_command(text, source="voice")         # voice ALWAYS goes through "Did you mean ...?" (or answers it)

    def update_voice_ui(self):
        v = self.voice
        listening = self.voice_state == "listening"
        if listening and v.timed_out:
            self.mic_release(self.mic_src)
            listening = False
        ok = self.mic_can_record() or listening
        self._cfg("b_mic", enabled=ok)
        if not v.mic_ok:
            tip = v.mic_error or "no microphone"
        elif v.status == "error":
            tip = "Voice model failed: " + v.error
        elif not v.ready:
            tip = "Voice model is loading ..."
        elif self.busy:
            tip = "Disabled while a task is running"
        elif not self.calibrated():
            tip = "Disabled until calibration is done"
        else:
            tip = "Hold, speak, release (or hold SPACE). Offline faster-whisper; the app asks Did you mean ... and acts after yes."
        self._val("mic_tip", tip)
        self._cfg("b_mic", label="🎤 Release to send" if listening else MIC_IDLE)
        if listening:
            txt, col = "Listening...  %.1f / %.0f s" % (v.rec_seconds(), MAX_RECORD_S), AMBER
        elif self.voice_state == "transcribing":
            txt, col = "Transcribing...", ACCENT
        elif not v.mic_ok:
            txt, col = "Voice: no microphone", RED
        else:
            txt, col = v.status_text(), (GREEN if v.ready else (RED if v.status == "error" else MUTED))
        self._cfg("v_level", overlay=txt)
        self._val("v_level", float(v.level) if listening else 0.0)
        self._val("v_heard", self.voice_heard)
        self._val("brain_line", self.brain[0] or "Brain: checking ...")
        self._cfg("v_heard", show=bool(self.voice_heard))

    def show_parse(self, res):
        """Parser errors go to the chat (the echo is on the plan / run card)."""
        for e in res.errors:
            self.chat_say("robot", e, "red")

    def refresh_tasks(self):
        if self.chat is not None and self.run_card is not None:
            self.chat.update_run(self.run_card, self.task_rows)

    def do_command(self, tasks, text, source="text"):
        self.n_cmds += 1
        self.tut_event("run_started", actions=[t.action for t in tasks])
        self.set_busy(True)
        self.set_status("Running")
        self.last_msg = None
        self.run_i, self.run_n = 0, len(tasks)
        self.cmd_stop = False
        self.last_fail = None
        dpg.configure_item("b_stop", enabled=True)
        self.step_n, self.run_t0 = 0, time.perf_counter()
        if source in ("auto", "retry"):                          # no typed command behind these two: give the story its own entry
            self.log_command(("Auto-catch / auto-feed: " if source == "auto" else "Retry: ") + (text or tasks[0].describe(self.names)), source)
        self.slog.add("run_start", text=text, source=source, tasks=[r[0] for r in self.task_rows], tasks_data=[slog_mod.task_to_dict(t) for t in tasks])

        def on_status(i, state, rec):
            if 1 <= i <= len(self.task_rows):
                row = self.task_rows[i - 1]
                row[1] = state
                if rec and rec.get("place_err_mm", "") != "":
                    row[2] = "%.1f" % rec["place_err_mm"]
                elif rec and rec.get("detail"):
                    row[2] = "-"
                if state == "queued":
                    pass
                self.refresh_tasks()
            if state in ("done", "failed", "skipped"):
                rr = rec or {}
                self.slog.add("task", idx=i, text=self.task_rows[i - 1][0] if 1 <= i <= len(self.task_rows) else "",
                              outcome=rr.get("outcome", "SKIPPED"), detail=rr.get("detail", ""), place_err_mm=rr.get("place_err_mm"),
                              cycle_s=rr.get("cycle_s"), action=rr.get("action", tasks[i - 1].action if 1 <= i <= len(tasks) else ""))
            if rec is not None and state in ("done", "failed"):
                self.show_result(rec)
            if state in ("done", "failed") and 1 <= i <= len(tasks):
                self.tut_event("task_done", action=tasks[i - 1].action, ok=(state == "done"))
            if state == "running":
                self.run_i = i
                self.tee("--- task %d/%d: %s ---" % (i, len(tasks), self.task_rows[i - 1][0]))
        recs = []
        try:
            recs = self.R.execute(tasks, text, on_status=on_status, should_stop=lambda: self.cmd_stop)
        except (sd.UserStop, pb.error):
            self.P.phase = "idle"
            dpg.set_value("k_phase", "idle")
            raise
        except Exception as e:
            self.tee("[command] ERROR %s: %s" % (type(e).__name__, e))
            self.tee(traceback.format_exc().splitlines()[-2][:150])
            self.slog.add("error", text="%s: %s" % (type(e).__name__, e))
            try:
                self.w.detach_cube()
            except Exception:
                pass
        for j in range(len(recs), len(self.task_rows)):        # tasks never reached (stopped)
            if self.task_rows[j][1] in ("queued", "running"):
                self.task_rows[j][1] = "skipped"
        self.refresh_tasks()
        self.after_motion()
        if any(t.action == "reset" for t in tasks):
            self.cam_frozen = False
            self.cam_dirty = True
        ok = bool(recs) and all(r.get("outcome") == "SUCCESS" for r in recs) and len(recs) == len(tasks)
        n_ok = sum(r.get("outcome") == "SUCCESS" for r in recs)
        dt_cmd = time.perf_counter() - self.run_t0
        self.last_msg = (("Done - %d of %d steps OK (%.1f s)" % (n_ok, len(tasks), dt_cmd)) if ok else
                         ("Stopped after the current step - %d of %d done" % (n_ok, len(tasks)) if self.cmd_stop else
                          "Failed - %d of %d steps done. The chat says why." % (n_ok, len(tasks))), GREEN if ok else (AMBER if self.cmd_stop else RED))
        self.sync_belt_cfg()
        self.tee("[command] done: %d/%d tasks SUCCESS (%.1f s)" % (
            sum(r.get("outcome") == "SUCCESS" for r in recs), len(tasks), time.perf_counter() - self.run_t0))
        self.run_card = None
        self.slog.add("run_done", ok=ok, n_ok=n_ok, n_total=len(tasks), dt_s=round(dt_cmd, 1))
        self.tut_event("run_done", ok=ok)
        self.finish_command(tasks, recs, text, source, ok, n_ok, dt_cmd)
        self.set_busy(False)
        self.set_status("Done" if ok else "Failed")
        self.test_result = "SUCCESS" if ok else "FAIL"

    def show_result(self, rec, history_only=False):
        if rec is None:
            self.set_status("Failed")
            dpg.set_value("r_outcome", "ERROR")
            dpg.configure_item("r_outcome", color=RED)
            return
        oc = rec["outcome"]
        ok = oc == "SUCCESS"
        dpg.set_value("r_outcome", oc)
        dpg.configure_item("r_outcome", color=self.tok(GREEN if ok else RED))
        dpg.set_value("r_true", "x %.0f  y %.0f mm   yaw %.1f%s" % (1000 * rec["true_x"], 1000 * rec["true_y"],
                                                                  rec["true_yaw_deg"], DEG))
        if rec["est_x"] != "":
            dpg.set_value("r_est", "x %.0f  y %.0f mm   yaw %.1f%s" % (1000 * rec["est_x"], 1000 * rec["est_y"],
                                                                      rec["est_yaw_deg"], DEG))
            dpg.set_value("r_err", "%.1f mm / %.2f%s" % (rec["pos_err_mm"], abs(rec["yaw_err_deg"]), DEG))
        else:
            dpg.set_value("r_est", "-")
            dpg.set_value("r_err", "-")
        if rec.get("chosen_id"):
            dpg.set_value("r_grasp", "%s  yaw %.0f%s  (rank %s, %s feasible)" % (
                rec["chosen_id"], rec["chosen_yaw_deg"], DEG, rec["chosen_rank"], rec["feasible"]))
        else:
            dpg.set_value("r_grasp", "-")
        dpg.set_value("r_place", ("%.1f mm" % rec["place_err_mm"]) if rec["place_err_mm"] != "" else "-")
        if rec.get("detail"):
            dpg.set_value("r_grasp", rec["detail"][:70])
        if rec.get("belt_v_est_mm_s") is not None:
            dpg.set_value("belt_info", "Belt: v_est %.1f +- %.1f (true %.1f) mm/s | %d/%d frames | contact %s mm | grasp %s mm" % (
                rec["belt_v_est_mm_s"], rec["belt_sigma_v_mm_s"], rec["belt_v_true_mm_s"], rec["belt_frames_used"],
                rec["belt_frames"], ("%.1f" % rec["belt_track_err_mm"]) if rec.get("belt_track_err_mm") not in (None, "") else "-",
                ("%.1f" % rec["grasp_offset_mm"]) if rec.get("grasp_offset_mm") not in (None, "") else "-"))
        self.hist.insert(0, rec)
        dpg.set_value("lr_outcome", oc)
        dpg.configure_item("lr_outcome", color=self.tok(GREEN if ok else RED))
        parts = []
        if rec.get("task_text"):
            parts.append(rec["task_text"])
        if rec["place_err_mm"] != "":
            parts.append("Place error %.1f mm" % rec["place_err_mm"])
        if rec["est_x"] != "":
            parts.append("Pose error %.1f mm / %.1f%s" % (rec["pos_err_mm"], abs(rec["yaw_err_deg"]), DEG))
        if rec.get("detail"):
            parts.append(rec["detail"][:90])
        dpg.set_value("lr_text", "\n".join(parts) or "-")
        if not self.busy:
            self.set_status("Done" if ok else "Failed")

    # ------------------------------------------------------------ screenshots (test hook)
    def take_shots(self, name):
        os.makedirs(self.shots, exist_ok=True)
        for _ in range(3):
            dpg.render_dearpygui_frame()
        dpg.output_frame_buffer(file=os.path.join(self.shots, name + "_dpg.png"))
        for _ in range(3):
            dpg.render_dearpygui_frame()
            time.sleep(0.03)
        try:
            wd, ht, view, proj = self.w.p.getDebugVisualizerCamera()[:4]
            img = self.w.p.getCameraImage(wd, ht, view, proj, renderer=pb.ER_BULLET_HARDWARE_OPENGL, shadow=1)[2]
            rgb = np.asarray(img, np.uint8).reshape(ht, wd, 4)[:, :, :3]
            cv2.imwrite(os.path.join(self.shots, name + "_3d.png"), rgb[:, :, ::-1])
        except Exception as e:
            self.tee("[shot] 3d failed %s" % e)
        try:
            if os.environ.get("XARM_APP_TEST_VOICE") or os.environ.get("XARM_APP_NO_SCREEN"):
                raise RuntimeError("full-desktop capture disabled for the voice test (dpg + 3d only)")
            from PIL import ImageGrab
            hws = _pb_hwnds()                                    # only the 3D window (raised for a moment): debug lines / labels
            if not hws:                                          # are not in getCameraImage, so this is how the hints are seen
                raise RuntimeError("no 3D window")
            u = ctypes.windll.user32
            u.SetWindowPos(hws[0], -1, 0, 0, 0, 0, 0x0001 | 0x0002 | 0x0010)     # HWND_TOPMOST, no move / size / activate
            for _ in range(4):
                self.pump(force=True)
                time.sleep(0.08)
            rc = wintypes.RECT()
            u.GetWindowRect(hws[0], ctypes.byref(rc))
            ImageGrab.grab(bbox=(rc.left, rc.top, rc.right, rc.bottom), all_screens=True).save(os.path.join(self.shots, name + "_pbwin.png"))
            u.SetWindowPos(hws[0], -2, 0, 0, 0, 0, 0x0001 | 0x0002 | 0x0010)     # back to non-topmost
        except Exception as e:
            self.tee("[shot] screen failed %s" % e)
        try:
            u = ctypes.windll.user32
            rc = wintypes.RECT()
            hw = []

            @ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
            def cb(h, _):
                pid = wintypes.DWORD()
                u.GetWindowThreadProcessId(h, ctypes.byref(pid))
                if pid.value == os.getpid() and u.IsWindowVisible(h):
                    u.GetWindowRect(h, ctypes.byref(rc))
                    n = u.GetWindowTextLengthW(h)
                    bf = ctypes.create_unicode_buffer(n + 1)
                    u.GetWindowTextW(h, bf, n + 1)
                    hw.append("%s %d,%d,%d,%d" % (bf.value[:12], rc.left, rc.top, rc.right, rc.bottom))
                return True
            u.EnumWindows(cb, 0)
            self.tee("[diag] windows %s | dpg vp %dx%d | dpi_aware=%s" % (
                hw, dpg.get_viewport_client_width(), dpg.get_viewport_client_height(), u.IsProcessDPIAware()))
        except Exception as e:
            self.tee("[diag] %s" % e)
        self.tee("[shot] saved " + name)

    def test_tick(self, now):
        s = self.test_stage
        if not self._shot_start and now - self.t_start > 3.0:
            self._shot_start = True
            self.take_shots("00_startup")
            if not os.environ.get("XARM_APP_KEEP_HEALTH"):
                self.on_health_close()
        if s == 0 and self.calib["state"] == "running" and not self.shot0 and now - self.t_start > 12:
            self.shot0 = True
            self.take_shots("00_calibrating")
        if self.pending is not None and not self._shot_pending:
            self._shot_pending = True
            self.take_shots("02_confirm")
            if self.autoconfirm:
                self.tee("[test] XARM_APP_AUTOCONFIRM: confirming")
                self.confirm_pending(auto=True)
        if os.environ.get("XARM_APP_SCENARIO"):
            return self.scenario_tick(now)
        cmd_text = os.environ.get("XARM_APP_COMMAND") or (os.environ.get("XARM_APP_TEST_VOICE") and "voice")
        if s == 0:
            if self.calibrated() and self.calib["state"] != "running" and not self.busy:
                self.test_t, self.test_stage = now, 1
                if cmd_text:
                    nums = [int(v) for v in os.environ.get("XARM_APP_CUBES", "1,2,3").split(",")]
                    for n in self.names:
                        if (n in nums) != self.cs[n]["on"]:
                            self.req.append(("toggle", n, n in nums))
                    if os.environ.get("XARM_APP_BELT_IDLE") and self.belt is not None:      # test hook: belt running + a fed cube riding it (idle animation)
                        self.belt.set_speed(float(os.environ["XARM_APP_BELT_IDLE"]) / 100.0)
                        self.belt.running = True
                        self.req.append(("feed", 1, False, 2))
                    lay = os.environ.get("XARM_APP_LAYOUT")
                    if lay:
                        for n, t in zip(nums, lay.split(";")):
                            x, y, yw = (float(v) for v in t.split(","))
                            self.set_cube_state(n, x, y, yw)
                    else:
                        self.req.append("layout")
                else:
                    self.set_sliders(0.38, 0.05, 25.0)
        elif s == 1 and now - self.test_t > (9.0 if os.environ.get("XARM_APP_BELT_IDLE") else 4.0) and not self.busy:
            self.tee("[perf] idle: UI %.0f fps, camera refresh %.0f ms per frame (4 Hz)" % (self.fps, self.cam_ms))
            self.take_shots("01_idle")
            self.test_stage = 2
            if os.environ.get("XARM_APP_TEST_VOICE"):
                self.test_stage = 5
            elif cmd_text:
                dpg.set_value("cmd_in", cmd_text)
                self.submit_command(cmd_text, "text")
            else:
                self.req.append("pick")
        elif s == 5 and self.voice.ready:
            # voice test hook: feed the wav as if it was spoken (no microphone needed)
            v = self.voice
            self.voice_state, self.mic_src = "listening", "test"
            v.recording, v.t_rec0, v.level = True, now - 2.4, 0.55
            self.test_t, self.test_stage = now, 6
        elif s == 6 and now - self.test_t > 0.6:
            v = self.voice
            self.take_shots("v1_listening")
            v.recording, v.level = False, 0.0
            audio = read_wav_16k(os.environ["XARM_APP_TEST_VOICE"])
            self.tee("[test] feeding %s (%.1f s) as spoken audio" % (os.environ["XARM_APP_TEST_VOICE"], len(audio) / 16000))
            self.finish_recording(audio)
            self.test_t, self.test_stage = now, 7
        elif s == 7 and self.voice_heard and self.voice_state == "idle":
            self.take_shots("v2_heard")
            self.test_stage = 2
        elif s == 2 and self.test_result is not None:
            self.test_t, self.test_stage = now, 3
        elif s == 3 and now - self.test_t > 1.0:
            self.take_shots("03_after_place")
            if os.environ.get("XARM_APP_DETAILS"):                 # test hook: Details open shot + report
                self.ui_req.append(("details",))
                for _ in range(40):
                    self.pump(force=True)
                    time.sleep(0.02)
                self.take_shots("04_details")
            if os.environ.get("XARM_APP_REPORT"):
                self.report_worker()
                self.tee("[test] report: %s" % self.report_msg)
            self.test_stage = 4

    # ------------------------------------------------------------ hardware prep (phase 7): realism, robustness, backends
    def on_realism(self, sender, app_data, user_data):
        self.ui_req.append(("realism", user_data, float(app_data)))

    def on_rl_reset(self):
        self.ui_req.append(("rl_reset",))

    def on_rl_open(self):
        self.ui_req.append(("rl_open",))

    def on_rl_close(self, *a):
        dpg.configure_item("rl_win", show=False)

    def on_chip_hw(self):
        self.ui_req.append(("hw_chip",))

    def on_backend_cam(self, sender, app_data):
        kind = next((k for k, v in bk_mod.CAMERA_LABELS.items() if v == app_data), "sim")
        self.ui_req.append(("cam_backend", kind))

    def on_backend_robot(self, sender, app_data):
        kind = next((k for k, v in bk_mod.ROBOT_LABELS.items() if v == app_data), "sim")
        self.ui_req.append(("robot_backend", kind))

    def on_rb_run(self):
        self.ui_req.append(("rb_run",))

    def on_rb_cancel(self):
        self.rb["cancel"] = True

    def on_dry_log(self):
        d = self.bk.log_dir
        os.makedirs(d, exist_ok=True)
        if self.test:
            self.tee("[test] would open %s" % d)
            return
        try:
            os.startfile(d)                                     # noqa: S606  Windows Explorer on the log folder
        except OSError as e:
            self.chat_say("robot", "Could not open the log folder: %s" % e, "amber")

    def hw_idle(self):
        """No webcam probe running (scenario helper)."""
        return self.bk_probe is None and not self.bk_q

    def set_realism(self, upd, widgets=False):
        """Change the camera realism (image effects only, calibration untouched) and remember it."""
        r = dict(self.cfg["realism"])
        r.update(upd)
        r = realism_mod.clean(r)
        self.cfg["realism"] = r
        realism_mod.apply(self.P.cam, r)
        for k, v in r.items():
            dpg.set_value("sl_rl_" + k, v)
        dpg.set_value("rl_state", realism_mod.describe(r))
        self.cam_frozen, self.cam_dirty = False, True
        self.save_cfg()
        self.tee("[realism] %s" % realism_mod.describe(r))

    def sync_hw_widgets(self):
        dpg.set_value("cb_camera", bk_mod.CAMERA_LABELS[self.bk.camera_kind])
        dpg.set_value("cb_robot", bk_mod.ROBOT_LABELS[self.bk.robot_kind])

    def hw_say(self, msg, ok=True):
        self.chat_say("robot", msg, "green" if ok else "amber")
        self.last_msg = (msg, GREEN if ok else AMBER)
        self.tee("[backend] " + msg)

    def apply_saved_backends(self):
        b = self.cfg["backends"]
        if b["robot"] != "sim":
            self.set_robot_backend(b["robot"], quiet=True)
        if b["camera"] != "sim":
            self.set_camera_backend(b["camera"], quiet=True)

    def set_robot_backend(self, kind, quiet=False):
        if self.busy:
            self.chat_say("robot", "The arm is busy. Change the robot when it has stopped.", "amber")
            self.sync_hw_widgets()
            return
        ok, msg = self.bk.select_robot(kind)
        self.dry_mark = getattr(self.bk.robot, "count", 0)
        self.cfg["backends"]["robot"] = self.bk.robot_kind
        self.save_cfg()
        self.slog.add("backend", what="robot", to=self.bk.robot_kind)
        if dpg.does_item_exist("cb_robot"):
            self.sync_hw_widgets()
        if not quiet or self.bk.dry_run:
            self.hw_say(msg, ok)

    def set_camera_backend(self, kind, quiet=False):
        if kind == "sim":
            ok, msg = self.bk.select_camera("sim")
            self.after_camera_backend(ok, msg, quiet)
            return
        if self.bk_probe is not None:
            return
        idx = self.bk.webcam_index
        self.bk_probe = threading.Thread(target=self._probe_webcam, args=(idx,), daemon=True)
        self.bk_probe.start()

    def _probe_webcam(self, idx):
        cam = bk_mod.WebcamCamera(idx)
        ok, msg = cam.start()
        self.bk_q.append((cam, ok, msg))

    def after_camera_backend(self, ok, msg, quiet=False):
        self.cfg["backends"]["camera"] = self.bk.camera_kind
        self.save_cfg()
        self.slog.add("backend", what="camera", to=self.bk.camera_kind)
        self.webcam_miss, self.cam_frozen, self.cam_dirty = 0, False, True
        self.webcam_tags = ""
        if dpg.does_item_exist("cb_camera"):
            self.sync_hw_widgets()
        if not quiet or not ok or self.bk.camera_kind != "sim":
            self.hw_say(msg, ok)

    def webcam_tick(self, now):
        """Webcam mode, idle: live picture + AprilTag outlines in the camera panel (no pose, no picks)."""
        if now - self.t_webcam < 0.15:
            return
        self.t_webcam = now
        frame = self.bk.camera.grab()
        if frame is None:
            self.webcam_miss += 1
            if self.webcam_miss > 40:
                ok, msg = self.bk.select_camera("sim")
                self.after_camera_backend(False, "The webcam stopped sending pictures. Back on the simulated camera.", False)
            return
        self.webcam_miss = 0
        dets = {}
        try:
            dets = self.P.detect(frame)
        except Exception:                                           # noqa: BLE001  a bad frame never breaks the app
            pass
        out = frame.copy()
        for tid, c in dets.items():
            cv2.polylines(out, [c.astype(np.int32).reshape(-1, 1, 2)], True, (90, 255, 140), 3)
            cv2.putText(out, "id%d" % tid, (int(c[0, 0]), int(c[0, 1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (90, 255, 140), 3)
        self.webcam_tags = ("tags seen: " + ", ".join(str(t) for t in sorted(dets))) if dets else "no tag in view"
        self.set_cam(out)

    def update_hw(self, now):
        """Backend probe results, camera title, Details > Backends text, robustness widgets (cheap, cached)."""
        while self.bk_q:
            cam, ok, msg = self.bk_q.popleft()
            self.bk_probe = None
            ok, msg = self.bk.adopt_camera(cam, ok, msg)
            self.after_camera_backend(ok, msg)
        if not dpg.does_item_exist("hw_status"):
            return
        cam_k = self.bk.camera_kind
        r = self.cfg["realism"]
        if cam_k == "webcam":
            title = "CAMERA (WEBCAM, TAGS ONLY) - %s" % (self.webcam_tags or "starting ...")
        elif realism_mod.is_default(r):
            title = "CAMERA (SIMULATED) - CLICK A CUBE"
        else:
            title = "CAMERA (SIMULATED, %s) - CLICK A CUBE" % realism_mod.describe(r).upper()
        self._val("t_cam_title", title)
        parts = ["Camera: %s." % ("webcam, tags only" if cam_k == "webcam" else "simulated"),
                 ("Robot: DRY-RUN, log only." if self.bk.dry_run else "Robot: simulated.")]
        self._val("hw_status", "  ".join(parts))
        if self.bk.dry_run:
            rb = self.bk.robot
            self._val("hw_last", "%d commands logged\n" % rb.count + "\n".join(list(rb.last_lines)[-3:]))
        else:
            self._val("hw_last", "")
        self.update_rb(now)

    def dry_summary(self):
        if not self.bk.dry_run:
            return
        rb = self.bk.robot
        n = rb.count - self.dry_mark
        self.dry_mark = rb.count
        if n > 0:
            self.chat_say("robot", "Dry-run: %d command%s logged, 0 sent. File: %s" % (
                n, "" if n == 1 else "s", os.path.relpath(rb.log_path, ROOT).replace("\\", "/") if rb.log_path.startswith(ROOT) else rb.log_path), "amber")

    # ---- robustness check
    def rb_start(self):
        rb = self.rb
        if rb["state"] == "running":
            return
        if self.calib_d is None or not self.calibrated():
            self.chat_say("robot", "The camera is not calibrated yet. Wait for the green Calibrated chip, then run the check.", "amber")
            return
        if self.busy:
            self.chat_say("robot", "The arm is busy. Run the check when it has stopped.", "amber")
            return
        n = int(dpg.get_value("in_rb_n"))
        rb.update(state="running", msg="Starting ...", rows=[], cancel=False, progress=(0, len(realism_mod.LEVELS), 0, n, ""), ui_rows=-1)
        self.chat_say("robot", "Robustness check started: %d picks at each of %d camera levels, in a hidden simulation. About %d s." % (
            n, len(realism_mod.LEVELS), int(6 * n * len(realism_mod.LEVELS))), "amber")
        self.slog.add("robustness_start", n=n)
        self.rb_thread = threading.Thread(target=self.rb_worker, args=(n,), daemon=True)
        self.rb_thread.start()

    def rb_worker(self, n):
        rb, close = self.rb, None
        try:
            attempt, close = rb_mod.make_attempt(self.args, self.calib_d)

            def prog(li, nl, i, nn, label):
                rb["progress"] = (li, nl, i, nn, label)

            rb["rows"] = rb_mod.run(attempt, realism_mod.LEVELS, n=n, progress=prog, cancel=lambda: rb["cancel"] or self.cancel)
            rb["state"] = "cancelled" if rb["cancel"] else "done"
        except Exception as e:                                       # noqa: BLE001
            rb["state"], rb["msg"] = "error", "%s: %s" % (type(e).__name__, e)
        finally:
            if close is not None:
                close()

    def update_rb(self, now):
        rb = self.rb
        st = rb["state"]
        running = st == "running"
        self._cfg("b_rb_run", enabled=not running and not self.busy)
        self._cfg("b_rb_cancel", show=running)
        if running:
            li, nl, i, nn, label = rb["progress"]
            self._val("rb_msg", "Level %d of %d (%s), pick %d of %d ..." % (li + 1, nl, label, i + 1, nn))
        rows = rb["rows"]
        sig = (st, len(rows), sum(r["n"] for r in rows))
        if sig != self._ui_cache.get("rb_sig"):
            self._ui_cache["rb_sig"] = sig
            for i in range(len(realism_mod.LEVELS)):
                r = rows[i] if i < len(rows) else None
                for j, v in enumerate(("-", "-", "-") if r is None or not r["n"] else
                                      ("%d / %d" % (r["ok"], r["n"]), "%.0f %%" % (100 * r["rate"]),
                                       "%.1f mm" % r["mean_err_mm"] if r["mean_err_mm"] is not None else "-")):
                    dpg.set_value("rb_%d_%d" % (i, j), v)
            dpg.set_value("rb_hint", rb_mod.hint_text(rows) if st in ("done", "cancelled") else "")
        if st in ("done", "cancelled", "error") and not rb.get("told"):
            rb["told"] = True
            if st == "error":
                self._val("rb_msg", "The check failed: " + rb["msg"])
                self.chat_say("robot", "The robustness check failed: " + rb["msg"], "red")
            else:
                self._val("rb_msg", "Done." if st == "done" else "Cancelled.")
                self.chat_say("robot", ("Robustness check %s. Picks that worked, per camera level:\n%s\n%s" % (
                    "done" if st == "done" else "cancelled (partial)", "\n".join(rb_mod.table_lines(rows)), rb_mod.hint_text(rows))), "green" if st == "done" else "amber")
                self.slog.add("robustness_done", rows=[{k: r[k] for k in ("label", "n", "ok", "rate", "mean_err_mm")} for r in rows])
        if running:
            rb["told"] = False

    # ------------------------------------------------------------ scripted scenario (test hook)
    def scn_action(self, a):
        if a[0] == "feed":
            self.on_feed()
        elif a[0] == "belt":
            self.on_belt_toggle()
        elif a[0] in ("yes", "no", "retry", "skip", "resetcube"):       # the plan / failure card buttons
            self.card_action(a[0])

    def scenario_tick(self, now):
        if self.scn is None:
            self.scn = self.scenario_gen(os.environ["XARM_APP_SCENARIO"])
        try:
            next(self.scn)
        except StopIteration:
            self.test_result, self.test_stage = "SUCCESS", 4
        except Exception as e:                                   # noqa: BLE001
            self.tee("[scn] ERROR %s: %s" % (type(e).__name__, e))
            self.tee(traceback.format_exc())
            self.test_result, self.test_stage = "FAIL", 4

    def scn_settled(self, card_ok=False):
        """Nothing running / queued. card_ok: a plan card waiting for Yes / No (with its ghost preview ready) counts as settled."""
        return not (self.busy or self.req or self.thinking or (self.pending is not None and not card_ok) or self.think_q or self.ui_req
                    or self.preview_busy or self.replan)

    def scenario_gen(self, path):
        with open(path, encoding="utf-8") as f:
            lines = [ln.strip() for ln in f if ln.strip() and not ln.strip().startswith("#")]
        while not (self.calibrated() and self.calib["state"] != "running" and self.scn_settled()):
            yield
        self.on_health_close()
        nums = [int(v) for v in os.environ.get("XARM_APP_CUBES", "1,2,3").split(",")]
        for n in self.names:                                     # cubes in the scene, at their start spots
            if (n in nums) != self.cs[n]["on"]:
                self.req.append(("toggle", n, n in nums))
        while not self.scn_settled():
            yield
        for ln in lines:
            op, _, arg = ln.partition(" ")
            self.tee("[scn] > %s" % ln)
            if op == "cmd":
                self.submit_command(arg, "text")
                t0 = time.perf_counter()
                yield
                while not self.scn_settled(card_ok=True):
                    yield
                self.tee("[scn] result: %s" % (self.last_msg[0] if self.last_msg else "-"))
            elif op == "shot":
                for _ in range(8):                               # let the throttled widgets (0.1 s) catch up before capturing
                    self.pump(force=True)
                    time.sleep(0.12)
                self.take_shots(arg)
            elif op in ("camshot", "fullcam"):                    # camera panel picture (2x) / one full camera-model frame, to the shots folder
                os.makedirs(self.shots, exist_ok=True)
                if op == "camshot":
                    for _ in range(8):
                        self.pump(force=True)
                        time.sleep(0.12)
                    img = cv2.resize(self.grab_cam(), (2 * CAM_W, 2 * CAM_H), interpolation=cv2.INTER_CUBIC)
                else:
                    img = self.P.grab()
                cv2.imwrite(os.path.join(self.shots, arg + ".png"), img)
                self.tee("[scn] saved %s" % arg)
            elif op == "watch":
                ph, name, *rest = arg.split()
                self.watch.append([ph, name, int(rest[0]) if rest else 20, 0])
            elif op == "wait":
                t_end = time.perf_counter() + float(arg)
                while time.perf_counter() < t_end:
                    yield
            elif op == "waitidle":
                while not self.scn_settled():
                    yield
            elif op == "waitfor":
                t_end = time.perf_counter() + 300
                while not eval(arg, {"self": self, "np": np}):
                    if time.perf_counter() > t_end:
                        raise RuntimeError("waitfor timeout: " + arg)
                    yield
            elif op in ("mapclick", "camclick"):                  # click a cube (by number) on the map / in the camera image
                n = int(arg)
                pose = self.cube_poses()[n]
                if op == "mapclick":
                    u, v = self.painter.view.to_px(pose[0], pose[1])
                    x0, y0 = dpg.get_item_rect_min("dl_map")
                else:
                    u, v = self.cam_pixels()[n][:2]
                    x0, y0 = dpg.get_item_rect_min("img_cam")
                got = self.click_at("map" if op == "mapclick" else "cam", u, v, (x0 + u, y0 + v))
                self.tee("[scn] clicked cube %s" % got)
                for _ in range(6):
                    yield
            elif op == "realclick":                               # a REAL mouse click (Windows cursor) on a cube: map|cam <n>
                kind, n = arg.split()
                pose = self.cube_poses()[int(n)]
                if kind == "map":
                    u, v = self.painter.view.to_px(pose[0], pose[1])
                    x0, y0 = dpg.get_item_rect_min("dl_map")
                else:
                    u, v = self.cam_pixels()[int(n)][:2]
                    x0, y0 = dpg.get_item_rect_min("img_cam")
                self.real_click(x0 + u, y0 + v)
                for _ in range(20):
                    yield
            elif op == "menu":                                    # choose the menu entry whose label contains the text
                idx = next((i for i, it in enumerate(self.menu["items"]) if arg.lower() in it.label.lower()), -1) if self.menu else -1
                self.tee("[scn] menu %r -> item %d" % (arg, idx))
                self.pick_menu(idx)
                yield
                while not self.scn_settled(card_ok=True):
                    yield
            elif op == "set":
                exec(arg, {"self": self, "np": np})
            elif op == "click":
                self.req.append(("scn", arg))
                yield
                while not self.scn_settled():
                    yield
            elif op == "end":
                break
            yield
        self.tee("[scn] done; catches recorded: %d" % len(self.R.belt.catches))

    def real_click(self, cx, cy):
        """Test hook: press the real left mouse button at viewport client position (cx, cy)."""
        u = ctypes.windll.user32
        hw = []

        @ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
        def cb(h, _):
            pid = wintypes.DWORD()
            u.GetWindowThreadProcessId(h, ctypes.byref(pid))
            if pid.value == os.getpid() and u.IsWindowVisible(h):
                n = u.GetWindowTextLengthW(h)
                bf = ctypes.create_unicode_buffer(n + 1)
                u.GetWindowTextW(h, bf, n + 1)
                if "Pick & Place" in bf.value:
                    hw.append(h)
            return True
        u.EnumWindows(cb, 0)
        if not hw:
            self.tee("[scn] realclick: no window")
            return
        pt = wintypes.POINT(0, 0)
        u.ClientToScreen(hw[0], ctypes.byref(pt))
        u.SetForegroundWindow(hw[0])
        u.SetCursorPos(int(pt.x + cx), int(pt.y + cy))
        time.sleep(0.15)
        for _ in range(3):
            self.pump(force=True)
            time.sleep(0.05)
        u.mouse_event(0x0002, 0, 0, 0, 0)
        time.sleep(0.08)
        u.mouse_event(0x0004, 0, 0, 0, 0)
        self.tee("[scn] real click at screen %d,%d" % (pt.x + cx, pt.y + cy))

    def set_sliders(self, x, y, yaw_deg):
        self.set_cube_state(self.sel, x, y, yaw_deg)

    # ------------------------------------------------------------ main loop
    def run(self):
        tl = time.perf_counter()
        try:
            while dpg.is_dearpygui_running() and self.w.is_connected():
                now = time.perf_counter()
                self.pump(force=True)
                self.poll_calibration()
                self.poll_voice()
                self.poll_think()
                while self.req:
                    try:
                        self.handle(self.req.popleft())
                    except EmergencyStop:
                        self.after_estop()
                if self.replan and not self.busy and self.pending is not None and not self.preview_busy:
                    self.run_preview()
                if not self.busy:
                    self.belt_sched(now)
                if not self.busy:
                    self.belt_idle_advance(now)
                    tf = time.perf_counter()
                    self.cube_follow()
                    self.prof["cube_follow"] += time.perf_counter() - tf
                    if self.bk.camera_kind != "sim":
                        self.webcam_tick(now)
                    elif not self.cam_frozen and now - self.t_cam > 0.3 and (self.cam_dirty or now - self.t_cam > 5.0):
                        self.t_cam = now
                        self.cam_dirty = False
                        tg = time.perf_counter()
                        self.set_cam(self.preview())
                        self.cam_ms = 0.8 * self.cam_ms + 0.2 * 1000 * (time.perf_counter() - tg)
                        self.prof["preview"] += time.perf_counter() - tg
                        self.prof["n_preview"] += 1
                if self.driver is not None and not self.busy:
                    self.tick_driver()
                if self.test:
                    self.test_tick(now)
                    if self.test_result == "NOPARSE":
                        return 2
                    if self.test_stage == 4:
                        return 0 if self.test_result in ("SUCCESS", "STOPPED") else 2
                    if now - self.t_start > (1800 if os.environ.get("XARM_APP_SCENARIO") else 600):
                        self.tee("[test] timeout")
                        return 3
                el = time.perf_counter() - tl
                tl = time.perf_counter()
                ts = time.perf_counter()
                time.sleep(max(0.0, 1 / 60 - (time.perf_counter() - now)))
                self.prof["sleep"] += time.perf_counter() - ts
                self.prof["frames"] += 1
                if PROFILE and self.ready_abs is not None and now < self.ready_abs + PROFILE_AFTER:
                    self.prof.clear()
                if PROFILE and self.ready_abs is not None and now > self.ready_abs + PROFILE_AFTER + PROFILE:
                    self.report_profile()
                    return 0
        except (sd.UserStop, pb.error) as e:
            if isinstance(e, pb.error) and "not connected" not in str(e).lower():
                raise
        return 0

    def report_profile(self):
        cam = self.P.cam
        tt = {"sync_aux": [], "getCameraImage": [], "convert+resize": []}
        for _ in range(5):
            t0 = time.perf_counter()
            self.P.sync_aux()
            t1 = time.perf_counter()
            img = self.P.aux.p.getCameraImage(PREV_W, PREV_H, cam.view, cam.proj, renderer=pb.ER_TINY_RENDERER, shadow=0)[2]
            t2 = time.perf_counter()
            self.set_cam(cv2.cvtColor(np.asarray(img, np.uint8).reshape(PREV_H, PREV_W, 4)[:, :, :3], cv2.COLOR_RGB2BGR))
            t3 = time.perf_counter()
            for k, v in zip(tt, (t1 - t0, t2 - t1, t3 - t2)):
                tt[k].append(1000 * v)
        self.tee("[profile] preview parts ms: " + ", ".join("%s %.1f" % (k, np.mean(v)) for k, v in tt.items()) +
                 "; cubes in world %s, aux %s" % (sorted(self.w.cubes), sorted(self.P.aux.cubes)))
        n = max(1.0, self.prof["frames"])
        self.tee("[profile] idle %d frames; ms/frame: %s; previews %d, preview ms %.1f; UI fps %.1f" % (
            n, ", ".join("%s %.2f" % (k, 1000 * v / n) for k, v in self.prof.items() if k not in ("frames", "n_preview", "preview")),
            self.prof["n_preview"], 1000 * self.prof["preview"] / max(1.0, self.prof["n_preview"]), self.fps))

    def close(self):
        self.cancel = True
        try:
            if not FORCED_VP and dpg.is_dearpygui_running():
                vw, vh = dpg.get_viewport_width(), dpg.get_viewport_height()
                if vw >= 800 and vh >= 500:
                    self.cfg["viewport"] = [int(vw), int(vh)]
            self.save_cfg()
        except Exception:
            pass
        self.rb["cancel"] = True
        for th in (self.worker, self.rb_thread):
            if th is not None:
                th.join(timeout=8)
        try:
            self.bk.close()
        except Exception:                                       # noqa: BLE001
            pass

        try:
            self.P.close()
        except Exception:
            pass
        try:
            dpg.destroy_context()
        except Exception:
            pass


def main():
    t0 = time.perf_counter()
    sys.setswitchinterval(0.002)        # keep the UI responsive while the calibration worker thread computes
    app = App(test=bool(os.environ.get("XARM_APP_TEST")))
    code = 0
    try:
        sd.log("[app] constructed in %.1f s" % (time.perf_counter() - t0))
        code = app.run()
    finally:
        app.close()
    if app.ready_t is not None:
        print("[app] first Ready at %.1f s after launch" % app.ready_t, flush=True)
    return code


if __name__ == "__main__":
    sys.exit(main())
