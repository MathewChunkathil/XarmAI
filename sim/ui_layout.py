"""Screen layout maths for the control app (pure Python, no GUI imports).  SIMULATION ONLY.

All sizes are PHYSICAL pixels. U is the UI scale (DPI scale x text-size factor): a design made in "logical" pixels is
multiplied by U. compute() returns the rectangle of every block from the real viewport size, so the same code serves
1920x1080, 1366x768 and anything in between (no page scroll: every block lives inside the viewport).

    L = compute(1366, 768, U=1.0, details_open=False)
    L["banner"], L["stop"], L["chips"], L["left"], L["map"], L["cam"], L["info"], L["cubes"], L["belt"], L["bottom"], L["details"]
    plan_windows(scr_w, scr_h, S) -> where the control window and the PyBullet 3D window go.
"""
from collections import namedtuple

Rect = namedtuple("Rect", "x y w h")

PAD, GAP = 10, 8                 # logical px
BANNER_H, CHIP_H, BOTTOM_H = 62, 30, 46
STOP_W = 200
BELT_H = 286                     # conveyor panel minimum (logical): controls + live readout
CUBES_H = 356                    # cubes panel, at most (logical)
LAST_MIN_H = 96                  # Last-run panel is hidden when it would be shorter than this
DESIGN_W, DESIGN_H = 1366, 768   # the layout is designed for this size and scaled up (U) on bigger screens
from sim.ui_scene import ASPECT as MAP_ASPECT   # noqa: E402  drawn world width (y span) / height (x span)
CAM_ASPECT = 16 / 9
PANEL_CHROME_H = 52              # title + paddings inside a panel
MIN_MAIN_AFTER_DETAILS = 470     # below this the Details panel floats over the main area instead of shrinking it


TALK_FIXED_H = 232               # Talk panel: everything under the chat (title, chips, input, mic, switches), logical px
CHAT_MIN_H = 120


def chat_height(left_h_px, U):
    """Height (logical px) of the scrolling chat inside the Talk panel."""
    return max(CHAT_MIN_H, left_h_px / U - TALK_FIXED_H)


def _r(x, y, w, h, U):
    return Rect(int(round(x * U)), int(round(y * U)), int(round(max(0, w) * U)), int(round(max(0, h) * U)))


def compute(vw, vh, U=1.0, details_open=False):
    """Viewport size (physical px) + UI scale -> {name: Rect} in physical px."""
    lw, lh = vw / U, vh / U
    y0 = PAD + BANNER_H + GAP + CHIP_H + GAP
    bottom_y = lh - PAD - BOTTOM_H
    full_h = bottom_y - GAP - y0                         # main area height with Details closed
    d_h = max(260.0, min(0.47 * lh, 430.0))
    shrink = details_open and (full_h - d_h - GAP) >= MIN_MAIN_AFTER_DETAILS
    main_h = (full_h - d_h - GAP) if shrink else full_h
    main_h = max(main_h, 200.0)
    L = {}
    L["banner"] = _r(PAD, PAD, lw - 3 * PAD - STOP_W, BANNER_H, U)
    L["stop"] = _r(lw - PAD - STOP_W, PAD, STOP_W, BANNER_H, U)
    L["chips"] = _r(PAD, PAD + BANNER_H + GAP, lw - 2 * PAD, CHIP_H, U)
    left_w = max(300.0, min(0.23 * lw, 440.0))
    right_w = max(300.0, min(0.23 * lw, 430.0))
    mid_w = lw - 2 * PAD - left_w - right_w - 2 * GAP
    L["left"] = _r(PAD, y0, left_w, main_h, U)
    mid_x = PAD + left_w + GAP
    # middle: column A = map over camera, column B = scene info
    map_h = 0.60 * main_h
    cam_h = main_h - map_h - GAP
    draw_h = map_h - PANEL_CHROME_H
    draw_w = draw_h * MAP_ASPECT
    cam_dh = cam_h - PANEL_CHROME_H
    cam_dw = cam_dh * CAM_ASPECT
    a_w = max(draw_w, cam_dw) + 2 * 8
    a_w = min(a_w, 0.70 * mid_w)
    L["map"] = _r(mid_x, y0, a_w, map_h, U)
    L["cam"] = _r(mid_x, y0 + map_h + GAP, a_w, cam_h, U)
    L["info"] = _r(mid_x + a_w + GAP, y0, mid_w - a_w - GAP, main_h, U)
    # drawing areas inside the panels (what the app really draws)
    mw = min(a_w - 16, (map_h - PANEL_CHROME_H) * MAP_ASPECT)
    L["map_draw"] = _r(0, 0, mw, mw / MAP_ASPECT, U)
    cw = min(a_w - 16, cam_dw)
    L["cam_draw"] = _r(0, 0, cw, cw / CAM_ASPECT, U)
    right_x = lw - PAD - right_w
    cubes_h = max(240.0, min(CUBES_H, main_h - BELT_H - GAP))
    rest = main_h - cubes_h - GAP
    if rest >= BELT_H + GAP + LAST_MIN_H:
        belt_h, last_h = BELT_H, rest - BELT_H - GAP
    else:
        belt_h, last_h = rest, 0
    L["cubes"] = _r(right_x, y0, right_w, cubes_h, U)
    L["belt"] = _r(right_x, y0 + cubes_h + GAP, right_w, belt_h, U)
    L["last"] = _r(right_x, y0 + cubes_h + GAP + belt_h + GAP, right_w, last_h, U)
    L["bottom"] = _r(PAD, bottom_y, lw - 2 * PAD, BOTTOM_H, U)
    L["details"] = _r(PAD, bottom_y - GAP - d_h, lw - 2 * PAD, d_h, U)
    L["details_shrinks"] = shrink
    return L


def ui_scale(vw, vh, text_factor=1.0):
    """UI scale U: the layout is designed for 1366x768 and scaled up on bigger windows (never below 0.6)."""
    return max(0.6, min(vw / DESIGN_W, vh / DESIGN_H)) * text_factor


def overlaps(a, b):
    return not (a.x + a.w <= b.x or b.x + b.w <= a.x or a.y + a.h <= b.y or b.y + b.h <= a.y)


def plan_windows(scr_w, scr_h, S=1.0, work_h=None, forced=None, min_pb=(560, 420)):
    """Where the control window and the PyBullet 3D window go (physical px).
    -> {"vp": (x, y, w, h), "pb": (x, y, w, h), "mode": "beside" | "behind"}.
    beside: enough room (control window <= ~64 % of the screen width, at least 1100 logical px wide, the rest is 3D).
    behind: small screen - the control window takes the whole width, the 3D window sits behind it at the right and a
            button (bottom bar) brings it forward / sends it back."""
    work_h = scr_h - int(56 * S) if work_h is None else work_h
    lw = scr_w / S
    min_pb_w, min_pb_h = int(min_pb[0] * S), int(min_pb[1] * S)
    if forced:
        vw, vh = forced
        pb_w = scr_w - vw
        if pb_w >= min_pb_w:
            return {"vp": (0, 0, vw, vh), "pb": (vw, 0, pb_w, min(work_h, max(min_pb_h, vh))), "mode": "beside"}
        return {"vp": (0, 0, vw, vh), "pb": (max(0, scr_w - int(640 * S)), 0, int(640 * S), int(480 * S)), "mode": "behind"}
    vp_w = int(max(1100, min(0.64 * lw, 1300)) * S)
    if scr_w - vp_w >= min_pb_w:
        vp_h = min(work_h, int(vp_w / 1.5))                 # not taller than 3:2 (a tall window only adds empty space)
        return {"vp": (0, 0, vp_w, vp_h), "pb": (vp_w, 0, scr_w - vp_w, min(work_h, int(1100 * S))), "mode": "beside"}
    pb_w, pb_h = int(min(700, 0.5 * lw) * S), int(min(560, 0.6 * work_h / S) * S)
    return {"vp": (0, 0, scr_w, work_h), "pb": (scr_w - pb_w, 0, pb_w, pb_h), "mode": "behind"}
