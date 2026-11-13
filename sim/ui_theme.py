"""Colour palettes (normal / high contrast) and Dear PyGui themes for the control app.  SIMULATION ONLY."""

NORMAL = {
    "bg": (17, 19, 25), "panel": (27, 30, 39), "panel2": (38, 42, 54), "text": (228, 232, 240), "muted": (137, 146, 164),
    "accent": (64, 150, 255), "green": (74, 205, 125), "red": (240, 96, 96), "amber": (246, 188, 70),
    "border": (52, 57, 72), "hover": (50, 56, 72), "btn": (48, 54, 70), "btn_hover": (62, 70, 92), "btn_active": (74, 84, 110),
    "map_bg": (21, 24, 31), "grid": (40, 45, 58), "belt": (30, 31, 34), "soft": (190, 198, 214),
    "primary": (46, 124, 246), "primary_hover": (70, 146, 255), "primary_active": (34, 100, 210),
    "hint": (150, 158, 175), "zone_pick": (150, 160, 180), "belt_edge": (110, 114, 124), "belt_arrow": (170, 176, 190),
    "cube_edge": (255, 255, 255), "grab": (255, 80, 200), "endstop": (240, 130, 60), "ghost": (60, 220, 255),
    "limit": (236, 96, 96), "select": (255, 235, 90),       # safety box lines / clicked-cube highlight
    "scrim": (0, 0, 0),                                      # tour: dims everything but the lit panel (alpha: SCRIM_ALPHA)
}
HIGH_CONTRAST = {
    "bg": (0, 0, 0), "panel": (8, 8, 8), "panel2": (30, 30, 30), "text": (255, 255, 255), "muted": (214, 214, 214),
    "accent": (110, 200, 255), "green": (90, 255, 150), "red": (255, 120, 120), "amber": (255, 214, 70),
    "border": (235, 235, 235), "hover": (60, 60, 60), "btn": (45, 45, 45), "btn_hover": (80, 80, 80), "btn_active": (110, 110, 110),
    "map_bg": (0, 0, 0), "grid": (70, 70, 70), "belt": (45, 45, 45), "soft": (255, 255, 255),
    "primary": (0, 100, 220), "primary_hover": (30, 130, 255), "primary_active": (0, 70, 170),
    "hint": (200, 200, 200), "zone_pick": (220, 226, 240), "belt_edge": (200, 200, 200), "belt_arrow": (255, 255, 255),
    "cube_edge": (255, 255, 255), "grab": (255, 140, 225), "endstop": (255, 175, 95), "ghost": (110, 235, 255),
    "limit": (255, 140, 140), "select": (255, 245, 120),
    "scrim": (0, 0, 0),
}
SCRIM_ALPHA = {False: 170, True: 215}                         # normal / high contrast
CHIP = {"Calibrating": (246, 188, 70), "Ready": (70, 130, 220), "Running": (64, 150, 255), "Done": (74, 205, 125),
        "Failed": (240, 96, 96)}
TASK_COL = {"queued": "muted", "running": "accent", "done": "green", "failed": "red", "skipped": "amber", "stopped": "amber"}


def palette(high_contrast):
    return dict(HIGH_CONTRAST if high_contrast else NORMAL)


def make_theme(dpg, pal, sc, high_contrast=False):
    """Global theme. sc(v) scales a logical size to pixels."""
    P = pal
    with dpg.theme() as th:
        with dpg.theme_component(dpg.mvAll):
            col = {
                dpg.mvThemeCol_WindowBg: P["bg"], dpg.mvThemeCol_ChildBg: P["panel"], dpg.mvThemeCol_PopupBg: P["panel2"],
                dpg.mvThemeCol_Text: P["text"], dpg.mvThemeCol_TextDisabled: P["hint"],
                dpg.mvThemeCol_Border: P["border"], dpg.mvThemeCol_FrameBg: P["panel2"],
                dpg.mvThemeCol_FrameBgHovered: P["hover"], dpg.mvThemeCol_FrameBgActive: P["btn_hover"],
                dpg.mvThemeCol_Button: P["btn"], dpg.mvThemeCol_ButtonHovered: P["btn_hover"],
                dpg.mvThemeCol_ButtonActive: P["btn_active"], dpg.mvThemeCol_SliderGrab: P["accent"],
                dpg.mvThemeCol_SliderGrabActive: (120, 185, 255), dpg.mvThemeCol_Header: P["panel2"],
                dpg.mvThemeCol_HeaderHovered: P["hover"], dpg.mvThemeCol_TableHeaderBg: P["panel2"],
                dpg.mvThemeCol_TableBorderLight: P["border"], dpg.mvThemeCol_TableBorderStrong: P["border"],
                dpg.mvThemeCol_TableRowBgAlt: (31, 35, 45) if not high_contrast else (22, 22, 22),
                dpg.mvThemeCol_PlotHistogram: P["accent"], dpg.mvThemeCol_CheckMark: P["accent"],
                dpg.mvThemeCol_ScrollbarBg: P["panel"], dpg.mvThemeCol_ScrollbarGrab: (70, 76, 96),
                dpg.mvThemeCol_Separator: P["border"], dpg.mvThemeCol_TitleBg: P["panel2"],
                dpg.mvThemeCol_TitleBgActive: P["panel2"],
            }
            for k, v in col.items():
                dpg.add_theme_color(k, v, category=dpg.mvThemeCat_Core)
            for k, v in {dpg.mvStyleVar_FrameRounding: sc(7), dpg.mvStyleVar_ChildRounding: sc(10),
                         dpg.mvStyleVar_GrabRounding: sc(7), dpg.mvStyleVar_ScrollbarRounding: sc(8),
                         dpg.mvStyleVar_GrabMinSize: sc(16), dpg.mvStyleVar_ChildBorderSize: 2 if high_contrast else 1,
                         dpg.mvStyleVar_ScrollbarSize: sc(10), dpg.mvStyleVar_WindowBorderSize: 1,
                         dpg.mvStyleVar_FrameBorderSize: 1 if high_contrast else 0}.items():
                dpg.add_theme_style(k, v, category=dpg.mvThemeCat_Core)
            for k, v in {dpg.mvStyleVar_WindowPadding: (12, 8), dpg.mvStyleVar_FramePadding: (8, 3),
                         dpg.mvStyleVar_ItemSpacing: (8, 5), dpg.mvStyleVar_CellPadding: (6, 3)}.items():
                dpg.add_theme_style(k, sc(v[0]), sc(v[1]), category=dpg.mvThemeCat_Core)
        with dpg.theme_component(dpg.mvPlot):
            dpg.add_theme_color(dpg.mvPlotCol_PlotBg, P["map_bg"], category=dpg.mvThemeCat_Plots)
            dpg.add_theme_color(dpg.mvPlotCol_FrameBg, P["panel"], category=dpg.mvThemeCat_Plots)
            dpg.add_theme_color(dpg.mvPlotCol_PlotBorder, P["border"], category=dpg.mvThemeCat_Plots)
            dpg.add_theme_color(dpg.mvPlotCol_LegendBg, P["panel"] + (200,), category=dpg.mvThemeCat_Plots)
            dpg.add_theme_style(dpg.mvPlotStyleVar_PlotPadding, sc(8), sc(6), category=dpg.mvThemeCat_Plots)
    return th


def button_theme(dpg, sc, base, hover, active, text=(255, 255, 255), rounding=8):
    rounding = sc(rounding)
    with dpg.theme() as th:
        with dpg.theme_component(dpg.mvButton):
            dpg.add_theme_color(dpg.mvThemeCol_Button, base, category=dpg.mvThemeCat_Core)
            dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, hover, category=dpg.mvThemeCat_Core)
            dpg.add_theme_color(dpg.mvThemeCol_ButtonActive, active, category=dpg.mvThemeCat_Core)
            dpg.add_theme_color(dpg.mvThemeCol_Text, text, category=dpg.mvThemeCat_Core)
            dpg.add_theme_style(dpg.mvStyleVar_FrameRounding, rounding, category=dpg.mvThemeCat_Core)
    return th
