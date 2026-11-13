"""Scene map belt drawing (flow arrows, catch window label, predicted grab point) with a recording fake of Dear PyGui."""
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from sim import ui_scene as us  # noqa: E402
from sim.ui_theme import NORMAL  # noqa: E402


class FakeDpg:
    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)

        def f(*a, **k):
            self.calls.append((name, a, k))
            return len(self.calls)
        return f

    def count(self, name):
        return sum(1 for c in self.calls if c[0] == name)

    def texts(self):
        return [c[1][1] for c in self.calls if c[0] == "draw_text"]


def belt_cfg():
    c = SimpleNamespace(length=0.29, width=0.07, window=(0.07, 0.215), box={"x_m": [0.18, 0.47], "y_m": [-0.205, -0.135]})
    c.to_world = lambda s, cc=0.0: (0.47 - s, -0.17 + cc)
    c.window_box = lambda: {"x_m": [0.255, 0.40], "y_m": [-0.205, -0.135]}
    return c


def painter():
    d = FakeDpg()
    p = us.ScenePainter(d, "dl", {"cube_workspace_box": {"x_m": [0.25, 0.5], "y_m": [-0.1, 0.2]}}, belt_cfg(), [], 0.05, {1: "red"})
    p.rebuild(400, 300, NORMAL)
    return d, p


def test_static_belt_labels_and_no_static_arrows():
    d, p = painter()
    t = d.texts()
    assert "CATCH" in t and "FEED" in t and "END STOP" in t
    assert d.count("draw_arrow") == 0                         # arrows live in the dynamic layer (they move)


def test_dynamic_belt_arrows_speed_label_and_grab_marker():
    d, p = painter()
    d.calls.clear()
    p.paint_dynamic([], None, {"running": True, "speed_cm_s": 3.0, "phase": 0.01, "grab": (0.33, -0.17), "tags": {}})
    assert d.count("draw_arrow") >= 3
    assert "BELT 3.0 cm/s" in d.texts() and "GRAB" in d.texts() and d.count("draw_circle") == 1
    d.calls.clear()
    p.paint_dynamic([], None, {"running": False, "speed_cm_s": 3.0, "phase": 0.01, "grab": None, "tags": {}})
    assert "BELT stopped" in d.texts() and "GRAB" not in d.texts()


def test_time_left_tag_is_drawn_next_to_the_cube():
    d, p = painter()
    d.calls.clear()
    p.paint_dynamic([(1, 0.30, -0.17, 0.0, 0.0385, (200, 30, 30), False)], None,
                    {"running": True, "speed_cm_s": 3.0, "phase": 0.0, "grab": None, "tags": {1: "8 s"}})
    assert "8 s" in d.texts() and "1" in d.texts()


def test_dynamic_layer_is_not_redrawn_when_nothing_changed():
    d, p = painter()
    b = {"running": True, "speed_cm_s": 3.0, "phase": 0.01, "grab": None, "tags": {}}
    p.paint_dynamic([], None, b)
    n = len(d.calls)
    p.paint_dynamic([], None, dict(b))
    assert len(d.calls) == n
    p.paint_dynamic([], None, dict(b, phase=0.05))             # the belt moved: arrows move
    assert len(d.calls) > n
