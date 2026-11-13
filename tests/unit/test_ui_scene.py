"""Scene-map geometry and the plain-words 'where is the cube'. Run: python -m pytest tests/unit/test_ui_scene.py"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from sim import ui_layout, ui_scene as us  # noqa: E402
from sim.zones import place_zones  # noqa: E402

WS = {"cube_workspace_box": {"x_m": [0.25, 0.50], "y_m": [-0.10, 0.20]},
      "place_zones": [{"number": 1, "x_m": [0.24, 0.40], "y_m": [-0.36, -0.22], "target": {"x_m": 0.32, "y_m": -0.29, "yaw_rad": 0}},
                      {"number": 2, "x_m": [0.20, 0.50], "y_m": [0.25, 0.39], "target": {"x_m": 0.35, "y_m": 0.315, "yaw_rad": 0}}]}


def test_aspect_matches_layout():
    assert ui_layout.MAP_ASPECT == us.ASPECT


@pytest.mark.parametrize("w,h", [(400, 330), (600, 450), (300, 300)])
def test_roundtrip_and_orientation(w, h):
    v = us.MapView(w, h)
    for x, y in [(0.0, 0.0), (0.3, -0.2), (0.6, 0.5), (0.375, 0.05)]:
        u, vv = v.to_px(x, y)
        assert v.to_world(u, vv) == pytest.approx((x, y), abs=1e-9)
        assert -1e-6 <= u <= w + 1e-6 and -1e-6 <= vv <= h + 1e-6
    # +x is up (smaller v), +y is left (smaller u)
    assert v.to_px(0.5, 0)[1] < v.to_px(0.1, 0)[1]
    assert v.to_px(0, 0.3)[0] < v.to_px(0, -0.3)[0]


def test_square_px_is_a_square():
    v = us.MapView(500, 400)
    pts = v.square_px(0.3, 0.0, 0.0, 0.05)
    side = ((pts[0][0] - pts[1][0]) ** 2 + (pts[0][1] - pts[1][1]) ** 2) ** 0.5
    assert side == pytest.approx(0.05 * v.s)


def test_where():
    e, tz = 0.05, 0.0
    z = e / 2
    f = lambda x, y, zz=z, **k: us.where(x, y, zz, e, tz, WS, **k)      # noqa: E731
    assert f(0.375, 0.05) == "in the pick zone"
    assert f(0.32, -0.29) == "in zone 1"
    assert f(0.35, 0.31) == "in zone 2"
    assert f(0.10, 0.0) == "on the table"
    assert f(0.3, 0.0, attached=True) == "in the gripper"
    assert f(0.3, 0.0, z + e, others=[(2, 0.3, 0.0, z)], names={2: "green"}) == "on the green cube"
    assert f(0.3, 0.0, z + e) == "stacked"
