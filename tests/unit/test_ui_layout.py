"""Layout maths: every block inside the viewport, none overlapping, for the sizes we support."""
import itertools
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from sim import ui_layout as ul  # noqa: E402

SIZES = [(1920, 1080, 1.0), (1366, 768, 1.0), (1536, 864, 1.0), (2560, 1440, 1.0), (1707, 1067, 1.5), (1280, 720, 1.0)]
BLOCKS = ["banner", "stop", "chips", "left", "map", "cam", "info", "cubes", "belt", "bottom"]


@pytest.mark.parametrize("w,h,U", SIZES)
@pytest.mark.parametrize("det", [False, True])
def test_inside_and_disjoint(w, h, U, det):
    L = ul.compute(w, h, U, det)
    for k in BLOCKS + ["details"]:
        r = L[k]
        assert r.x >= 0 and r.y >= 0 and r.x + r.w <= w and r.y + r.h <= h, (k, r)
        assert r.w > 0 and r.h > 0, (k, r)
    boxes = BLOCKS + (["details"] if det and L["details_shrinks"] else [])
    for a, b in itertools.combinations(boxes, 2):
        assert not ul.overlaps(L[a], L[b]), (a, b, L[a], L[b])


@pytest.mark.parametrize("w,h,U", SIZES)
def test_draw_areas_fit_panels(w, h, U):
    L = ul.compute(w, h, U, False)
    assert L["map_draw"].w <= L["map"].w and L["map_draw"].h <= L["map"].h
    assert L["cam_draw"].w <= L["cam"].w and L["cam_draw"].h <= L["cam"].h


def test_details_shrinks_only_when_room():
    assert ul.compute(2560, 1600, 1.0, True)["details_shrinks"] is True
    assert ul.compute(1366, 768, 1.0, True)["details_shrinks"] is False
    L = ul.compute(1366, 768, 1.0, True)          # floats over the main area but stays above the bottom bar
    assert L["details"].y + L["details"].h <= L["bottom"].y


def test_main_height_usable_at_768():
    L = ul.compute(1366, 768, 1.0, False)
    assert L["left"].h >= 500 and L["cubes"].h + L["belt"].h >= 500


def test_plan_windows_wide_and_small():
    p = ul.plan_windows(2560, 1600, 1.0)
    assert p["mode"] == "beside" and p["vp"][2] + p["pb"][2] == 2560
    p = ul.plan_windows(1366, 768, 1.0)
    assert p["mode"] == "behind" and p["vp"][2] == 1366
    p = ul.plan_windows(1920, 1080, 1.0)
    assert p["mode"] == "beside" and p["pb"][2] >= 560
    p = ul.plan_windows(2560, 1600, 1.0, forced=(1920, 1080))
    assert p["vp"] == (0, 0, 1920, 1080) and p["mode"] == "beside"
    p = ul.plan_windows(1920, 1080, 1.0, forced=(1366, 768))
    assert p["vp"][2] == 1366 and p["mode"] == "behind"      # only 554 px left: 3D goes behind


@pytest.mark.parametrize("w,h,U", SIZES)
def test_chat_has_room(w, h, U):
    L = ul.compute(w, h, U, False)
    ch = ul.chat_height(L["left"].h, U)
    assert ch >= ul.CHAT_MIN_H
    assert ch + ul.TALK_FIXED_H <= L["left"].h / U + ul.CHAT_MIN_H          # never absurdly taller than the panel
    if (w, h) in ((1366, 768), (1920, 1080)):
        assert ch >= 150                                                     # at least ~5 lines + a card at 768p
