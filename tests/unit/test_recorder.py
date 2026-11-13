"""Clip recorder (MP4 / AVI / GIF) with synthetic frames. SIMULATION ONLY."""
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from sim import recorder as rc  # noqa: E402


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def _frames(n, h=480, w=640):
    for k in range(n):
        img = np.zeros((h, w, 3), np.uint8)
        img[:, :, 1] = (k * 20) % 255
        cv2.circle(img, (50 + 10 * k, 100), 20, (255, 255, 255), -1)
        yield img


def test_compose_shape_and_odd_inputs():
    f = rc.compose(next(_frames(1)), next(_frames(1, 225, 400)), label="rec 00:01")
    assert f.shape == (rc.H, rc.W, 3) and f.dtype == np.uint8
    assert rc.compose(None, None).shape == (rc.H, rc.W, 3)
    gray_ok = rc.compose(np.zeros((10, 10, 3), np.uint8), np.zeros((1, 1, 3), np.uint8))
    assert gray_ok.shape == (rc.H, rc.W, 3)


def test_mp4_clip_is_written_and_readable(tmp_path):
    ck = Clock()
    r = rc.Recorder(str(tmp_path / "rec"), fps=8, max_s=60, clock=ck)
    path = r.start("t")
    assert r.active and path.endswith((".mp4", ".avi"))
    n = 0
    for img in _frames(12):
        assert r.due()
        r.add(rc.compose(img, img))
        n += 1
        assert not r.due()                                    # not due again until 1/fps later
        ck.t += 0.125
    out = r.stop()
    assert out == path and os.path.getsize(out) > 1000 and not r.active
    cap = cv2.VideoCapture(out)
    got = 0
    while cap.read()[0]:
        got += 1
    cap.release()
    assert got >= 10


def test_gif_clip(tmp_path):
    from PIL import Image
    ck = Clock()
    r = rc.Recorder(str(tmp_path), fps=5, clock=ck)
    path = r.start("g", fmt="gif")
    assert path.endswith(".gif")
    for img in _frames(6):
        r.add(rc.compose(img, img))
        ck.t += 0.2
    out = r.stop()
    im = Image.open(out)
    assert im.n_frames == 6 and im.size == (int(rc.W * rc.GIF_SCALE), int(rc.H * rc.GIF_SCALE))


def test_stop_without_frames_leaves_no_file(tmp_path):
    r = rc.Recorder(str(tmp_path), clock=Clock())
    p = r.start("e")
    assert r.stop() is None and not os.path.exists(p)
    assert r.stop() is None                                   # stopping twice is harmless
    assert not r.add(np.zeros((rc.H, rc.W, 3), np.uint8))     # adding while stopped is ignored


def test_expires_after_max_seconds_and_names_do_not_clash(tmp_path):
    ck = Clock()
    r = rc.Recorder(str(tmp_path), max_s=2.0, clock=ck)
    r.start("x")
    assert not r.expired()
    ck.t += 2.5
    assert r.expired()
    r.add(rc.compose(None, None))
    assert r.stop() is not None
    assert rc.stamp_name("a", "mp4").startswith("a_") and rc.stamp_name("a", "mp4").endswith(".mp4")


def test_start_twice_returns_same_path(tmp_path):
    r = rc.Recorder(str(tmp_path), clock=Clock())
    p = r.start("s")
    assert r.start("s") == p
    r.add(rc.compose(None, None))
    r.stop()
