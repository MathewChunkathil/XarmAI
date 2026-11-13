"""Clip recorder + screenshot helpers (no GUI imports).  SIMULATION ONLY.

    rec = Recorder(folder, fps=8, max_s=60)
    path = rec.start()                       # MP4 (mp4v), falls back to AVI (MJPG), then to an animated GIF
    if rec.due(): rec.add(compose(img3d, cam_bgr, label="rec 00:03"))
    path = rec.stop()                        # file path, or None when nothing was written

compose() puts the 3D view and the camera view side by side in one 1280x360 frame with a "SIMULATION ONLY" strip, so a clip
used in slides is never mistaken for a real robot. A clip stops by itself after max_s seconds (small files).
"""
import datetime
import os
import time

import cv2
import numpy as np

W, H = 1280, 360                    # clip frame size (two 640x360 tiles)
GIF_SCALE = 0.5                     # GIF frames are halved (file size)


def _tile(img, w, h):
    """Fit img (BGR) into a w x h tile, keep the aspect ratio, dark letterbox."""
    out = np.full((h, w, 3), 24, np.uint8)
    if img is None or getattr(img, "size", 0) == 0:
        cv2.putText(out, "no image", (12, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 1, cv2.LINE_AA)
        return out
    ih, iw = img.shape[:2]
    k = min(w / iw, h / ih)
    nw, nh = max(1, int(iw * k)), max(1, int(ih * k))
    r = cv2.resize(img[:, :, :3], (nw, nh), interpolation=cv2.INTER_AREA if k < 1 else cv2.INTER_LINEAR)
    y0, x0 = (h - nh) // 2, (w - nw) // 2
    out[y0:y0 + nh, x0:x0 + nw] = r
    return out


def compose(img3d, cam, label=""):
    """3D view (BGR) | camera view (BGR) -> one W x H BGR frame with captions."""
    a, b = _tile(img3d, W // 2, H), _tile(cam, W // 2, H)
    frame = np.hstack([a, b])
    for x, txt in ((8, "3D view"), (W // 2 + 8, "Camera (simulated)")):
        cv2.putText(frame, txt, (x, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, txt, (x, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (240, 240, 240), 1, cv2.LINE_AA)
    cv2.rectangle(frame, (0, H - 24), (W, H), (24, 24, 24), -1)
    cv2.putText(frame, "SIMULATION ONLY   " + label, (8, H - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (90, 200, 255), 1, cv2.LINE_AA)
    return frame


def stamp_name(prefix, ext):
    return "%s_%s.%s" % (prefix, datetime.datetime.now().strftime("%Y%m%d_%H%M%S"), ext)


class Recorder:
    def __init__(self, folder, fps=8.0, max_s=60.0, clock=time.perf_counter):
        self.folder, self.fps, self.max_s, self.clock = folder, float(fps), float(max_s), clock
        self.path, self.kind, self.n = None, None, 0
        self.t0 = self.t_last = 0.0
        self._w, self._gif = None, []
        self.error = ""

    @property
    def active(self):
        return self.kind is not None

    @property
    def elapsed(self):
        return (self.clock() - self.t0) if self.active else 0.0

    def start(self, prefix="clip", fmt="mp4"):
        """-> path of the file being written (the final extension may differ from fmt after a fallback)."""
        if self.active:
            return self.path
        self.error = ""
        os.makedirs(self.folder, exist_ok=True)
        self.n, self._gif, self._w = 0, [], None
        if fmt != "gif":
            for ext, cc in (("mp4", "mp4v"), ("avi", "MJPG")):
                if fmt == "avi" and ext == "mp4":
                    continue
                path = os.path.join(self.folder, stamp_name(prefix, ext))
                try:
                    w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*cc), self.fps, (W, H))
                except Exception:                           # noqa: BLE001
                    continue
                if w.isOpened():
                    self._w, self.path, self.kind = w, path, ext
                    break
                w.release()
                if os.path.exists(path):
                    os.remove(path)
        if self._w is None:                                 # GIF: frames are kept in memory (halved) and written at stop()
            self.path, self.kind = os.path.join(self.folder, stamp_name(prefix, "gif")), "gif"
        self.t0 = self.t_last = self.clock()
        self.t_last -= 1.0 / self.fps                       # the first frame is due at once
        return self.path

    def due(self):
        if not self.active:
            return False
        now = self.clock()
        return now - self.t_last >= 1.0 / self.fps

    def expired(self):
        return self.active and self.elapsed >= self.max_s

    def add(self, frame):
        """Append one W x H BGR frame."""
        if not self.active:
            return False
        self.t_last = self.clock()
        if frame.shape[:2] != (H, W):
            frame = cv2.resize(frame, (W, H))
        if self._w is not None:
            self._w.write(frame)
        else:
            small = cv2.resize(frame, (int(W * GIF_SCALE), int(H * GIF_SCALE)), interpolation=cv2.INTER_AREA)
            self._gif.append(small[:, :, ::-1].copy())
            if len(self._gif) > 600:                        # hard cap: memory
                self._gif = self._gif[::2]
        self.n += 1
        return True

    def stop(self):
        """Close the file -> path (None when no frame was written; the empty file is removed)."""
        if not self.active:
            return None
        path, kind, n = self.path, self.kind, self.n
        try:
            if self._w is not None:
                self._w.release()
            elif self._gif:
                from PIL import Image
                ims = [Image.fromarray(g) for g in self._gif]
                ims[0].save(path, save_all=True, append_images=ims[1:], duration=int(1000 / self.fps), loop=0, optimize=False)
        except Exception as e:                              # noqa: BLE001
            self.error = "%s: %s" % (type(e).__name__, e)
            n = 0
        self._w, self._gif, self.kind = None, [], None
        if n == 0:
            try:
                if path and os.path.exists(path):
                    os.remove(path)
            except OSError:
                pass
            return None
        return path
