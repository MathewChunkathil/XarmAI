"""Realism sliders for the simulated C270 (pure Python + numpy, no GUI).  SIMULATION ONLY.

    r = clean({"noise": 3})                       # complete, valid dict (UI units, see FIELDS)
    apply(camera, r)                              # camera.set_effects(...): image effects only, K / dist / calibration untouched
    img = degrade_preview(img, r, rng, patches)   # the same effects on the cheap idle preview image
    patches = tag_patches(K, T_world_cam, xyz, edge, W=1280, H=720)     # where the cube top tags are, for 'tag partly hidden'

What it is for: the real C270 is noisier, dimmer, blurrier than a lab render and a finger or a shadow can cover a tag. Moving the
sliders shows how far the simulated camera can be pushed before a pick fails (sim/robustness.py runs the picks). The default
values are the placeholder camera of config/camera/c270_sim.yaml, so Reset gives the scored demo camera back exactly.
"""
import cv2
import numpy as np

# key: (label, default, lo, hi, format, what it does)  - UI units
FIELDS = {
    "noise": ("Noise", 1.0, 0.0, 5.0, "%.1fx", "Sensor noise, in times the placeholder amount (0 = clean image)."),
    "light": ("Light", 100.0, 20.0, 130.0, "%.0f %%", "Scene brightness. Low = dim room, a harder picture for the tag detector."),
    "blur": ("Blur", 0.0, 0.0, 4.0, "%.1f px", "Extra blur (out of focus, motion), on top of the placeholder blur."),
    "hidden": ("Tag hidden", 0.0, 0.0, 50.0, "%.0f %%", "A dark patch (finger, shadow) covers this part of the top tag of every cube. The side tags stay visible."),
}
DEFAULTS = {k: v[1] for k, v in FIELDS.items()}

WHAT_IT_TESTS = ("What this tests: the cube tags must still be found and the pose still be good when the camera is worse than the "
                 "lab render. Push a slider until a pick fails to see the margin the real C270 needs. "
                 "A hidden top tag can be survived by reading a side tag. The calibration stays valid: only the picture changes, not the lens.")

# levels of the robustness check: (label, overrides)
LEVELS = (("Normal camera", {}),
          ("Noisy (x4)", {"noise": 4.0}),
          ("Dim (35 %)", {"light": 35.0}),
          ("Blurry (+2.5 px)", {"blur": 2.5}),
          ("Tag 40 % hidden", {"hidden": 40.0}))


def clean(d):
    """Any dict -> a complete, valid realism dict (bad / missing values -> default, out of range -> clamped)."""
    d = d if isinstance(d, dict) else {}
    out = {}
    for k, (_, dv, lo, hi, _f, _t) in FIELDS.items():
        v = d.get(k, dv)
        if isinstance(v, bool):
            v = dv
        try:
            v = float(v)
        except (TypeError, ValueError):
            v = dv
        out[k] = dv if v != v else min(hi, max(lo, v))
    return out


def is_default(r):
    r = clean(r)
    return all(abs(r[k] - DEFAULTS[k]) < 1e-9 for k in DEFAULTS)


def describe(r):
    """Short plain text of what is changed ('normal camera' when nothing)."""
    r = clean(r)
    parts = []
    for k, (lab, dv, _lo, _hi, fmt, _t) in FIELDS.items():
        if abs(r[k] - dv) > 1e-9:
            parts.append("%s %s" % (lab.lower(), (fmt % r[k]).replace(" %%", "%")))
    return ", ".join(parts) if parts else "normal camera"


def camera_args(r):
    """UI units -> C270SimCamera.set_effects keyword arguments."""
    r = clean(r)
    return {"noise": r["noise"], "light": r["light"] / 100.0, "blur_px": r["blur"], "hidden": r["hidden"] / 100.0}


def apply(camera, r):
    camera.set_effects(**camera_args(r))


def tag_patches(K, T_world_cam, cubes, edge, W=1280, H=720, tag_m=0.050, sides=False):
    """cubes: [4x4 world<-cube pose] -> [(u, v, w_px, h_px)] ideal pixels: the TOP tag of each cube (sides=True: every face that
    looks at the camera). The tag area includes its white margin (a face is 50 mm). Tags outside the frame are dropped; w is
    foreshortened by the viewing angle."""
    T_wc = np.asarray(T_world_cam, float)
    Tinv = np.linalg.inv(T_wc)
    cam_pos = T_wc[:3, 3]
    out = []
    for T in cubes:
        T = np.asarray(T, float)
        for ax in range(3):
            for sgn in (1.0, -1.0):
                n = sgn * T[:3, ax]
                if (ax == 2 and sgn < 0) or (not sides and not (ax == 2 and sgn > 0)):
                    continue                                     # bottom face / side faces
                c = T[:3, 3] + n * edge / 2
                view = cam_pos - c
                d = float(np.linalg.norm(view))
                cosv = float(n @ view) / d
                if cosv < 0.2:
                    continue
                pc = Tinv @ np.append(c, 1.0)
                if pc[2] <= 1e-6:
                    continue
                u, v = K[0][0] * pc[0] / pc[2] + K[0][2], K[1][1] * pc[1] / pc[2] + K[1][2]
                if -20 <= u <= W + 20 and -20 <= v <= H + 20:
                    s_px = K[0][0] * tag_m / pc[2]
                    out.append((float(u), float(v), float(s_px * max(0.45, cosv)), float(s_px)))
    return out


def degrade_preview(bgr, r, rng, patches=None, scale=1.0):
    """The slider effects on an already rendered picture (the idle camera view): same look, no lens / JPEG model.
    scale = preview width / 1280 (patch positions and blur are given in 1280 px units)."""
    r = clean(r)
    if is_default(r):
        return bgr
    x = np.ascontiguousarray(bgr.copy())
    if r["hidden"] > 0 and patches:
        for (u, v, sw, sh) in patches:
            hw, hh = sw * scale / 2.0, sh * scale / 2.0
            cv2.rectangle(x, (int(round(u * scale - hw - 1)), int(round(v * scale - hh - 1))),
                          (int(round(u * scale - hw + r["hidden"] / 100.0 * sw * scale + 1)), int(round(v * scale + hh + 1))),
                          (48, 48, 52), -1)
    x = x.astype(np.float32)
    sig = (0.8 + r["blur"]) * scale
    if sig > 0.3:
        x = cv2.GaussianBlur(x, (0, 0), sig)
    x *= r["light"] / 100.0
    s = r["noise"]
    if s > 0:
        var = (2.5 * s) ** 2 + 0.04 * s * s * np.clip(x, 0, 255)
        x += rng.standard_normal(x.shape).astype(np.float32) * np.sqrt(var)
    return np.clip(x, 0, 255).astype(np.uint8)
