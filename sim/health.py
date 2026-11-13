"""Startup health check: mic, GPU, Ollama, calibration, voice model (no GUI imports).  SIMULATION ONLY.

Every check returns a Check(key, label, level, detail, fix) where level is "ok" | "warn" | "bad" | "wait" and `fix` is the
id of a fix button ("" = nothing to press). The app shows green / amber / red ticks and runs the fix when pressed.
All environment access goes through small functions that tests replace (no network / GPU needed to test).
"""
import json
import os
import shutil
import subprocess
import urllib.request
from dataclasses import dataclass

FIX_LABELS = {"start_ollama": "Start Ollama", "pull_model": "Download model", "recheck": "Check again",
              "recalibrate": "Calibrate now", "load_voice": "Load voice model"}
LEVEL_RANK = {"ok": 0, "wait": 1, "warn": 2, "bad": 3}


@dataclass
class Check:
    key: str
    label: str
    level: str          # ok | warn | bad | wait
    detail: str = ""
    fix: str = ""       # fix id (FIX_LABELS) or ""

    @property
    def fix_label(self):
        return FIX_LABELS.get(self.fix, "")


def worst(checks):
    return max((c.level for c in checks), key=lambda lv: LEVEL_RANK[lv], default="ok")


# ---------------------------------------------------------------- environment access (replaceable in tests)
def http_get_json(url, timeout=2.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def cuda_device_count():
    try:
        import ctranslate2
        return int(ctranslate2.get_cuda_device_count())
    except Exception:
        pass
    try:
        out = subprocess.run(["nvidia-smi", "-L"], capture_output=True, text=True, timeout=4,
                             creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        return sum(1 for ln in out.stdout.splitlines() if ln.startswith("GPU "))
    except Exception:
        return 0


def find_ollama():
    p = shutil.which("ollama")
    if p:
        return p
    for base in (os.environ.get("LOCALAPPDATA", ""), os.environ.get("ProgramFiles", "")):
        c = os.path.join(base, "Programs", "Ollama", "ollama.exe") if base else ""
        if c and os.path.exists(c):
            return c
    return None


# ---------------------------------------------------------------- the checks
def check_mic(mic_name="", mic_error=""):
    if mic_name:
        return Check("mic", "Microphone", "ok", mic_name)
    return Check("mic", "Microphone", "bad", mic_error or "no microphone found", "recheck")


def check_gpu(count_fn=cuda_device_count):
    n = count_fn()
    if n > 0:
        return Check("gpu", "GPU (voice)", "ok", "%d CUDA device%s" % (n, "" if n == 1 else "s"))
    return Check("gpu", "GPU (voice)", "warn", "no CUDA GPU - voice runs on the CPU (slower)")


def check_ollama(url="http://localhost:11434", model="qwen2.5:3b", get_fn=http_get_json, find_fn=find_ollama):
    try:
        tags = get_fn(url.rstrip("/") + "/api/tags", 2.0)
    except Exception:
        return Check("ollama", "Brain (Ollama)", "warn", "not running - rules only", "start_ollama" if find_fn() else "")
    have = [m.get("name", "") for m in tags.get("models", [])]
    if any(n == model or n.split(":")[0] == model for n in have):
        return Check("ollama", "Brain (Ollama)", "ok", "%s ready" % model)
    return Check("ollama", "Brain (Ollama)", "warn", "running, model %s missing" % model, "pull_model")


def check_calibration(calibrated, state="none", error=None):
    if calibrated:
        return Check("calib", "Calibration", "ok", "camera calibrated")
    if state == "running":
        return Check("calib", "Calibration", "wait", "calibrating in the background ...")
    if state in ("error", "failed"):
        return Check("calib", "Calibration", "bad", "failed: %s" % (error or "unknown"), "recalibrate")
    return Check("calib", "Calibration", "warn", "not calibrated yet", "recalibrate")


def check_voice_model(status="idle", error="", present=True, device=""):
    if status == "ready":
        return Check("voice", "Voice model", "ok", ("ready (%s)" % device) if device else "ready")
    if status == "loading":
        return Check("voice", "Voice model", "wait", "loading ...")
    if status == "error":
        return Check("voice", "Voice model", "bad", error or "failed to load", "load_voice")
    return Check("voice", "Voice model", "warn" if present else "bad",
                 "not loaded" if present else "not downloaded yet (first use downloads it)", "load_voice")


# ---------------------------------------------------------------- fixes
def start_ollama(find_fn=find_ollama, popen=subprocess.Popen):
    """Start `ollama serve` detached (no console window). -> (ok, message)."""
    exe = find_fn()
    if not exe:
        return False, "ollama is not installed (https://ollama.com)"
    try:
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0) | getattr(subprocess, "DETACHED_PROCESS", 0)
        popen([exe, "serve"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL,
              creationflags=flags)
        return True, "starting Ollama ... (check again in a few seconds)"
    except OSError as e:
        return False, "could not start Ollama: %s" % e


def pull_model(model, find_fn=find_ollama, popen=subprocess.Popen):
    """Download the model in the background (`ollama pull`). -> (ok, message)."""
    exe = find_fn()
    if not exe:
        return False, "ollama is not installed"
    try:
        popen([exe, "pull", model], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL,
              creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        return True, "downloading %s in the background (a few GB, can take minutes)" % model
    except OSError as e:
        return False, "could not run ollama: %s" % e
