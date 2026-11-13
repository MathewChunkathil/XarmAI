"""Settings (remembered UI state) and startup health check. Run: python -m pytest tests/unit/test_settings_health.py"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from sim import health, settings  # noqa: E402


# ---------------------------------------------------------------- settings
def test_defaults_when_missing(tmp_path):
    s = settings.load(str(tmp_path / "nope.json"))
    assert s == settings.clean({})
    assert s["text_scale"] == 1.0 and s["high_contrast"] is False and s["show_tour"] is True


def test_roundtrip(tmp_path):
    p = str(tmp_path / "sub" / "s.json")
    s = settings.load(p)
    s.update(text_scale=1.3, high_contrast=True, details_open=True, viewport=[1366, 768], playback_speed=2.0)
    s["belt"].update(speed_cm_s=4.5, auto_catch=True, catch_zone=3, feed_cube=2)
    s["voice"]["speak_replies"] = False
    s["start_layout"] = {"1": [400.0, 20.0, 15.0]}
    assert settings.save(s, p)
    assert settings.load(p) == settings.clean(s)
    assert settings.load(p)["belt"]["speed_cm_s"] == 4.5


def test_bad_values_repaired(tmp_path):
    p = tmp_path / "s.json"
    p.write_text(json.dumps({"text_scale": "huge", "high_contrast": 1, "playback_speed": 99, "viewport": [5, 5],
                             "belt": {"speed_cm_s": 99, "catch_zone": "x"}, "voice": 3, "start_layout": {"a": [1]}}))
    s = settings.load(str(p))
    assert s["text_scale"] == 1.0 and s["high_contrast"] is False and s["playback_speed"] == 1.0
    assert s["viewport"] is None and s["belt"]["speed_cm_s"] == 3.0 and s["belt"]["catch_zone"] == 1
    assert s["voice"]["speak_replies"] is True and s["start_layout"] is None


def test_corrupt_file(tmp_path):
    p = tmp_path / "s.json"
    p.write_text("{not json")
    assert settings.load(str(p)) == settings.clean({})


def test_text_scale_snaps_and_steps():
    assert settings.clean({"text_scale": 1.12})["text_scale"] == 1.15
    assert settings.step_text_scale(1.0, +1) == 1.15
    assert settings.step_text_scale(1.0, -1) == 0.85
    assert settings.step_text_scale(0.85, -1) == 0.85
    assert settings.step_text_scale(1.5, +1) == 1.5


def test_unknown_keys_kept():
    assert settings.clean({"future": 7})["future"] == 7


# ---------------------------------------------------------------- health
def test_mic():
    assert health.check_mic("USB mic").level == "ok"
    c = health.check_mic("", "no microphone (x)")
    assert c.level == "bad" and c.fix == "recheck" and c.fix_label == "Check again"


def test_gpu():
    assert health.check_gpu(lambda: 1).level == "ok"
    assert health.check_gpu(lambda: 0).level == "warn"


def test_ollama_states():
    ok = health.check_ollama(get_fn=lambda u, t: {"models": [{"name": "qwen2.5:3b"}]}, find_fn=lambda: "x")
    assert ok.level == "ok"
    miss = health.check_ollama(get_fn=lambda u, t: {"models": [{"name": "llama3:8b"}]}, find_fn=lambda: "x")
    assert miss.level == "warn" and miss.fix == "pull_model"

    def boom(u, t):
        raise OSError("refused")
    off = health.check_ollama(get_fn=boom, find_fn=lambda: "C:/ollama.exe")
    assert off.level == "warn" and off.fix == "start_ollama"
    assert health.check_ollama(get_fn=boom, find_fn=lambda: None).fix == ""


def test_calibration_and_voice():
    assert health.check_calibration(True).level == "ok"
    assert health.check_calibration(False, "running").level == "wait"
    c = health.check_calibration(False, "error", "boom")
    assert c.level == "bad" and c.fix == "recalibrate" and "boom" in c.detail
    assert health.check_voice_model("ready", device="GPU").level == "ok"
    assert health.check_voice_model("loading").level == "wait"
    assert health.check_voice_model("error", "x").fix == "load_voice"
    assert health.check_voice_model("idle", present=False).level == "bad"


def test_worst():
    cs = [health.Check("a", "A", "ok"), health.Check("b", "B", "warn"), health.Check("c", "C", "wait")]
    assert health.worst(cs) == "warn"
    assert health.worst([]) == "ok"


def test_start_ollama_uses_popen():
    calls = []
    ok, msg = health.start_ollama(find_fn=lambda: "ollama.exe", popen=lambda *a, **k: calls.append(a))
    assert ok and calls and calls[0][0] == ["ollama.exe", "serve"]
    ok, msg = health.start_ollama(find_fn=lambda: None, popen=lambda *a, **k: calls.append(a))
    assert not ok and "not installed" in msg
