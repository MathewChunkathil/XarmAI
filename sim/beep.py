"""Short, non-blocking beeps that mark the start and end of voice listening (Windows winsound).  SIMULATION UI helper.

    beep.beep("start")      # higher tone, ~90 ms     beep.beep("end")   # lower tone
Does nothing when disabled (setting), when not on Windows, or when no sound device exists.
"""
import sys
import threading

enabled = True
TONES = {"start": (988, 90), "end": (660, 110)}        # (Hz, ms)


def available() -> bool:
    return sys.platform == "win32"


def beep(kind: str = "start") -> bool:
    """Fire and forget. True when a beep thread was started."""
    if not enabled or not available() or kind not in TONES:
        return False
    hz, ms = TONES[kind]

    def run():
        try:
            import winsound
            winsound.Beep(hz, ms)
        except Exception:                                # noqa: BLE001  (no sound device)
            pass
    threading.Thread(target=run, daemon=True).start()
    return True
