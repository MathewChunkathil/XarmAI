"""Hard-abort exception for the STOP NOW button / ESC key.  SIMULATION ONLY.

EmergencyStop derives from BaseException on purpose: the many `except Exception` blocks of the pipeline must not
swallow it. It is raised from the SimWorld step hook (sim_app.App.on_step) and caught once, in the app's command loop.
"""


class EmergencyStop(BaseException):
    """STOP NOW pressed: unwind the running task immediately (the arm stays where it is)."""
