"""Session story + calculation sheets in the PDF report (fixture data, no simulator). SIMULATION ONLY.
Reads the PDF back with PyMuPDF (pip install pymupdf; dev dependency, see requirements.txt)."""
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)
pytest.importorskip("matplotlib")
fitz = pytest.importorskip("fitz", reason="PyMuPDF needed to read the PDF back (pip install pymupdf)")
import session_fixture as sf  # noqa: E402
from sim.report_pdf import build_report  # noqa: E402


def _text(path):
    d = fitz.open(path)
    pages = [p.get_text() for p in d]
    d.close()
    return pages


def _session():
    s = sf.make_session()
    s.pop("log")
    return s


def test_full_session_pdf_pages_and_text(tmp_path):
    out = build_report([], str(tmp_path), session=_session())
    pages = _text(out)
    # cover, story (1), 3 task sheets, 2 catches x 2 sheets, appendix
    assert len(pages) == 1 + 1 + 3 + 4 + 1
    allt = "\n".join(pages)
    assert "Page skipped" not in allt
    assert "Session story" in pages[1]
    assert "put the red cube in zone 2" in pages[1] and "AI guess" in pages[1] and "where is the red cube" in pages[1]
    assert "Task 1 calculation sheet" in pages[2] and "T_base_cam" in pages[2] and "CHOSEN" in pages[2]
    assert "Conveyor catch" in pages[5] and "REJECTED" in pages[5] and "least-squares" in pages[5].lower()
    assert "Intercept time" in pages[6] and "Tracking equation" in pages[6]
    assert "Session" in pages[0]                                 # cover mentions the session


def test_story_is_before_kinematics_pages(tmp_path):
    import glob
    logs = sorted(glob.glob(os.path.join(ROOT, "results", "kin_logs", "*.txt")))[:1]
    if not logs:
        pytest.skip("no kin logs available")
    pages = _text(build_report(logs, str(tmp_path), session=_session()))
    first_story = next(i for i, t in enumerate(pages) if "Session story" in t)
    first_runs = next(i for i, t in enumerate(pages) if "Runs table" in t or "Summary" in t[:80])
    assert first_story < first_runs


def test_empty_and_odd_sessions_do_not_raise(tmp_path):
    for sess in ({"events": [], "records": [], "catches": []},
                 {"events": [{"i": 0, "kind": "command", "text": "hi", "dt": 0.0, "t": "x", "source": "text"}], "records": [{"calc": {}}, {}],
                  "catches": [{}, {"fit": None, "frames": None}]}):
        out = build_report([], str(tmp_path), session=sess)
        pages = _text(out)
        assert pages and "Page skipped" not in "\n".join(pages)


def test_long_story_flows_over_pages(tmp_path):
    s = _session()
    base = [e for e in s["events"] if e["kind"] in ("command", "understood", "proposal", "confirm", "run_start", "task", "run_done")]
    s["events"] = base * 8
    pages = _text(build_report([], str(tmp_path), session=s))
    assert sum("Session story" in t for t in pages) >= 2
    assert any("(continued)" in t for t in pages)


def test_two_reports_same_second_do_not_overwrite(tmp_path):
    a = build_report([], str(tmp_path), session=_session())
    b = build_report([], str(tmp_path), session=_session())
    assert a != b and os.path.exists(a) and os.path.exists(b)
