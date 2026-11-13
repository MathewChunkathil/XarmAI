"""TaskRunner._calc_grasp: the grasp table that the PDF calculation sheet prints (fake candidates, no simulator). SIMULATION ONLY."""
import json
import math
import os
import sys
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from sim import session_log as sl  # noqa: E402
from sim.task_runner import TaskRunner  # noqa: E402


def _cand(k, rejected=False):
    score = NS(total=0.1 * k, normalised=[0.1 * k] * 5, raw=[None] * 5, weights=[0.0] * 5 if rejected else [0.3, 0.2, 0.2, 0.2, 0.1],
               names=["motion", "clearance", "kinematic", "grasp", "time"])
    return NS(candidate_id="task01-c%02d" % k, grasp_yaw_rad=math.radians(10 * k), contact_faces="+x/-x", status=1 if rejected else 0,
              rejection_reason="NEIGHBOR_COLLISION" if rejected else "", score=score)


def test_grasp_table_rows_weights_and_json():
    cands = [_cand(0), _cand(1), _cand(2, rejected=True)]
    res = NS(selected_id="task01-c00", ranked=cands[:2])
    g = TaskRunner._calc_grasp(cands, res)
    assert g["n_candidates"] == 3 and g["n_feasible"] == 2 and g["selected_id"] == "task01-c00"
    assert g["weights"] == [0.3, 0.2, 0.2, 0.2, 0.1] and len(g["names"]) == 5
    rows = {r["id"]: r for r in g["rows"]}
    assert rows["task01-c02"]["total"] is None and rows["task01-c02"]["reject"] == "NEIGHBOR_COLLISION" and rows["task01-c02"]["norm"] == []
    assert rows["task01-c01"]["total"] == 0.1 and rows["task01-c01"]["yaw_deg"] == 10.0
    json.dumps(sl.clean(g))                                      # stays JSON-serialisable (session file, PDF thread)
