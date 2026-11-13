"""Fixture data for the PDF session pages (no simulator needed). SIMULATION ONLY.

make_session() -> {"events", "records", "catches", "stats"}: 4 commands (typed place, AI-understood stack with one unticked step,
a question, a failure), 3 arm task records with full "calc" blocks, 2 belt catches (one with a rejected frame).
"""
import copy
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
import sys  # noqa: E402

sys.path.insert(0, ROOT)
from sim import session_log as sl  # noqa: E402
from sim import stats as st  # noqa: E402


def _T(x, y, z, yaw=0.0):
    c, s = np.cos(yaw), np.sin(yaw)
    return [[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def make_calc(name="red", ok=True, grasp=True, stack=False):
    rows = []
    names = ["motion", "clearance", "kinematic", "grasp", "time"]
    w = [0.3, 0.2, 0.2, 0.2, 0.1]
    for k in range(8):
        norm = [round(0.05 * k + 0.1 * j % 0.7, 3) for j in range(5)]
        tot = sum(a * b for a, b in zip(w, norm))
        rows.append({"id": "task01-c%02d" % k, "yaw_deg": -45 + 12 * k, "faces": "+x/-x", "reject": "NEIGHBOR_COLLISION" if k in (6, 7) else "",
                     "total": None if k in (6, 7) else tot, "norm": [] if k in (6, 7) else norm, "raw": [None] * 5})
    c = {"version": 1, "cube": 1, "cube_name": name, "action": "stack" if stack else "place", "src_pick": "perception (camera, tags 0,2, 3/3 frames)",
         "K": [[820.0, 0, 320.0], [0, 821.0, 240.0], [0, 0, 1]], "dist": [0.01, -0.02, 0, 0, 0], "T_base_cam": _T(0.52, 0.0, 0.62, 3.1),
         "n_frames": 3, "cube_tag_ids": [0, 1, 2, 3, 4, 5], "max_reproj_rms_px": 2.0,
         "perception": {"valid_frames": 3, "tags_used": [0, 2], "tags_by_frame": [[0, 2], [0, 2], [0, 2]], "rms_px": [0.31, 0.28, 0.35],
                        "bad_frames": [], "T_cam_cube": _T(0.01, -0.02, 0.45, 0.2),
                        "est_base": {"x_m": 0.3751, "y_m": 0.0498, "z_m": 0.027, "yaw_deg": 12.3}},
         "target": {"x_m": 0.35, "y_m": 0.315, "z_m": 0.029, "yaw_deg": 0.0, "src": "zone 2 slot (0.350, 0.315) from workspace.yaml place_zones", "action": "place"},
         "grasp": {"n_candidates": 8, "n_feasible": 6, "selected_id": "task01-c00", "chosen_id": "task01-c01" if grasp else "task01-c00",
                   "rows": rows, "weights": w, "names": names, "chosen_rank_feasible": 2, "place_rejects": {"NO_IK": 1}},
         "place": {"err_mm": 1.4 if ok else 38.0, "yaw_err_deg": 0.6, "tol_mm": 10.0, "upright": ok, "outcome": "SUCCESS" if ok else "PLACE_FAIL",
                   "stack_z_err_mm": 0.8 if stack else "", "stack_z_tol_mm": 10.0, "grasp_offset_mm": 0.9, "final_xy_m": [0.35, 0.315], "final_yaw_deg": 0.4}}
    return c


def make_record(idx, text, ok=True, stack=False, action=None):
    rec = {"run": idx, "task_idx": idx, "task_text": text, "action": action or ("stack" if stack else "place"), "cube": 1, "cube_name": "red",
           "true_x": 0.3749, "true_y": 0.0501, "true_yaw_deg": 12.0, "est_x": 0.3751, "est_y": 0.0498, "est_yaw_deg": 12.3,
           "pos_err_mm": 0.4, "yaw_err_deg": 0.3, "outcome": "SUCCESS" if ok else "PLACE_FAIL", "detail": "" if ok else "cube tipped over",
           "place_err_mm": 1.4 if ok else 38.0, "cycle_s": 14.2 + idx, "upright": ok, "stack_z_err_mm": "", "grasp_offset_mm": 0.9}
    rec["calc"] = make_calc(ok=ok, stack=stack)
    return rec


def make_catches():
    with open(os.path.join(HERE, "data", "belt_catches_sample.json"), encoding="utf-8") as f:
        cs = json.load(f)["catches"]
    bad = copy.deepcopy(cs[0])
    bad["frames"][3]["used"] = False
    bad["frames"][3]["resid_m"] = 0.0041
    bad["frames"][3]["s_m"] += 0.0041
    bad["fit"]["rejected_frames"] = [3]
    bad["fit"]["n_used"] = 4
    return [bad, cs[1]]


def make_session():
    lg = sl.SessionLog(clock=iter([1000.0 + k * 3.1 for k in range(400)]).__next__)
    lg.add("session_start")
    # 1 typed, rules, confirmed, ok
    lg.add("command", text="put the red cube in zone 2", source="text")
    lg.add("understood", text="put the red cube in zone 2", by="rules", echo="1) place red (cube 1) in zone 2", errors=[], say="")
    lg.add("proposal", question="Here is my plan. Shall I do it?", rows=["place red (cube 1) in zone 2"], by="rules")
    lg.add("confirm", kept=1, total=1, auto=False)
    t1 = {"action": "place", "cube": 1, "zone": 2, "onto": None, "text": "put the red cube in zone 2"}
    lg.add("run_start", text="put the red cube in zone 2", source="text", tasks=["place red (cube 1) in zone 2"], tasks_data=[t1])
    lg.add("task", idx=1, text="place red (cube 1) in zone 2", outcome="SUCCESS", detail="", place_err_mm=1.4, cycle_s=15.2, action="place")
    lg.add("run_done", ok=True, n_ok=1, n_total=1, dt_s=21.4)
    # 2 voice, AI guess, one step unticked
    lg.add("command", text="stack the green on the blue then the red", source="voice")
    lg.add("understood", text="x", by="ollama", echo="1) stack green on blue; 2) stack red on green", errors=[], say="")
    lg.add("proposal", question="Did you mean:", rows=["stack green (cube 2) on blue (cube 3)", "stack red (cube 1) on green (cube 2)"], by="ollama")
    lg.add("confirm", kept=1, total=2, auto=False)
    lg.add("run_start", text="stack the green on the blue then the red", source="voice", tasks=["stack green on blue"],
           tasks_data=[{"action": "stack", "cube": 2, "zone": None, "onto": 3, "text": ""}])
    lg.add("task", idx=1, text="stack green (cube 2) on blue (cube 3)", outcome="SUCCESS", detail="", place_err_mm=2.1, cycle_s=16.0, action="stack")
    lg.add("run_done", ok=True, n_ok=1, n_total=1, dt_s=22.0)
    # 3 question
    lg.add("question", text="where is the red cube?", qkind="where", answer="The red cube is in zone 2.")
    # 4 failure
    lg.add("command", text="put the blue cube in zone 1", source="text")
    lg.add("understood", text="x", by="rules", echo="1) place blue in zone 1", errors=[], say="")
    lg.add("proposal", question="Here is my plan. Shall I do it?", rows=["place blue (cube 3) in zone 1"], by="rules")
    lg.add("confirm", kept=1, total=1, auto=True)
    lg.add("run_start", text="put the blue cube in zone 1", source="text", tasks=["place blue (cube 3) in zone 1"],
           tasks_data=[{"action": "place", "cube": 3, "zone": 1, "onto": None, "text": ""}])
    lg.add("task", idx=1, text="place blue (cube 3) in zone 1", outcome="NO_FEASIBLE", detail="no feasible grasp (NEIGHBOR_COLLISION)", place_err_mm=None, cycle_s=3.0, action="place")
    lg.add("run_done", ok=False, n_ok=0, n_total=1, dt_s=5.0)
    lg.add("command", text="stop that", source="text")
    lg.add("stop", where="busy")
    recs = [make_record(1, "place red (cube 1) in zone 2"), make_record(2, "stack green (cube 2) on blue (cube 3)", stack=True),
            make_record(3, "place blue (cube 3) in zone 1", ok=False)]
    recs[2]["outcome"] = "PLACE_FAIL"
    return {"events": lg.events, "records": recs, "catches": make_catches(), "stats": st.summarize(recs), "log": lg}
