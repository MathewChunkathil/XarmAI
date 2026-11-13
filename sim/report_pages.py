"""PDF report pages for a whole session: story, per-task calculation sheets, conveyor calculation sheets.  SIMULATION ONLY.

Used by sim/report_pdf.build_report(..., session=...). Every page function takes the report `doc` (sim.report_pdf._Doc) and plain
data (session events, task records with their "calc" block, belt catch records), so it can be tested without the app.
Design tokens (same as the kinematics pages): INK text, LABEL for small captions (contrast >= 6:1 on white), Okabe-Ito colours.
Outcome is never shown by colour alone: every result carries a word (OK / FAILED / STOPPED).
"""
import math
import textwrap

import numpy as np
from matplotlib.patches import Rectangle

from sim import report_pdf as rp
from sim import session_log as sl

INK, GRID = rp.INK, rp.GRID
LABEL = "#4a5563"          # captions (6.7:1 on white)
OK_COL, BAD_COL, WARN_COL, ACC = "#007a5a", "#b8470a", "#8a5d00", "#0072B2"      # text-safe versions of the Okabe-Ito colours
PANEL_BG = "#f5f7fa"
FS_BODY, FS_SMALL, FS_MONO = 9.0, 8.0, 7.6
LH = 0.0215                # text line height in figure fraction at 9 pt


def _f(v, fmt="%.2f", dash="-"):
    try:
        if v is None or v == "" or (isinstance(v, float) and not math.isfinite(v)):
            return dash
        return fmt % v
    except (TypeError, ValueError):
        return dash


def _mm(v, fmt="%.1f"):
    return _f(None if v is None else 1000.0 * v, fmt)


def _wrap(s, width):
    return textwrap.wrap(str(s), width) or [""]


def _verdict(ok):
    return ("OK", OK_COL) if ok is True else (("FAILED", BAD_COL) if ok is False else ("-", LABEL))


def _panel(f, x, y, w, h, title):
    """Light box with a title; returns nothing, draw text / axes inside with figure coordinates."""
    f.add_artist(Rectangle((x, y), w, h, transform=f.transFigure, fc=PANEL_BG, ec=GRID, lw=0.8, zorder=-10))
    f.text(x + 0.010, y + h - 0.016, title, fontsize=10, fontweight="bold", color=INK, va="center")


def _mat(M, fmt="%8.4f"):
    return "\n".join("[" + " ".join(fmt % v for v in row) + " ]" for row in np.asarray(M, float))


def _mono(f, x, y, text, fs=FS_MONO, color=INK, **kw):
    f.text(x, y, text, family="monospace", fontsize=fs, va="top", color=color, linespacing=1.3, **kw)


# ============================================================================================ session story
def _entry_lines(e, width=112):
    """One story entry -> (header, [(text, colour, bold)]) all plain strings."""
    src = sl.SOURCE_LABEL.get(e["source"], e["source"] or "")
    if e["kind"] == "system":
        head = "%s%s" % (e["text"], (" - " + e["outcome"]) if e["outcome"] else "")
        return head, []
    if e["kind"] == "question":
        return "asked: \"%s\"" % e["text"], [("Answer: " + e["outcome"], INK, False)]
    head = "%s: \"%s\"" % (src or "said", e["text"])
    body = []
    if e["echo"] or e["by"]:
        body.append(("Understood by %s:  %s" % (sl.BY_LABEL.get(e["by"], e["by"] or "-"), e["echo"] or "-"), INK, False))
    if e["proposal"] and e["decision"] not in ("",):
        body.append(("Plan card: " + " | ".join("%d) %s" % (i + 1, r) for i, r in enumerate(e["proposal"])), LABEL, False))
    if e["decision"] and e["decision"] != "asked":
        body.append(("Confirmation: " + e["decision"], INK, False))
    for t in e["tasks"]:
        oc = t.get("outcome", "")
        ok = oc == "SUCCESS"
        bits = [oc if not ok else "OK"]
        if t.get("place_err_mm") not in (None, ""):
            bits.append("place error %s mm" % _f(t["place_err_mm"], "%.1f"))
        if t.get("cycle_s") not in (None, ""):
            bits.append("%s s" % _f(t["cycle_s"], "%.1f"))
        if t.get("detail") and not ok:
            bits.append(str(t["detail"])[:70])
        body.append(("   step %s: %s   [%s]" % (t.get("idx", "?"), t.get("text", ""), ", ".join(bits)), OK_COL if ok else BAD_COL, False))
    for n in e["notes"][:3]:
        body.append(("Note: " + n, WARN_COL, False))
    if e["outcome"]:
        word, col = _verdict(e["ok"])
        extra = ("   (%.1f s)" % e["dur_s"]) if e.get("dur_s") else ""
        body.append(("Result: %s - %s%s" % (word, e["outcome"], extra), col, True))
    out = []
    for txt, col, bold in body:
        for k, ln in enumerate(_wrap(txt, width)):
            out.append(((ln if k == 0 else "      " + ln), col, bold))
    return head, out


def page_story(doc, events, stats=None, title="Session story"):
    """Timeline of every command. Entries flow over as many pages as needed (an entry is never split)."""
    story = sl.build_story(events)
    cmds = [e for e in story if e["kind"] == "command"]
    n_ok = sum(1 for e in cmds if e["ok"] is True)
    sub = "what was said or typed, how it was understood, the confirmation, the tasks and the outcome   |   %d command%s, %d worked" % (
        len(cmds), "" if len(cmds) == 1 else "s", n_ok)
    pages = 0
    i = 0
    if not story:
        f = doc.fig(title, sub)
        f.text(0.06, 0.78, "No commands were given in this session.", fontsize=11, color=LABEL)
        doc.save(f)
        return 1
    while i < len(story):
        pages += 1
        f = doc.fig(title if pages == 1 else title + " (continued)", sub)
        y = 0.88
        if pages == 1 and stats and stats.get("n"):
            f.text(0.04, y, "Session numbers:  %d arm task%s,  %.0f %% OK,  mean place error %s mm,  mean time per task %s s" % (
                stats["n"], "" if stats["n"] == 1 else "s", stats["success_pct"], _f(stats.get("mean_place_err_mm"), "%.1f"),
                _f(stats.get("mean_cycle_s"), "%.1f")), fontsize=9.5, fontweight="bold", color=INK, va="center")
            y -= 0.04
        f.add_artist(rp.plt.Line2D([0.128, 0.128], [0.06, y + 0.01], color=GRID, lw=1.6, transform=f.transFigure, zorder=0))
        while i < len(story):
            e = story[i]
            head, body = _entry_lines(e)
            need = LH * (1 + len(body)) + 0.018
            if y - need < 0.06 and y < 0.86:
                break
            ok_col = {True: OK_COL, False: BAD_COL}.get(e["ok"], LABEL)
            f.text(0.04, y, "%.1f s" % e["dt"], fontsize=FS_SMALL, color=LABEL, va="top", family="monospace")
            f.text(0.04, y - LH * 0.9, "#%d" % e["n"], fontsize=FS_SMALL, color=LABEL, va="top")
            f.add_artist(rp.plt.Line2D([0.128], [y - 0.004], marker="o", ms=7, color=ok_col, transform=f.transFigure, zorder=3,
                                       markeredgecolor="white"))
            f.text(0.145, y, head[:150], fontsize=FS_BODY + 0.5, fontweight="bold", color=INK, va="top")
            yy = y - LH
            for txt, col, bold in body:
                f.text(0.155, yy, txt[:170], fontsize=FS_SMALL + 0.5, color=col, va="top", fontweight="bold" if bold else "normal")
                yy -= LH * 0.95
            y -= need
            i += 1
        doc.save(f)
        if pages > 40:
            break
    return pages


# ============================================================================================ per-task calc sheets
def is_task_sheet(rec):
    return isinstance(rec, dict) and isinstance(rec.get("calc"), dict) and rec.get("action") in ("place", "stack", "moveto") \
        and rec.get("outcome") not in ("SKIPPED", None, "")


def page_task_calc(doc, rec, n_of="", dt_hint=None):
    """One calculation sheet for one place / stack task: 1 camera -> pose, 2 camera -> robot base, 3 grasp choice, 4 result."""
    c = rec["calc"]
    ok = rec.get("outcome") == "SUCCESS"
    word, col = _verdict(ok)
    ttl = "Task %s calculation sheet  |  %s" % (rec.get("task_idx", "?"), rec.get("task_text", "")[:70])
    sub = "cube %s   |   outcome %s %s   |   cycle %s s (simulated)   %s" % (
        c.get("cube_name", "-"), word, "" if ok else "(%s)" % rec.get("outcome"), _f(rec.get("cycle_s"), "%.1f"), n_of)
    f = doc.fig(ttl, sub)
    per, K, T_bc = c.get("perception"), c.get("K"), c.get("T_base_cam")
    # ---- 1 camera -> cube pose
    _panel(f, 0.04, 0.50, 0.45, 0.385, "1   Camera image to cube pose  (AprilTags + PnP)")
    if per:
        rms = per.get("rms_px", [])
        lines = ["frames used     : %d of %d (median of the valid ones)" % (per.get("valid_frames", 0), c.get("n_frames", 0)),
                 "tags seen       : %s   (cube carries %s)" % (",".join(map(str, per.get("tags_used", []))) or "-",
                                                             ",".join(map(str, c.get("cube_tag_ids", []))) or "-")]
        if K:
            lines.append("camera matrix K : fx %.1f  fy %.1f  cx %.1f  cy %.1f  [px]" % (K[0][0], K[1][1], K[0][2], K[1][2]))
        lines.append("T_cam_cube (median pose of the cube in the camera frame, metres):")
        _mono(f, 0.052, 0.845, "\n".join(lines))
        _mono(f, 0.062, 0.762, _mat(per["T_cam_cube"]), fs=FS_MONO)
        # RMS bars
        ax = f.add_axes([0.11, 0.545, 0.34, 0.095])
        lim = float(c.get("max_reproj_rms_px", 2.0))
        if rms:
            yy = np.arange(len(rms))
            ax.barh(yy, rms, color=ACC, height=0.55)
            for k, v in enumerate(rms):
                ax.text(v + 0.01 * lim, k, "%.2f px   tags %s" % (v, ",".join(map(str, per["tags_by_frame"][k])) if k < len(per.get("tags_by_frame", [])) else ""),
                        va="center", fontsize=7.5, color=INK)
            ax.axvline(lim, color=BAD_COL, ls="--", lw=1)
            ax.text(lim, len(rms) - 0.45, "limit %.1f px" % lim, color=BAD_COL, fontsize=7.5, ha="right", va="bottom")
            ax.set_yticks(yy)
            ax.set_yticklabels(["frame %d" % (k + 1) for k in yy], fontsize=7.5)
            ax.set_xlim(0, lim * 1.25)
            ax.invert_yaxis()
        ax.set_xlabel("RMS reprojection error [px]", fontsize=7.5)
        ax.tick_params(labelsize=7.5)
        ax.grid(False)
    else:
        f.text(0.06, 0.80, "The cube was not seen by the camera.\nThe robot used its last recorded pose:\n%s" % c.get("src_pick", "-"),
               fontsize=FS_BODY, color=INK, va="top")
    # ---- 2 camera -> base
    _panel(f, 0.04, 0.085, 0.45, 0.40, "2   Camera frame to robot base frame")
    f.text(0.052, 0.435, r"$T_{base\,cube}\;=\;T_{base\,cam}\,\cdot\,T_{cam\,cube}$", fontsize=12, color=INK, va="center")
    if T_bc:
        f.text(0.052, 0.402, "T_base_cam (from the camera calibration, metres):", fontsize=FS_SMALL, color=LABEL, va="center", family="monospace")
        _mono(f, 0.062, 0.388, _mat(T_bc))
    eb = per["est_base"] if per else None
    lines = []
    if eb:
        lines.append("estimated cube centre in the base frame:")
        lines.append("   x %8.1f mm   y %8.1f mm   z %6.1f mm   yaw %7.1f deg" % (1000 * eb["x_m"], 1000 * eb["y_m"], 1000 * eb["z_m"], eb["yaw_deg"]))
        lines.append("   (z snapped to the table / stack level; yaw folded to +-45 deg)")
    lines.append("scoring only (the robot never used it):")
    lines.append("   true  x %8s mm   y %8s mm   yaw %7s deg" % (_f(1000 * rec["true_x"] if rec.get("true_x") not in ("", None) else None, "%.1f"),
                                                                _f(1000 * rec["true_y"] if rec.get("true_y") not in ("", None) else None, "%.1f"),
                                                                _f(rec.get("true_yaw_deg"), "%.1f")))
    lines.append("   pose error  %s mm   yaw error %s deg" % (_f(rec.get("pos_err_mm"), "%.2f"), _f(abs(rec["yaw_err_deg"]) if rec.get("yaw_err_deg") not in ("", None) else None, "%.2f")))
    lines.append("source: " + str(c.get("src_pick", "-"))[:62])
    _mono(f, 0.052, 0.265, "\n".join(lines))
    # ---- 3 grasp choice
    g = c.get("grasp")
    _panel(f, 0.51, 0.34, 0.45, 0.545, "3   Grasp choice  (candidates, scores, winner)")
    if g and g.get("rows"):
        rows = g["rows"]
        feas = sorted([r for r in rows if r["total"] is not None], key=lambda r: (r["total"], r["id"]))
        rej = [r for r in rows if r["total"] is None]
        shown = (feas[:9] + rej[:max(0, 11 - len(feas[:9]))])
        names = g.get("names") or ["motion", "clearance", "kinematic", "grasp", "time"]
        hdr = ["id", "yaw"] + [{"clearance": "clear", "kinematic": "kinem"}.get(n, n) for n in names] + ["total", "result"]
        cells = []
        for r in shown:
            sid = r["id"].split("-")[-1]
            if r["total"] is None:
                cells.append([sid, "%d" % round(r["yaw_deg"])] + ["-"] * 5 + ["-", r["reject"].replace("NEIGHBOR_COLLISION", "neighbour").lower()[:16]])
            else:
                tag = "CHOSEN" if r["id"] == c["grasp"].get("chosen_id") else ("best score" if r["id"] == g.get("selected_id") else "")
                cells.append([sid, "%d" % round(r["yaw_deg"])] + ["%.2f" % v for v in r["norm"]] + ["%.3f" % r["total"], tag])
        ax = f.add_axes([0.52, 0.52, 0.43, 0.315])
        ax.axis("off")
        tb = ax.table(cellText=cells, colLabels=hdr, loc="upper center", cellLoc="center",
                      colWidths=[0.07, 0.07, 0.09, 0.08, 0.09, 0.08, 0.075, 0.095, 0.27])
        tb.auto_set_font_size(False)
        tb.set_fontsize(7.6)
        tb.scale(1, 1.25)
        for (i, j), cell in tb.get_celld().items():
            cell.set_edgecolor(GRID)
            if i == 0:
                cell.set_facecolor("#e6ebf0")
                cell.set_text_props(fontweight="bold")
            else:
                cell.set_facecolor("white")
                if cells[i - 1][-1] == "CHOSEN":
                    cell.set_facecolor("#dff3ea")
                    cell.set_text_props(fontweight="bold")
        w = g.get("weights") or []
        yb = max(0.49, 0.835 - 0.0318 * (len(cells) + 1) - 0.04)
        f.text(0.52, yb, "%d candidates, %d feasible, %d rejected. Scores are normalised 0..1, lower is better." % (
            g.get("n_candidates", len(rows)), g.get("n_feasible", len(feas)), len(rej)), fontsize=FS_SMALL, color=LABEL, va="center")
        f.text(0.52, yb - 0.034, r"$total=\sum_i w_i\,s_i$      weights  $w$ = [%s]" % ", ".join("%.2f" % v for v in w), fontsize=10.5, color=INK, va="center")
        win = next((r for r in rows if r["id"] == g.get("chosen_id")), None)
        if win and win.get("norm") and w:
            terms = "+".join("%.2f*%.2f" % (a, b) for a, b in zip(w, win["norm"]))
            f.text(0.52, yb - 0.068, "winner %s:  %s = %.3f" % (win["id"].split("-")[-1], terms, win["total"]), fontsize=FS_SMALL + 0.4, color=INK,
                   va="center", family="monospace")
        extra = ""
        if g.get("chosen_id") and g.get("chosen_id") != g.get("selected_id"):
            extra = "Best-scoring grasp could not also place; next feasible one used (rank %s)." % g.get("chosen_rank_feasible", "?")
        if g.get("place_rejects"):
            extra += "  Place checks: " + ", ".join("%s x%d" % kv for kv in g["place_rejects"].items())
        if extra:
            for k, ln in enumerate(_wrap(extra, 78)[:2]):
                f.text(0.52, yb - 0.098 - 0.026 * k, ln, fontsize=FS_SMALL, color=WARN_COL, va="center")
    else:
        f.text(0.53, 0.80, "No grasp table: the task stopped before candidates were scored\n(%s)." % (rec.get("detail") or rec.get("outcome", "")),
               fontsize=FS_BODY, color=INK, va="top")
    # ---- 4 result
    _panel(f, 0.51, 0.085, 0.45, 0.24, "4   Target and result")
    t, pl = c.get("target"), c.get("place")
    lines = []
    if t:
        lines.append("target   x %7.1f  y %7.1f  z %6.1f mm   yaw %6.1f deg" % (1000 * t["x_m"], 1000 * t["y_m"], 1000 * t["z_m"], t["yaw_deg"]))
        lines.append("         " + str(t.get("src", ""))[:64])
    if pl:
        lines.append("place error   %s mm   (tolerance %s mm)" % (_f(pl.get("err_mm"), "%.2f"), _f(pl.get("tol_mm"), "%.0f")))
        lines.append("yaw error     %s deg   upright: %s" % (_f(pl.get("yaw_err_deg"), "%.2f"), "yes" if pl.get("upright") else "NO"))
        if pl.get("stack_z_err_mm") not in ("", None):
            lines.append("stack height error %s mm (limit %s mm)" % (_f(pl["stack_z_err_mm"], "%.2f"), _f(pl.get("stack_z_tol_mm"), "%.0f")))
        lines.append("grasp offset  %s mm  (cube centre vs tool centre)" % _f(pl.get("grasp_offset_mm"), "%.2f"))
    else:
        lines.append("no placement happened: %s" % (rec.get("detail") or rec.get("outcome", "")))
    _mono(f, 0.52, 0.29, "\n".join(lines))
    f.text(0.95, 0.10, "%s  %s" % (word, "" if ok else rec.get("outcome", "")), fontsize=11, fontweight="bold", color=col, ha="right", va="center")
    doc.save(f)


def pages_task_calc(doc, records, cap=12):
    sheets = [r for r in records if is_task_sheet(r)]
    n = 0
    for k, r in enumerate(sheets[:cap]):
        page_task_calc(doc, r, n_of="(sheet %d of %d)" % (k + 1, len(sheets)))
        n += 1
    if len(sheets) > cap:                                   # the rest as one compact table
        f = doc.fig("More tasks (compact)", "%d further tasks: the full calculation sheet is in the session JSON" % (len(sheets) - cap))
        rows = [[str(r.get("task_idx", "")), r.get("task_text", "")[:60], r.get("outcome", ""), _f(r.get("pos_err_mm"), "%.1f"),
                 _f(r.get("place_err_mm"), "%.1f"), _f(r.get("cycle_s"), "%.1f")] for r in sheets[cap:cap + 30]]
        ax = f.add_axes([0.04, 0.07, 0.92, 0.78])
        ax.axis("off")
        tb = ax.table(cellText=rows, colLabels=["Task", "What", "Outcome", "Pose err [mm]", "Place err [mm]", "Cycle [s]"], loc="upper center",
                      cellLoc="left", colWidths=[0.06, 0.42, 0.14, 0.12, 0.13, 0.10])
        tb.auto_set_font_size(False)
        tb.set_fontsize(8)
        tb.scale(1, 1.3)
        doc.save(f)
        n += 1
    return n


# ============================================================================================ conveyor calc sheets
def _catch_head(cr):
    r = cr.get("result") or {}
    ok = r.get("outcome") == "SUCCESS"
    return "Conveyor catch %s  |  %s" % (cr.get("idx", "?"), str(cr.get("task", ""))[:72]), ok, r


def page_catch_fit(doc, cr, k=1, n=1):
    """Page A of a catch: the camera frames, the least-squares line, v_est +- sigma against the true speed."""
    ttl, ok, res = _catch_head(cr)
    word, col = _verdict(ok)
    fit, tru, belt = cr.get("fit") or {}, cr.get("true") or {}, cr.get("belt") or {}
    frames = cr.get("frames") or []
    f = doc.fig(ttl, "sheet A: vision tracking and speed estimate   |   %s %s   |   catch %d of %d   |   times are simulated seconds" % (
        word, "" if ok else "(%s)" % res.get("outcome", ""), k, n))
    # plot
    ax = f.add_axes([0.075, 0.47, 0.40, 0.37])
    if frames:
        t = np.array([fr["t_s"] for fr in frames])
        s = 1000 * np.array([fr["s_m"] for fr in frames])
        used = np.array([bool(fr.get("used", True)) for fr in frames])
        ax.plot(t[used], s[used], "o", color=ACC, ms=6, label="frame used")
        if (~used).any():
            ax.plot(t[~used], s[~used], "x", color=BAD_COL, ms=8, mew=2, label="frame rejected")
        if fit.get("v_m_s") is not None:
            tt = np.linspace(t.min() - 0.05, t.max() + 0.05, 50)
            ax.plot(tt, 1000 * (fit["s0_m"] + fit["v_m_s"] * (tt - fit["t_mean_s"])), "-", color=INK, lw=1.2, label="least-squares line")
        if fit.get("t_ref_s") is not None:
            ax.axvline(fit["t_ref_s"], color=LABEL, ls=":", lw=1)
            ax.text(fit["t_ref_s"], 1.0, " t_ref", transform=ax.get_xaxis_transform(), fontsize=7.5, color=LABEL, va="top")
        ax.legend(loc="lower right", fontsize=7.5)
    ax.set_xlabel("sim time t [s]", fontsize=8.5)
    ax.set_ylabel("position along the belt s [mm]", fontsize=8.5)
    ax.set_title("Cube position seen by the camera", fontsize=10)
    ax.tick_params(labelsize=8)
    # equations
    y = 0.405
    f.text(0.04, y, "Straight-line fit (least squares)", fontsize=10, fontweight="bold", color=ACC, va="center")
    eq = [r"$s(t)=s_0+v\,(t-\bar t)$"]
    if fit.get("v_m_s") is not None:
        eq.append(r"$s_0=%.2f\,\mathrm{mm},\quad v=%.2f\,\mathrm{mm/s},\quad \bar t=%.3f\,\mathrm{s}$" % (1000 * fit["s0_m"], 1000 * fit["v_m_s"], fit["t_mean_s"]))
        used_t = [fr["t_s"] for fr in frames if fr.get("used", True)]
        sxx = sum((x - fit["t_mean_s"]) ** 2 for x in used_t) if used_t else None
        eq.append(r"$\sigma_v=\dfrac{\sigma_{res}}{\sqrt{\sum_i (t_i-\bar t)^2}}=\dfrac{%.4f\,\mathrm{mm}}{\sqrt{%.4f\,\mathrm{s^2}}}=%.3f\,\mathrm{mm/s}$" % (
            1000 * fit.get("rms_m", 0.0), sxx if sxx is not None else float("nan"), 1000 * fit.get("sigma_v_m_s", float("nan"))))
    ys = [y - 0.040, y - 0.085, y - 0.150]
    for q, e in enumerate(eq):
        f.text(0.05, ys[q], e, fontsize=11.5, color=INK, va="center")
    yb = ys[len(eq) - 1] - (0.055 if len(eq) > 2 else 0.03)
    if fit.get("v_m_s") is not None:
        verr = tru.get("v_err_m_s")
        sig = fit.get("sigma_v_m_s") or 0.0
        txt = ["v_est = %.2f +- %.3f mm/s     (belt speed true = %s mm/s, scoring only)" % (1000 * fit["v_m_s"], 1000 * sig, _f(None if tru.get("v_m_s") is None else 1000 * tru["v_m_s"], "%.2f")),
               "estimate error = %s mm/s%s" % (_f(None if verr is None else 1000 * verr, "%+.3f"),
                                              ("   = %.1f sigma" % (abs(verr) / sig)) if (verr is not None and sig) else ""),
               "frames used %s of %s;  rejected: %s  (rule: residual > %s mm after the first fit)" % (
                   fit.get("n_used", "-"), fit.get("n_frames", len(frames)), ", ".join(str(i) for i in fit.get("rejected_frames", [])) or "none",
                   _f(fit.get("outlier_threshold_mm"), "%.1f"))]
        if fit.get("stationary"):
            txt.append("speed below %.1f mm/s: treated as STATIONARY (v set to 0)" % (1000 * belt.get("stationary_threshold_m_s", 0.003)))
        for q, ln in enumerate(txt):
            f.text(0.05, yb - 0.028 * q, ln, fontsize=FS_BODY, color=INK, va="center")
    # frame table
    ax2 = f.add_axes([0.52, 0.30, 0.44, 0.55])
    ax2.axis("off")
    cells = []
    for fr in frames[:14]:
        cells.append([str(fr.get("i", "")), "%.3f" % fr["t_s"], "%.1f" % (1000 * fr["x_m"]), "%.1f" % (1000 * fr["y_m"]), "%.2f" % (1000 * fr["s_m"]),
                      "%+.1f" % (1e6 * fr["resid_m"]) if fr.get("resid_m") is not None else "-", "yes" if fr.get("used", True) else "REJECTED",
                      ",".join(map(str, fr.get("tags", [])))])
    if cells:
        tb = ax2.table(cellText=cells, colLabels=["i", "t [s]", "x [mm]", "y [mm]", "s [mm]", "resid [um]", "used", "tags"], loc="upper center",
                       cellLoc="center", colWidths=[0.05, 0.14, 0.13, 0.13, 0.13, 0.14, 0.15, 0.09])
        tb.auto_set_font_size(False)
        tb.set_fontsize(7.8)
        tb.scale(1, 1.3)
        for (i, j), cell in tb.get_celld().items():
            cell.set_edgecolor(GRID)
            if i == 0:
                cell.set_facecolor("#e6ebf0")
                cell.set_text_props(fontweight="bold")
            elif cells[i - 1][6] != "yes":
                cell.set_facecolor("#fbe3d6")
    yn = max(0.22, 0.845 - 0.0345 * (len(cells) + 1) - 0.03)
    f.text(0.52, yn, "x, y: cube centre in the robot base frame from each camera frame (PnP + ray on the belt plane).\n"
                       "s: distance along the belt from its start point; resid: frame minus fitted line.",
           fontsize=FS_SMALL, color=LABEL, va="top")
    f.text(0.52, yn - 0.065, "belt direction %s, true length %.0f mm, catch window s = %.0f .. %.0f mm" % (
        tuple(round(v, 2) for v in belt.get("direction", [])), 1000 * belt.get("length_m", 0.0),
        1000 * (belt.get("window_s_m") or [0, 0])[0], 1000 * (belt.get("window_s_m") or [0, 0])[1]), fontsize=FS_SMALL, color=LABEL, va="top")
    doc.save(f)


def page_catch_plan(doc, cr, k=1, n=1):
    """Page B of a catch: intercept time, tracking equation, contact error."""
    ttl, ok, res = _catch_head(cr)
    word, col = _verdict(ok)
    ic, te, fit, tru = cr.get("intercept"), cr.get("tracking_eq"), cr.get("fit") or {}, cr.get("true") or {}
    f = doc.fig(ttl, "sheet B: intercept time, tracking equation and result   |   %s %s   |   catch %d of %d" % (
        word, "" if ok else "(%s)" % res.get("outcome", ""), k, n))
    if not ic:
        f.text(0.06, 0.80, "The catch ended before an intercept plan existed.\nOutcome: %s\n%s" % (res.get("outcome", "-"), res.get("detail", "")),
               fontsize=FS_BODY + 1, color=BAD_COL, va="top")
        doc.save(f)
        return
    # timeline
    _panel(f, 0.04, 0.585, 0.92, 0.30, "Intercept time t*  (when the arm can be on the moving cube)")
    ax = f.add_axes([0.07, 0.625, 0.86, 0.075])
    parts = [("join", ic.get("join_s", 0.0), "#56B4E9"), ("hover", ic.get("hover_s", 0.0), "#E69F00"), ("descend", ic.get("descend_s", 0.0), "#009E73")]
    if ic.get("extra_hover_s"):
        parts.insert(2, ("extra hover", ic["extra_hover_s"], "#CC79A7"))
    x0 = 0.0
    for name, d, colr in parts:
        ax.barh(0, d, left=x0, color=colr, height=0.6, edgecolor="white")
        ax.text(x0 + d / 2, 0, "%s\n%.3f s" % (name, d), ha="center", va="center", fontsize=7.8, color=INK)
        x0 += d
    ax.set_xlim(0, max(x0 * 1.02, 1e-3))
    ax.set_ylim(-0.5, 0.5)
    ax.set_yticks([])
    ax.set_xlabel("time after the last camera frame t_now [s]", fontsize=8)
    ax.tick_params(labelsize=8)
    ax.grid(False)
    f.text(0.05, 0.82, r"$t^*=t_{now}+t_{join}+t_{hover}+t_{descend}=%.3f+%.3f+%.3f+%.3f=%.3f\ \mathrm{s}$" % (
        ic.get("t_now_s", 0), ic.get("join_s", 0), ic.get("hover_s", 0), ic.get("descend_s", 0), ic.get("t_star_abs_s", 0)),
        fontsize=12, color=INK, va="center")
    s_ref = fit.get("s_ref_m")
    if s_ref is not None and fit.get("v_used_m_s") is not None:
        f.text(0.05, 0.775, r"$s^*=s_{ref}+v\,(t^*-t_{ref})=%.1f+%.2f\cdot%.3f=%.1f\ \mathrm{mm}$     catch window %.0f .. %.0f mm,  end stop %.0f mm,  contact point %.1f mm" % (
            1000 * s_ref, 1000 * fit["v_used_m_s"], ic.get("t_star_rel_s", 0), 1000 * ic.get("s_star_m", 0),
            1000 * (ic.get("window_s_m") or [0, 0])[0], 1000 * (ic.get("window_s_m") or [0, 0])[1], 1000 * ic.get("end_stop_s_m", 0),
            1000 * ic.get("s_attach_m", 0)), fontsize=9.5, color=INK, va="center")
    f.text(0.05, 0.745, "grasp candidate %s (rank %s), tool yaw %.1f deg" % (ic.get("candidate", "-"), ic.get("candidate_rank", "-"), ic.get("grasp_yaw_deg", 0.0)),
           fontsize=FS_SMALL + 0.5, color=LABEL, va="center")
    # tracking
    _panel(f, 0.04, 0.085, 0.55, 0.48, "Tracking equation  (what the tool follows while the belt moves)")
    f.text(0.052, 0.505, r"$p(t)=p_0+w(t)\;\vec v\;(t-t_{ref})$", fontsize=13, color=INK, va="center")
    if te:
        p0, v = te.get("p0_m", [0, 0, 0]), te.get("v_vec_m_s", [0, 0, 0])
        lines = ["p0    = (%.1f, %.1f, %.1f) mm   tool target at t_ref = %.3f s" % (1000 * p0[0], 1000 * p0[1], 1000 * p0[2], te.get("t_ref_s", 0)),
                 "v     = (%.2f, %.2f, %.2f) mm/s   estimated belt velocity" % (1000 * v[0], 1000 * v[1], 1000 * v[2]),
                 "w(t)  = weight of the belt velocity, ramps linearly inside each phase:"]
        for nm, (a, b) in (te.get("weights") or {}).items():
            lines.append("   %-14s w: %.1f -> %.1f" % (nm, a, b))
        pa, pb_ = te.get("predicted_at_t_star_m"), te.get("predicted_at_attach_m")
        if pa:
            tsr = ic.get("t_star_abs_s", 0) - te.get("t_ref_s", 0)
            lines.append("")
            lines.append("worked at t* (w = 1):  p0x + vx (t* - t_ref) = %.1f + (%.2f)(%.3f) = %.1f mm" % (1000 * p0[0], 1000 * v[0], tsr, 1000 * pa[0]))
            lines.append("p(t*)      = (%.1f, %.1f, %.1f) mm" % tuple(1000 * x for x in pa))
        if pb_:
            lines.append("p(attach)  = (%.1f, %.1f, %.1f) mm   (gripper closed here)" % tuple(1000 * x for x in pb_))
        _mono(f, 0.052, 0.462, "\n".join(lines), fs=FS_MONO + 0.9)
    # result
    _panel(f, 0.61, 0.085, 0.35, 0.48, "Result")
    lines = ["outcome            %s" % res.get("outcome", "-"),
             "contact error      %s mm" % _f(res.get("contact_err_xy_mm"), "%.2f"),
             "  planned tool vs cube: xy %s, z %s mm" % (_f(abs(ic.get("tool_vs_predicted_cube_xy_mm") or 0.0), "%.2f"), _f(abs(ic.get("tool_vs_predicted_cube_z_mm") or 0.0), "%.2f")),
             "closing-axis off   %s mm  (limit 7.5)" % _f(res.get("closing_axis_off_mm"), "%.2f"),
             "grasp offset       %s mm" % _f(res.get("grasp_offset_mm"), "%.2f"),
             "place error        %s mm" % _f(res.get("place_err_mm"), "%.2f"),
             "upright            %s" % ("yes" if res.get("upright") else ("no" if res.get("upright") is False else "-")),
             "",
             "speed estimate error %s mm/s" % _f(None if tru.get("v_err_m_s") is None else 1000 * tru["v_err_m_s"], "%+.3f")]
    tgt = cr.get("target") or {}
    if tgt:
        lines.append("target             %s" % ("zone %s" % tgt.get("zone") if tgt.get("kind") == "zone" else "on top of cube %s" % tgt.get("cube")))
    if res.get("detail"):
        lines += [""] + _wrap("detail: " + str(res["detail"]), 44)[:4]
    _mono(f, 0.62, 0.52, "\n".join(lines), fs=FS_MONO + 0.2)
    f.text(0.95, 0.10, "%s" % word, fontsize=12, fontweight="bold", color=col, ha="right", va="center")
    doc.save(f)


def pages_catches(doc, catches, cap=6):
    n = 0
    sel = [c for c in catches if isinstance(c, dict)]
    for k, cr in enumerate(sel[:cap]):
        page_catch_fit(doc, cr, k + 1, len(sel))
        page_catch_plan(doc, cr, k + 1, len(sel))
        n += 2
    if len(sel) > cap:
        f = doc.fig("More conveyor catches (compact)", "%d further catches; full numbers are in the belt_catches JSON" % (len(sel) - cap))
        rows = []
        for cr in sel[cap:cap + 30]:
            r, fit, tru = cr.get("result") or {}, cr.get("fit") or {}, cr.get("true") or {}
            rows.append([str(cr.get("idx", "")), str(cr.get("task", ""))[:46], r.get("outcome", ""), _f(None if fit.get("v_m_s") is None else 1000 * fit["v_m_s"], "%.2f"),
                         _f(None if tru.get("v_m_s") is None else 1000 * tru["v_m_s"], "%.2f"), _f(r.get("contact_err_xy_mm"), "%.2f"), _f(r.get("place_err_mm"), "%.2f")])
        ax = f.add_axes([0.04, 0.07, 0.92, 0.78])
        ax.axis("off")
        tb = ax.table(cellText=rows, colLabels=["Task", "What", "Outcome", "v_est [mm/s]", "v_true [mm/s]", "Contact [mm]", "Place [mm]"], loc="upper center",
                      cellLoc="left", colWidths=[0.06, 0.36, 0.12, 0.11, 0.11, 0.11, 0.10])
        tb.auto_set_font_size(False)
        tb.set_fontsize(8)
        tb.scale(1, 1.3)
        doc.save(f)
        n += 1
    return n
