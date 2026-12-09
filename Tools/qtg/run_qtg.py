#!/usr/bin/env python3
"""Mini-QTG: the SimCore model of avion A against a real flight, test by test, with the tolerances of
the SRS (section 7, fixed before the validation flight was compared).

    run_qtg.py LOG.ulg VEHICLE.json OUT_DIR [--override JSON] [--tag NAME]

Extracts the test conditions from the log (Tools/qtg/segments.py, same rules for every flight), has
simcore_qtg evaluate the model at those conditions, compares, writes OUT_DIR/qtg.json, OUT_DIR/qtg.md
and figures. Exit status 0 if every test passes.
"""
import argparse
import json
import os
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flight_log as fl  # noqa: E402
import segments as sg  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EXE = os.environ.get("SIMCORE_QTG", os.path.expanduser("~/px4sim-build/Validation/simcore_qtg"))

# Tolerances: SRS section 7 (QTG-01 to QTG-04). Do not change one without a new SRS revision.
TOL = {
    "QTG-01": {"throttle": 0.05, "pitch_deg": 1.0},
    "QTG-02": {"Ps_rel": 0.10},
    "QTG-03": {"turn_rate_rel": 0.05, "throttle": 0.05},
    "QTG-04": {"vaf_min": 0.60},
}


def build_tasks(d, vehicle, md):
    segs = sg.find(d)
    tasks = {"vehicle": vehicle, "trim": [], "climb": [], "turn": [], "replay": []}
    for i, w in enumerate(segs["level"]):
        tasks["trim"].append({"id": i, "V": w["V"], "rho": w["rho"], "gamma": float(np.arcsin(np.clip(w["climb"] / w["V"], -1, 1)))})
    ft = sg.full_throttle_windows(d)
    for i, w in enumerate(ft):
        tasks["climb"].append({"id": i, "V": w["V"], "rho": w["rho"], "throttle": 1.0})
    for i, w in enumerate(segs["turn"]):
        tasks["turn"].append({"id": i, "V": w["V"], "rho": w["rho"], "bank_deg": float(np.degrees(w["roll"])),
                              "beta_deg": float(np.degrees(w["beta"]))})
    starts, W = sg.roll_windows(d)
    ail, ele, rud = fl.surfaces(d)
    for k, i in enumerate(starts):
        s = slice(i, i + W)
        rho = float(1.225 * np.mean((d["ias"][s] / np.maximum(d["tas"][s], 1.0)) ** 2))
        ctl = np.vstack([ail[s] * md, -ele[s] * md, -rud[s] * md, np.nan_to_num(d["throttle"][s])]).T
        tasks["replay"].append({"id": k, "rho": rho, "wind": d["wind"][i].tolist(), "vel_ned": d["vel"][i].tolist(),
                                "q_nb": d["q"][i].tolist(), "omega_b": d["gyro"][i].tolist(), "dt": 0.02,
                                "controls": ctl.tolist()})
    return tasks, segs, ft, starts, W


def evaluate(d, tasks, res, segs, ft, starts, W):
    out = {}
    # QTG-01, binned by airspeed terciles of the level segments
    lv = segs["level"]
    rows = []
    for w, r in zip(lv, res["trim"]):
        rows.append({"V": w["V"], "thr_meas": w["thr"], "thr_sim": r["throttle"], "pitch_meas": float(np.degrees(w["pitch"])),
                     "pitch_sim": r["pitch_deg"], "converged": r["converged"]})
    bins = []
    if rows:
        Vs = np.array([r["V"] for r in rows])
        edges = np.percentile(Vs, [0, 100 / 3, 200 / 3, 100])
        for b in range(3):
            sel = [r for r in rows if (edges[b] <= r["V"] <= edges[b + 1]) if r["converged"]]
            if not sel:
                continue
            dthr = float(np.mean([r["thr_sim"] - r["thr_meas"] for r in sel]))
            dpit = float(np.mean([r["pitch_sim"] - r["pitch_meas"] for r in sel]))
            bins.append({"V": float(np.mean([r["V"] for r in sel])), "n": len(sel),
                         "thr_meas": float(np.mean([r["thr_meas"] for r in sel])), "thr_sim": float(np.mean([r["thr_sim"] for r in sel])),
                         "pitch_meas": float(np.mean([r["pitch_meas"] for r in sel])), "pitch_sim": float(np.mean([r["pitch_sim"] for r in sel])),
                         "d_thr": dthr, "d_pitch": dpit,
                         "pass": abs(dthr) <= TOL["QTG-01"]["throttle"] and abs(dpit) <= TOL["QTG-01"]["pitch_deg"]})
    out["QTG-01"] = {"segments": rows, "bins": bins, "pass": bool(bins) and all(b["pass"] for b in bins)}
    # QTG-02
    rows = []
    for w, r in zip(ft, res["climb"]):
        rel = (r["climb_rate"] - w["Ps"]) / max(abs(w["Ps"]), 1e-6)
        rows.append({"V": w["V"], "t0": w["t0"], "duration": w["t1"] - w["t0"], "Ps_meas": w["Ps"], "Ps_sim": r["climb_rate"],
                     "rel": rel, "pass": r["converged"] and abs(rel) <= TOL["QTG-02"]["Ps_rel"]})
    out["QTG-02"] = {"windows": rows, "pass": bool(rows) and all(x["pass"] for x in rows)}
    # QTG-03, pooled over the turn segments
    rows = []
    for w, r in zip(segs["turn"], res["turn"]):
        rows.append({"V": w["V"], "bank": float(np.degrees(w["roll"])), "r_meas": float(np.degrees(w["yaw_rate"])),
                     "r_sim": r["turn_rate_deg_s"], "thr_meas": w["thr"], "thr_sim": r["throttle"], "bank_sim": r["bank_deg"],
                     "beta_meas": float(np.degrees(w["beta"])), "beta_sim": r["beta_deg"]})
    if rows:
        rr = np.array([x["r_meas"] for x in rows]); rs = np.array([x["r_sim"] for x in rows])
        rel = float(np.mean((rs - rr) / rr))
        dthr = float(np.mean([x["thr_sim"] - x["thr_meas"] for x in rows]))
        out["QTG-03"] = {"segments": rows, "turn_rate_rel": rel, "d_thr": dthr,
                         "pass": abs(rel) <= TOL["QTG-03"]["turn_rate_rel"] and abs(dthr) <= TOL["QTG-03"]["throttle"]}
    else:
        out["QTG-03"] = {"segments": [], "pass": False}
    # QTG-04, pooled VAF on p over the manual windows
    pm, ps = [], []
    for i, r in zip(starts, res["replay"]):
        pm.append(d["gyro"][i:i + W, 0])
        ps.append(np.array(r["p"]))
    if pm:
        pm_all, ps_all = np.concatenate(pm), np.concatenate(ps)
        vaf = float(1 - np.sum((ps_all - pm_all) ** 2) / np.sum((pm_all - pm_all.mean()) ** 2))
        per = [float(1 - np.sum((b - a) ** 2) / max(np.sum((a - a.mean()) ** 2), 1e-12)) for a, b in zip(pm, ps)]
        out["QTG-04"] = {"windows": len(pm), "vaf": vaf, "vaf_per_window": per, "pass": vaf >= TOL["QTG-04"]["vaf_min"]}
    else:
        out["QTG-04"] = {"windows": 0, "pass": False}
    return out


def figures(d, out, res, starts, W, outdir, tag):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(2, 2, figsize=(11, 8))
    q1 = out["QTG-01"]["segments"]
    if q1:
        V = [r["V"] for r in q1]
        ax[0, 0].plot(V, [r["thr_meas"] for r in q1], "o", color="0.3", label="vol")
        ax[0, 0].plot(V, [r["thr_sim"] for r in q1], "x", color="C0", label="SimCore")
        ax[0, 0].set(xlabel="vitesse air [m/s]", ylabel="gaz en palier", title="QTG-01 gaz de trim")
        ax[0, 0].legend(fontsize=8)
        ax[0, 1].plot(V, [r["pitch_meas"] for r in q1], "o", color="0.3", label="vol")
        ax[0, 1].plot(V, [r["pitch_sim"] for r in q1], "x", color="C0", label="SimCore")
        ax[0, 1].set(xlabel="vitesse air [m/s]", ylabel="assiette [deg]", title="QTG-01 assiette de trim")
    q3 = out["QTG-03"]["segments"]
    if q3:
        ax[1, 0].plot([abs(r["bank"]) for r in q3], [abs(r["r_meas"]) for r in q3], "o", color="0.3", label="vol")
        ax[1, 0].plot([abs(r["bank"]) for r in q3], [abs(r["r_sim"]) for r in q3], "x", color="C0", label="SimCore")
        ax[1, 0].set(xlabel="inclinaison [deg]", ylabel="taux de virage [deg/s]", title="QTG-03 virage stabilisé")
    if starts:
        k = int(np.argsort(out["QTG-04"]["vaf_per_window"])[len(starts) // 2])  # median window
        i = starts[k]
        t = np.arange(W) * 0.02
        ax[1, 1].plot(t, np.degrees(d["gyro"][i:i + W, 0]), color="0.3", label="vol")
        ax[1, 1].plot(t, np.degrees(res["replay"][k]["p"]), color="C0", label="SimCore, commandes rejouées")
        ax[1, 1].set(xlabel="temps [s]", ylabel="p [deg/s]", title=f"QTG-04 fenêtre médiane (VAF {100 * out['QTG-04']['vaf_per_window'][k]:.0f} %)")
        ax[1, 1].legend(fontsize=8)
    for a in ax.flat:
        a.grid(alpha=0.3)
    fig.suptitle(tag, fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "qtg.png"), dpi=100)
    plt.close(fig)


def report(out, tag, log):
    v = lambda ok: "PASS" if ok else "FAIL"
    L = [f"# Mini-QTG — {tag}", "", f"Vol de référence : `{os.path.basename(log)}`. Généré par `Tools/qtg/run_qtg.py`.", "",
         "| Test | Verdict | Mesuré | Tolérance |", "| --- | --- | --- | --- |"]
    q = out["QTG-01"]
    for b in q["bins"]:
        L.append(f"| QTG-01 trim à {b['V']:.1f} m/s ({b['n']} paliers) | {v(b['pass'])} | gaz {b['thr_sim']:.2f} contre {b['thr_meas']:.2f} ; "
                 f"assiette {b['pitch_sim']:+.1f}° contre {b['pitch_meas']:+.1f}° | ±{TOL['QTG-01']['throttle']} gaz, ±{TOL['QTG-01']['pitch_deg']}° |")
    if not q["bins"]:
        L.append("| QTG-01 | FAIL | aucun palier | — |")
    for w in out["QTG-02"]["windows"]:
        L.append(f"| QTG-02 plein gaz à {w['V']:.1f} m/s ({w['duration']:.0f} s) | {v(w['pass'])} | excès de puissance spécifique "
                 f"{w['Ps_sim']:.2f} m/s contre {w['Ps_meas']:.2f} m/s ({100 * w['rel']:+.0f} %) | ±{100 * TOL['QTG-02']['Ps_rel']:.0f} % |")
    if not out["QTG-02"]["windows"]:
        L.append("| QTG-02 | FAIL | aucune fenêtre plein gaz | — |")
    q = out["QTG-03"]
    if q["segments"]:
        L.append(f"| QTG-03 virages ({len(q['segments'])} segments) | {v(q['pass'])} | taux de virage {100 * q['turn_rate_rel']:+.1f} % ; "
                 f"gaz {q['d_thr']:+.3f} | ±{100 * TOL['QTG-03']['turn_rate_rel']:.0f} %, ±{TOL['QTG-03']['throttle']} gaz |")
    else:
        L.append("| QTG-03 | FAIL | aucun virage | — |")
    q = out["QTG-04"]
    L.append(f"| QTG-04 roulis, commandes rejouées ({q['windows']} fenêtres de 3 s) | {v(q['pass'])} | VAF sur p {100 * q.get('vaf', float('nan')):.0f} % "
             f"| ≥ {100 * TOL['QTG-04']['vaf_min']:.0f} % |")
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("vehicle")
    ap.add_argument("outdir")
    ap.add_argument("--override", default=None, help="JSON merged into the vehicle (QTG mutants)")
    ap.add_argument("--tag", default="avion A")
    a = ap.parse_args()
    os.makedirs(a.outdir, exist_ok=True)
    with open(a.vehicle) as f:
        vj = json.load(f)
    md = vj["outputs"]["max_deflection"]
    # The autopilot mounting identified on the identification flight is applied as is (not re-estimated).
    d = fl.load(a.log, imu_yaw_deg=vj.get("imu_yaw_offset_deg", 0.0))
    tasks, segs, ft, starts, W = build_tasks(d, os.path.abspath(a.vehicle), md)
    if a.override:
        tasks["vehicle_override"] = json.loads(a.override)
    tp, rp = os.path.join(a.outdir, "tasks.json"), os.path.join(a.outdir, "results.json")
    with open(tp, "w") as f:
        json.dump(tasks, f)
    subprocess.run([EXE, tp, rp], check=True)
    with open(rp) as f:
        res = json.load(f)
    out = evaluate(d, tasks, res, segs, ft, starts, W)
    ok = all(out[k]["pass"] for k in out)
    with open(os.path.join(a.outdir, "qtg.json"), "w") as f:
        json.dump({"tag": a.tag, "log": os.path.basename(a.log), "override": a.override, "tolerances": TOL, "pass": ok, "tests": out}, f, indent=1)
    text = report(out, a.tag, a.log)
    with open(os.path.join(a.outdir, "qtg.md"), "w") as f:
        f.write(text)
    figures(d, out, res, starts, W, a.outdir, a.tag)
    print(text)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
