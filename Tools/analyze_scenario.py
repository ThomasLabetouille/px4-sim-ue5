#!/usr/bin/env python3
"""Scores a fault scenario (Config/scenarios/*.json) on a flight log directory.

    analyze_scenario.py LOG_DIR SCENARIO.json      -> LOG_DIR/scenario_report.{md,json}

Criteria are judged, "info" items are measured and reported. Times are named by flight events
("hover_start", "mission_start", "airborne"...), fault events ("fault:<name>") or "end".
"""
import json
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analyze_navigation as an  # noqa: E402


def t_of(name, ev, truth):
    if name == "end":
        return float(truth["t"][-1])
    if name not in ev:
        raise KeyError(f"event '{name}' did not happen")
    return float(ev[name])


def window(truth, t0, t1):
    return (truth["t"] >= t0) & (truth["t"] <= t1)


def contacts(truth):
    """Vertical speed at each ground contact after the vehicle has been above 2 m."""
    alt = -truth["pd"]
    out, airborne = [], False
    for i in range(1, len(alt)):
        if alt[i] > 2.0:
            airborne = True
        if airborne and alt[i] < 0.3 <= alt[i - 1]:
            out.append((float(truth["t"][i]), float(truth["vd"][i])))
            airborne = False
    return out


def nav_errors_at(truth, s, t):
    i = int(np.searchsorted(truth["t"], t)) - 2  # last sample before the event
    i = max(i, 0)
    out = {}
    if truth.get("nav_valid") is not None and truth["nav_valid"][i] > 0.5:
        tn = truth["nav_t"][i]
        e = [truth["nav_p" + k][i] - np.interp(tn, truth["t"], truth["p" + k]) for k in "ne"]
        sig = math.hypot(truth["nav_sn"][i], truth["nav_se"][i])
        out["navest_err_h"] = float(math.hypot(*e))
        out["navest_sigma_h"] = float(sig)
    if s is not None:
        k = int(np.searchsorted(s["t"], truth["t"][i])) - 1
        if 0 <= k < len(s["t"]):
            e2 = s["ekf"][k] - s["truth"][k]
            out["ekf2_err_h"] = float(math.hypot(e2[0], e2[1]))
            out["ekf2_eph"] = float(s["eph"][k])
    return out


def twin_window(c, truth, ev, twin):
    """Fault flight and twin flight on the same time axis (aligned on hover_start), from c["from"] to
    c["to"]. Returns the fault-flight samples and the twin truth interpolated at the matching times."""
    if twin is None:
        raise KeyError("no twin flight")
    tw_truth, tw_ev = twin
    shift = t_of("hover_start", tw_ev, tw_truth) - t_of("hover_start", ev, truth)
    t0 = t_of(c["from"], ev, truth)
    t1 = min(t_of(c["to"], ev, truth), float(tw_truth["t"][-1]) - shift)
    m = window(truth, t0, t1)
    tf = truth["t"][m]
    tw = {k: np.interp(tf + shift, tw_truth["t"], tw_truth[k]) for k in ("pn", "pe", "pd")}
    return m, tw, shift


def judge(c, truth, ev, texts, s, ulog_status, twin=None):
    t = c["type"]
    if t == "twin_drift_h":
        m, tw, shift = twin_window(c, truth, ev, twin)
        dn = (truth["pn"][m] - truth["pn"][m][0]) - (tw["pn"] - tw["pn"][0])
        de = (truth["pe"][m] - truth["pe"][m][0]) - (tw["pe"] - tw["pe"][0])
        v = float(np.max(np.hypot(dn, de)))
        return v <= c["max"], f"{v:.2f} m (jumeau décalé de {shift:+.2f} s)", f"≤ {c['max']} m"
    if t == "twin_alt_change":
        m, tw, shift = twin_window(c, truth, ev, twin)
        dz = (truth["pd"][m] - truth["pd"][m][0]) - (tw["pd"] - tw["pd"][0])
        v = float(np.max(np.abs(dz)))
        return v <= c["max"], f"{v:.2f} m (jumeau décalé de {shift:+.2f} s)", f"≤ {c['max']} m"
    if t == "px4_text":
        t0 = t_of(c["after"], ev, truth)
        hits = [x for x in texts if t0 <= x[0] <= t0 + c["within_s"] and re.search(c["pattern"], x[2])]
        ok = bool(hits)
        return ok, (f"{hits[0][0] - t0:.1f} s : « {hits[0][2].strip()} »" if hits else "aucun message"), f"dans les {c['within_s']:.0f} s"
    if t == "impact":
        cs = contacts(truth)
        worst = max((vd for _, vd in cs), default=0.0)
        return worst <= c["max_vd"], f"{worst:.2f} m/s ({len(cs)} contact(s))", f"≤ {c['max_vd']} m/s"
    if t in ("min_alt", "min_va"):
        m = window(truth, t_of(c["from"], ev, truth), t_of(c["to"], ev, truth))
        if "above_alt" in c:
            m &= -truth["pd"] > c["above_alt"]
        x = -truth["pd"][m] if t == "min_alt" else truth["va"][m]
        v = float(x.min()) if len(x) else float("nan")
        unit = "m" if t == "min_alt" else "m/s"
        return v >= c["min"], f"{v:.1f} {unit}", f"≥ {c['min']} {unit}"
    if t == "max_drift_h":
        m = window(truth, t_of(c["from"], ev, truth), t_of(c["to"], ev, truth))
        n0, e0 = truth["pn"][m][0], truth["pe"][m][0]
        v = float(np.max(np.hypot(truth["pn"][m] - n0, truth["pe"][m] - e0)))
        return v <= c["max"], f"{v:.2f} m", f"≤ {c['max']} m"
    if t == "navest_vs_sigma":
        e = nav_errors_at(truth, None, t_of(c["at"], ev, truth))
        if "navest_err_h" not in e:
            return False, "pas d'estimation", "—"
        z = e["navest_err_h"] / e["navest_sigma_h"]
        return z <= c["k"], f"{e['navest_err_h']:.1f} m pour {e['navest_sigma_h']:.1f} m annoncés ({z:.2f} σ)", f"≤ {c['k']:.0f} σ"
    if t == "mission_complete":
        ok = "loiter_home" in ev or "landed" in ev
        return ok, "terminée" if ok else "non terminée", "mission terminée"
    if t == "px4_failure_flag":
        t0 = t_of(c["after"], ev, truth)
        if ulog_status is None:
            return False, "pas de ULog", "—"
        ts, flags = ulog_status
        m = (ts >= t0) & (ts <= t0 + c["within_s"]) & (flags != 0)
        if m.any():
            return True, f"{ts[m][0] - t0:.2f} s (failure_detector_status = {int(flags[m][0])})", f"dans les {c['within_s']} s"
        return False, "aucun drapeau", f"dans les {c['within_s']} s"
    raise ValueError(t)


def info(c, truth, ev, s):
    t = c["type"]
    if t == "drift_h":
        m = window(truth, t_of(c["from"], ev, truth), t_of(c["to"], ev, truth))
        n0, e0 = truth["pn"][m][0], truth["pe"][m][0]
        return f"dérive horizontale vraie {np.max(np.hypot(truth['pn'][m] - n0, truth['pe'][m] - e0)):.1f} m"
    if t == "nav_errors":
        e = nav_errors_at(truth, s, t_of(c["at"], ev, truth))
        parts = []
        if "navest_err_h" in e:
            parts.append(f"NavEst {e['navest_err_h']:.1f} m (annonce {e['navest_sigma_h']:.1f} m)")
        if "ekf2_err_h" in e:
            parts.append(f"EKF2 {e['ekf2_err_h']:.1f} m (eph {e['ekf2_eph']:.1f} m)")
        return "erreur horizontale juste avant " + c["at"] + " : " + ", ".join(parts)
    if t == "max_nav_errors":
        t0, t1 = t_of(c["from"], ev, truth), t_of(c["to"], ev, truth)
        m = window(truth, t0, t1) & (truth["nav_valid"] > 0.5)
        en = np.hypot(truth["nav_pn"][m] - np.interp(truth["nav_t"][m], truth["t"], truth["pn"]),
                      truth["nav_pe"][m] - np.interp(truth["nav_t"][m], truth["t"], truth["pe"]))
        txt = f"erreur horizontale max : NavEst {en.max():.1f} m"
        if s is not None:
            k = (s["t"] >= t0) & (s["t"] <= t1)
            e2 = s["ekf"][k] - s["truth"][k]
            txt += f", EKF2 {np.max(np.hypot(e2[:, 0], e2[:, 1])):.1f} m"
        return txt
    if t == "min_alt":
        m = window(truth, t_of(c["from"], ev, truth), t_of(c["to"], ev, truth))
        return f"altitude vraie minimale {float(np.min(-truth['pd'][m])):.1f} m"
    if t == "impact_speed":
        cs = contacts(truth)
        return "contacts avec le sol : " + (", ".join(f"t={a:.1f} s à {b:.1f} m/s" for a, b in cs) if cs else "aucun")
    raise ValueError(t)


def main():
    d, scen_path = sys.argv[1], sys.argv[2]
    twin = None
    if len(sys.argv) > 3:  # twin flight without the fault (Docs/SRS.md, section 7, rev H)
        with open(os.path.join(sys.argv[3], "events.json")) as f:
            twin = (an.load_truth(sys.argv[3]), json.load(f).get("events", {}))
    with open(scen_path) as f:
        sc = json.load(f)
    with open(os.path.join(d, "events.json")) as f:
        evj = json.load(f)
    ev, texts = evj.get("events", {}), evj.get("texts", [])
    truth = an.load_truth(d)
    try:
        s = an.series(d)
    except Exception:
        s = None
    ulog_status = None
    try:
        from pyulog import ULog
        path = an.find_ulog(d)
        u = ULog(path, ["vehicle_status"])
        vs = u.data_list[0].data
        off = an.load_meta(d).get("px4_time_offset_us", 1000000)
        ulog_status = ((vs["timestamp"].astype(float) - off) * 1e-6, vs["failure_detector_status"].astype(int))
    except Exception:
        pass
    rows, ok_all = [], True
    for c in sc.get("criteria", []):
        try:
            ok, meas, lim = judge(c, truth, ev, texts, s, ulog_status, twin)
        except KeyError as e:
            ok, meas, lim = False, str(e), "—"
        ok_all &= bool(ok)
        rows.append({"criterion": c["type"], "pass": bool(ok), "measured": meas, "limit": lim})
    infos = []
    for c in sc.get("info", []):
        try:
            infos.append(info(c, truth, ev, s))
        except Exception as e:  # report, never hide
            infos.append(f"{c['type']} : {e}")
    faults = {k: v for k, v in ev.items() if k.startswith("fault:")}
    L = [f"# {sc['id']} — {'PASS' if ok_all else 'FAIL'}", "", sc.get("title", ""), "",
         "Pannes injectées (temps simulé) : " + ", ".join(f"{k[6:]} à {v:.1f} s" for k, v in faults.items()), "",
         "| Critère | Verdict | Mesuré | Limite |", "| --- | --- | --- | --- |"]
    L += [f"| {r['criterion']} | {'PASS' if r['pass'] else 'FAIL'} | {r['measured']} | {r['limit']} |" for r in rows]
    if infos:
        L += [""] + [f"- {x}" for x in infos]
    t0 = min(faults.values()) if faults else 0.0
    msgs = [x for x in texts if x[0] >= t0 - 1.0][:12]
    if msgs:
        L += ["", "Messages de PX4 après la première panne :", ""] + [f"- {x[0] - t0:+.1f} s : {x[2].strip()}" for x in msgs]
    text = "\n".join(L) + "\n"
    with open(os.path.join(d, "scenario_report.md"), "w") as f:
        f.write(text)
    with open(os.path.join(d, "scenario_report.json"), "w") as f:
        json.dump({"id": sc["id"], "pass": bool(ok_all), "criteria": rows, "info": infos, "faults": faults}, f, indent=1)
    print(text)
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
