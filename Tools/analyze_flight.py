#!/usr/bin/env python3
"""Scores a closed-loop flight against the SIM-PX4 requirements, from the host's truth log.

Usage: analyze_flight.py LOG_DIR   (expects truth.csv and events.json, writes report.json and report.md)
"""
import csv
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_navigation import is_realistic, load_meta, navigation_checks  # noqa: E402


def load(dirpath):
    rows = []
    with open(os.path.join(dirpath, "truth.csv")) as f:
        for r in csv.DictReader(f):
            rows.append({k: float(v) for k, v in r.items()})
    with open(os.path.join(dirpath, "events.json")) as f:
        ev = json.load(f)
    return rows, ev


def window(rows, t0, t1):
    return [r for r in rows if t0 <= r["t"] <= t1]


def main():
    d = sys.argv[1]
    rows, ev = load(d)
    e = ev.get("events", {})
    meta = load_meta(d)
    realistic = is_realistic(meta)
    checks = []

    def check(req, ok, measured, limit, info=False):
        checks.append({"id": req, "pass": bool(ok), "measured": measured, "limit": limit, "info": info})

    check("SIM-PX4-001 connection + scripted flight completed", ev.get("ok"), ev.get("error", "completed"), "no error")
    # SIM-PX4-003 rev B (FA-SIM-003): what counts is the state at the arming request. A warning emitted
    # after PX4 reported its pre-arm checks as passed fails the test; earlier ones are boot transients
    # that PX4 cleared by itself. They are listed in the report, never hidden.
    all_pre = ev.get("preflight_warnings", [])
    t_ok = e.get("prearm_passed")
    if t_ok is None:  # log from before rev B: every warning counts
        late, transients = all_pre, []
    else:
        late = [w for w in all_pre if w[0] >= t_ok]
        transients = [w for w in all_pre if w[0] < t_ok]
    msg = f"{len(late)} warning(s) between pre-arm OK and arming" + (f": {late[0][2]}" if late else "")
    if transients:
        msg += "; boot transients cleared by PX4: " + "; ".join(f"t={w[0]:.1f} s {w[2]}" for w in transients)
    check("SIM-PX4-003 armed with pre-arm checks passed, no warning after they passed", "armed" in e and not late, msg, "0")

    if ev["vehicle"] == "quad" and "hover_start" in e and "hover_end" in e:
        w = window(rows, e["hover_start"], e["hover_end"])
        ref = w[0]
        dh = max(math.hypot(r["pn"] - ref["pn"], r["pe"] - ref["pe"]) for r in w)
        dv = max(abs(-r["pd"] - 5.0) for r in w)
        if realistic:
            # With realistic sensors the vehicle holds its estimate, not the truth: the true drift is the
            # GNSS error and is judged through SIM-PX4-009 (analyze_navigation.py). Reported, not judged.
            check("hover: true horizontal drift over 60 s (follows the GNSS error)", True, f"{dh:.3f} m", "reported", info=True)
            check("hover: true altitude error over 60 s", True, f"{dv:.3f} m", "reported", info=True)
        else:
            check("SIM-PX4-004 hover at 5 m, horizontal deviation over 60 s", dh < 0.3, f"{dh:.3f} m", "< 0.3 m")
            check("SIM-PX4-004 hover at 5 m, altitude error over 60 s", dv < 0.3, f"{dv:.3f} m", "< 0.3 m")
    if ev["vehicle"] == "quad" and "landed" in e:
        last = rows[-1]
        dist = math.hypot(last["pn"], last["pe"])
        req, land_lim, wp_lim = ("SIM-PX4-008", 2.5, 3.0) if realistic else ("SIM-PX4-005", 1.0, 2.0)
        check(f"{req} mission then landing near the start", dist < land_lim, f"{dist:.3f} m", f"< {land_lim} m")
        wps = [(20, 0), (20, 20), (0, 20), (0, 0)]
        mw = window(rows, e["mission_start"], e["landed"])
        miss = max(min(math.hypot(r["pn"] - n, r["pe"] - ea) for r in mw) for n, ea in wps)
        check(f"{req} each of the 4 waypoints reached", miss < wp_lim, f"closest approach {miss:.2f} m (worst)", f"< {wp_lim} m")
    if ev["vehicle"] == "plane" and "mission_start" in e:
        wps = [(400, 0), (400, 400), (0, 400), (0, 0)]
        t_end = e.get("loiter_home", rows[-1]["t"])
        mw = window(rows, e["mission_start"], t_end)
        miss = max(min(math.hypot(r["pn"] - n, r["pe"] - ea) for r in mw) for n, ea in wps)
        preq = "SIM-PX4-010" if realistic else "SIM-PX4-006"
        check(f"{preq} plane reaches the 4 waypoints", miss < 30.0, f"closest approach {miss:.1f} m (worst)", "< 30 m")
        if "loiter_home" in e:
            lw = window(rows, e["loiter_home"] - 40.0, e["loiter_home"])
            cn = sum(r["pn"] for r in lw) / len(lw)
            ce = sum(r["pe"] for r in lw) / len(lw)
            dc = math.hypot(cn, ce)
            check(f"{preq} plane returns and loiters above home", dc < 60.0, f"loiter centre {dc:.1f} m from home", "< 60 m")
        tw = window(rows, e.get("airborne", 0), t_end)
        vmin = min(math.sqrt(r["vn"] ** 2 + r["ve"] ** 2 + r["vd"] ** 2) for r in tw) if tw else 0
        check("plane never slower than 15 m/s once airborne (no stall)", vmin > 15.0, f"{vmin:.1f} m/s", "> 15 m/s")

    nav_checks, nav_metrics = navigation_checks(d, ev)
    for c in nav_checks:
        c.setdefault("info", False)
    checks += nav_checks

    ok = all(c["pass"] for c in checks)
    report = {"vehicle": ev["vehicle"], "pass": ok, "sensors": "realistic" if realistic else "ideal",
              "seed": meta.get("seed"), "checks": checks, "navigation": nav_metrics, "events": e,
              "duration_s": rows[-1]["t"] if rows else 0}
    with open(os.path.join(d, "report.json"), "w") as f:
        json.dump(report, f, indent=2)
    title = f"# Vol {ev['vehicle']}, capteurs {'réalistes' if realistic else 'idéaux'}, graine {meta.get('seed', '?')} — {'PASS' if ok else 'FAIL'}"
    lines = [title, "", "| Exigence | Verdict | Mesuré | Limite |", "| --- | --- | --- | --- |"]
    for c in checks:
        verdict = "info" if c.get("info") else ("PASS" if c["pass"] else "FAIL")
        lines.append(f"| {c['id']} | {verdict} | {c['measured']} | {c['limit']} |")
    ob = nav_metrics.get("onboard")
    hv = nav_metrics.get("hover") or nav_metrics.get("mission")
    if hv:
        phase = "le stationnaire" if "hover" in nav_metrics else "la mission"
        lines += ["", f"Navigation pendant {phase} (EKF2, repère NED vrai) :", "",
                  f"- erreur de navigation horizontale : RMS {hv['nav_h_rms']:.3f} m, max {hv['nav_h_max']:.3f} m",
                  f"- erreur GNSS injectée : RMS {hv['gnss_err_h_rms']:.3f} m ; corrélation nord {hv['corr_nav_gnss_n']:.2f}, est {hv['corr_nav_gnss_e']:.2f}",
                  f"- résidu (navigation − GNSS injectée) : RMS {hv['residual_h_rms']:.3f} m ; retard de l'EKF2 sur l'erreur injectée {hv['nav_lag_s']:.2f} s (corrélation {hv['nav_lag_corr']:.2f})",
                  f"- vertical : erreur de navigation RMS {hv['nav_v_rms']:.3f} m, corrélation avec l'erreur GNSS verticale {hv['corr_nav_gnss_d']:.2f}, résidu RMS {hv['residual_v_rms']:.3f} m",
                  f"- cohérence EKF2 : {100 * hv['frac_within_eph']:.0f} % des échantillons dans eph, {100 * hv['frac_within_2eph']:.0f} % dans 2·eph (eph moyen {hv['eph_mean']:.2f} m)"]
    if ob:
        lines += ["", "Estimateur embarqué (NavEst) contre EKF2, de l'armement à la fin du vol :", "",
                  "| | NavEst | EKF2 |", "| --- | --- | --- |",
                  f"| erreur horizontale RMS | {ob['err_h_rms']:.3f} m | {ob.get('ekf2_err_h_rms', float('nan')):.3f} m |",
                  f"| échantillons dans eph (attendu 63 %) | {100 * ob['frac_within_eph']:.0f} % | {100 * ob.get('ekf2_frac_within_eph', float('nan')):.0f} % |",
                  f"| échantillons dans 2·eph (attendu 98 %) | {100 * ob['frac_within_2eph']:.0f} % | {100 * ob.get('ekf2_frac_within_2eph', float('nan')):.0f} % |",
                  f"| erreur normalisée RMS nord / est (attendu 1) | {ob['nees_rms_n']:.2f} / {ob['nees_rms_e']:.2f} | — |",
                  f"| eph moyen | {ob['eph_mean']:.2f} m | — |"]
    open(os.path.join(d, "report.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
