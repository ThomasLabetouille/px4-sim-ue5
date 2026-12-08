#!/usr/bin/env python3
"""Scores a closed-loop flight against the SIM-PX4 requirements, from the host's truth log.

Usage: analyze_flight.py LOG_DIR   (expects truth.csv and events.json, writes report.json and report.md)
"""
import csv
import json
import math
import os
import sys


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
    checks = []

    def check(req, ok, measured, limit):
        checks.append({"id": req, "pass": bool(ok), "measured": measured, "limit": limit})

    check("SIM-PX4-001 connection + scripted flight completed", ev.get("ok"), ev.get("error", "completed"), "no error")
    # Warnings caused by the test procedure itself, not by the simulated vehicle. PX4 emits this one at
    # boot, before the test script's first GCS heartbeat. The list is short and every exclusion is reported.
    procedural = ("No connection to the GCS",)
    all_pre = ev.get("preflight_warnings", [])
    pre = [w for w in all_pre if not any(p in w[2] for p in procedural)]
    excluded = len(all_pre) - len(pre)
    check("SIM-PX4-003 arm without pre-flight warning", "armed" in e and len(pre) == 0,
          f"{len(pre)} warning(s) before arming" + (f": {pre[0][2]}" if pre else "")
          + (f" ({excluded} procedural excluded: GCS not yet connected)" if excluded else ""), "0")

    if ev["vehicle"] == "quad" and "hover_start" in e and "hover_end" in e:
        w = window(rows, e["hover_start"], e["hover_end"])
        ref = w[0]
        dh = max(math.hypot(r["pn"] - ref["pn"], r["pe"] - ref["pe"]) for r in w)
        dv = max(abs(-r["pd"] - 5.0) for r in w)
        check("SIM-PX4-004 hover at 5 m, horizontal deviation over 60 s", dh < 0.3, f"{dh:.3f} m", "< 0.3 m")
        check("SIM-PX4-004 hover at 5 m, altitude error over 60 s", dv < 0.3, f"{dv:.3f} m", "< 0.3 m")
    if ev["vehicle"] == "quad" and "landed" in e:
        last = rows[-1]
        dist = math.hypot(last["pn"], last["pe"])
        check("SIM-PX4-005 mission then landing within 1 m of the start", dist < 1.0, f"{dist:.3f} m", "< 1 m")
        wps = [(20, 0), (20, 20), (0, 20), (0, 0)]
        mw = window(rows, e["mission_start"], e["landed"])
        miss = max(min(math.hypot(r["pn"] - n, r["pe"] - ea) for r in mw) for n, ea in wps)
        check("SIM-PX4-005 each of the 4 waypoints reached", miss < 2.0, f"closest approach {miss:.2f} m (worst)", "< 2 m")
    if ev["vehicle"] == "plane" and "mission_start" in e:
        wps = [(400, 0), (400, 400), (0, 400), (0, 0)]
        t_end = e.get("loiter_home", rows[-1]["t"])
        mw = window(rows, e["mission_start"], t_end)
        miss = max(min(math.hypot(r["pn"] - n, r["pe"] - ea) for r in mw) for n, ea in wps)
        check("SIM-PX4-006 plane reaches the 4 waypoints", miss < 30.0, f"closest approach {miss:.1f} m (worst)", "< 30 m")
        if "loiter_home" in e:
            lw = window(rows, e["loiter_home"] - 40.0, e["loiter_home"])
            cn = sum(r["pn"] for r in lw) / len(lw)
            ce = sum(r["pe"] for r in lw) / len(lw)
            dc = math.hypot(cn, ce)
            check("SIM-PX4-006 plane returns and loiters above home", dc < 60.0, f"loiter centre {dc:.1f} m from home", "< 60 m")
        tw = window(rows, e.get("airborne", 0), t_end)
        vmin = min(math.sqrt(r["vn"] ** 2 + r["ve"] ** 2 + r["vd"] ** 2) for r in tw) if tw else 0
        check("plane never slower than 15 m/s once airborne (no stall)", vmin > 15.0, f"{vmin:.1f} m/s", "> 15 m/s")

    ok = all(c["pass"] for c in checks)
    report = {"vehicle": ev["vehicle"], "pass": ok, "checks": checks, "events": e, "duration_s": rows[-1]["t"] if rows else 0}
    with open(os.path.join(d, "report.json"), "w") as f:
        json.dump(report, f, indent=2)
    lines = [f"# Vol {ev['vehicle']} — {'PASS' if ok else 'FAIL'}", "", "| Exigence | Verdict | Mesuré | Limite |", "| --- | --- | --- | --- |"]
    for c in checks:
        lines.append(f"| {c['id']} | {'PASS' if c['pass'] else 'FAIL'} | {c['measured']} | {c['limit']} |")
    open(os.path.join(d, "report.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
