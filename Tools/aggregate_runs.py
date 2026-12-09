#!/usr/bin/env python3
"""Aggregates the report.json of several runs (listed in runs.txt) into summary.md and summary.json."""
import json
import math
import os
import sys


def main():
    out = sys.argv[1]
    with open(os.path.join(out, "runs.txt")) as f:
        runs = [line.strip() for line in f if line.strip()]
    reports = []
    for r in runs:
        p = os.path.join(r, "report.json")
        if os.path.exists(p):
            with open(p) as f:
                rep = json.load(f)
            rep["dir"] = os.path.basename(r.rstrip("/"))
            reports.append(rep)
        else:
            reports.append({"dir": os.path.basename(r.rstrip("/")), "pass": False, "checks": [], "missing": True})
    ids = []
    for rep in reports:
        for c in rep["checks"]:
            if not c.get("info") and c["id"] not in ids:
                ids.append(c["id"])
    lines = [f"# Monte Carlo — {len(reports)} vols, {sum(r['pass'] for r in reports)} PASS", "",
             "| Exigence | " + " | ".join(f"graine {r.get('seed', '?')}" for r in reports) + " |",
             "| --- |" + " --- |" * len(reports)]
    for i in ids:
        cells = []
        for rep in reports:
            c = next((c for c in rep["checks"] if c["id"] == i), None)
            cells.append("—" if c is None else f"{'PASS' if c['pass'] else 'FAIL'} {c['measured']}")
        lines.append(f"| {i} | " + " | ".join(cells) + " |")
    hov = [r["navigation"]["hover"] for r in reports if r.get("navigation", {}).get("hover")]
    if hov:
        def row(name, key, fmt):
            return f"| {name} | " + " | ".join(fmt.format(h[key]) for h in hov) + " |"
        lines += ["", "Navigation pendant le stationnaire :", "",
                  "| Grandeur | " + " | ".join(f"graine {r.get('seed', '?')}" for r in reports if r.get("navigation", {}).get("hover")) + " |",
                  "| --- |" + " --- |" * len(hov),
                  row("erreur de navigation horizontale RMS [m]", "nav_h_rms", "{:.3f}"),
                  row("erreur GNSS injectée RMS [m]", "gnss_err_h_rms", "{:.3f}"),
                  row("résidu horizontal RMS [m]", "residual_h_rms", "{:.3f}"),
                  row("retard EKF2 sur l'erreur injectée [s]", "nav_lag_s", "{:.2f}"),
                  row("erreur de navigation verticale RMS [m]", "nav_v_rms", "{:.3f}"),
                  row("échantillons dans eph (attendu 63 %)", "frac_within_eph", "{:.0%}"),
                  row("échantillons dans 2·eph (attendu 98 %)", "frac_within_2eph", "{:.0%}")]
    # SIM-NAV-006: consistency of the onboard estimator, pooled over the flights with realistic sensors.
    pooled_ok = True
    obs = [r["navigation"]["onboard"] for r in reports
           if r.get("sensors") == "realistic" and r.get("navigation", {}).get("onboard")]
    if obs:
        n = sum(o["samples"] for o in obs)
        rn = math.sqrt(sum(o["sum_zn2"] for o in obs) / n)
        re_ = math.sqrt(sum(o["sum_ze2"] for o in obs) / n)
        own = math.sqrt(sum(o["sum_eh2"] for o in obs) / n)
        n2 = sum(o.get("ekf2_samples", 0) for o in obs)
        ekf2 = math.sqrt(sum(o.get("ekf2_sum_eh2", 0.0) for o in obs) / n2) if n2 else float("nan")
        c1 = 0.5 <= rn <= 1.5 and 0.5 <= re_ <= 1.5
        c2 = own <= 1.25 * ekf2
        pooled_ok = c1 and c2
        lines += ["", f"Estimateur embarqué, {len(obs)} vols réalistes mis en commun ({n} échantillons) :", "",
                  "| Exigence | Verdict | Mesuré | Limite |", "| --- | --- | --- | --- |",
                  f"| SIM-NAV-006 erreur normalisée RMS nord / est | {'PASS' if c1 else 'FAIL'} | {rn:.2f} / {re_:.2f} | dans [0,5 ; 1,5] |",
                  f"| SIM-NAV-006 erreur horizontale RMS, NavEst contre EKF2 | {'PASS' if c2 else 'FAIL'} | {own:.3f} m contre {ekf2:.3f} m | ≤ 1,25 × EKF2 |"]
        pooled = {"nees_rms_n": rn, "nees_rms_e": re_, "navest_err_h_rms": own, "ekf2_err_h_rms": ekf2, "samples": n, "pass": pooled_ok}
    else:
        pooled = None
    text = "\n".join(lines) + "\n"
    with open(os.path.join(out, "summary.md"), "w") as f:
        f.write(text)
    with open(os.path.join(out, "summary.json"), "w") as f:
        json.dump({"runs": reports, "onboard_pooled": pooled} if pooled else reports, f, indent=2)
    print(text)
    return 0 if all(r["pass"] for r in reports) and pooled_ok else 1


if __name__ == "__main__":
    sys.exit(main())
