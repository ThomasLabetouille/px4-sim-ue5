#!/usr/bin/env python3
"""Aggregates the report.json of several runs (listed in runs.txt) into summary.md and summary.json."""
import json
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
    text = "\n".join(lines) + "\n"
    with open(os.path.join(out, "summary.md"), "w") as f:
        f.write(text)
    with open(os.path.join(out, "summary.json"), "w") as f:
        json.dump(reports, f, indent=2)
    print(text)
    return 0 if all(r["pass"] for r in reports) else 1


if __name__ == "__main__":
    sys.exit(main())
