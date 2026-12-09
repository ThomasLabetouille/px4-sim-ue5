#!/usr/bin/env python3
"""Summary table of a scenario campaign (runs.txt written by run_scenarios.sh)."""
import json
import os
import sys

out = sys.argv[1]
rows = []
for line in open(os.path.join(out, "runs.txt")):
    d, scen = line.split()
    p = os.path.join(d, "scenario_report.json")
    r = json.load(open(p)) if os.path.exists(p) else {"id": os.path.basename(scen), "pass": False, "criteria": []}
    rows.append((r, d))
L = [f"# Scénarios de pannes — {sum(r['pass'] for r, _ in rows)} sur {len(rows)} PASS", "",
     "| Scénario | Verdict | Critères en échec |", "| --- | --- | --- |"]
for r, d in rows:
    bad = [f"{c['criterion']} ({c['measured']})" for c in r["criteria"] if not c["pass"]]
    L.append(f"| {r['id']} | {'PASS' if r['pass'] else 'FAIL'} | {'; '.join(bad) if bad else '—'} |")
text = "\n".join(L) + "\n"
open(os.path.join(out, "summary.md"), "w").write(text)
print(text)
