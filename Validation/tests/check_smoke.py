#!/usr/bin/env python3
"""CI smoke test of simcore_qtg (the QTG campaign itself needs the flight logs, not in the repository):
every kind of task runs, the trim converges, and the turn at zero sideslip is within 5 % of r V = g tan(phi)
(not exact: the rudder holding the sideslip and the ailerons also make side force)."""
import json
import math
import subprocess
import sys

exe, tasks, out = sys.argv[1], sys.argv[2], sys.argv[3]
subprocess.run([exe, tasks, out], check=True)
r = json.load(open(out))
ok = True
ok &= r["trim"][0]["converged"] and 0.3 < r["trim"][0]["throttle"] < 0.8
ok &= r["climb"][0]["converged"] and r["climb"][0]["climb_rate"] > 0.5
t = r["turn"][0]
kin = math.degrees(9.80665 * math.tan(math.radians(t["bank_deg"])) / t["V"])
ok &= abs(t["turn_rate_deg_s"] / kin - 1.0) < 0.05 and abs(t["bank_deg"] - 20.0) < 0.5
ok &= len(r["replay"][0]["p"]) == 3 and r["replay"][0]["p"][2] > 0.0  # right aileron rolls right
print(json.dumps({"trim": r["trim"][0], "climb": r["climb"][0], "turn": t, "kinematic_turn_rate": kin}, indent=1))
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
