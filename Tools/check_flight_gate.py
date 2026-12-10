#!/usr/bin/env python3
"""Checks that the closed-loop gate can fail: a flight that passed is altered, and must then fail.

Usage: check_flight_gate.py LOG_DIR      (a quad flight with --ideal sensors that passed analyze_flight.py)

The truth log is copied and every true altitude is lowered by 1 m (pd + 1). SIM-PX4-004 allows 0.3 m in
hover, so analyze_flight.py must report that criterion as FAIL and exit non-zero. The original log is
scored again first and must still pass, otherwise the check proves nothing.
"""
import csv
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ANALYZE = os.path.join(HERE, "analyze_flight.py")
TARGET = "SIM-PX4-004 hover at 5 m, altitude error over 60 s"


def score(d):
    r = subprocess.run([sys.executable, ANALYZE, d], capture_output=True, text=True)
    return r.returncode, r.stdout


def main():
    src = sys.argv[1]
    code, _ = score(src)
    if code != 0:
        print(f"original flight does not pass (exit {code}): nothing to check")
        return 2
    with tempfile.TemporaryDirectory() as tmp:
        dst = os.path.join(tmp, "mutant")
        shutil.copytree(src, dst)
        with open(os.path.join(src, "truth.csv")) as f:
            rd = csv.DictReader(f)
            fields, rows = rd.fieldnames, list(rd)
        for r in rows:
            r["pd"] = repr(float(r["pd"]) + 1.0)
        with open(os.path.join(dst, "truth.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(rows)
        code, out = score(dst)
    line = next((x for x in out.splitlines() if TARGET in x), "")
    print(f"original: exit 0; altered (altitude - 1 m): exit {code}")
    print(line or f"criterion not found: {TARGET}")
    ok = code != 0 and "| FAIL |" in line
    print("gate check: " + ("OK, the altered flight fails" if ok else "FAILED, the altered flight was not caught"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
