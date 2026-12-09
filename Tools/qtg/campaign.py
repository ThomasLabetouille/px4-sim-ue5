#!/usr/bin/env python3
"""Mini-QTG campaign: identification on flight A1, validation on flight A2, self-check on A1, mutants.

    campaign.py LOG_DIR OUT_DIR

LOG_DIR holds the public PX4 logs of avion A (review.px4.io):
    7ce4abb5-cacd-4732-a302-acd3a265deed.ulg   flight A1, identification
    178e9452-5ce8-4024-9ef5-1e9ce6da4cd9.ulg   flight A2, validation

Every QTG test must pass on the model and fail on at least one of its mutants (a deliberately wrong
model); a test whose mutants all pass cannot fail and is reported as invalid. The mutants are fixed
here, before the validation run (SRS rev D, section 7).
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
A1 = "7ce4abb5-cacd-4732-a302-acd3a265deed.ulg"
A2 = "178e9452-5ce8-4024-9ef5-1e9ce6da4cd9.ulg"

# (test it must fail, what it breaks, {path: factor})
MUTANTS = [
    ("QTG-01", "traînée parasite x 1,5", {"aero.C_D_p": 1.5}),
    ("QTG-01", "portance à incidence nulle - 0,1", {"aero.C_L_0": ("add", -0.1)}),
    ("QTG-02", "poussée x 0,8", {"propulsion.t2": 0.8}),
    ("QTG-03", "Oswald x 0,4 (traînée induite x 2,5)", {"aero.e": 0.4}),
    ("QTG-04", "efficacité des ailerons x 0,5", {"aero.C_ell_delta_a": 0.5}),
    ("QTG-04", "amortissement en roulis x 2", {"aero.C_ell_p": 2.0}),
]


def override(vehicle, changes):
    out = {}
    for path, f in changes.items():
        sec, key = path.split(".")
        v = vehicle[sec][key]
        new = v + f[1] if isinstance(f, tuple) else v * f
        out.setdefault(sec, {})[key] = new
    return out


def run(args):
    r = subprocess.run([sys.executable, os.path.join(HERE, "run_qtg.py")] + args, stdout=subprocess.PIPE, text=True)
    return r.returncode


def main():
    logs, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    veh_path = os.path.join(ROOT, "Config", "vehicles", "avion_a.json")
    subprocess.run([sys.executable, os.path.join(HERE, "identify.py"), os.path.join(logs, A1),
                    os.path.join(ROOT, "Config", "vehicles", "aerosonde.json"), veh_path,
                    os.path.join(out, "identification.md")], check=True, stdout=subprocess.DEVNULL)
    with open(veh_path) as f:
        veh = json.load(f)
    run([os.path.join(logs, A2), veh_path, os.path.join(out, "validation_A2"), "--tag", "validation sur le vol A2"])
    run([os.path.join(logs, A1), veh_path, os.path.join(out, "selfcheck_A1"), "--tag", "vol A1, celui de l'identification (contrôle de cohérence, pas une validation)"])
    with open(os.path.join(out, "validation_A2", "qtg.json")) as f:
        nominal = json.load(f)["tests"]
    rows = []
    for test, what, changes in MUTANTS:
        tag = f"mutant {what}"
        d = os.path.join(out, "mutants", what.replace(" ", "_").replace(",", "").replace("(", "").replace(")", ""))
        run([os.path.join(logs, A2), veh_path, d, "--override", json.dumps(override(veh, changes)), "--tag", tag])
        with open(os.path.join(d, "qtg.json")) as f:
            mt = json.load(f)["tests"]
        rows.append({"test": test, "mutant": what, "nominal_pass": nominal[test]["pass"], "mutant_pass": mt[test]["pass"]})
    L = ["# Mutants du mini-QTG (vol A2)", "", "Un test valide passe sur le modèle et échoue sur au moins un de ses mutants.", "",
         "| Test | Mutant | Modèle | Mutant | Le test sait-il échouer ? |", "| --- | --- | --- | --- | --- |"]
    for r in rows:
        ok = "oui" if not r["mutant_pass"] else "non"
        if not r["nominal_pass"]:
            ok = "sans objet (le test échoue déjà sur le modèle)"
        L.append(f"| {r['test']} | {r['mutant']} | {'PASS' if r['nominal_pass'] else 'FAIL'} | {'PASS' if r['mutant_pass'] else 'FAIL'} | {ok} |")
    with open(os.path.join(out, "mutants.md"), "w") as f:
        f.write("\n".join(L) + "\n")
    with open(os.path.join(out, "mutants.json"), "w") as f:
        json.dump(rows, f, indent=1)
    print("\n".join(L))


if __name__ == "__main__":
    main()
