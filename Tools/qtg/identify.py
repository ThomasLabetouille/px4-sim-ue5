#!/usr/bin/env python3
"""Identification of a SimCore model of "avion A" from one real PX4 flight (the identification flight).

The aircraft of the public logs is unknown: no mass, inertia or geometry. Only ratios are identifiable
from flight data (force / mass, moment / inertia), so a mass, inertias and a geometry are ASSUMED below;
any other consistent choice gives the same dynamics.

What the logs allow, and what they do not (see Docs/qtg/identification.md):
- Forces, from quasi-steady segments (level flight, full-throttle climbs, steady turns), 5 s averages:
  lift curve (C_L_0, C_L_alpha), drag polar (C_D_p, induced-drag factor) and a thrust map
  T = rho (t2 dt^2 + t1 dt Va). Least squares on segment means: the averaging removes the noise of the
  estimated angle of attack and of the 10 Hz commands.
- Roll, by output error on 3 s windows of manual flight (surfaces = sticks, no autopilot loop):
  p_dot = Lp(V) p + La(V) da + L0(V). Gives C_ell_p and C_ell_delta_a.
- The other moment derivatives are NOT identifiable from these logs. A first attempt by equation error
  on the whole flight gave R2 = 0.10 in pitch and 0.31 in roll, with signs that contradict physics
  (C_ell_p > 0, C_m_q > 0): surface commands logged as 10 Hz snapshots of a 250 Hz controller, most of
  the flight in closed loop. They are taken from the Aerosonde (same class, non-dimensional) and are
  marked as such; no QTG test depends on them except through trim elevator, which is not compared.

Usage: identify.py LOG.ulg AEROSONDE.json OUT_VEHICLE.json OUT_REPORT.md
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flight_log as fl  # noqa: E402
import segments as sg  # noqa: E402

G = 9.80665
ASSUMED = {"mass": 2.0, "S_wing": 0.40, "b": 1.80, "c": 0.22, "Jx": 0.12, "Jy": 0.10, "Jz": 0.20, "Jxz": 0.0,
           "max_deflection": 0.35}
V_REF = 16.0  # m/s, normalisation of the roll model


def lsq(X, y, names):
    coef, *_ = np.linalg.lstsq(X, y, rcond=None)
    res = y - X @ coef
    dof = max(len(y) - X.shape[1], 1)
    cov = (res @ res / dof) * np.linalg.inv(X.T @ X)
    r2 = 1 - (res @ res) / max(np.sum((y - y.mean()) ** 2), 1e-12)
    return {n: (float(c), float(np.sqrt(cov[i, i]))) for i, (n, c) in enumerate(zip(names, coef))}, float(r2), res


def imu_yaw_offset(d):
    """Yaw of the autopilot relative to the aircraft, from the apparent sideslip in steady, wings-level
    flight (zero for a symmetric aircraft flying straight): psi = -mean(beta) over the level segments."""
    lv = sg.find(d)["level"]
    return float(-np.degrees(np.mean([w["beta"] for w in lv]))), len(lv)


def alpha_from_attitude(w):
    """Angle of attack from pitch, bank and air-relative flight-path angle, (theta - gamma) / cos(phi).
    The EKF2 velocity-and-wind estimate of alpha is not used: its wind is 1 Hz and the aircraft flies
    with 6 to 10 deg of apparent sideslip (autopilot mounted at an angle, or crabbing), which leaks into
    it. This definition is the one a SimCore trim reproduces (pitch = alpha + gamma, wings level)."""
    gamma = np.arcsin(np.clip(w["climb"] / w["V"], -1, 1))
    return (w["pitch"] - gamma) / np.cos(w["roll"])


def lift_slope_theory(AR):
    """Finite-wing lift slope from thin-airfoil theory (Helmbold): 2 pi AR / (2 + sqrt(AR^2 + 4))."""
    return 2 * np.pi * AR / (2 + np.sqrt(AR ** 2 + 4))


def forces(d, segs):
    """What this log supports, and only that (see the module docstring and identification.md):
    - lift slope and Oswald factor are NOT identifiable (15-18 m/s, CL 0.29-0.45, alpha range of a few
      degrees under estimation noise): taken from theory for the assumed aspect ratio (Helmbold, e = 0.8);
    - C_L_0 from the quasi-steady segments, given that slope: CL (load factor) - CL_alpha alpha;
    - C_D_p and the thrust map from the energy balance over the whole free flight, 1 s samples of 2 s
      averages: dV/dt + g climb/V = T/m - D/m, T = rho t2 dt^2. A speed term t1 is not determined
      (standard error larger than the value) and is left at 0."""
    A = ASSUMED
    AR = A["b"] ** 2 / A["S_wing"]
    CLa = lift_slope_theory(AR)
    e = 0.8
    K = 1.0 / (np.pi * e * AR)
    rows = [w for k in ("level", "climb", "turn") for w in segs[k]]
    CLs = np.array([-w["fz"] / (0.5 * w["rho"] * w["V"] ** 2 * A["S_wing"] / A["mass"]) for w in rows])
    al = np.array([alpha_from_attitude(w) for w in rows])
    c0 = CLs - CLa * al
    lift = ({"C_L_0": (float(np.mean(c0)), float(np.std(c0, ddof=1) / np.sqrt(len(c0)))),
             "C_L_alpha (théorie)": (float(CLa), 0.0)}, float("nan"), None)

    t = d["t"]
    air = d["tas"] > 10.0
    idx = np.where(air)[0]
    m = air & (t > t[idx[0]] + 8) & (t < t[idx[-1]] - 8) & np.isfinite(d["throttle"]) & (np.abs(d["roll"]) < np.radians(45))
    N = 100

    def ma(x):
        return np.convolve(x, np.ones(N) / N, mode="same")

    V = ma(d["tas"])
    climb = ma(-d["vel"][:, 2])
    thr = ma(np.nan_to_num(d["throttle"]))
    dV = np.gradient(V, t)
    fz = ma(d["acc"][:, 2])
    rho = 1.225 * ma((d["ias"] / np.maximum(d["tas"], 1.0)) ** 2)
    sel = np.where(m)[0][::50]
    V, climb, thr, dV, fz, rho = (x[sel] for x in (V, climb, thr, dV, fz, rho))
    qS_m = 0.5 * rho * V ** 2 * A["S_wing"] / A["mass"]
    CL = -fz / qS_m
    y = dV + G * climb / V + qS_m * K * CL ** 2
    drag = lsq(np.vstack([-qS_m, rho * thr ** 2 / A["mass"]]).T, y, ["C_D_p", "thrust_t2"])
    drag[0]["thrust_t1"] = (0.0, 0.0)
    drag[0]["e (classe)"] = (e, 0.0)
    # Side force, static: fy = qbar S / m (C_Y_0 + C_Y_beta beta), from the same segment means. It sets
    # the turn rate for a given bank and sideslip (QTG-03).
    be = np.array([w["beta"] for w in rows])
    CY = np.array([w["fy"] / (0.5 * w["rho"] * w["V"] ** 2 * A["S_wing"] / A["mass"]) for w in rows])
    side = lsq(np.vstack([np.ones(len(be)), be]).T, CY, ["C_Y_0", "C_Y_beta"])
    return lift, drag, side, len(rows), len(sel), float(CLa), e


def roll_sim(theta, d, i, W, ail):
    Lp, La, L0 = theta
    p = d["gyro"][:, 0]
    V = d["tas"]
    x = p[i]
    out = np.empty(W)
    for k in range(W):
        s = V[i + k] / V_REF
        x = x + 0.02 * (Lp * s * x + La * s * s * ail[i + k] + L0 * s * s)
        out[k] = x
    return out


def roll_oe(d):
    """Output error, Gauss-Newton with a finite-difference Jacobian, over all manual windows."""
    starts, W = sg.roll_windows(d)
    ail, _, _ = fl.surfaces(d)
    meas = np.concatenate([d["gyro"][i:i + W, 0] for i in starts])

    def resid(th):
        return np.concatenate([roll_sim(th, d, i, W, ail) for i in starts]) - meas

    th = np.array([-10.0, 20.0, 0.0])
    for _ in range(30):
        r = resid(th)
        J = np.empty((len(r), 3))
        for j in range(3):
            h = 1e-4 * max(1.0, abs(th[j]))
            e = np.zeros(3)
            e[j] = h
            J[:, j] = (resid(th + e) - r) / h
        step, *_ = np.linalg.lstsq(J, -r, rcond=None)
        th = th + step
        if np.max(np.abs(step) / np.maximum(np.abs(th), 1e-3)) < 1e-6:
            break
    r = resid(th)
    cov = (r @ r / (len(r) - 3)) * np.linalg.inv(J.T @ J)
    vaf = 1 - np.sum(r ** 2) / np.sum((meas - meas.mean()) ** 2)
    return th, np.sqrt(np.diag(cov)), float(vaf), len(starts)


def main():
    log, donor_path, out_json, out_md = sys.argv[1:5]
    psi_m, n_lv = imu_yaw_offset(fl.load(log))
    d = fl.load(log, imu_yaw_deg=psi_m)
    segs = sg.find(d)
    lift, drag, side, nseg, nener, CLa, e_cls = forces(d, segs)
    th, th_sd, vaf, nwin = roll_oe(d)
    A = ASSUMED
    rho_ref = float(np.median([w["rho"] for k in segs for w in segs[k]]))
    qS = 0.5 * rho_ref * V_REF ** 2 * A["S_wing"]
    Clp = th[0] * 2 * V_REF * A["Jx"] / (qS * A["b"] ** 2)
    Clda = th[1] * A["Jx"] / (qS * A["b"]) / A["max_deflection"]
    Cl0 = th[2] * A["Jx"] / (qS * A["b"])
    with open(donor_path) as f:
        donor = json.load(f)["aero"]
    AR = A["b"] ** 2 / A["S_wing"]
    aero = {k: donor[k] for k in donor}
    aero.update({"S_wing": A["S_wing"], "b": A["b"], "c": A["c"],
                 "e": e_cls,
                 "C_L_0": lift[0]["C_L_0"][0], "C_L_alpha": CLa,
                 "C_D_p": drag[0]["C_D_p"][0], "C_D_delta_e": 0.0, "C_D_q": 0.0,
                 "C_ell_p": float(Clp), "C_ell_delta_a": float(Clda), "C_ell_0": float(Cl0),
                 "C_Y_0": side[0]["C_Y_0"][0], "C_Y_beta": side[0]["C_Y_beta"][0],
                 "alpha0": 0.30})
    identified = ["C_L_0", "C_D_p", "C_Y_0", "C_Y_beta", "C_ell_p", "C_ell_delta_a", "C_ell_0"]
    veh = {
        "type": "fixed_wing", "name": "avion_a",
        "source": (f"Identified by Tools/qtg/identify.py on PX4 log {os.path.basename(log)} (review.px4.io, public). "
                   f"Identified: {', '.join(identified)}, thrust map. C_L_alpha from thin-airfoil theory, e = 0.8 (class). "
                   "Other aerodynamic coefficients: Aerosonde "
                   "(Config/vehicles/aerosonde.json), not identifiable from this log. Mass, inertia and geometry ASSUMED."),
        "identified": identified,
        "imu_yaw_offset_deg": psi_m,
        "assumed": {k: A[k] for k in ("mass", "S_wing", "b", "c", "Jx", "Jy", "Jz", "Jxz")},
        "mass": A["mass"], "inertia": {"Jx": A["Jx"], "Jy": A["Jy"], "Jz": A["Jz"], "Jxz": A["Jxz"]},
        "aero": aero,
        "propulsion": {"model": "thrust_map", "t2": drag[0]["thrust_t2"][0], "t1": drag[0]["thrust_t1"][0]},
        "outputs": {"throttle": 0, "aileron_left": 1, "aileron_right": 2, "elevator": 3, "rudder": 4,
                    "max_deflection": A["max_deflection"], "servo_tau": 0.02},
        "contacts": [
            {"pos": [0.30, 0.00, 0.10], "stiffness": 4000.0, "damping": 80.0, "mu_long": 0.3, "mu_lat": 0.6},
            {"pos": [-0.10, 0.35, 0.10], "stiffness": 4000.0, "damping": 80.0, "mu_long": 0.3, "mu_lat": 0.6},
            {"pos": [-0.10, -0.35, 0.10], "stiffness": 4000.0, "damping": 80.0, "mu_long": 0.3, "mu_lat": 0.6}],
    }
    with open(out_json, "w") as f:
        json.dump(veh, f, indent=2)
    L = [f"# Identification de l'avion A — vol `{os.path.basename(log)}`", "",
         "Généré par `Tools/qtg/identify.py`. Masse, inerties et géométrie supposées : "
         + ", ".join(f"{k} = {v}" for k, v in A.items()) + ".", "",
         f"Autopilote tourné de {psi_m:+.1f}° en lacet par rapport à l'avion (dérapage apparent moyen sur {n_lv} paliers du vol, "
         "attitude, vitesses angulaires et force spécifique ramenées dans les axes de l'avion avant tout le reste).", "",
         f"Segments quasi stationnaires retenus : {len(segs['level'])} paliers, {len(segs['climb'])} montées plein gaz, "
         f"{len(segs['turn'])} virages stabilisés ({nseg} au total). Masse volumique médiane {rho_ref:.3f} kg/m³.", "",
         "## Portance", "", f"Pente théorique (Helmbold, allongement {AR:.1f}) : C_L_alpha = {CLa:.3f} /rad. "
         f"C_L_0 = {lift[0]['C_L_0'][0]:.4f} ± {lift[0]['C_L_0'][1]:.2g} (moyenne sur les {nseg} segments).", "",
         f"## Traînée et poussée, bilan d'énergie sur {nener} échantillons de 1 s (R² = {drag[1]:.3f})", "",
         "| Coefficient | Valeur | Écart type |", "| --- | --- | --- |"]
    L += [f"| {k} | {v:.4g} | {s_:.2g} |" for k, (v, s_) in drag[0].items()]
    L += ["", f"## Force latérale, segments (R² = {side[1]:.3f})", "", "| Coefficient | Valeur | Écart type |", "| --- | --- | --- |"]
    L += [f"| {k} | {v:.4g} | {s_:.2g} |" for k, (v, s_) in side[0].items()]
    L += ["",
          f"## Roulis, erreur de sortie sur {nwin} fenêtres de 3 s en vol manuel (VAF = {100 * vaf:.0f} %)", "",
          "| Paramètre | Valeur à 16 m/s | Écart type | Coefficient | Valeur |", "| --- | --- | --- | --- | --- |",
          f"| Lp | {th[0]:.2f} 1/s | {th_sd[0]:.2g} | C_ell_p | {Clp:.4g} |",
          f"| La | {th[1]:.2f} rad/s² par unité de commande | {th_sd[1]:.2g} | C_ell_delta_a | {Clda:.4g} |",
          f"| L0 | {th[2]:.3f} rad/s² | {th_sd[2]:.2g} | C_ell_0 | {Cl0:.4g} |", ""]
    with open(out_md, "w") as f:
        f.write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
