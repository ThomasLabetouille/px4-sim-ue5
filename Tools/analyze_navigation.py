#!/usr/bin/env python3
"""Separates estimation errors from control errors in a closed-loop flight, from PX4's ULog.

With realistic sensors the vehicle does not stay where it is told to: it stays where its estimate says
it is. Three errors are computed on PX4's own timestamps (lockstep, so ULog time = sim time + offset):

    tracking error    EKF2 estimate - setpoint          (what the controller is responsible for)
    navigation error  EKF2 estimate - truth             (what the estimator is responsible for)
    injected error    GNSS Gauss-Markov error           (what the simulator put in the measurements)

The EKF2 local frame is anchored on a GNSS fix (ref_lat/ref_lon), which carries GNSS error itself. The
estimate is therefore moved into the true NED frame through that origin before being compared to truth.

Usage: analyze_navigation.py LOG_DIR      (also called by analyze_flight.py)
Needs numpy and pyulog; writes nav_hover.png when matplotlib is available.
"""
import csv
import glob
import json
import math
import os
import sys

import numpy as np

A_WGS84 = 6378137.0
E2_WGS84 = 6.69437999014e-3


def load_truth(d):
    with open(os.path.join(d, "truth.csv")) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0].keys()}


def load_meta(d):
    p = os.path.join(d, "truth_meta.json")
    if os.path.exists(p):
        with open(p) as f:
            return json.load(f)
    # Logs from before the metadata file: ideal sensors, default home.
    return {"noise_scale": 0.1, "correlated_errors": False, "home_lat_deg": 43.565, "home_lon_deg": 1.48,
            "home_alt_m": 150.0, "px4_time_offset_us": 1000000}


def is_realistic(meta):
    return bool(meta.get("correlated_errors")) and meta.get("noise_scale", 0) >= 1.0


def latlon_to_ned_offset(lat_deg, lon_deg, lat0_deg, lon0_deg):
    """North/east offset of (lat, lon) from (lat0, lon0) [m]; exact enough for offsets of a few km."""
    phi = math.radians(lat0_deg)
    s = math.sin(phi)
    rn = A_WGS84 / math.sqrt(1 - E2_WGS84 * s * s)           # prime vertical radius
    rm = rn * (1 - E2_WGS84) / (1 - E2_WGS84 * s * s)         # meridian radius
    return (math.radians(lat_deg - lat0_deg) * rm, math.radians(lon_deg - lon0_deg) * rn * math.cos(phi))


def topic(ulog, name):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == 0:
            return d.data
    return None


def find_ulog(d):
    files = sorted(glob.glob(os.path.join(d, "px4_ulog", "**", "*.ulg"), recursive=True))
    return files[-1] if files else None


def series(d):
    """Everything on the EKF2 output timestamps, in the true NED frame. Returns None without a ULog."""
    from pyulog import ULog  # imported here so analyze_flight.py still runs without pyulog

    path = find_ulog(d)
    if path is None:
        return None
    meta = load_meta(d)
    truth = load_truth(d)
    u = ULog(path)
    lp = topic(u, "vehicle_local_position")
    sp = topic(u, "vehicle_local_position_setpoint")
    gt = topic(u, "vehicle_local_position_groundtruth")
    off = meta.get("px4_time_offset_us", 1000000)
    t = (lp["timestamp"].astype(np.float64) - off) * 1e-6
    ok = (lp["ref_timestamp"] > 0) & (t >= truth["t"][0]) & (t <= truth["t"][-1])
    t = t[ok]
    # EKF2 origin in the true frame. It can be reset during the flight, so it is taken sample by sample.
    on, oe = np.zeros(len(t)), np.zeros(len(t))
    lat, lon = lp["ref_lat"][ok], lp["ref_lon"][ok]
    cache = {}
    for i in range(len(t)):
        key = (lat[i], lon[i])
        if key not in cache:
            cache[key] = latlon_to_ned_offset(lat[i], lon[i], meta["home_lat_deg"], meta["home_lon_deg"])
        on[i], oe[i] = cache[key]
    ekf = np.vstack([lp["x"][ok] + on, lp["y"][ok] + oe, lp["z"][ok]]).T
    tru = np.vstack([np.interp(t, truth["t"], truth[k]) for k in ("pn", "pe", "pd")]).T
    if "gnss_err_n" in truth:
        gerr = np.vstack([np.interp(t, truth["t"], truth[k]) for k in ("gnss_err_n", "gnss_err_e", "gnss_err_d")]).T
    else:
        gerr = np.zeros_like(tru)
    ts = (sp["timestamp"].astype(np.float64) - off) * 1e-6
    # Setpoints are held between updates (zero-order hold), not interpolated.
    idx = np.clip(np.searchsorted(ts, t, side="right") - 1, 0, len(ts) - 1)
    spt = np.vstack([sp["x"][idx] + on, sp["y"][idx] + oe, sp["z"][idx]]).T
    vel = np.vstack([np.interp(t, truth["t"], truth[k]) for k in ("vn", "ve")]).T
    out = {"t": t, "ekf": ekf, "truth": tru, "gnss_err": gerr, "setpoint": spt, "vel_h": vel,
           "truth_raw": truth, "params": dict(u.initial_parameters),
           "eph": lp["eph"][ok], "epv": lp["epv"][ok], "ulog": os.path.relpath(path, d), "meta": meta}
    if gt is not None:
        out["gt_t"] = (gt["timestamp"].astype(np.float64) - off) * 1e-6
        out["gt_vz"] = gt["vz"]
        out["truth_t"], out["truth_vd"] = truth["t"], truth["vd"]
    return out


def time_alignment_ms(s):
    """Lag between PX4's ground-truth topic and the host log, from the vertical velocity. Checks the time
    convention (ULog time = sim time + offset) that every other number here relies on."""
    if "gt_t" not in s:
        return None
    t = np.arange(max(s["gt_t"][0], s["truth_t"][0]) + 1, min(s["gt_t"][-1], s["truth_t"][-1]) - 1, 0.002)
    a = np.interp(t, s["gt_t"], s["gt_vz"])
    best, best_lag = -1.0, 0.0
    for lag in np.arange(-0.1, 0.1001, 0.002):
        b = np.interp(t + lag, s["truth_t"], s["truth_vd"])
        c = np.dot(a - a.mean(), b - b.mean()) / (np.std(a) * np.std(b) * len(a) + 1e-12)
        if c > best:
            best, best_lag = c, lag
    return best_lag * 1e3


def _best_lag(t, est, tr):
    best = None
    for lag in np.arange(-0.3, 0.3001, 0.005):
        tn = np.interp(t - lag, tr["t"], tr["pn"])
        te = np.interp(t - lag, tr["t"], tr["pe"])
        r = float(np.sqrt(np.mean((est[:, 0] - tn) ** 2 + (est[:, 1] - te) ** 2)))
        if best is None or r < best[1]:
            best = (float(lag), r)
    return best


def position_delay_s(s, t0, t1, min_speed=2.0, segments=4):
    """Delay of the EKF2 position behind the true position while moving faster than min_speed, after the
    injected GNSS error is removed: the delay that best superimposes the two tracks. Zero for a
    well-configured filter; a mismatch between the real GNSS latency and EKF2_GPS_DELAY shows up here.

    Returns (delay, track residual, standard error). The standard error comes from the spread of the delay
    found on `segments` consecutive parts of the flight: the residual is correlated in time, so the
    spread is a more honest measure of precision than any formula assuming independent samples."""
    m = (s["t"] >= t0) & (s["t"] <= t1) & (np.hypot(s["vel_h"][:, 0], s["vel_h"][:, 1]) > min_speed)
    if m.sum() < 200 * segments:
        return None
    t = s["t"][m]
    est = s["ekf"][m][:, :2] - s["gnss_err"][m][:, :2]
    tr = s["truth_raw"]
    lag, resid = _best_lag(t, est, tr)
    parts = [_best_lag(t[i], est[i], tr)[0] for i in np.array_split(np.arange(len(t)), segments)]
    stderr = float(np.std(parts, ddof=1) / np.sqrt(segments))
    return lag, resid, stderr


def window_stats(s, t0, t1):
    m = (s["t"] >= t0) & (s["t"] <= t1)
    track = s["ekf"][m] - s["setpoint"][m]
    nav = s["ekf"][m] - s["truth"][m]
    resid = nav - s["gnss_err"][m]
    dev = s["truth"][m] - s["setpoint"][m]
    h = lambda v: np.hypot(v[:, 0], v[:, 1])
    rms = lambda x: float(np.sqrt(np.mean(x ** 2)))
    nav_h = h(nav)
    eph = s["eph"][m]
    corr = [float(np.corrcoef(nav[:, k], s["gnss_err"][m][:, k])[0, 1]) if np.std(s["gnss_err"][m][:, k]) > 0 else float("nan")
            for k in range(3)]
    # Lag of the navigation error behind the injected error (EKF2 low-pass filters the GNSS), from the
    # cross-correlation of the horizontal components. Reported, not judged.
    tt = s["t"][m]
    best, lag_s = -1.0, 0.0
    if len(tt) > 100:
        grid = np.arange(tt[0] + 5.0, tt[-1] - 5.0, 0.05)
        for lag in np.arange(-1.0, 5.001, 0.05):
            c = 0.0
            for k in range(2):
                a = np.interp(grid, tt, nav[:, k])
                b = np.interp(grid - lag, tt, s["gnss_err"][m][:, k])
                if np.std(b) > 0:
                    c += np.corrcoef(a, b)[0, 1] / 2
            if c > best:
                best, lag_s = c, float(lag)
    return {
        "samples": int(m.sum()),
        "nav_lag_s": lag_s, "nav_lag_corr": float(best),
        "residual_v_rms": rms(resid[:, 2]),
        "tracking_h_max": float(h(track).max()), "tracking_v_max": float(np.abs(track[:, 2]).max()),
        "truth_vs_setpoint_h_max": float(h(dev).max()), "truth_vs_setpoint_v_max": float(np.abs(dev[:, 2]).max()),
        "nav_h_rms": rms(nav_h), "nav_h_max": float(nav_h.max()), "nav_v_rms": rms(nav[:, 2]),
        "gnss_err_h_rms": rms(h(s["gnss_err"][m])),
        "residual_h_rms": rms(h(resid)),
        "corr_nav_gnss_n": corr[0], "corr_nav_gnss_e": corr[1], "corr_nav_gnss_d": corr[2],
        "frac_within_eph": float(np.mean(nav_h <= eph)), "frac_within_2eph": float(np.mean(nav_h <= 2 * eph)),
        "eph_mean": float(np.mean(eph)),
    }


def plot_hover(s, t0, t1, path, title):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    m = (s["t"] >= t0) & (s["t"] <= t1)
    t = s["t"][m] - t0
    nav = s["ekf"][m] - s["truth"][m]
    track = s["ekf"][m] - s["setpoint"][m]
    dev = s["truth"][m] - s["setpoint"][m]
    g = s["gnss_err"][m]
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for k, name in ((0, "north"), (1, "east")):
        ax[k].plot(t, g[:, k], color="0.6", lw=2.5, label="GNSS error injected by the simulator")
        ax[k].plot(t, nav[:, k], color="C0", lw=1.2, label="EKF2 navigation error (estimate - truth)")
        ax[k].plot(t, -dev[:, k], color="C3", lw=0.8, ls="--", label="-(truth - setpoint)")
        ax[k].set_ylabel(f"{name} [m]")
        ax[k].grid(alpha=0.3)
    ax[0].legend(loc="upper right", fontsize=8)
    ax[2].plot(t, np.hypot(track[:, 0], track[:, 1]), color="C2", label="horizontal tracking error (estimate - setpoint)")
    ax[2].plot(t, np.abs(track[:, 2]), color="C1", label="vertical tracking error")
    ax[2].set_ylabel("[m]")
    ax[2].set_xlabel("time in hover [s]")
    ax[2].grid(alpha=0.3)
    ax[2].legend(loc="upper right", fontsize=8)
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def onboard_stats(truth, t0, t1, ekf2_series=None):
    """The onboard estimator (NavEst, columns nav_* of truth.csv, already in the true frame) over [t0, t1]:
    errors, the uncertainty it announces, and the sums needed to pool consistency over several flights."""
    if "nav_valid" not in truth:
        return None
    m = (truth["t"] >= t0) & (truth["t"] <= t1) & (truth["nav_valid"] > 0.5)
    if m.sum() < 50:
        return None
    # The estimate is for the instant of the newest IMU sample (nav_t), up to 4 ms before the log line:
    # the truth is interpolated at that instant (3 ms at 25 m/s is 7.5 cm).
    tn = truth["nav_t"][m] if "nav_t" in truth else truth["t"][m]
    e = np.vstack([truth["nav_p" + k][m] - np.interp(tn, truth["t"], truth["p" + k]) for k in ("n", "e", "d")]).T
    sig = np.vstack([truth["nav_s" + k][m] for k in ("n", "e", "d")]).T
    eh = np.hypot(e[:, 0], e[:, 1])
    eph = np.hypot(sig[:, 0], sig[:, 1])
    zn, ze = e[:, 0] / sig[:, 0], e[:, 1] / sig[:, 1]
    out = {
        "samples": int(m.sum()),
        "err_h_rms": float(np.sqrt(np.mean(eh ** 2))), "err_h_max": float(eh.max()),
        "err_v_rms": float(np.sqrt(np.mean(e[:, 2] ** 2))),
        "eph_mean": float(np.mean(eph)),
        "frac_within_eph": float(np.mean(eh <= eph)), "frac_within_2eph": float(np.mean(eh <= 2 * eph)),
        "nees_rms_n": float(np.sqrt(np.mean(zn ** 2))), "nees_rms_e": float(np.sqrt(np.mean(ze ** 2))),
        "sum_zn2": float(np.sum(zn ** 2)), "sum_ze2": float(np.sum(ze ** 2)), "sum_eh2": float(np.sum(eh ** 2)),
    }
    if ekf2_series is not None:
        k = (ekf2_series["t"] >= t0) & (ekf2_series["t"] <= t1)
        e2 = ekf2_series["ekf"][k] - ekf2_series["truth"][k]
        eh2 = np.hypot(e2[:, 0], e2[:, 1])
        out["ekf2_err_h_rms"] = float(np.sqrt(np.mean(eh2 ** 2)))
        out["ekf2_sum_eh2"] = float(np.sum(eh2 ** 2))
        out["ekf2_samples"] = int(k.sum())
        out["ekf2_frac_within_eph"] = float(np.mean(eh2 <= ekf2_series["eph"][k]))
        out["ekf2_frac_within_2eph"] = float(np.mean(eh2 <= 2 * ekf2_series["eph"][k]))
    return out


def plot_onboard(truth, s, t0, t1, path, title):
    """North and east errors of NavEst and EKF2 with the 2-sigma band each one announces."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    m = (truth["t"] >= t0) & (truth["t"] <= t1) & (truth["nav_valid"] > 0.5)
    tn = truth["nav_t"][m] if "nav_t" in truth else truth["t"][m]
    k = (s["t"] >= t0) & (s["t"] <= t1)
    fig, ax = plt.subplots(2, 1, figsize=(9, 6.5), sharex=True)
    for i, (axis, name) in enumerate((("n", "north"), ("e", "east"))):
        e_nav = truth["nav_p" + axis][m] - np.interp(tn, truth["t"], truth["p" + axis])
        sig = truth["nav_s" + axis][m]
        e2 = s["ekf"][k][:, i] - s["truth"][k][:, i]
        sig2 = s["eph"][k] / math.sqrt(2.0)
        ax[i].fill_between(tn - t0, -2 * sig, 2 * sig, color="C0", alpha=0.15, lw=0, label="NavEst: 2 sigma announced")
        ax[i].plot(tn - t0, e_nav, color="C0", lw=1.2, label="NavEst error")
        ax[i].plot(s["t"][k] - t0, 2 * sig2, color="C3", lw=0.8, ls=":", label="EKF2: 2 eph/sqrt(2) announced")
        ax[i].plot(s["t"][k] - t0, -2 * sig2, color="C3", lw=0.8, ls=":")
        ax[i].plot(s["t"][k] - t0, e2, color="C3", lw=1.0, label="EKF2 error")
        ax[i].set_ylabel(f"{name} error [m]")
        ax[i].grid(alpha=0.3)
    ax[0].legend(loc="upper right", fontsize=8, ncol=2)
    ax[1].set_xlabel("time since arming [s]")
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def host_navest_line(d):
    """'[host] onboard estimator: ... N dropped, X us per IMU sample' -> (dropped, us) or None."""
    import re
    p = os.path.join(d, "host.log")
    if not os.path.exists(p):
        return None
    with open(p) as f:
        for line in f:
            m = re.search(r"onboard estimator: .* (\d+) dropped, ([0-9.eE+-]+) us per IMU sample", line)
            if m:
                return int(m.group(1)), float(m.group(2))
    return None


def navigation_checks(d, ev):
    """Returns (checks, metrics). Checks follow the SRS rev B; metrics are reported, not judged."""
    checks, metrics = [], {}
    meta = load_meta(d)
    realistic = is_realistic(meta)
    try:
        s = series(d)
    except ImportError:
        if realistic:
            checks.append({"id": "SIM-PX4-009 navigation analysis", "pass": False, "measured": "pyulog not installed", "limit": "-"})
        return checks, metrics
    if s is None:
        if realistic:
            checks.append({"id": "SIM-PX4-009 navigation analysis", "pass": False, "measured": "no ULog in px4_ulog/", "limit": "-"})
        return checks, metrics
    lag = time_alignment_ms(s)
    metrics["time_alignment_ms"] = None if lag is None else float(lag)
    metrics["ulog"] = s["ulog"]
    if lag is not None:
        checks.append({"id": "time convention: PX4 ground truth vs host log", "pass": bool(abs(lag) <= 20.0),
                       "measured": f"lag {lag:+.0f} ms", "limit": "|lag| <= 20 ms (one HIL_STATE period)"})
    e = ev.get("events", {})
    # SIM-PX4-012: PX4 must expect the GNSS latency the simulator really applies (FA-SIM-004).
    gps_delay = s["params"].get("EKF2_GPS_DELAY")
    lat_ms = meta.get("gnss_latency_ms", 120.0)
    metrics["EKF2_GPS_DELAY_ms"] = gps_delay
    if gps_delay is not None:
        checks.append({"id": "SIM-PX4-012 EKF2_GPS_DELAY equals the simulated GNSS latency", "pass": bool(abs(gps_delay - lat_ms) <= 1.0),
                       "measured": f"EKF2_GPS_DELAY {gps_delay:.0f} ms, model {lat_ms:.0f} ms", "limit": "equal to 1 ms"})
    t_move0 = e.get("mission_start", e.get("takeoff_cmd"))
    t_move1 = e.get("loiter_home", e.get("landed", float(s["t"][-1])))
    if t_move0 is not None:
        pd = position_delay_s(s, t_move0, t_move1)
        if pd is not None:
            metrics["position_delay_s"], metrics["position_delay_residual_m"], metrics["position_delay_stderr_s"] = pd
            # SRS rev C: judged only where the measurement resolves the limit (standard error <= half of it).
            judged = pd[2] <= 0.010
            checks.append({"id": "SIM-PX4-012 EKF2 position delay behind truth in motion (> 2 m/s)",
                           "pass": bool(abs(pd[0]) <= 0.02) if judged else True, "info": not judged,
                           "measured": f"{pd[0] * 1e3:+.0f} ms (standard error {pd[2] * 1e3:.0f} ms over 4 segments, track residual {pd[1]:.2f} m RMS)"
                                       + ("" if judged else ", not resolvable on this flight"),
                           "limit": "|delay| <= 20 ms, judged if standard error <= 10 ms"})
    if ev.get("vehicle") == "quad" and "hover_start" in e and "hover_end" in e:
        w = window_stats(s, e["hover_start"], e["hover_end"])
        metrics["hover"] = w
        plot = plot_hover(s, e["hover_start"], e["hover_end"], os.path.join(d, "nav_hover.png"),
                          f"Quad hover, {'realistic' if realistic else 'ideal'} sensors, seed {meta.get('seed', '?')}")
        if plot:
            metrics["figure"] = "nav_hover.png"
        if realistic:
            checks.append({"id": "SIM-PX4-009 hover: horizontal tracking error (EKF2 - setpoint)", "pass": bool(w["tracking_h_max"] < 0.3),
                           "measured": f"{w['tracking_h_max']:.3f} m", "limit": "< 0.3 m"})
            checks.append({"id": "SIM-PX4-009 hover: vertical tracking error (EKF2 - setpoint)", "pass": bool(w["tracking_v_max"] < 0.3),
                           "measured": f"{w['tracking_v_max']:.3f} m", "limit": "< 0.3 m"})
            checks.append({"id": "SIM-PX4-009 hover: navigation error explained by the injected GNSS error", "pass": bool(w["residual_h_rms"] < 0.2),
                           "measured": f"RMS residual {w['residual_h_rms']:.3f} m (navigation error RMS {w['nav_h_rms']:.3f} m)",
                           "limit": "< 0.2 m RMS"})
    if ev.get("vehicle") == "plane" and "mission_start" in e:
        t1 = e.get("loiter_home", float(s["t"][-1]))
        metrics["mission"] = window_stats(s, e["mission_start"], t1)

    # Onboard estimator (NavEst) next to EKF2, over the whole flight (arming to landing or end of loiter).
    hl = host_navest_line(d)
    if hl is not None:
        dropped, us = hl
        metrics["navest_us_per_imu"] = us
        checks.append({"id": "SIM-NAV-005 onboard estimator on every frame, in real time", "pass": bool(dropped == 0 and us < 400.0),
                       "measured": f"{dropped} frames dropped, {us:.1f} us per IMU sample", "limit": "0 dropped, < 400 us (10 % of 4 ms)"})
    if "armed" in e:
        t_end = e.get("landed", e.get("loiter_home", float(s["truth_raw"]["t"][-1])))
        ob = onboard_stats(s["truth_raw"], e["armed"], t_end, s)
        if ob:
            metrics["onboard"] = ob
            fig = plot_onboard(s["truth_raw"], s, e["armed"], t_end, os.path.join(d, "nav_onboard.png"),
                               f"{ev.get('vehicle')}, {'realistic' if realistic else 'ideal'} sensors, seed {meta.get('seed', '?')}: "
                               "position error and announced uncertainty")
            if fig:
                metrics["figure_onboard"] = "nav_onboard.png"
    return checks, metrics


def main():
    d = sys.argv[1]
    with open(os.path.join(d, "events.json")) as f:
        ev = json.load(f)
    checks, metrics = navigation_checks(d, ev)
    print(json.dumps({"checks": checks, "metrics": metrics}, indent=2))
    return 0 if all(c["pass"] for c in checks) else 1


if __name__ == "__main__":
    sys.exit(main())
