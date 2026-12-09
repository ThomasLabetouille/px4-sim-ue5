"""Selection of the flight segments compared in the QTG, by fixed rules applied identically to the
identification flight and to the validation flight. The rules were written before the validation
flight was looked at (SRS rev D, QTG section).

A candidate is a 5 s window (sliding by 1 s); a segment is a window that meets every condition of its
kind; overlapping segments of the same kind are not kept (first one wins).
"""
import numpy as np

RATE = 50
WIN = 5 * RATE


def _windows(d):
    n = len(d["t"])
    for i in range(0, n - WIN, RATE):
        yield slice(i, i + WIN)


def stats(d, s):
    V = d["tas"][s]
    climb = -d["vel"][s][:, 2]
    thr = d["throttle"][s]
    out = {
        "i0": s.start, "i1": s.stop, "t0": float(d["t"][s.start]), "t1": float(d["t"][s.stop - 1]),
        "V": float(np.mean(V)), "V_std": float(np.std(V)), "dVdt": float((V[-RATE:].mean() - V[:RATE].mean()) / 4.0),
        "climb": float(np.mean(climb)), "climb_std": float(np.std(climb)),
        "roll": float(np.mean(d["roll"][s])), "roll_std": float(np.std(d["roll"][s])),
        "pitch": float(np.mean(d["pitch"][s])),
        "alpha": float(np.mean(d["alpha"][s])), "beta": float(np.mean(d["beta"][s])),
        "thr": float(np.mean(thr)) if np.all(np.isfinite(thr)) else float("nan"),
        "thr_std": float(np.std(thr)) if np.all(np.isfinite(thr)) else float("nan"),
        "thr_min": float(np.min(thr)) if np.all(np.isfinite(thr)) else float("nan"),
        "rho": float(1.225 * np.mean((d["ias"][s] / np.maximum(d["tas"][s], 1.0)) ** 2)),
        "yaw_rate": float(np.mean(np.gradient(np.unwrap(d["yaw"][s]), d["t"][s]))),
        "fx": float(np.mean(d["acc"][s][:, 0])), "fy": float(np.mean(d["acc"][s][:, 1])), "fz": float(np.mean(d["acc"][s][:, 2])),
        "nav": int(np.bincount(d["nav_state"][s].astype(int)).argmax()),
    }
    return out


def _kind(w):
    deg = np.degrees
    if not np.isfinite(w["thr"]) or w["V"] < 10.0 or w["V_std"] > 0.8 or abs(w["dVdt"]) > 0.3:
        return None
    if abs(deg(w["roll"])) < 5 and deg(w["roll_std"]) < 3 and abs(w["climb"]) < 0.4 and w["climb_std"] < 0.6 \
            and w["thr_std"] < 0.05 and w["thr"] < 0.95:
        return "level"
    if w["thr_min"] >= 0.95 and w["climb"] > 1.0 and abs(deg(w["roll"])) < 10:
        return "climb"
    if 12 <= abs(deg(w["roll"])) <= 45 and deg(w["roll_std"]) < 3 and abs(w["climb"]) < 0.5 and w["thr_std"] < 0.06 \
            and w["thr"] < 0.95:
        return "turn"
    return None


def find(d):
    """{"level": [...], "climb": [...], "turn": [...]}, each segment a dict of window statistics."""
    out = {"level": [], "climb": [], "turn": []}
    last_end = {k: -1 for k in out}
    for s in _windows(d):
        w = stats(d, s)
        k = _kind(w)
        if k and w["i0"] >= last_end[k]:
            out[k].append(w)
            last_end[k] = w["i1"]
    return out


def roll_windows(d, length_s=3.0, step_s=1.0):
    """3 s windows of manual flight (nav_state 0: the surfaces follow the sticks, no autopilot loop)
    with real aileron activity, for the roll-response test."""
    from flight_log import surfaces
    ail, _, _ = surfaces(d)
    W, step = int(length_s * RATE), int(step_s * RATE)
    ok = (d["nav_state"] == 0) & (d["tas"] > 10) & (np.abs(d["roll"]) < np.radians(50)) & np.isfinite(d["throttle"])
    starts = []
    i = 0
    n = len(d["t"])
    while i + W < n:
        if ok[i:i + W].all() and np.std(ail[i:i + W]) > 0.03:
            starts.append(i)
            i += W  # non-overlapping
        else:
            i += step
    return starts, W


def full_throttle_windows(d, length_s=3.0):
    """Windows of at least 3 s at full throttle (command >= 0.95), wings roughly level, away from the
    launch (first 8 s of flight): the specific excess power measured there, climb + V dV/dt / g, is what
    a full-throttle climb test measures, corrected for the acceleration."""
    W = int(length_s * RATE)
    t = d["t"]
    air = d["tas"] > 10.0
    idx = np.where(air)[0]
    if not len(idx):
        return []
    ok = air & (t > t[idx[0]] + 8.0) & (t < t[idx[-1]] - 8.0) & np.isfinite(d["throttle"])
    ok &= (np.nan_to_num(d["throttle"]) >= 0.95) & (np.abs(d["roll"]) < np.radians(15))
    out = []
    i = 0
    n = len(t)
    while i + W <= n:
        if ok[i:i + W].all():
            j = i + W
            while j < n and ok[j]:
                j += 1
            s = slice(i, j)
            V = d["tas"][s]
            k = min(RATE, (j - i) // 3)
            dVdt = (V[-k:].mean() - V[:k].mean()) / ((j - i - k) / RATE)
            climb = float(np.mean(-d["vel"][s][:, 2]))
            out.append({"t0": float(t[i]), "t1": float(t[j - 1]), "V": float(np.mean(V)), "climb": climb, "dVdt": float(dVdt),
                        "Ps": climb + float(np.mean(V)) * float(dVdt) / 9.80665,
                        "rho": float(1.225 * np.mean((d["ias"][s] / np.maximum(d["tas"][s], 1.0)) ** 2))})
            i = j
        else:
            i += 1
    return out
