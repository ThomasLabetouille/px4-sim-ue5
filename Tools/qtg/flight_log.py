"""A real PX4 fixed-wing flight log, resampled on one time base for model identification and the QTG.

Everything is read from the ULog as it was logged on board; nothing is filtered beyond what the
resampling needs. Rates in the public logs used here (PX4 v1.15/1.16, default logging profile):
gyro and accelerometer 200 Hz (sensor_combined), attitude 20 Hz, local position 10 Hz, actuators
10 Hz, airspeed 5 Hz, wind 1 Hz. The base rate is 50 Hz; slow signals are linearly interpolated, the
actuator commands are held (zero-order hold), as the servos received them.

Usage: python3 flight_log.py LOG.ulg [OUT.npz]   (prints a summary)
"""
import sys

import numpy as np

G = 9.80665


def _topic(u, name, multi=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == multi:
            return d.data
    return None


def _quat_to_euler(q):
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def _rot_nb(q):
    """Rotation matrices body -> NED, shape (n, 3, 3)."""
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z); R[:, 0, 1] = 2 * (x * y - w * z); R[:, 0, 2] = 2 * (x * z + w * y)
    R[:, 1, 0] = 2 * (x * y + w * z); R[:, 1, 1] = 1 - 2 * (x * x + z * z); R[:, 1, 2] = 2 * (y * z - w * x)
    R[:, 2, 0] = 2 * (x * z - w * y); R[:, 2, 1] = 2 * (y * z + w * x); R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def load(path, rate=50.0, imu_yaw_deg=0.0):
    from pyulog import ULog

    u = ULog(path)
    att = _topic(u, "vehicle_attitude")
    lp = _topic(u, "vehicle_local_position")
    sc = _topic(u, "sensor_combined")
    asp = _topic(u, "airspeed_validated")
    srv = _topic(u, "actuator_servos")
    mot = _topic(u, "actuator_motors")
    wind = _topic(u, "wind") or _topic(u, "estimator_wind")
    st = _topic(u, "vehicle_status")
    bat = _topic(u, "battery_status")
    p = u.initial_parameters

    t0 = max(att["timestamp"][0], lp["timestamp"][0], sc["timestamp"][0], asp["timestamp"][0], srv["timestamp"][0])
    t1 = min(att["timestamp"][-1], lp["timestamp"][-1], sc["timestamp"][-1], asp["timestamp"][-1], srv["timestamp"][-1])
    t = np.arange(t0, t1, 1e6 / rate)
    ts = lambda d: d["timestamp"].astype(np.float64)
    li = lambda d, k: np.interp(t, ts(d), d[k].astype(np.float64))

    def zoh(d, k):
        # Commands are placed at the instant they were computed (timestamp_sample when logged), not when
        # the logger wrote them.
        tt = d["timestamp_sample"].astype(np.float64) if "timestamp_sample" in d else ts(d)
        i = np.clip(np.searchsorted(tt, t, side="right") - 1, 0, len(d[k]) - 1)
        return d[k][i].astype(np.float64)

    # Attitude: quaternion interpolated component-wise then normalised (20 Hz, small steps).
    q = np.vstack([li(att, f"q[{i}]") for i in range(4)]).T
    q /= np.linalg.norm(q, axis=1)[:, None]
    # Mounting of the autopilot: if its x axis is yawed by psi from the aircraft's, vectors in aircraft
    # axes are Rz(psi) times vectors in IMU axes, and C_nb(aircraft) = C_nb(IMU) Rz(psi)^T, that is
    # q_aircraft = q_imu * conj(q_z(psi)). Applied below to the attitude, the rates and the specific force.
    psi = np.radians(imu_yaw_deg)
    if psi != 0.0:
        cz, sz = np.cos(psi / 2), np.sin(psi / 2)
        w0, x0, y0, z0 = q[:, 0].copy(), q[:, 1].copy(), q[:, 2].copy(), q[:, 3].copy()
        # (w0, x0, y0, z0) * (cz, 0, 0, -sz)
        q = np.vstack([w0 * cz + z0 * sz, x0 * cz - y0 * sz, y0 * cz + x0 * sz, z0 * cz - w0 * sz]).T
    Rz = np.array([[np.cos(psi), -np.sin(psi), 0.0], [np.sin(psi), np.cos(psi), 0.0], [0.0, 0.0, 1.0]])
    roll, pitch, yaw = _quat_to_euler(q)
    # Gyro and accelerometer: 200 Hz, averaged over each 20 ms bin, then interpolated.
    def smooth(k, n=4):
        x = sc[k].astype(np.float64)
        x = np.convolve(x, np.ones(n) / n, mode="same")
        return np.interp(t, ts(sc), x)
    gyro = np.vstack([smooth(f"gyro_rad[{i}]") for i in range(3)]).T @ Rz.T
    acc = np.vstack([smooth(f"accelerometer_m_s2[{i}]") for i in range(3)]).T @ Rz.T
    vel = np.vstack([li(lp, k) for k in ("vx", "vy", "vz")]).T
    pos = np.vstack([li(lp, k) for k in ("x", "y", "z")]).T
    tas = li(asp, "true_airspeed_m_s")
    ias = li(asp, "indicated_airspeed_m_s")
    w = np.vstack([li(wind, "windspeed_north"), li(wind, "windspeed_east"), np.zeros(len(t))]).T
    servos = np.vstack([zoh(srv, f"control[{i}]") for i in range(int(p.get("CA_SV_CS_COUNT", 4)))]).T
    throttle = zoh(mot, "control[0]")
    nav = zoh(st, "nav_state")
    vbat = li(bat, "voltage_v") if bat is not None else np.full(len(t), np.nan)
    # Air-relative velocity in body axes, from the EKF2 velocity and wind: angle of attack and sideslip.
    R = _rot_nb(q)
    v_air_b = np.einsum("nji,nj->ni", R, vel - w)
    alpha = np.arctan2(v_air_b[:, 2], v_air_b[:, 0])
    va_ekf = np.linalg.norm(v_air_b, axis=1)
    beta = np.arcsin(np.clip(v_air_b[:, 1] / np.maximum(va_ekf, 1e-3), -1, 1))
    types = [int(p.get(f"CA_SV_CS{i}_TYPE", 0)) for i in range(servos.shape[1])]
    return {
        "t": (t - t[0]) * 1e-6, "t0_us": float(t[0]), "q": q, "roll": roll, "pitch": pitch, "yaw": yaw,
        "gyro": gyro, "acc": acc, "vel": vel, "pos": pos, "tas": tas, "ias": ias, "va_ekf": va_ekf,
        "wind": w, "alpha": alpha, "beta": beta, "servos": servos, "servo_types": np.array(types),
        "throttle": throttle, "nav_state": nav, "vbat": vbat, "imu_yaw_deg": imu_yaw_deg, "params": {k: float(v) for k, v in p.items()},
    }


def surfaces(d):
    """Aileron, elevator, rudder commands in [-1, 1], PX4 sign convention (positive torque about the
    axis: roll right, pitch up, yaw right), from the servo types: 1 left aileron, 2 right aileron,
    3 elevator, 4 rudder (CA_SV_CSn_TYPE)."""
    s, ty = d["servos"], list(d["servo_types"])
    p = d["params"]
    def col(k):
        return s[:, ty.index(k)] if k in ty else np.zeros(len(d["t"]))
    # Control allocation: servo command = torque * TRQ coefficient (CA_SV_CSn_TRQ_R/P/Y); the left aileron
    # usually has TRQ_R = -0.5, the right +0.5, so the roll command is (right - left).
    ail = 0.5 * (col(2) - col(1)) if (1 in ty and 2 in ty) else col(2)
    return ail, col(3), col(4)


if __name__ == "__main__":
    d = load(sys.argv[1])
    t = d["t"]
    print(f"{sys.argv[1]}: {t[-1]:.0f} s, {len(t)} samples")
    print("servo types", d["servo_types"], " TRQ:", {k: v for k, v in d["params"].items() if k.startswith("CA_SV_CS") and "TRQ" in k and v != 0})
    air = d["tas"] > 8
    print(f"airborne {air.sum() / 50:.0f} s, TAS {np.percentile(d['tas'][air], [5, 50, 95]).round(1)} m/s, throttle {np.percentile(d['throttle'][air], [5, 50, 95]).round(2)}")
    print("TAS (validated) vs EKF2 air-relative speed: median ratio %.3f" % np.median(d["tas"][air] / d["va_ekf"][air]))
    print("alpha deg p5/50/95", np.degrees(np.percentile(d["alpha"][air], [5, 50, 95])).round(1),
          " beta", np.degrees(np.percentile(d["beta"][air], [5, 50, 95])).round(1))
    print("nav states", {int(k): int(v) for k, v in zip(*np.unique(d["nav_state"], return_counts=True))})
    if len(sys.argv) > 2:
        np.savez_compressed(sys.argv[2], **{k: v for k, v in d.items() if k != "params"})
