# Brouillon d'issue pour PX4/PX4-Autopilot (FA-SIM-002)

Non publié : à poster par Thomas s'il le souhaite. Le défaut est déjà corrigé sur `main` par PX4/PX4-Autopilot#29078 (fusionnée le 3 décembre 2026), mais ni v1.17.0 ni v1.18.0 (24 novembre 2026) ne contiennent ce correctif. Le texte demande donc un report dans la branche de version plutôt que de signaler un nouveau bug.

---

**Title:** Backport request: TECS altitude reference starts at 0 m AMSL when a fixed-wing takes off right after boot (fixed on main by #29078)

**Describe the bug**

On v1.17.0 (and, from reading the code, v1.18.0), a fixed-wing that arms and takes off in the first minute after boot dives as soon as it switches from takeoff to mission, and hits the ground a few seconds later.

`FwLateralLongitudinalControl::updateAltitudeAndHeightRate()` computes `altitude_msl = -z + ref_alt` with `ref_alt = 0` while `vehicle_local_position.ref_alt` is still NaN. The first `tecs_status` arrives before EKF2 sets its global origin, so the TECS altitude reference is initialised at the local height (0 m), not at the AMSL altitude. When the origin appears, nothing steps the reference: `handle_alt_step` is only called on a `z_reset_counter` change, and only with manual altitude control. The reference then climbs towards the real altitude at the maximum climb rate, and `height_rate_setpoint` stays at the maximum sink rate until it gets there. During takeoff pitch and throttle are imposed and hide it; in mission, TECS takes over and dives.

#29078 fixes this on main: the controller now calls `handle_alt_step` whenever the origin altitude moves, in every mode.

**To reproduce**

SITL with lockstep, home at 150 m AMSL, arm 5 s after boot, auto takeoff then a mission. With an operator this is rarely seen, since takeoff usually happens more than a minute after boot, when the reference has caught up.

Measured in `tecs_status` (time since boot, aircraft still on the ground at 150.3 m AMSL):

| t | altitude_reference v1.17.0 | altitude_reference with the fix | height_rate_setpoint v1.17.0 |
| --- | --- | --- | --- |
| 2 s | 3.1 m | 150.3 m | −5.0 m/s |
| 5 s | 12.1 m | 150.3 m | −5.0 m/s |
| 12 s | 36.5 m | 158.3 m (climbing) | −5.0 m/s |

v1.17.0: the aircraft reaches no waypoint and is on the ground at t = 37 s. With the fix below (equivalent to #29078 for this case: step the TECS reference when `ref_alt` becomes finite), the same flight completes its mission.

```diff
+	const bool ref_alt_valid = _local_pos.z_global && PX4_ISFINITE(_local_pos.ref_alt);
 ...
+	if (ref_alt_valid && !_ref_alt_valid) {
+		_tecs.handle_alt_step(_long_control_state.altitude_msl, _long_control_state.height_rate);
+	}
+	_ref_alt_valid = ref_alt_valid;
```

**Expected behaviour**

The TECS altitude reference starts at the AMSL altitude of the aircraft, whatever the time between boot and takeoff.

**Request**

Backport #29078 (or its fixed-wing part) to the 1.18 release branch.

**Setup**

PX4 v1.17.0 `px4_sitl_default`, custom lockstep simulator over MAVLink HIL (Aerosonde model), airframe derived from the standard plane. Logs available on request.
