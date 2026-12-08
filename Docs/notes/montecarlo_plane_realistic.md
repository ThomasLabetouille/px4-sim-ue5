# Monte Carlo — 2 vols, 2 PASS

| Exigence | graine 2 | graine 3 |
| --- | --- | --- |
| SIM-PX4-001 connection + scripted flight completed | PASS completed | PASS completed |
| SIM-PX4-003 armed with pre-arm checks passed, no warning after they passed | PASS 0 warning(s) between pre-arm OK and arming; boot transients cleared by PX4: t=2.6 s Preflight Fail: No connection to the GCS | PASS 0 warning(s) between pre-arm OK and arming; boot transients cleared by PX4: t=1.5 s Preflight Fail: No connection to the GCS |
| SIM-PX4-010 plane reaches the 4 waypoints | PASS closest approach 3.7 m (worst) | PASS closest approach 3.4 m (worst) |
| SIM-PX4-010 plane returns and loiters above home | PASS loiter centre 7.1 m from home | PASS loiter centre 6.5 m from home |
| plane never slower than 15 m/s once airborne (no stall) | PASS 23.7 m/s | PASS 23.8 m/s |
| time convention: PX4 ground truth vs host log | PASS lag +0 ms | PASS lag +0 ms |
| SIM-PX4-012 EKF2_GPS_DELAY equals the simulated GNSS latency | PASS EKF2_GPS_DELAY 120 ms, model 120 ms | PASS EKF2_GPS_DELAY 120 ms, model 120 ms |
| SIM-PX4-012 EKF2 position delay behind truth in motion (> 2 m/s) | PASS +0 ms (track residual 0.60 m RMS) | PASS +0 ms (track residual 0.58 m RMS) |
