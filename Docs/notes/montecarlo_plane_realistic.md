# Monte Carlo — 2 vols, 2 PASS

| Exigence | graine 2 | graine 3 |
| --- | --- | --- |
| SIM-PX4-001 connection + scripted flight completed | PASS completed | PASS completed |
| SIM-PX4-003 armed with pre-arm checks passed, no warning after they passed | PASS 0 warning(s) between pre-arm OK and arming; boot transients cleared by PX4: t=2.6 s Preflight Fail: No connection to the GCS | PASS 0 warning(s) between pre-arm OK and arming; boot transients cleared by PX4: t=2.6 s Preflight Fail: No connection to the GCS |
| SIM-PX4-010 plane reaches the 4 waypoints | PASS closest approach 3.7 m (worst) | PASS closest approach 3.3 m (worst) |
| SIM-PX4-010 plane returns and loiters above home | PASS loiter centre 7.0 m from home | PASS loiter centre 6.5 m from home |
| plane never slower than 15 m/s once airborne (no stall) | PASS 23.8 m/s | PASS 23.8 m/s |
| time convention: PX4 ground truth vs host log | PASS lag +0 ms | PASS lag +0 ms |
| SIM-PX4-012 EKF2_GPS_DELAY equals the simulated GNSS latency | PASS EKF2_GPS_DELAY 120 ms, model 120 ms | PASS EKF2_GPS_DELAY 120 ms, model 120 ms |
| SIM-PX4-012 EKF2 position delay behind truth in motion (> 2 m/s) | PASS +0 ms (standard error 3 ms over 4 segments, track residual 0.60 m RMS) | PASS +0 ms (standard error 3 ms over 4 segments, track residual 0.58 m RMS) |
| SIM-NAV-005 onboard estimator on every frame, in real time | PASS 0 frames dropped, 15.7 us per IMU sample | PASS 0 frames dropped, 16.2 us per IMU sample |

Estimateur embarqué, 2 vols réalistes mis en commun (15231 échantillons) :

| Exigence | Verdict | Mesuré | Limite |
| --- | --- | --- | --- |
| SIM-NAV-006 erreur normalisée RMS nord / est | PASS | 0.61 / 1.14 | dans [0,5 ; 1,5] |
| SIM-NAV-006 erreur horizontale RMS, NavEst contre EKF2 | PASS | 0.466 m contre 0.690 m | ≤ 1,25 × EKF2 |
