# Monte Carlo — 5 vols, 5 PASS

| Exigence | graine 2 | graine 3 | graine 4 | graine 5 | graine 6 |
| --- | --- | --- | --- | --- | --- |
| SIM-PX4-001 connection + scripted flight completed | PASS completed | PASS completed | PASS completed | PASS completed | PASS completed |
| SIM-PX4-003 armed with pre-arm checks passed, no warning after they passed | PASS 0 warning(s) between pre-arm OK and arming | PASS 0 warning(s) between pre-arm OK and arming | PASS 0 warning(s) between pre-arm OK and arming | PASS 0 warning(s) between pre-arm OK and arming | PASS 0 warning(s) between pre-arm OK and arming |
| SIM-PX4-008 mission then landing near the start | PASS 1.119 m | PASS 0.489 m | PASS 0.763 m | PASS 1.088 m | PASS 0.295 m |
| SIM-PX4-008 each of the 4 waypoints reached | PASS closest approach 1.12 m (worst) | PASS closest approach 0.58 m (worst) | PASS closest approach 0.63 m (worst) | PASS closest approach 0.28 m (worst) | PASS closest approach 0.30 m (worst) |
| time convention: PX4 ground truth vs host log | PASS lag +0 ms | PASS lag +0 ms | PASS lag +0 ms | PASS lag -2 ms | PASS lag -2 ms |
| SIM-PX4-012 EKF2_GPS_DELAY equals the simulated GNSS latency | PASS EKF2_GPS_DELAY 120 ms, model 120 ms | PASS EKF2_GPS_DELAY 120 ms, model 120 ms | PASS EKF2_GPS_DELAY 120 ms, model 120 ms | PASS EKF2_GPS_DELAY 120 ms, model 120 ms | PASS EKF2_GPS_DELAY 120 ms, model 120 ms |
| SIM-PX4-012 EKF2 position delay behind truth in motion (> 2 m/s) | PASS -5 ms (standard error 8 ms over 4 segments, track residual 0.15 m RMS) | PASS +0 ms (standard error 9 ms over 4 segments, track residual 0.14 m RMS) | PASS -10 ms (standard error 11 ms over 4 segments, track residual 0.13 m RMS), not resolvable on this flight | PASS -20 ms (standard error 8 ms over 4 segments, track residual 0.16 m RMS) | PASS +0 ms (standard error 4 ms over 4 segments, track residual 0.11 m RMS) |
| SIM-PX4-009 hover: horizontal tracking error (EKF2 - setpoint) | PASS 0.115 m | PASS 0.133 m | PASS 0.147 m | PASS 0.134 m | PASS 0.132 m |
| SIM-PX4-009 hover: vertical tracking error (EKF2 - setpoint) | PASS 0.135 m | PASS 0.216 m | PASS 0.118 m | PASS 0.155 m | PASS 0.146 m |
| SIM-PX4-009 hover: navigation error explained by the injected GNSS error | PASS RMS residual 0.147 m (navigation error RMS 1.046 m) | PASS RMS residual 0.155 m (navigation error RMS 0.381 m) | PASS RMS residual 0.176 m (navigation error RMS 0.890 m) | PASS RMS residual 0.140 m (navigation error RMS 0.641 m) | PASS RMS residual 0.140 m (navigation error RMS 0.533 m) |
| SIM-NAV-005 onboard estimator on every frame, in real time | PASS 0 frames dropped, 13.4 us per IMU sample | PASS 0 frames dropped, 13.1 us per IMU sample | PASS 0 frames dropped, 12.9 us per IMU sample | PASS 0 frames dropped, 12.5 us per IMU sample | PASS 0 frames dropped, 14.7 us per IMU sample |

Navigation pendant le stationnaire :

| Grandeur | graine 2 | graine 3 | graine 4 | graine 5 | graine 6 |
| --- | --- | --- | --- | --- | --- |
| erreur de navigation horizontale RMS [m] | 1.046 | 0.381 | 0.890 | 0.641 | 0.533 |
| erreur GNSS injectée RMS [m] | 1.014 | 0.407 | 0.928 | 0.660 | 0.563 |
| résidu horizontal RMS [m] | 0.147 | 0.155 | 0.176 | 0.140 | 0.140 |
| retard EKF2 sur l'erreur injectée [s] | 1.75 | 1.45 | 2.05 | 1.65 | 1.50 |
| erreur de navigation verticale RMS [m] | 0.464 | 0.634 | 0.424 | 0.591 | 0.840 |
| échantillons dans eph (attendu 63 %) | 0% | 10% | 14% | 0% | 0% |
| échantillons dans 2·eph (attendu 98 %) | 9% | 70% | 18% | 13% | 29% |

Estimateur embarqué, 5 vols réalistes mis en commun (32208 échantillons) :

| Exigence | Verdict | Mesuré | Limite |
| --- | --- | --- | --- |
| SIM-NAV-006 erreur normalisée RMS nord / est | PASS | 0.54 / 1.27 | dans [0,5 ; 1,5] |
| SIM-NAV-006 erreur horizontale RMS, NavEst contre EKF2 | PASS | 0.577 m contre 0.637 m | ≤ 1,25 × EKF2 |
