# Monte Carlo — 5 vols, 5 PASS

| Exigence | graine 2 | graine 3 | graine 4 | graine 5 | graine 6 |
| --- | --- | --- | --- | --- | --- |
| SIM-PX4-001 connection + scripted flight completed | PASS completed | PASS completed | PASS completed | PASS completed | PASS completed |
| SIM-PX4-003 armed with pre-arm checks passed, no warning after they passed | PASS 0 warning(s) between pre-arm OK and arming | PASS 0 warning(s) between pre-arm OK and arming | PASS 0 warning(s) between pre-arm OK and arming | PASS 0 warning(s) between pre-arm OK and arming | PASS 0 warning(s) between pre-arm OK and arming |
| SIM-PX4-008 mission then landing near the start | PASS 1.120 m | PASS 0.420 m | PASS 0.730 m | PASS 0.845 m | PASS 0.483 m |
| SIM-PX4-008 each of the 4 waypoints reached | PASS closest approach 1.09 m (worst) | PASS closest approach 0.74 m (worst) | PASS closest approach 0.62 m (worst) | PASS closest approach 1.13 m (worst) | PASS closest approach 0.35 m (worst) |
| time convention: PX4 ground truth vs host log | PASS lag -2 ms | PASS lag +0 ms | PASS lag -2 ms | PASS lag -2 ms | PASS lag +2 ms |
| SIM-PX4-012 EKF2_GPS_DELAY equals the simulated GNSS latency | PASS EKF2_GPS_DELAY 120 ms, model 120 ms | PASS EKF2_GPS_DELAY 120 ms, model 120 ms | PASS EKF2_GPS_DELAY 120 ms, model 120 ms | PASS EKF2_GPS_DELAY 120 ms, model 120 ms | PASS EKF2_GPS_DELAY 120 ms, model 120 ms |
| SIM-PX4-012 EKF2 position delay behind truth in motion (> 2 m/s) | PASS -5 ms (track residual 0.16 m RMS) | PASS +0 ms (track residual 0.13 m RMS) | PASS -10 ms (track residual 0.13 m RMS) | PASS +5 ms (track residual 0.11 m RMS) | PASS -10 ms (track residual 0.11 m RMS) |
| SIM-PX4-009 hover: horizontal tracking error (EKF2 - setpoint) | PASS 0.115 m | PASS 0.134 m | PASS 0.148 m | PASS 0.112 m | PASS 0.131 m |
| SIM-PX4-009 hover: vertical tracking error (EKF2 - setpoint) | PASS 0.135 m | PASS 0.216 m | PASS 0.118 m | PASS 0.125 m | PASS 0.146 m |
| SIM-PX4-009 hover: navigation error explained by the injected GNSS error | PASS RMS residual 0.148 m (navigation error RMS 1.031 m) | PASS RMS residual 0.155 m (navigation error RMS 0.380 m) | PASS RMS residual 0.174 m (navigation error RMS 0.881 m) | PASS RMS residual 0.144 m (navigation error RMS 0.747 m) | PASS RMS residual 0.139 m (navigation error RMS 0.494 m) |

Navigation pendant le stationnaire :

| Grandeur | graine 2 | graine 3 | graine 4 | graine 5 | graine 6 |
| --- | --- | --- | --- | --- | --- |
| erreur de navigation horizontale RMS [m] | 1.031 | 0.380 | 0.881 | 0.747 | 0.494 |
| erreur GNSS injectée RMS [m] | 0.999 | 0.407 | 0.917 | 0.745 | 0.532 |
| résidu horizontal RMS [m] | 0.148 | 0.155 | 0.174 | 0.144 | 0.139 |
| retard EKF2 sur l'erreur injectée [s] | 1.65 | 1.40 | 2.00 | 1.70 | 1.50 |
| erreur de navigation verticale RMS [m] | 0.452 | 0.633 | 0.643 | 0.394 | 0.820 |
| échantillons dans eph (attendu 63 %) | 0% | 10% | 16% | 9% | 0% |
| échantillons dans 2·eph (attendu 98 %) | 11% | 70% | 21% | 21% | 36% |
