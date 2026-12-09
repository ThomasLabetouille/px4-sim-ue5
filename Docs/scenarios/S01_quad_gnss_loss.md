# S01_quad_gnss_loss — PASS

Quadrirotor : perte du GNSS 30 s en stationnaire

Pannes injectées (temps simulé) : gnss_off à 30.3 s, gnss_on à 60.3 s

| Critère | Verdict | Mesuré | Limite |
| --- | --- | --- | --- |
| px4_text | PASS | 5.2 s : « Failsafe activated » | dans les 15 s |
| impact | PASS | 0.69 m/s (1 contact(s)) | ≤ 2.0 m/s |
| navest_vs_sigma | PASS | 22.2 m pour 19.7 m annoncés (1.13 σ) | ≤ 3 σ |

- dérive horizontale vraie 3.6 m
- erreur horizontale juste avant fault:gnss_on : NavEst 22.2 m (annonce 19.7 m), EKF2 4.6 m (eph 0.0 m)

Messages de PX4 après la première panne :

- +5.2 s : Failsafe activated
- +15.8 s : Landing detected
- +17.8 s : Disarmed by landing
