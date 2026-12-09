# S04_quad_motor_failure — PASS

Quadrirotor : panne du moteur 1 en stationnaire

Pannes injectées (temps simulé) : motor_fail à 29.5 s

| Critère | Verdict | Mesuré | Limite |
| --- | --- | --- | --- |
| px4_failure_flag | PASS | 0.77 s (failure_detector_status = 1) | dans les 2.0 s |

- contacts avec le sol : t=30.6 s à 9.7 m/s

Messages de PX4 après la première panne :

- +0.8 s : Preflight Fail: Attitude failure (roll)
