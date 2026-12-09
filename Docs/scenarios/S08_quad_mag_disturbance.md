# S08_quad_mag_disturbance — FAIL

Quadrirotor : perturbation magnétique de 0,15 G pendant 30 s

Pannes injectées (temps simulé) : mag_on à 30.4 s, mag_off à 60.4 s

| Critère | Verdict | Mesuré | Limite |
| --- | --- | --- | --- |
| max_drift_h | PASS | 1.70 m | ≤ 3.0 m |
| min_alt | FAIL | 2.5 m | ≥ 3.0 m |
