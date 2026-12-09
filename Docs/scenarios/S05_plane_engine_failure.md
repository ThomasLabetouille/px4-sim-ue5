# S05_plane_engine_failure — PASS

Avion : panne moteur à 60 m

Pannes injectées (temps simulé) : engine_fail à 96.4 s

| Critère | Verdict | Mesuré | Limite |
| --- | --- | --- | --- |
| min_va | PASS | 16.6 m/s | ≥ 12.0 m/s |

- contacts avec le sol : t=134.8 s à 0.6 m/s

Messages de PX4 après la première panne :

- +40.6 s : Landing detected
