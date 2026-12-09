# S06_plane_pitot_blocked — PASS

Avion : tube de Pitot bouché (lecture figée)

Pannes injectées (temps simulé) : pitot_block à 96.5 s

| Critère | Verdict | Mesuré | Limite |
| --- | --- | --- | --- |
| px4_text | PASS | 2.2 s : « Airspeed sensor failure detected. Return to launch » | dans les 30 s |
| min_alt | PASS | 55.9 m | ≥ 15.0 m |
| min_va | PASS | 22.3 m/s | ≥ 12.0 m/s |

Messages de PX4 après la première panne :

- +2.2 s : Airspeed sensor failure detected. Return to launch
- +2.2 s : (RTL) is advised.
- +2.3 s : Preflight Fail: Airspeed invalid
