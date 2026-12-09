# S07_plane_wind_turbulence — PASS

Avion : vent d'ouest 6 m/s et turbulence pendant toute la mission

Pannes injectées (temps simulé) : wind à 76.4 s, turbulence à 76.4 s

| Critère | Verdict | Mesuré | Limite |
| --- | --- | --- | --- |
| mission_complete | PASS | terminée | mission terminée |
| min_va | PASS | 23.0 m/s | ≥ 12.0 m/s |
| min_alt | PASS | 23.7 m | ≥ 15.0 m |

Messages de PX4 après la première panne :

- +1.1 s : Executing Mission
- +1.2 s : Climb to 60.0 meters above home
