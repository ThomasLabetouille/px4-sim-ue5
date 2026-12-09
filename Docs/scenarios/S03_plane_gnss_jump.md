# S03_plane_gnss_jump — PASS

Avion : saut de 50 m de la position GNSS pendant 20 s

Pannes injectées (temps simulé) : jump à 116.4 s, jump_end à 136.4 s

| Critère | Verdict | Mesuré | Limite |
| --- | --- | --- | --- |
| min_alt | PASS | 55.8 m | ≥ 15.0 m |
| min_va | PASS | 23.9 m/s | ≥ 12.0 m/s |

- erreur horizontale max : NavEst 17.7 m, EKF2 51.0 m
