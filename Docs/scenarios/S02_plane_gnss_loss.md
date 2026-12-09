# S02_plane_gnss_loss — FAIL

Avion : perte du GNSS 60 s en mission

Pannes injectées (temps simulé) : gnss_off à 106.9 s, gnss_on à 166.9 s

| Critère | Verdict | Mesuré | Limite |
| --- | --- | --- | --- |
| px4_text | FAIL | aucun message | dans les 15 s |
| min_alt | PASS | 55.0 m | ≥ 15.0 m |
| min_va | PASS | 24.4 m/s | ≥ 12.0 m/s |
| navest_vs_sigma | PASS | 7.5 m pour 28.9 m annoncés (0.26 σ) | ≤ 3 σ |

- erreur horizontale juste avant fault:gnss_on : NavEst 7.5 m (annonce 28.9 m), EKF2 11.1 m (eph 26.1 m)
