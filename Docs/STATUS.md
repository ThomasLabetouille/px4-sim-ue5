# État de vérification — 9 décembre 2026

Exigences de [`SRS.md`](SRS.md) rév. E. Tests unitaires : `simcore_tests` (31 cas), `navest_tests` (3 cas), `navest_alloc_test`, `interop_tests` (4 cas). Vols : `Tools/monte_carlo.sh`, PX4 v1.17.0, airframes `22001` et `22050`, tous à ×2 ; graine 1 en capteurs `--ideal`, graines 2 à 6 (quad) et 2 à 3 (avion) en capteurs réalistes. Rapports : `logs/montecarlo-*/summary.md`, recopiés dans [`notes/`](notes/).

CI en boucle fermée ([`closed_loop.yml`](../.github/workflows/closed_loop.yml)) : à chaque push qui touche au code, vol quad (avec sortie DIS vérifiée) et vol avion en capteurs `--ideal`, scénarios S01, S03, S04, S05, S06 et S08 (avec son vol jumeau), à ×2. Premier passage le 10 décembre 2026 (run 48544872448, commit `d249a8d`) : les 6 jobs verts, de 2,2 à 5,9 min ; PX4 compilé en 2,6 min, puis pris dans le cache.

| Exigence | Verdict | Mesuré | Preuve |
| --- | --- | --- | --- |
| SIM-CORE-001 | PASS | SimCore compile sans Unreal ni PX4 | CI GitHub |
| SIM-CORE-002 | PASS | pas de 1 ms, horloge en µs entières | `Simulator::kPhysicsStepUs` |
| SIM-CORE-003 | PASS | ordre RK4 mesuré 3,99994 et 3,99999 | `test_dynamics.cpp` |
| SIM-CORE-004 | PASS | dérive relative 1,8e-14 (L) et 6,3e-15 (E) sur 60 s | `test_dynamics.cpp` |
| SIM-CORE-005 | PASS | dérive nulle sur 60 s | `test_vehicles.cpp` |
| SIM-CORE-006 | PASS | cap croissant, roulis induit égal au calcul | `test_vehicles.cpp` |
| SIM-CORE-007 | PASS | trajectoire identique au bit près (même binaire) | `test_sensors_simulator.cpp` |
| SIM-CORE-008 | PASS | aller-retour et sens physique de chaque axe | `test_math_frames.cpp` |
| SIM-CORE-009 | PASS | 0,6 s pour toute la suite | CI |
| SIM-FW-001 | PASS | résidu 5,5e-15 en 5 itérations | `test_flight_analysis.cpp` |
| SIM-FW-002 | PASS | 11,02 contre 11,12 rad/s (0,9 %) | idem |
| SIM-FW-003 | PASS | 0,499 contre 0,555 rad/s (10,1 %) | idem |
| SIM-FW-004 | PASS | −22,44 contre −22,63 s⁻¹ (0,8 %) | idem |
| SIM-FW-005 | PASS (rév. G) | spirale instable comme le prévoit le critère ; 0,0892 s⁻¹ contre 0,0819 s⁻¹ pour l'approximation (8,9 %) | `test_flight_analysis.cpp`, [FA-SIM-001](anomalies/FA-SIM-001.md) close |
| SIM-FW-006 | PASS | écart < 4e-11 entre deux pas de différences finies | idem |
| SIM-SENS-001 | PASS | 2500 / 500 / 500 / 500 / 99 échantillons en 10 s | `test_sensors_simulator.cpp` |
| SIM-SENS-002 | PASS | (0, 0, −g) à 1e-3 près | idem |
| SIM-SENS-003 | PASS | N gyro à 1 %, N accéléro à 1,4 % | idem |
| SIM-SENS-004 | PASS | latence exactement 120 ms | idem |
| SIM-SENS-005 | PASS | altitude baro à 1e-6 m | idem |
| SIM-SENS-006 | PASS | écarts types initiaux à ±6 % sur 2000 graines | idem |
| SIM-PX4-001 | PASS | PX4 se connecte, 0 à 1 dépassement de délai sur 33 000 échanges | `logs/*/host.log` |
| SIM-PX4-002 | A | contrat lockstep écrit d'après `SimulatorMavlink.cpp` | `px4_bridge.hpp` |
| SIM-PX4-003 | PASS | 0 avertissement après les contrôles pré-vol, sur les 9 vols ; transitoires de démarrage listés | `report.md`, [FA-SIM-003](anomalies/FA-SIM-003.md) |
| SIM-PX4-004 | PASS | 0,028 m horizontal, 0,097 m vertical | quad `--ideal`, CI `closed-loop` |
| SIM-PX4-005 | PASS | 4 waypoints à 0,22 m, atterrissage à 0,007 m | quad `--ideal`, CI `closed-loop` |
| SIM-PX4-006 | PASS | waypoints à 3,5 m, cercle d'attente centré à 5,9 m | avion `--ideal`, contournement FA-SIM-002 (cause confirmée par un PX4 corrigé), CI `closed-loop` |
| SIM-PX4-007 | PASS | les 9 vols à ×2 | `report.md` |
| SIM-PX4-008 | PASS | atterrissage à 0,29–1,12 m, waypoints à 1,12 m au pire | quad réaliste, graines 2–6 |
| SIM-PX4-009 | PASS | suivi ≤ 0,147 m (H), ≤ 0,216 m (V) ; résidu de navigation 0,140–0,176 m RMS | idem, [note](notes/navigation_realistic_sensors.md) |
| SIM-PX4-010 | PASS | waypoints à 3,3 et 3,7 m, cercle centré à 6,5 et 7,0 m | avion réaliste, graines 2–3 |
| SIM-PX4-011 | PASS | 5 graines sur 5 | [montecarlo_quad_realistic.md](notes/montecarlo_quad_realistic.md) |
| SIM-PX4-012 | PASS | `EKF2_GPS_DELAY` = 120 ms sur les 9 vols ; retard en mouvement 0 ms sur les avions (erreur type 3 ms), −20 à 0 ms sur le quad (erreur type 4 à 9 ms ; graine 4 non jugée, erreur type 11 ms) | `report.md`, [FA-SIM-004](anomalies/FA-SIM-004.md) |
| SIM-NAV-001 | PASS | écarts 1,2e-13 m, 1,4e-15, 9,4e-15 sur 60 s | `navest_tests` |
| SIM-NAV-002 | PASS | 0 allocation, 0 perte sur 15 000 trames | `navest_alloc_test` |
| SIM-NAV-003 | PASS | −0,1 ms (119,8 ms sans horizon retardé) | `navest_tests` |
| SIM-NAV-004 | PASS | 1,04 / 0,91 avec biais GNSS ; 9,3 / 7,7 sans | `navest_tests` |
| SIM-NAV-005 | PASS | 0 trame perdue, 12,5 à 16,2 µs par échantillon IMU, 9 vols | `report.md` |
| SIM-NAV-006 | PASS | erreur normalisée 0,54 / 1,27 ; 0,58 m contre 0,64 m pour l'EKF2 | [note](notes/onboard_estimator.md) |
| QTG-01 | FAIL | trim : 1 vitesse sur 3 dans la tolérance sur le vol A2 | [qtg](qtg/README.md), [FA-SIM-005](anomalies/FA-SIM-005.md) |
| QTG-02 | FAIL | excès de puissance plein gaz : 3,21 m/s prédits, 1,21 m/s mesurés | idem |
| QTG-03 | FAIL | taux de virage −15 %, gaz −0,12 | idem |
| QTG-04 | PASS, test non valide | 75 % de variance de p expliquée ; les deux mutants passent aussi | [mutants](qtg/mutants.md) |
| SIM-FLT-001 | PASS | mesures identiques au bit près hors panne, décalées exactement de la panne pendant | `test_sensors_simulator.cpp` |
| SIM-FLT-002 | PASS | lecture du Pitot figée puis rendue ; moteur en panne à zéro sous plein gaz | idem |
| SIM-SCN-001 à 008 | 7 PASS, 1 FAIL | S02 : PX4 ne signale pas la perte du GNSS sur l'avion ; S08 (rév. H) contre son vol jumeau : 0,16 m d'écart d'altitude, 2,01 m d'écart horizontal | [note](notes/fault_scenarios.md) ; S01, S03 à S06 et S08 en CI |
| SIM-DIS-001 | PASS | 144 octets ; sur 2000 états tirés au hasard : position à 4,7e-9 m, vitesse à 1,8e-6 m/s, axes du corps à 2,0e-7 rad ; les deux cas calculés à la main à 1e-6 rad | `test_dis.cpp` |
| SIM-DIS-002 | PASS | quad `--ideal` ×2 : 2646 PDU décodés par Open-DIS, 0 rejeté, 0 perdu ; période à 1,41 µs près ; position à 2,0 mm au plus ; en CI (run 48570809258) : 2663 PDU, 1,41 µs, 0,225 mm | `dis_report.md`, CI `closed-loop` |
| SIM-IG-001 | PASS (I) | le plugin ne contient aucune physique | revue de `DroneSimIG` |
| SIM-IG-002 | PASS (A) | la trajectoire est calculée par le host | ADR-0002 |

`Tools/mutation_check.py` : 17 mutants sur 17 détectés (9 dans SimCore, 4 dans NavEst, 4 dans la sortie DIS). Le script vérifie d'abord que tous les tests passent sur le code non muté.

Observations sans exigence (détails dans [`notes/navigation_realistic_sensors.md`](notes/navigation_realistic_sensors.md)) :
- l'EKF2 annonce un écart type horizontal (`eph`) de 0,215 m alors que son erreur réelle vaut 0,38 à 1,03 m RMS : avec une erreur GNSS corrélée, son modèle de bruit blanc le rend trop confiant ;
- avion : 0,55 m RMS d'erreur de l'EKF2 non expliquée par l'erreur GNSS injectée, y compris en capteurs `--ideal`, où NavEst est à 8 mm sur les mêmes mesures. Le défaut est dans l'EKF2, sa cause n'est pas analysée.
