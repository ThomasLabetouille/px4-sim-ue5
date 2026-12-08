# État de vérification — 8 décembre 2026

Exigences de [`SRS.md`](SRS.md) rév. A. Tests unitaires : `simcore_tests`, 27 cas. Vols : `Tools/run_flight_test.sh`, PX4 v1.17.0, capteurs `--ideal`.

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
| SIM-FW-005 | FAIL connu | spirale instable, τ = 11,2 s | [FA-SIM-001](anomalies/FA-SIM-001.md) |
| SIM-FW-006 | PASS | écart < 4e-11 entre deux pas de différences finies | idem |
| SIM-SENS-001 | PASS | 2500 / 500 / 500 / 500 / 99 échantillons en 10 s | `test_sensors_simulator.cpp` |
| SIM-SENS-002 | PASS | (0, 0, −g) à 1e-3 près | idem |
| SIM-SENS-003 | PASS | N gyro à 1 %, N accéléro à 1,4 % | idem |
| SIM-SENS-004 | PASS | latence exactement 120 ms | idem |
| SIM-SENS-005 | PASS | altitude baro à 1e-6 m | idem |
| SIM-PX4-001 | PASS | PX4 se connecte, 0 à 1 dépassement de délai sur 33 000 échanges | `logs/*/host.log` |
| SIM-PX4-002 | A | contrat lockstep écrit d'après `SimulatorMavlink.cpp` | `px4_bridge.hpp` |
| SIM-PX4-003 | PASS quad, intermittent avion | quad : 0 ; avion : 0 ou 1 avertissement transitoire au démarrage | [FA-SIM-003](anomalies/FA-SIM-003.md) |
| SIM-PX4-004 | PASS | 0,025 m horizontal, 0,101 m vertical | `report.md` (quad, x2) |
| SIM-PX4-005 | PASS | 4 waypoints à 0,22 m, atterrissage à 0,059 m | `report.md` (quad, x2) |
| SIM-PX4-006 | PASS | waypoints à 3,4 m, loiter centré à 6,2 m | `report.md` (avion, x2), contournement FA-SIM-002 |
| SIM-PX4-007 | PASS | quad et avion à x2 | `report.md` |
| SIM-IG-001 | PASS (I) | le plugin ne contient aucune physique | revue de `DroneSimIG` |
| SIM-IG-002 | PASS (A) | la trajectoire est calculée par le host | ADR-0002 |

`Tools/mutation_check.py` : 8 mutants sur 8 détectés.
