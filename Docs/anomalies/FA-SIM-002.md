# FA-SIM-002 — L'avion pique au début de la mission : référence d'altitude du TECS initialisée trop tôt (PX4 v1.17.0)

- **Détectée** : 8 décembre 2026, premier vol de mission de l'avion (`Tools/run_flight_test.sh plane`).
- **Exigence touchée** : SIM-PX4-006.
- **Nature** : comportement de PX4, révélé par le test automatisé. Le simulateur n'est pas en cause.

## Constat
Le décollage est propre (assiette 12°, montée à 4,6 m/s). Au passage du mode décollage au mode mission, PX4 met les gaz au minimum (0,05), pique jusqu'à −22° dans un virage à 55° et l'avion percute le sol 5 s plus tard.

## Analyse (ULog de PX4)
- `tecs_status.height_rate_setpoint` vaut −5 m/s (descente maximale) pendant toute la montée. `altitude_reference` part de 0 et monte à 3 puis 5 m/s, alors que l'avion vole à 165–180 m AMSL. Le TECS croit l'avion 95 m trop haut. En mode décollage, assiette et gaz sont imposés et masquent le défaut ; en mission, le TECS reprend la main.
- Premier `tecs_status` à 0,504 s de simulation : `vehicle_local_position.ref_alt` vaut alors NaN (`z_global = 0`). L'altitude AMSL calculée (`-z + ref_alt`, `FwLateralLongitudinalControl.cpp` ligne 574) initialise la référence à 0. L'origine globale de l'EKF est fixée à 0,864 s.
- `TECS::update` ne réinitialise que si `dt > DT_MAX` ou au premier appel ; `handle_alt_step` ne réagit qu'à `z_reset_counter`, qui ne change pas quand l'origine apparaît. La référence rattrape l'altitude réelle au plus à la vitesse de montée maximale, soit environ 50 s pour 150 m.

Avec un opérateur humain, le décollage survient rarement moins d'une minute après le démarrage : le défaut reste invisible. Le test automatisé arme à 3 s et le révèle.

## Contournement (procédure de test)
`Tools/px4_flight_test.py --pre-arm-wait 60` (valeur par défaut pour l'avion) : 60 s au sol avant d'armer, le temps que la référence du TECS converge.

## Vérification de la cause (10 décembre 2026)

Correctif local dans `FwLateralLongitudinalControl.cpp` ([`Config/px4/patches/fa-sim-002-tecs-ref-alt.patch`](../../Config/px4/patches/fa-sim-002-tecs-ref-alt.patch)) : quand `ref_alt` passe de NaN à une valeur finie, la référence d'altitude du TECS repart de l'altitude courante (`TECS::handle_alt_step`). Deux vols de l'avion, capteurs `--ideal`, ×2, armement après 5 s au sol au lieu de 60 (`FLIGHT_ARGS="--pre-arm-wait 5"`) :

| PX4 v1.17.0 | Référence TECS / altitude à t = 5 s | Consigne de vitesse verticale | Vol |
| --- | --- | --- | --- |
| d'origine | 12,1 m / 150,3 m | −5 m/s jusqu'au décollage | FAIL : au sol à t = 37 s, aucun waypoint |
| corrigé | 150,3 m / 150,3 m | 0 au sol, +3 à +5 m/s en montée | PASS : waypoints à 3,5 m, 23,6 m/s au moins |

La cause décrite plus haut est confirmée. La CI et les campagnes gardent PX4 d'origine et le contournement de 60 s : le simulateur se teste contre le PX4 publié, pas contre une version modifiée.

## Suite proposée
PX4 a corrigé le défaut sur `main` le 3 décembre 2026 (PX4/PX4-Autopilot#29078 : le contrôleur appelle `handle_alt_step` dès que l'altitude de l'origine bouge, dans tous les modes). Le correctif n'est ni dans v1.17.0 ni dans v1.18.0, publiée le 24 novembre. Décision de Thomas (10 décembre) : préparer le texte sans le publier. Il demande le report de #29078 dans la branche 1.18, avec la reproduction ci-dessus : [`FA-SIM-002_issue_px4.md`](FA-SIM-002_issue_px4.md). La fiche reste ouverte tant que le projet vole sur une version de PX4 sans ce correctif ; le contournement de 60 s pourra disparaître avec la première version qui l'inclut.
