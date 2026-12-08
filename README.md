# PX4 Sim UE5

[![ci](https://github.com/ThomasLabetouille/px4-sim-ue5/actions/workflows/ci.yml/badge.svg)](https://github.com/ThomasLabetouille/px4-sim-ue5/actions/workflows/ci.yml)

Simulateur de drone en C++20, quadrirotor et avion à voilure fixe, piloté par l'autopilote PX4 v1.17.0 en SITL et affiché par Unreal Engine 5.8.

![Aerosonde en mission, vue Unreal](Docs/img/ig_plane_mission.png)

La physique, les capteurs et le pont MAVLink sont à moi : aucune ligne d'AirSim ni de Gazebo. PX4 ne sait pas qu'il ne vole pas pour de vrai : il reçoit des mesures d'IMU, de GNSS, de baromètre, de magnétomètre et de Pitot, et renvoie ses commandes moteurs et gouvernes, en lockstep à 250 Hz. Unreal ne calcule rien, il dessine l'état que lui envoie le simulateur.

## Ce qui tourne aujourd'hui

- **Quadrirotor** (paramètres de l'Iris de PX4) : PX4 décolle, tient un stationnaire à 5 m pendant 60 s (2,5 cm d'écart horizontal, 10 cm vertical), suit une mission de 4 waypoints et se pose à 6 cm de son point de départ.
- **Avion** (Aerosonde, modèle de Beard & McLain, coefficients de l'université BYU) : décollage seul sur piste, montée à 60 m, carré de 400 m, loiter au-dessus du départ. Les 4 waypoints sont passés à 3,4 m près au pire.
- Les deux vols tiennent à deux fois le temps réel. Sur les 33 428 échanges du vol du quad à x2, un seul a dépassé le délai d'attente du lockstep (1 s) ; le vol a continué normalement.
- **Modèle de vol vérifié** : trim, linéarisation et modes propres. L'oscillation d'incidence, la phugoïde et le roulis tombent à 1 %, 10 % et 0,8 % de leurs approximations analytiques (QTG-05).
- **Unreal** : vue poursuite, vue de dessus et vue station sol, trajectoire vraie en orange, estimation EKF2 de PX4 en vert. Le clavier sert de poste instructeur : gel, coupure GNSS, rafale de vent.

## Lancer

Sous Linux ou WSL2, avec PX4 v1.17.0 compilé dans `~/PX4-Autopilot` (`make px4_sitl_default`) et `pymavlink` installé :

```bash
bash Tools/build_linux.sh                                    # SimCore, pont PX4, tests
~/px4sim-build/SimCore/simcore_tests                         # tests unitaires (< 1 s)
HOST_ARGS=--ideal bash Tools/run_flight_test.sh quad 1       # vol complet du quad, rapport dans logs/
HOST_ARGS=--ideal bash Tools/run_flight_test.sh plane 2      # vol de l'avion à x2
```

Pour voir le vol, ouvrir `Unreal/PX4SimUE/PX4SimUE.uproject` avec UE 5.8 (le projet compile ses modules C++ au premier lancement) et lancer le jeu pendant que le simulateur tourne. Le simulateur envoie l'état en UDP sur le port 5600 ; avec WSL2 en mode réseau `mirrored`, localhost suffit.

Le simulateur seul, sans script de test :

```bash
~/px4sim-build/PX4Link/simcore_px4_headless --vehicle Config/vehicles/aerosonde.json --speed 1 --log run.csv
Tools/run_px4_sitl.sh 22050          # dans un autre terminal : PX4 avec l'airframe de l'Aerosonde
```

QGroundControl se connecte normalement sur UDP 14550.

## Organisation

```
SimCore/        bibliothèque C++20 sans dépendance : maths, repères, corps rigide RK4, véhicules,
                atmosphère, capteurs, vent, trim et analyse modale. Tests dans SimCore/tests.
PX4Link/        pont MAVLink en lockstep (TCP 4560), protocole host/IG, exécutable simcore_px4_headless
Unreal/         projet UE 5.8 et plugin DroneSimIG (affichage, HUD, poste instructeur)
Config/         véhicules en JSON (chaque valeur avec sa source) et airframe PX4 de l'Aerosonde
Tools/          compilation, lancement de PX4, vol scripté, analyse du vol, test de mutation
Docs/           exigences (SRS), décisions d'architecture (adr/), fiches d'anomalie, journal de vérification
```

La séparation host / IG est décrite dans [`Docs/adr/0002-host-ig-separation.md`](Docs/adr/0002-host-ig-separation.md) et les conventions de repères dans [`Docs/adr/0003-frames.md`](Docs/adr/0003-frames.md).

## Vérification

Les exigences sont dans [`Docs/SRS.md`](Docs/SRS.md), avec leurs tolérances fixées avant les calculs (l'historique Git le montre). Chaque vol scripté produit un `report.md` qui les reprend une par une.

`Tools/mutation_check.py` introduit 8 bugs volontaires dans SimCore (signe du terme gyroscopique, poids de RK4, sens de la gouverne de profondeur, latence GNSS…) et vérifie que les tests les attrapent tous. Le premier passage en a laissé filer un : une rotation ECEF → NED à l'axe « bas » inversé, invisible pour des tests aller-retour. Le test qui manquait a été ajouté.

Ce que les contrôles ont trouvé est consigné dans [`Docs/notes/verification_log.md`](Docs/notes/verification_log.md). Trois fiches d'anomalie restent ouvertes :

- [FA-SIM-001](Docs/anomalies/FA-SIM-001.md) : le jeu de coefficients de l'Aerosonde donne une spirale instable de constante de temps 11 s. C'est une propriété des données, le critère Clβ·Cnr − Cnβ·Clr est négatif.
- [FA-SIM-002](Docs/anomalies/FA-SIM-002.md) : dans PX4 v1.17.0, la référence d'altitude du TECS s'initialise avant que l'EKF ait son origine globale. Un avion qui décolle dans la première minute pique au début de sa mission. Analyse faite sur le ULog de PX4 ; le test attend 60 s au sol en contournement.
- [FA-SIM-003](Docs/anomalies/FA-SIM-003.md) : sur l'avion, un avertissement transitoire de PX4 au démarrage (« Airspeed selector module down ») a fait échouer SIM-PX4-003 sur deux des trois derniers vols. La formulation de l'exigence est à revoir.

## Pas encore fait

- Capteurs réalistes en vol fermé : avec le bruit et les erreurs corrélées du GNSS, le quad dérive de ±1 m en stationnaire. PX4 suit l'erreur du GNSS, comme un vrai drone ([ADR-0005](Docs/adr/0005-ideal-sensors.md)), et les exigences de cette phase restent à écrire.
- Mon EKF (projet [drone-nav-estimation](https://github.com/ThomasLabetouille/drone-nav-estimation)) branché en direct à côté de l'EKF2.
- Rejeu des vols réels et comparaison sim/réel (QTG-01 à 04).
- Scénarios de pannes en fichier, sortie DIS, géoréférencement Cesium.
- La CI GitHub compile et teste SimCore ; le vol en boucle fermée avec PX4 n'y tourne pas encore ([`closed_loop.yml`](.github/workflows/closed_loop.yml), déclenchement manuel, jamais exécuté).

## Sources

- R. Beard, T. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012, chapitres 3 à 5.
- Coefficients de l'Aerosonde : [byu-magicc/mavsim_public](https://github.com/byu-magicc/mavsim_public), `aerosonde_parameters.py`.
- Paramètres de l'Iris : PX4-Autopilot v1.17.0, `iris.sdf.jinja` et airframe `10016_none_iris`.
- [PX4, Simulation](https://docs.px4.io/main/en/simulation/) et le code de `SimulatorMavlink.cpp` (v1.17.0) pour le protocole et le lockstep.

Licence MIT. En-têtes tiers dans `ThirdParty/` (MAVLink, doctest, nlohmann/json), chacun avec sa licence.
