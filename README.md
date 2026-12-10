# PX4 Sim UE5

[![ci](https://github.com/ThomasLabetouille/px4-sim-ue5/actions/workflows/ci.yml/badge.svg)](https://github.com/ThomasLabetouille/px4-sim-ue5/actions/workflows/ci.yml)
[![closed-loop](https://github.com/ThomasLabetouille/px4-sim-ue5/actions/workflows/closed_loop.yml/badge.svg)](https://github.com/ThomasLabetouille/px4-sim-ue5/actions/workflows/closed_loop.yml)

Simulateur de drone en C++20, quadrirotor et avion à voilure fixe, piloté par l'autopilote PX4 v1.17.0 en SITL et affiché par Unreal Engine 5.8.

![Aerosonde en mission, vue Unreal](Docs/img/ig_plane_mission.png)

La physique, les capteurs et le pont MAVLink sont à moi : aucune ligne d'AirSim ni de Gazebo. PX4 ne sait pas qu'il ne vole pas pour de vrai : il reçoit des mesures d'IMU, de GNSS, de baromètre, de magnétomètre et de Pitot, et renvoie ses commandes moteurs et gouvernes, en lockstep à 250 Hz. Unreal ne calcule rien, il dessine l'état que lui envoie le simulateur.

## Ce qui tourne aujourd'hui

- **Quadrirotor** (paramètres de l'Iris de PX4) : PX4 décolle, tient un stationnaire à 5 m pendant 60 s, suit une mission de 4 waypoints et se pose. Avec des capteurs quasi parfaits (`--ideal`) : 1,6 cm d'écart horizontal en stationnaire, posé à 3 cm du départ.
- **Avion** (Aerosonde, modèle de Beard & McLain, coefficients de l'université BYU) : décollage seul sur piste, montée à 60 m, carré de 400 m, cercle d'attente au-dessus du départ. Les 4 waypoints sont passés à 3,5 m près au pire.
- **Capteurs réalistes** (bruit, biais qui dérivent, erreur GNSS corrélée) : 5 vols du quad et 2 de l'avion sur des graines différentes, toutes les exigences tenues. Le quad se pose entre 0,4 et 1,1 m de son départ.
- **Mon estimateur de navigation en direct** : le filtre de Kalman de [drone-nav-estimation](https://github.com/ThomasLabetouille/drone-nav-estimation) tourne à côté de l'EKF2 de PX4, sur les mêmes mesures, en 13 à 16 µs par échantillon IMU.
- Tous ces vols tournent à deux fois le temps réel.
- **CI GitHub en boucle fermée** ([`closed_loop.yml`](.github/workflows/closed_loop.yml)) : à chaque push qui touche au code, PX4 v1.17.0 (compilé une fois, puis pris dans le cache) vole le quad (sortie DIS vérifiée au passage) et l'avion, et passe six scénarios de pannes, dont S08 avec son vol jumeau. Un critère en échec fait échouer le job.
- **Sortie DIS** : avec `--dis HÔTE:PORT`, l'hôte diffuse l'état vrai en Entity State PDU (DIS 7), toutes les 50 ms de temps simulé. Relus par Open-DIS, un décodeur qui n'a rien à voir avec mon code, les PDU d'un vol du quad tombent à 2 mm au plus de la vérité.
- **Modèle de vol vérifié** : trim, linéarisation et modes propres. L'oscillation d'incidence, la phugoïde et le roulis tombent à 1 %, 10 % et 0,8 % de leurs approximations analytiques (QTG-05).
- **Unreal** : vue poursuite, vue de dessus et vue station sol, trajectoire vraie en orange, estimation EKF2 de PX4 en vert. Le clavier sert de poste instructeur : gel, coupure GNSS, rafale de vent.

## Navigation contre commande

Avec des capteurs réalistes, un drone ne va pas là où on lui dit d'aller : il va là où son estimateur croit qu'il doit être. `Tools/analyze_navigation.py` sépare les deux en lisant le ULog de PX4 : l'erreur de suivi (estimation − consigne) mesure la commande, l'erreur de navigation (estimation − vérité) mesure l'estimateur, et le simulateur écrit l'erreur GNSS qu'il a injectée pour qu'on puisse remonter à la cause.

![Stationnaire avec capteurs réalistes, graine 2](Docs/img/nav_hover_realistic_seed2.png)

En stationnaire, PX4 garde son estimation à moins de 15 cm de la consigne, mais le quad s'en écarte de 0,6 à 1,5 m : l'EKF2 suit l'erreur GNSS injectée avec 1,4 à 2 s de retard, sans pouvoir la distinguer d'un vrai déplacement. Il annonce pourtant un écart type de 0,2 m, quand son erreur réelle va jusqu'à 1 m : modéliser le bruit GNSS comme blanc alors qu'il est corrélé le rend trop confiant. Détails et chiffres dans [`Docs/notes/navigation_realistic_sensors.md`](Docs/notes/navigation_realistic_sensors.md).

La même analyse a trouvé un défaut que les premiers vols laissaient passer ([FA-SIM-004](Docs/anomalies/FA-SIM-004.md)) : PX4 en SITL attend une latence GNSS de 10 ms, mon modèle de récepteur en applique 120. L'estimation de l'avion avait 115 ms de retard, soit 3 m à 25 m/s. Les airframes déclarent maintenant la bonne latence, et SIM-PX4-012 vérifie à chaque vol que ce contrat tient.

## Mon estimateur à côté de l'EKF2

`NavEst/` reprend le filtre C++ de drone-nav-estimation (état d'erreur, 20 états, sans allocation dynamique) et lui ajoute trois états de biais GNSS. Un adaptateur le fait tourner 124 ms en retard, le temps que le GNSS arrive, et ramène l'estimation au présent avec les IMU en mémoire. Il est en écoute : PX4 pilote toujours sur l'EKF2.

![Erreur de position et incertitude annoncée, NavEst contre EKF2](Docs/img/nav_onboard_quad_seed2.png)

Sur 5 vols du quad avec capteurs réalistes, les deux filtres se trompent autant (0,58 m RMS pour le mien, 0,64 m pour l'EKF2) : sans autre référence de position que le GNSS, aucun ne peut retirer son erreur. La différence est dans ce qu'ils annoncent. L'EKF2 annonce 0,15 m d'écart type par axe quand il se trompe de 0,5 à 1 m. Mon filtre annonce 0,35 à 0,5 m, et son erreur normalisée (erreur / écart type annoncé) vaut 0,54 et 1,27 sur les deux axes, pour 1 attendu. Le même filtre, à qui l'on fait traiter l'erreur GNSS comme un bruit blanc, se croit 8 à 9 fois plus précis qu'il ne l'est (`NavEst/tests/test_navest.cpp`).

Sur l'avion, avec des capteurs quasi parfaits, mon filtre est à 8 mm de la vérité et l'EKF2 à 0,55 m, sur les mêmes mesures. Ça disculpe le simulateur : l'écart de l'EKF2 sur l'avion vient de l'EKF2. Détails : [`Docs/notes/onboard_estimator.md`](Docs/notes/onboard_estimator.md).

## Contre des vols réels : un QTG qui ne conclut pas

Un QTG compare le simulateur à des vols de référence, test par test, avec des tolérances écrites à l'avance. Les seuls vols réels dont je dispose sont deux vols publics d'un petit avion inconnu (« avion A »). J'en ai tiré un second avion pour SimCore : identifié sur le premier vol, comparé au second. Les règles et les tolérances ont été commitées avant la comparaison (SRS rév. D).

![Mini-QTG sur le vol de validation](Docs/img/qtg_validation_A2.png)

Le résultat est négatif. Le roulis rejoué passe, mais ses deux mutants aussi : le test ne sait pas échouer. Le trim, la montée plein gaz et le virage échouent. Le même modèle identifié sur l'un ou l'autre vol change de 22 à 24 % sur la poussée, la portance et l'efficacité des ailerons. Les journaux n'ont ni tension de batterie, ni masse, ni centrage, et leurs commandes sont enregistrées à 10 Hz. Autre trouvaille : l'autopilote est monté tourné de 9° par rapport à l'avion. Analyse et liste des données qu'il faudrait pour conclure : [`Docs/qtg/README.md`](Docs/qtg/README.md).

## Pannes

Huit scénarios (`Config/scenarios/`) injectent une panne en vol par le même canal que le poste instructeur : perte et saut du GNSS, moteur arrêté, Pitot bouché, perturbation magnétique, vent et turbulence. Chacun a des critères écrits avant son premier vol. Sept passent. Sur l'avion, PX4 ne signale pas la perte du GNSS : il finit sa mission à l'estime et retrouve sa position à 11 m près au bout d'une minute ; cet échec est gardé. Le scénario magnétique échouait sur un plancher d'altitude qui mesurait en fait l'erreur verticale du GNSS ; il se compare maintenant à un vol jumeau sans panne, même graine et même calendrier, et passe (0,16 m d'écart d'altitude, quand les deux vols descendent tous deux à 2,5 m). Détails dans [`Docs/notes/fault_scenarios.md`](Docs/notes/fault_scenarios.md).

## Lancer

Sous Linux ou WSL2, avec PX4 v1.17.0 compilé dans `~/PX4-Autopilot` (`make px4_sitl_default`), Eigen 3 (`libeigen3-dev`) et `pymavlink` installés :

```bash
bash Tools/build_linux.sh                                    # SimCore, NavEst, pont PX4, tests
~/px4sim-build/SimCore/simcore_tests                         # tests unitaires du simulateur (< 1 s)
~/px4sim-build/NavEst/navest_tests                           # tests de l'estimateur (~20 s)
HOST_ARGS=--ideal bash Tools/run_flight_test.sh quad 1       # vol complet du quad, rapport dans logs/
HOST_ARGS=--ideal bash Tools/run_flight_test.sh plane 2      # vol de l'avion à x2
DIS_PORT=3000 HOST_ARGS=--ideal bash Tools/run_flight_test.sh quad 2   # idem, avec sortie DIS vérifiée
bash Tools/monte_carlo.sh quad 2 2 3 4 5 6                   # capteurs réalistes, 5 graines, résumé dans logs/montecarlo-*
```

`run_flight_test.sh` et `run_scenarios.sh` sortent en erreur si un critère échoue ; la CI s'en sert.

L'analyse de navigation demande `numpy`, `pyulog` et, pour les figures, `matplotlib`. La vérification DIS demande `opendis`.

Le mini-QTG, avec les deux journaux de l'avion A téléchargés depuis review.px4.io (liens dans `Tools/qtg/campaign.py`) :

```bash
python3 Tools/qtg/campaign.py DOSSIER_DES_JOURNAUX logs/qtg         # identification, validation, mutants
bash Tools/run_scenarios.sh 2                                      # les 8 scénarios de pannes (~25 min)
```

Pour voir le vol, ouvrir `Unreal/PX4SimUE/PX4SimUE.uproject` avec UE 5.8 (le projet compile ses modules C++ au premier lancement) et lancer le jeu pendant que le simulateur tourne. Le simulateur envoie l'état en UDP sur le port 5600 ; avec WSL2 en mode réseau `mirrored`, localhost suffit.

Le simulateur seul, sans script de test :

```bash
~/px4sim-build/PX4Link/simcore_px4_headless --vehicle Config/vehicles/aerosonde.json --speed 1 --log run.csv
Tools/run_px4_sitl.sh 22050          # dans un autre terminal : PX4 avec l'airframe de l'Aerosonde (22001 pour le quad)
```

QGroundControl se connecte normalement sur UDP 14550.

## Organisation

```
SimCore/        bibliothèque C++20 sans dépendance : maths, repères, corps rigide RK4, véhicules,
                atmosphère, capteurs, vent, trim et analyse modale. Tests dans SimCore/tests.
NavEst/         estimateur embarqué : filtre de drone-nav-estimation (Eigen) et adaptateur temps réel
Interop/        sorties vers d'autres simulateurs : Entity State PDU DIS calculé depuis la vérité
PX4Link/        pont MAVLink en lockstep (TCP 4560), protocole host/IG, exécutable simcore_px4_headless
Unreal/         projet UE 5.8 et plugin DroneSimIG (affichage, HUD, poste instructeur)
Config/         véhicules en JSON (chaque valeur avec sa source, dont l'avion A identifié en vol)
                et airframes PX4 du quad et de l'Aerosonde
Tools/          compilation, lancement de PX4, vol scripté, analyse du vol et de la navigation,
                Monte Carlo, test de mutation ; Tools/qtg : identification et mini-QTG
Validation/     simcore_qtg : trim, montée, virage et rejeu du modèle aux conditions d'un vol réel
Docs/           exigences (SRS), décisions d'architecture (adr/), fiches d'anomalie, journal de vérification
```

La séparation host / IG est décrite dans [`Docs/adr/0002-host-ig-separation.md`](Docs/adr/0002-host-ig-separation.md) et les conventions de repères dans [`Docs/adr/0003-frames.md`](Docs/adr/0003-frames.md).

## Vérification

Les exigences sont dans [`Docs/SRS.md`](Docs/SRS.md), avec leurs tolérances fixées avant les calculs (l'historique Git le montre). Chaque vol scripté produit un `report.md` qui les reprend une par une.

`Tools/mutation_check.py` introduit 17 bugs volontaires dans SimCore, NavEst et la sortie DIS (signe du terme gyroscopique, poids de RK4, sens de la gouverne de profondeur, latence GNSS, biais GNSS absent du modèle de mesure, horizon retardé supprimé, orientation DIS rapportée au NED au lieu de l'ECEF…) et vérifie que les tests les attrapent tous. Le premier passage en a laissé filer un : une rotation ECEF → NED à l'axe « bas » inversé, invisible pour des tests aller-retour. Le test qui manquait a été ajouté.

Ce que les contrôles ont trouvé est consigné dans [`Docs/notes/verification_log.md`](Docs/notes/verification_log.md) et dans les fiches d'anomalie :

- [FA-SIM-001](Docs/anomalies/FA-SIM-001.md), close : le jeu de coefficients de l'Aerosonde donne une spirale instable de constante de temps 11 s. C'est une propriété des données, le critère Clβ·Cnr − Cnβ·Clr est négatif. L'exigence demande maintenant que la spirale du modèle tombe à 10 % de l'approximation calculée sur ces coefficients (8,9 % mesurés).
- [FA-SIM-002](Docs/anomalies/FA-SIM-002.md), ouverte : dans PX4 v1.17.0, la référence d'altitude du TECS s'initialise avant que l'EKF ait son origine globale. Un avion qui décolle dans la première minute pique au début de sa mission. Analyse faite sur le ULog de PX4, puis confirmée en recompilant PX4 avec un correctif de quelques lignes : armé après 5 s, l'avion pique avec PX4 d'origine et finit sa mission avec le correctif. PX4 a corrigé le défaut sur `main` le 3 décembre 2026 (#29078), mais pas encore dans une version publiée ; le test attend toujours 60 s au sol.
- [FA-SIM-003](Docs/anomalies/FA-SIM-003.md), close : un avertissement de PX4 au démarrage, qu'il levait lui-même ensuite, faisait échouer SIM-PX4-003 un vol sur deux. L'exigence porte maintenant sur l'état au moment de l'armement (révision B de la SRS).
- [FA-SIM-004](Docs/anomalies/FA-SIM-004.md), close : latence GNSS non déclarée à l'EKF2, voir plus haut.
- [FA-SIM-005](Docs/anomalies/FA-SIM-005.md), ouverte : validation sim/réel non concluante sur les vols de l'avion A.

Les vols avec capteurs réalistes séparent les graines de mise au point (1) et de vérification (2 à 6) : les seuils ont été fixés avant de voir les graines qui les vérifient.

## Pas encore fait

- Avion : 0,55 m d'erreur de l'EKF2 que ni l'erreur GNSS injectée ni le simulateur n'expliquent (mon filtre est à 8 mm sur les mêmes mesures). Cause dans l'EKF2 non cherchée.
- Mon filtre est réglé sur le vrai modèle d'erreur du simulateur ; reste à mesurer ce que coûte un réglage faux, et à le confronter aux pannes (perte et saut de GNSS).
- Un QTG concluant : il faut des vols faits pour ça (manœuvres dédiées, actionneurs à 50 Hz, tension de batterie, avion pesé) ; et un critère de gain pour QTG-04.
- Le rejeu des vols réels en 3D dans Unreal (lecture de l'état EKF2 sur une ligne de temps).
- Géoréférencement Cesium dans Unreal : Cesium for Unreal n'est pas encore installé dans mon UE 5.8. L'IG reçoit déjà la latitude, la longitude et l'altitude du départ dans chaque paquet d'état.
- DIS : un seul type de PDU (Entity State), pas de réception d'entités extérieures, catégorie d'entité laissée à « autre ».
- Pour les pannes : injection native de PX4 en seconde source, vol jumeau sans panne pour des critères spécifiques.
- En CI, un seul vol par configuration et capteurs idéaux pour les vols de mission ; les Monte Carlo en capteurs réalistes restent locaux.

## Sources

- R. Beard, T. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012, chapitres 3 à 5.
- Coefficients de l'Aerosonde : [byu-magicc/mavsim_public](https://github.com/byu-magicc/mavsim_public), `aerosonde_parameters.py`.
- Vols de l'avion A : journaux publics de review.px4.io, `7ce4abb5-cacd-4732-a302-acd3a265deed` et `178e9452-5ce8-4024-9ef5-1e9ce6da4cd9`.
- Identification : V. Klein, E. Morelli, *Aircraft System Identification: Theory and Practice*, AIAA, 2006 (erreur d'équation, erreur de sortie).
- Paramètres de l'Iris : PX4-Autopilot v1.17.0, `iris.sdf.jinja` et airframe `10016_none_iris`.
- Réglages de l'EKF2 relus dans le code de PX4 v1.17.0 : `src/modules/ekf2/module.yaml`, `EKF/ekf_helper.cpp`, `ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlinksim`.
- [PX4, Simulation](https://docs.px4.io/main/en/simulation/) et le code de `SimulatorMavlink.cpp` (v1.17.0) pour le protocole et le lockstep.

Licence MIT. En-têtes tiers dans `ThirdParty/` (MAVLink, doctest, nlohmann/json), chacun avec sa licence.
