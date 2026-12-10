# SIM-SRS-001 — Spécification du simulateur PX4 Sim UE5

Révision H, 10 décembre 2026 (historique en fin de document). Les tolérances de ce document sont fixées **avant** les calculs qui les vérifient ; l'historique Git en fait foi. Une tolérance modifiée après coup passe par une nouvelle révision et une fiche d'anomalie qui explique pourquoi.

Chaque exigence porte un identifiant, une valeur chiffrée et le test qui la vérifie. Méthodes : **T** test automatique, **A** analyse, **I** inspection.

## 1. Cœur de simulation (SimCore)

| ID | Exigence | Méthode | Vérifiée par |
| --- | --- | --- | --- |
| SIM-CORE-001 | SimCore ne dépend d'aucun en-tête Unreal ni PX4. | I | CI : compilation Linux sans Unreal |
| SIM-CORE-002 | La physique avance à pas fixe de 1 ms (1 kHz), temps en microsecondes entières. | T | `test_dynamics.cpp` |
| SIM-CORE-003 | RK4 : en divisant le pas par 2 sur un cas analytique, l'erreur est divisée par 16 ; pente mesurée en log-log dans 4 ± 0,2. | T | `test_dynamics.cpp` |
| SIM-CORE-004 | Corps libre sans couple : moment cinétique et énergie de rotation conservés à 1e-9 près (relatif) sur 60 s. | T | `test_dynamics.cpp` |
| SIM-CORE-005 | Poussée = poids, sans vent ni bruit : le quadrirotor reste à ±1 mm de sa position pendant 60 s simulées. | T | `test_vehicles.cpp` |
| SIM-CORE-006 | Un couple de lacet positif (FRD) fait tourner le véhicule vers la droite (cap croissant). | T | `test_vehicles.cpp` |
| SIM-CORE-007 | Même graine et mêmes commandes : trajectoire identique au bit près, deux exécutions de suite (même binaire). | T | `test_simulator.cpp` |
| SIM-CORE-008 | Les conversions NED / FRD / Unreal / ECEF / géodésique sont testées dans les deux sens. | T | `test_math_frames.cpp` |
| SIM-CORE-009 | Les tests unitaires SimCore tournent sans Unreal en moins de 10 s. | T | CI |

## 2. Modèle de l'avion (Aerosonde)

| ID | Exigence | Méthode | Vérifiée par |
| --- | --- | --- | --- |
| SIM-FW-001 | Le trim en palier à Va = 25 m/s converge ; résidus de forces et moments < 1e-6. | T | `test_flight_analysis.cpp` |
| SIM-FW-002 | QTG-05a — Oscillation d'incidence : pulsation propre du modèle linéarisé à ±10 % de l'approximation littérale à vitesse constante (Zα, Mα, Mq) calculée depuis les coefficients. | T | `test_flight_analysis.cpp` |
| SIM-FW-003 | QTG-05b — Phugoïde : pulsation propre à ±20 % de l'approximation de Lanchester √2·g/Va. | T | `test_flight_analysis.cpp` |
| SIM-FW-004 | QTG-05c — Roulis pur : valeur propre de roulis à ±10 % de l'approximation Lp. | T | `test_flight_analysis.cpp` |
| SIM-FW-005 | *(rév. G, [FA-SIM-001](anomalies/FA-SIM-001.md))* Tous les modes sont stables, sauf la spirale. La valeur propre de la spirale est à ±10 % de l'approximation λ ≈ −(g/V)·(Lβ·Nr − Lr·Nβ)/(Lβ·Np − Lp·Nβ) (Etkin et Reid), calculée sur les coefficients du modèle, et son signe est celui du critère Clβ·Cnr − Cnβ·Clr. | T | `test_flight_analysis.cpp` |
| SIM-FW-006 | Les valeurs propres ne changent pas de plus de 1e-4 (relatif) quand le pas de différences finies varie d'un facteur 10. | T | `test_flight_analysis.cpp` |

Remarque : QTG-05 est une **vérification** (le modèle est cohérent avec la théorie qu'il implémente), pas une **validation** (il ressemble à un vrai avion). La validation contre des vols réels est l'objet de QTG-01 à QTG-04 (phase 6).

## 3. Capteurs

| ID | Exigence | Méthode | Vérifiée par |
| --- | --- | --- | --- |
| SIM-SENS-001 | Fréquences : IMU 250 Hz, magnétomètre 50 Hz, baromètre 50 Hz, pression différentielle 50 Hz, GNSS 10 Hz, toutes sur l'horloge de simulation. | T | `test_sensors.cpp` |
| SIM-SENS-002 | Accéléromètre au repos sur le sol : force spécifique (0, 0, −g) à 1e-3 m/s² près, sans bruit. | T | `test_sensors.cpp` |
| SIM-SENS-003 | Sur 10 min immobile, la densité de bruit blanc retrouvée par la variance d'Allan (τ ≤ 60 s) est à ±10 % de la valeur saisie. | T | `test_sensors.cpp` |
| SIM-SENS-004 | La latence GNSS mesurée est égale à la valeur saisie à 1 ms près. | T | `test_sensors.cpp` |
| SIM-SENS-005 | Le baromètre restitue l'altitude par la loi ISA inverse à 1e-6 m près, sans bruit. | T | `test_sensors.cpp` |
| SIM-SENS-006 | *(rév. B)* L'erreur GNSS de Gauss-Markov démarre dans sa loi stationnaire : sur 2000 graines, écart type initial à ±6 % de σ par axe, moyenne à moins de 4 erreurs types de zéro. | T | `test_sensors_simulator.cpp` |

## 4. Pont PX4 (PX4Link)

| ID | Exigence | Méthode | Vérifiée par |
| --- | --- | --- | --- |
| SIM-PX4-001 | Le simulateur écoute en TCP sur le port 4560 ; PX4 v1.17.0 s'y connecte. | T | `Tools/px4_flight_test.py` |
| SIM-PX4-002 | Lockstep : un pas de 4 ms n'est simulé qu'après réception des commandes du pas précédent ; l'horloge de PX4 suit `time_usec` de HIL_SENSOR. | A | `Docs/notes/lockstep.md` |
| SIM-PX4-003 | *(rév. B, [FA-SIM-003](anomalies/FA-SIM-003.md))* L'armement est accepté ; au moment de la demande, PX4 a déclaré ses contrôles pré-vol réussis et n'a émis aucun avertissement depuis. Les avertissements antérieurs, levés par PX4 lui-même, sont listés dans le rapport. | T | `Tools/analyze_flight.py` |
| SIM-PX4-004 | Capteurs `--ideal`. Quadrirotor : stationnaire à 5 m, écart à la consigne < 0,3 m pendant 60 s. | T | `Tools/px4_flight_test.py` |
| SIM-PX4-005 | Capteurs `--ideal`. Quadrirotor : mission à 4 waypoints, atterrissage à moins de 1 m du point de départ. | T | `Tools/px4_flight_test.py` |
| SIM-PX4-006 | Avion : décollage, 4 waypoints, retour au-dessus du point de départ. | T | `Tools/px4_flight_test.py` |
| SIM-PX4-007 | Vol à ×2 plus vite que le temps réel sans divergence. | T | `Tools/px4_flight_test.py` |
| SIM-PX4-008 | *(rév. B)* Capteurs réalistes. Quadrirotor : mission à 4 waypoints, chaque waypoint approché à moins de 3 m, atterrissage à moins de 2,5 m du point de départ (position vraie). | T | `Tools/analyze_flight.py` |
| SIM-PX4-009 | *(rév. B)* Capteurs réalistes. Quadrirotor en stationnaire 60 s : erreur de suivi (estimation EKF2 − consigne) < 0,3 m en horizontal et en vertical ; l'erreur de navigation horizontale (estimation EKF2 − vérité) diffère de l'erreur GNSS injectée de moins de 0,2 m RMS. | T | `Tools/analyze_navigation.py` |
| SIM-PX4-010 | *(rév. B)* Capteurs réalistes. Avion : mêmes critères que SIM-PX4-006 (waypoints approchés à moins de 30 m, cercle d'attente centré à moins de 60 m du départ, jamais sous 15 m/s). | T | `Tools/analyze_flight.py` |
| SIM-PX4-011 | *(rév. B)* SIM-PX4-003, 008, 009 et 012 tiennent sur les 5 graines de vérification 2 à 6, à ×2. La graine 1 a servi à mettre au point l'analyse et n'en fait pas partie. | T | `Tools/monte_carlo.sh` |
| SIM-PX4-012 | *(rév. B, [FA-SIM-004](anomalies/FA-SIM-004.md) ; rév. C)* PX4 attend la latence GNSS que le simulateur applique : `EKF2_GPS_DELAY` (lu dans le ULog) égal à la latence du modèle à 1 ms près, et en mouvement (> 2 m/s) la position EKF2, corrigée de l'erreur GNSS injectée, retarde d'au plus 20 ms sur la position vraie. Pour tous les vols ; le critère de retard n'est jugé que si l'erreur type de la mesure, tirée de la dispersion du retard trouvé sur quatre tronçons successifs du vol, vaut au plus 10 ms. | T | `Tools/analyze_navigation.py` |

« Capteurs réalistes » : bruit blanc nominal, biais en marche aléatoire et erreur GNSS de Gauss-Markov (σ = 0,5 m horizontal, 1 m vertical, τ = 60 s) actifs. Avec ces capteurs, le véhicule tient la position que son estimateur croit tenir, pas la position vraie. Les exigences séparent donc ce qui relève de la commande (estimation − consigne) de ce qui relève de la navigation (estimation − vérité).

Budgets d'erreur, établis avant le premier vol réaliste :

- **Atterrissage (2,5 m).** PX4 prend comme point de départ la position GNSS à l'armement et se pose là où son estimation la retrouve. L'écart vrai vaut à peu près g(t_atterrissage) − g(t_armement), où g est l'erreur de Gauss-Markov ; par axe, sa variance vaut 2σ²(1 − e^(−Δt/τ)) ≤ 2σ², soit un écart type d'au plus 0,71 m. En 2D (loi de Rayleigh), P(r > 2,5 m) = exp(−2,5² / (2 × 0,5)) ≈ 0,2 %.
- **Waypoints (3 m).** La limite de SIM-PX4-005 (2 m) plus le même terme d'erreur GNSS.
- **Résidu de navigation (0,2 m RMS).** Sans autre référence de position absolue, l'EKF2 suit l'erreur GNSS ; ce qui reste vient du bruit blanc filtré et du retard de filtrage. Limite fixée à deux fois le bruit blanc horizontal par axe (0,1 m), sans modèle du retard de filtrage de l'EKF2 : le retard a été mesuré ensuite (voir `STATUS.md`).

## 5. Estimateur embarqué (NavEst)

Le filtre de Kalman à état d'erreur de [drone-nav-estimation](https://github.com/ThomasLabetouille/drone-nav-estimation) (C++, commit `5b16198`), complété de trois états de biais GNSS et exécuté à côté de l'EKF2 de PX4 sur les mêmes mesures. Voir [ADR-0007](adr/0007-onboard-estimator.md).

| ID | Exigence | Méthode | Vérifiée par |
| --- | --- | --- | --- |
| SIM-NAV-001 | États de biais GNSS désactivés, le filtre calcule ce que calcule drone-nav-estimation v1.0 : sur 60 s de vol, écarts de position < 1e-9 m, de quaternion < 1e-12, de covariance < 1e-9. | T | `NavEst/tests/test_navest.cpp` |
| SIM-NAV-002 | Une fois construit, l'estimateur (filtre, horizon retardé, prédicteur de sortie) n'alloue aucune mémoire dynamique et ne perd aucune mesure. | T | `NavEst/tests/test_navest_alloc.cpp` |
| SIM-NAV-003 | Horizon retardé : en vol à 25 m/s, la position que le filtre attend du GNSS coïncide le long de la trajectoire avec celle que le GNSS rapporte, à 10 ms près. Le même test, fusion à réception, doit voir un retard de plus de 80 ms. | T | `test_navest.cpp` |
| SIM-NAV-004 | Avec les états de biais GNSS, l'incertitude annoncée est cohérente : sur 5 graines de 180 s, erreur normalisée RMS (e / σ) nord et est dans [0,5 ; 1,5]. Sans ces états (erreur GNSS traitée comme un bruit blanc, comme dans l'EKF2), elle dépasse 1,8. | T | `test_navest.cpp` |
| SIM-NAV-005 | En boucle fermée avec PX4, l'estimateur traite chaque trame de capteurs envoyée à PX4, sans perte, en moins de 400 µs par échantillon IMU en moyenne (10 % de la période IMU). | T | `Tools/analyze_navigation.py` |
| SIM-NAV-006 | En boucle fermée, capteurs réalistes, quadrirotor, graines 2 à 6 mises en commun, de l'armement à l'atterrissage : erreur normalisée RMS nord et est dans [0,5 ; 1,5] ; erreur horizontale RMS au plus 1,25 fois celle de l'EKF2. | T | `Tools/aggregate_runs.py` |

Les seuils de SIM-NAV-003 et 004 ont été fixés avant le premier lancement des tests ; ceux de SIM-NAV-005 et 006 avant la campagne de vérification. Une erreur normalisée RMS de 1 correspond à un filtre dont l'incertitude annoncée est exactement la bonne ; [0,5 ; 1,5] laisse la place à la variabilité d'un petit nombre de réalisations d'une erreur corrélée sur 60 s.

## 6. Mini-QTG : le modèle contre des vols réels

Référence : deux vols publics d'un même avion à voilure fixe sous PX4 (« avion A », review.px4.io) : `7ce4abb5-cacd-4732-a302-acd3a265deed` (A1) et `178e9452-5ce8-4024-9ef5-1e9ce6da4cd9` (A2). Masse, inerties et géométrie de l'avion sont inconnues ; elles sont supposées, et seuls les rapports (force / masse, moment / inertie) sont identifiés.

Méthode, fixée avant la comparaison au vol A2 :
- **identification sur A1 seul** (`Tools/qtg/identify.py`) : calage en lacet de l'autopilote (dérapage apparent en palier), C_L_0 (segments quasi stationnaires, pente C_L_α donnée par la théorie de l'aile finie pour l'allongement supposé), C_D_p et poussée (bilan d'énergie sur tout le vol libre, Oswald e = 0,8 supposé), C_Y_0 et C_Y_β (segments), C_ℓ_p, C_ℓ_δa et C_ℓ_0 (erreur de sortie sur les fenêtres de vol manuel). Les autres coefficients viennent de l'Aerosonde, faute de pouvoir être identifiés sur ces journaux ;
- **validation sur A2** (`Tools/qtg/run_qtg.py`) : les conditions de chaque test sont extraites de A2 par les mêmes règles (`Tools/qtg/segments.py`), et SimCore est évalué à ces conditions (`simcore_qtg`) ;
- **chaque test a ses mutants** (`Tools/qtg/campaign.py`) : il doit passer sur le modèle et échouer sur au moins un modèle volontairement faussé ; sinon il est déclaré non valide.

| ID | Test | Conditions extraites du vol | Grandeur comparée | Tolérance |
| --- | --- | --- | --- | --- |
| QTG-01 | Trim en palier, trois vitesses (terciles des paliers) | Fenêtres de 5 s : ailes à plat (< 5°), vario < 0,4 m/s, vitesse et gaz stables | Gaz et assiette de trim, moyennés par tiers de vitesse | ±0,05 de gaz, ±1° d'assiette |
| QTG-02 | Plein gaz | Au moins 3 s à gaz ≥ 0,95, inclinaison < 15°, hors des 8 premières secondes de vol | Excès de puissance spécifique (vario + V·dV/dt / g) contre vario de montée stabilisée du modèle à la même vitesse | ±10 % |
| QTG-03 | Virage stabilisé | Fenêtres de 5 s : inclinaison 12 à 45° stable, vario < 0,5 m/s, gaz stables | Taux de virage (écart relatif moyen) et gaz (écart moyen), à inclinaison, vitesse et dérapage du vol | ±5 %, ±0,05 de gaz |
| QTG-04 | Réponse en roulis, commandes rejouées | Fenêtres de 3 s de vol manuel (gouvernes = manches) avec activité des ailerons | p, part de variance expliquée (VAF) sur l'ensemble des fenêtres, en partant de l'état enregistré | VAF ≥ 60 % |

Les tolérances de QTG-01 à 03 sont celles du plan du projet ; celle de QTG-04, « à fixer », l'est ici : le modèle de roulis identifié sur A1 explique 74 à 76 % de la variance de p sur ses propres fenêtres, et 60 % laisse la marge d'un vol à l'autre.

Contrôle de cohérence fait sur A1 avant de figer cette section (ce n'est pas une validation, A1 a servi à l'identification) : QTG-01 et QTG-04 passent ; QTG-02 n'a pas de fenêtre plein gaz sur A1 ; QTG-03 donne un taux de virage 9 % sous le vol, gaz à 0,003 près. Le vol tourne plus vite que ne l'explique son inclinaison ; causes possibles : étalonnage de la vitesse air, virages pas tout à fait stabilisés sur 5 s, modèle de force latérale. QTG-03 est donc attendu en échec sur A2, et il est maintenu tel quel plutôt qu'ajusté.

## 7. Pannes

Les pannes sont injectées dans le simulateur, jamais dans PX4. Elles passent par le canal de commande du poste instructeur (UDP 5601, `ig_protocol.hpp`), que ce soit une touche dans Unreal ou un fichier de scénario qui les déclenche. Un scénario (`Config/scenarios/*.json`) fixe ses pannes par rapport aux phases du vol, l'instant où il se termine et ses critères. `Tools/run_scenarios.sh` le fait voler, `Tools/analyze_scenario.py` le note.

| ID | Exigence | Méthode | Vérifiée par |
| --- | --- | --- | --- |
| SIM-FLT-001 | Une panne de GNSS (saut), de magnétomètre ou de baromètre modifie la mesure exactement de sa valeur pendant qu'elle est active, et ne change aucun flux aléatoire : hors de la fenêtre de panne, toutes les mesures sont identiques au bit près à celles d'un vol sans panne. | T | `test_sensors_simulator.cpp` |
| SIM-FLT-002 | Un Pitot bouché fige la lecture de pression différentielle, et elle redevient vivante quand la panne cesse ; une sortie d'actionneur en panne reste à zéro quelle que soit la commande de PX4. | T | `test_sensors_simulator.cpp` |
| SIM-SCN-001 à 008 | Chaque scénario de `Config/scenarios/` satisfait ses critères, à ×2. | T | `Tools/run_scenarios.sh` |

Les critères des scénarios ont été écrits avant leur première exécution. Ils portent sur ce que le pilote d'un vrai drone attendrait : PX4 signale la panne, l'appareil ne décroche pas et ne percute pas le sol, et l'incertitude annoncée par l'estimateur embarqué couvre son erreur. Une partie d'entre eux teste donc le comportement de PX4 autant que celui du simulateur ; l'écart à l'attendu est consigné, pas corrigé dans le critère.

Vol jumeau (rév. H) : un scénario marqué `"twin": true` vole une seconde fois avec la même graine, le même calendrier et aucune panne. Les deux vols sont alignés sur le début du stationnaire ; un critère « jumeau » compare les déplacements vrais comptés depuis le début de la panne, ce qui retire ce que les deux vols ont en commun (erreur GNSS corrélée, dérive de l'estimateur). PX4 n'étant pas déterministe d'un vol à l'autre, le rapport donne aussi le décalage entre les deux débuts de stationnaire en temps simulé.

| Scénario | Panne | Critères |
| --- | --- | --- |
| S01 | Quadrirotor en stationnaire, GNSS coupé 30 s | message de PX4 dans les 15 s ; contact avec le sol ≤ 2 m/s ; erreur de NavEst à la fin ≤ 3 σ annoncés |
| S02 | Avion en mission, GNSS coupé 60 s | message de PX4 dans les 15 s ; altitude ≥ 15 m et vitesse air ≥ 12 m/s ; erreur de NavEst ≤ 3 σ |
| S03 | Avion en mission, position GNSS décalée de 50 m pendant 20 s | altitude ≥ 15 m et vitesse air ≥ 12 m/s ; erreurs de navigation de NavEst et de l'EKF2 rapportées |
| S04 | Quadrirotor en stationnaire, moteur 1 arrêté | drapeau du détecteur de pannes de PX4 levé dans les 2 s |
| S05 | Avion en mission, moteur arrêté à 60 m | vitesse air ≥ 12 m/s tant que l'altitude dépasse 5 m (pas de décrochage en plané) |
| S06 | Avion en mission, Pitot bouché | message de PX4 sur la vitesse air dans les 30 s ; altitude ≥ 15 m et vitesse air ≥ 12 m/s |
| S07 | Avion, vent d'ouest de 6 m/s et turbulence (σ 1,5 m/s) dès le décollage | mission terminée ; vitesse air ≥ 12 m/s ; altitude ≥ 15 m en mission |
| S08 | Quadrirotor en stationnaire, perturbation magnétique de 0,15 G pendant 30 s | *(rév. H)* comparé à son vol jumeau sans panne : écart de déplacement horizontal ≤ 3 m et écart de variation d'altitude ≤ 2 m, du début de la panne à la fin du vol |

## 8. Affichage (Unreal)

| ID | Exigence | Méthode | Vérifiée par |
| --- | --- | --- | --- |
| SIM-IG-001 | Unreal ne calcule aucune physique : il reçoit l'état du host et l'affiche. | I | revue du plugin |
| SIM-IG-002 | Le rendu à 30 ou 144 FPS ne change pas la trajectoire (elle est calculée par le host). | A | architecture host / IG |

## 9. Sortie DIS

L'hôte peut diffuser l'état vrai de l'appareil en Entity State PDU (IEEE 1278.1-2012, DIS version 7), pour qu'un autre simulateur ou un outil d'analyse DIS le voie. Option `--dis HÔTE:PORT` de `simcore_px4_headless`, désactivée par défaut. Position et vitesse en ECEF (WGS84), orientation en angles d'Euler ψ, θ, φ du corps par rapport à l'ECEF (ordre z-y-x, comme le définit la norme).

| ID | Exigence | Méthode | Vérifiée par |
| --- | --- | --- | --- |
| SIM-DIS-001 | Le PDU fait 144 octets, en gros-boutiste, en-tête version 7, type 1, famille 1. Relu octet par octet, il rend la position ECEF de SimCore à 1 mm près, la vitesse à 1 mm/s près, et des angles qui reconstruisent les axes du corps à 1e-6 rad près. Cas calculés à la main : à (0°, 0°), en palier cap à l'est, (ψ, θ, φ) = (90°, 0°, −90°) ; cap au nord à 45° de latitude, (ψ, θ, φ) = (180°, −45°, 180°) à 1e-6 rad près. | T | `Interop/tests/test_dis.cpp` |
| SIM-DIS-002 | En vol (quad, `--ideal`, ×2), un décodeur indépendant (Open-DIS pour Python) reçoit un PDU toutes les 50 ms de temps simulé (écart ≤ 2 µs, la résolution de l'horodatage DIS) ; la position décodée, ramenée dans le repère NED du départ, est à 1 cm au plus de la vérité du journal à l'instant du PDU ; aucun PDU perdu. | T | `Tools/dis_check.py` |

## Historique

| Révision | Date | Changements |
| --- | --- | --- |
| A | 8 décembre 2026 | Première version. |
| B | 8 décembre 2026 | SIM-PX4-003 reformulée après FA-SIM-003 (l'exigence portait sur tout le démarrage de PX4, elle porte désormais sur l'état à l'armement). SIM-PX4-004/005 limitées aux capteurs `--ideal`. Ajout de SIM-SENS-006 et SIM-PX4-008 à 011 (vol avec capteurs réalistes), puis SIM-PX4-012 après FA-SIM-004. |
| C | 9 décembre 2026 | Section 5, estimateur embarqué : SIM-NAV-001 à 006. SIM-PX4-012 : critère de retard jugé seulement quand la mesure le résout, d'après son erreur type (voir `notes/verification_log.md`). |
| D | 9 décembre 2026 | Section 6, mini-QTG (QTG-01 à 04) : référence, méthode, règles d'extraction et tolérances, écrites avant la comparaison au vol de validation. |
| E | 9 décembre 2026 | Section 7, pannes : SIM-FLT-001 et 002, scénarios SIM-SCN-001 à 008. |
| F | 10 décembre 2026 | Section 9, sortie DIS : SIM-DIS-001 et 002. |
| G | 10 décembre 2026 | SIM-FW-005 reformulée après FA-SIM-001 : la spirale n'a plus de constante de temps minimale, elle doit être cohérente avec ses coefficients. La forme et la tolérance de ±10 % viennent de la fiche, écrite le 8 décembre. |
| H | 10 décembre 2026 | S08 : critères comparés à un vol jumeau sans panne (le plancher d'altitude mesurait l'erreur verticale du GNSS, voir `notes/fault_scenarios.md`). Seuils inchangés : 3 m de dérive, 2 m de perte d'altitude (de 5 à 3 m). |
