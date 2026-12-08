# SIM-SRS-001 — Spécification du simulateur PX4 Sim UE5

Révision A, 8 décembre 2026. Les tolérances de ce document sont fixées **avant** les calculs qui les vérifient ; l'historique Git en fait foi. Une tolérance modifiée après coup passe par une nouvelle révision et une fiche d'anomalie qui explique pourquoi.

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
| SIM-FW-005 | Tous les modes sont stables, sauf la spirale, dont la constante de temps doit dépasser 20 s si elle est instable. | T | `test_flight_analysis.cpp` |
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

## 4. Pont PX4 (PX4Link)

| ID | Exigence | Méthode | Vérifiée par |
| --- | --- | --- | --- |
| SIM-PX4-001 | Le simulateur écoute en TCP sur le port 4560 ; PX4 v1.17.0 s'y connecte. | T | `Tools/px4_flight_test.py` |
| SIM-PX4-002 | Lockstep : un pas de 4 ms n'est simulé qu'après réception des commandes du pas précédent ; l'horloge de PX4 suit `time_usec` de HIL_SENSOR. | A | `Docs/notes/lockstep.md` |
| SIM-PX4-003 | PX4 arme sans avertissement de pré-vol. | T | `Tools/px4_flight_test.py` |
| SIM-PX4-004 | Quadrirotor : stationnaire à 5 m, écart à la consigne < 0,3 m pendant 60 s. | T | `Tools/px4_flight_test.py` |
| SIM-PX4-005 | Quadrirotor : mission à 4 waypoints, atterrissage à moins de 1 m du point de départ. | T | `Tools/px4_flight_test.py` |
| SIM-PX4-006 | Avion : décollage, 4 waypoints, retour au-dessus du point de départ. | T | `Tools/px4_flight_test.py` |
| SIM-PX4-007 | Vol à ×2 plus vite que le temps réel sans divergence. | T | `Tools/px4_flight_test.py` |

## 5. Affichage (Unreal)

| ID | Exigence | Méthode | Vérifiée par |
| --- | --- | --- | --- |
| SIM-IG-001 | Unreal ne calcule aucune physique : il reçoit l'état du host et l'affiche. | I | revue du plugin |
| SIM-IG-002 | Le rendu à 30 ou 144 FPS ne change pas la trajectoire (elle est calculée par le host). | A | architecture host / IG |
