# Mon estimateur en direct à côté de l'EKF2

9 décembre 2026. Le filtre de Kalman à état d'erreur de [drone-nav-estimation](https://github.com/ThomasLabetouille/drone-nav-estimation) (C++, commit `5b16198`), avec trois états de biais GNSS en plus, tourne dans l'hôte sur les trames de capteurs que reçoit PX4. Il n'influe pas sur le vol : PX4 pilote sur l'EKF2. Choix et raisons : [ADR-0007](../adr/0007-onboard-estimator.md). Exigences : SRS rév. C, section 5.

## Ce que fait le code

- `NavEst/src/eskf.cpp` : le filtre de drone-nav-estimation, 23 états. Les 20 premiers sont ceux de la configuration R3 (position, vitesse, attitude, biais gyro et accéléro, dérive du baromètre, vent horizontal, échelle du Pitot, décalage de dérapage). Les 3 derniers sont un biais GNSS de Gauss-Markov par axe, porté depuis le filtre Python de l'étape 4.
- `NavEst/src/nav_runner.cpp` : l'adaptateur. Le GNSS arrive 120 ms après l'instant qu'il décrit ; le filtre tourne donc 124 ms en retard, sur des tampons circulaires de taille fixe, et l'estimation du présent s'obtient en propageant une copie du filtre sur les IMU en mémoire.
- `navest::configFor` règle le filtre sur le modèle de capteurs de SimCore. C'est le cas favorable : le filtre connaît le vrai modèle d'erreur.

## Tests sans PX4 (SimCore seul)

| Exigence | Mesuré |
| --- | --- |
| SIM-NAV-001, biais désactivés = filtre d'origine | 60 s de vol : écarts de 1,2e-13 m en position, 1,4e-15 sur le quaternion, 9,4e-15 sur la covariance |
| SIM-NAV-002, aucune allocation | 15 000 trames, 0 allocation, 0 mesure perdue |
| SIM-NAV-003, horizon retardé | retard apparent −0,1 ms ; 119,8 ms si l'on fusionne à réception |
| SIM-NAV-004, cohérence, 5 graines × 180 s | erreur normalisée RMS 1,04 (nord) et 0,91 (est) ; 9,3 et 7,7 si l'erreur GNSS est traitée comme un bruit blanc |

Le dernier test résume la question : avec le même filtre et les mêmes mesures, traiter l'erreur GNSS comme un bruit blanc, comme le fait l'EKF2, donne une incertitude annoncée 8 à 9 fois trop petite. L'erreur réelle, elle, change peu : 0,54 m RMS avec les états de biais, 0,62 m sans.

Les quatre défauts que ces tests gardent (biais absent du modèle de mesure, bruit de processus du biais, horizon retardé, prédicteur de sortie) sont des mutants de `Tools/mutation_check.py`.

## En boucle fermée avec PX4

Mêmes vols que pour l'EKF2 : quadrirotor graines 2 à 6 et avion graines 2 et 3 en capteurs réalistes, une graine de chaque en `--ideal`, tous à ×2. L'estimateur coûte 12,5 à 16 µs par échantillon IMU, prédicteur de sortie compris, pour un budget de 4 ms ; aucune trame perdue (SIM-NAV-005).

| | erreur horizontale RMS, NavEst | erreur horizontale RMS, EKF2 | erreur normalisée RMS NavEst, nord / est |
| --- | --- | --- | --- |
| quadrirotor, 5 graines mises en commun | 0,58 m | 0,64 m | 0,54 / 1,27 |
| avion, 2 graines mises en commun | 0,47 m | 0,69 m | 0,61 / 1,14 |
| quadrirotor, `--ideal` | 0,004 m | 0,019 m | — |
| avion, `--ideal` | 0,008 m | 0,552 m | 0,91 / 1,18 |

Sur le quadrirotor, SIM-NAV-006 passe : erreur normalisée dans [0,5 ; 1,5] sur les deux axes, erreur au plus 1,25 fois celle de l'EKF2. L'axe nord, à 0,54, est près de la borne : sur ces cinq graines, le filtre annonce un peu plus d'incertitude qu'il n'en a au nord, et un peu moins à l'est. Cinq vols de deux minutes contiennent peu de réalisations indépendantes d'une erreur dont la constante de temps est d'une minute ; la dispersion d'une graine à l'autre (0,22 à 0,71 au nord, 0,52 à 2,1 à l'est) le montre.

![Erreur et incertitude annoncée, quadrirotor, graine 2](../img/nav_onboard_quad_seed2.png)

Sur la graine 2, l'erreur GNSS est forte vers l'ouest au moment où les deux filtres fixent leur origine (plus de 2σ). Les deux estimations partent avec 1,1 m d'erreur à l'est. L'EKF2 annonce 0,15 m d'écart type par axe pendant tout le vol ; NavEst annonce 0,49 m au départ et 0,36 m à la fin. Son incertitude diminue parce que l'IMU lui montre les variations du biais GNSS, et qu'un processus de Gauss-Markov revient vers zéro : en une ou deux constantes de temps, on apprend un peu de sa valeur absolue.

## Ce que ça dit de l'EKF2 sur l'avion

En capteurs `--ideal`, NavEst est à 8 mm de la vérité sur l'avion, l'EKF2 à 0,55 m, sur les mêmes mesures. La vérité et les mesures du simulateur sont donc cohérentes à quelques millimètres ; l'écart de 0,55 m observé jusqu'ici ([navigation_realistic_sensors.md](navigation_realistic_sensors.md)) vient de l'EKF2. Je n'en ai pas cherché la cause.

## Limites

- Le filtre est réglé sur le vrai modèle d'erreur du simulateur. Sur un vrai récepteur, σ et τ seraient à estimer ; l'essai suivant serait de désaccorder volontairement le filtre (τ = 20 s ou 180 s, σ × 2) et de mesurer la cohérence obtenue.
- La comparaison est faite en conditions nominales. Perte de GNSS, saut de GNSS et perturbation magnétique, que drone-nav-estimation traite à l'étape 6, ne sont pas encore injectés en boucle fermée (scénarios de pannes, phase suivante).
