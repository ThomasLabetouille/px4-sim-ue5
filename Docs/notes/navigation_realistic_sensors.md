# Vol avec capteurs réalistes : ce que fait l'EKF2 de l'erreur GNSS

8 décembre 2026, PX4 v1.17.0, quadrirotor iris (airframe `22001`), stationnaire de 60 s à 5 m puis mission, ×2, après correction de [FA-SIM-004](../anomalies/FA-SIM-004.md). Graine 1 : mise au point de l'analyse. Graines 2 à 6 : vérification (SIM-PX4-011). Chiffres bruts : [montecarlo_quad_realistic.md](montecarlo_quad_realistic.md).

## Méthode

`Tools/analyze_navigation.py` lit le ULog de PX4 et le journal de vérité du host. Trois erreurs, sur les horodatages de l'EKF2 :

- erreur de suivi = estimation EKF2 − consigne : ce dont la commande est responsable ;
- erreur de navigation = estimation EKF2 − vérité : ce dont l'estimateur est responsable ;
- erreur injectée = erreur de Gauss-Markov que le simulateur a ajoutée au GNSS, écrite dans `truth.csv`.

Le repère local de l'EKF2 a pour origine un point GNSS (`ref_lat`, `ref_lon`), lui-même entaché d'erreur. Avant toute comparaison, l'estimation est ramenée dans le repère NED vrai par cette origine. Contrôle de la méthode : en capteurs `--ideal`, l'erreur de navigation tombe à 5 mm RMS.

Contrôle de la convention de temps : la vitesse verticale du topic `vehicle_local_position_groundtruth` de PX4 (alimenté par HIL_STATE_QUATERNION) est recalée sur celle du journal du host par intercorrélation. Le décalage mesuré est de 0 à 2 ms sur tous les vols, pour une période d'envoi de 20 ms : la règle « temps ULog = temps simulé + 1 s » tient.

## Résultats (graines 2 à 6)

| | min | max |
| --- | --- | --- |
| erreur de suivi horizontale max | 0,115 m | 0,147 m |
| erreur de suivi verticale max | 0,118 m | 0,216 m |
| écart vrai à la consigne, horizontal max | 0,64 m | 1,45 m |
| erreur de navigation horizontale RMS | 0,381 m | 1,046 m |
| erreur GNSS injectée horizontale RMS | 0,407 m | 1,014 m |
| résidu horizontal (navigation − injectée) RMS | 0,140 m | 0,176 m |
| retard de l'erreur de navigation sur l'erreur injectée | 1,45 s | 2,05 s |
| atterrissage, distance vraie au départ | 0,29 m | 1,12 m |

![Stationnaire, graine 2](../img/nav_hover_realistic_seed2.png)

La commande fait son travail aussi bien qu'avec des capteurs idéaux : l'estimation reste à moins de 0,22 m de la consigne. Le véhicule, lui, s'écarte de la consigne de 0,6 à 1,5 m, parce que l'EKF2 suit l'erreur GNSS : sans autre référence de position absolue, il ne peut pas la distinguer d'un vrai déplacement. Le résidu (0,14 à 0,18 m) est surtout le retard de filtrage, 1,45 à 2,05 s.

Sur la verticale, PX4 v1.17.0 prend le GNSS comme référence de hauteur par défaut (`EKF2_HGT_REF` = 1, `module.yaml` de l'EKF2) et estime un biais du baromètre. L'erreur verticale suit donc aussi l'erreur GNSS, mais à travers ce biais : corrélation de 0,33 à 0,93 selon la graine, résidu de 0,40 à 1,33 m. Aucune exigence ne porte dessus.

## L'EKF2 se croit plus précis qu'il ne l'est

`eph`, l'écart type de position horizontale annoncé par l'EKF2, vaut `sqrt(trace(P_pos))` (`Ekf::get_ekf_lpos_accuracy`, `ekf_helper.cpp`). Pour une erreur gaussienne circulaire, 63 % des échantillons devraient tomber dans `eph` et 98 % dans `2·eph`.

Mesuré : `eph` ≈ 0,215 m sur les cinq vols, alors que l'erreur réelle vaut 0,38 à 1,05 m RMS. Entre 0 et 14 % des échantillons tombent dans `eph`, entre 9 et 70 % dans `2·eph`.

C'est le comportement attendu d'un filtre de Kalman qui modélise le bruit de mesure comme blanc alors qu'il est corrélé : à 10 Hz, sa covariance décroît comme si les erreurs se moyennaient, et une erreur qui dure une minute ne se moyenne pas. Parades classiques : augmenter l'état d'un biais GNSS de Gauss-Markov, ou gonfler le bruit de mesure pour tenir compte de la corrélation. La première est essayée sur l'estimateur embarqué : [onboard_estimator.md](onboard_estimator.md).

Limite de cette conclusion : le modèle d'erreur GNSS (σ = 0,5 m, τ = 60 s) est une hypothèse raisonnable pour un récepteur mono-fréquence sans correction, pas un modèle identifié sur un récepteur réel. L'ampleur de l'écart dépend de ces deux paramètres ; son existence, non.

## Avion (SIM-PX4-010)

Graines 2 et 3, mission complète à ×2 : waypoints approchés à 3,4 et 3,7 m, cercle d'attente centré à 6,5 et 7,1 m du départ ([montecarlo_plane_realistic.md](montecarlo_plane_realistic.md)).

Le premier vol de l'avion avec capteurs réalistes a mis au jour [FA-SIM-004](../anomalies/FA-SIM-004.md) : l'erreur de navigation valait 3 m RMS parce que PX4 attendait une latence GNSS de 10 ms au lieu de 120. Après correction, elle vaut 0,54 et 0,84 m RMS.

Reste un résidu de 0,5 à 0,6 m RMS que l'erreur GNSS injectée n'explique pas, présent aussi en capteurs `--ideal` (0,55 m). L'estimateur embarqué, sur les mêmes mesures et le même vol `--ideal`, est à 8 mm de la vérité ([onboard_estimator.md](onboard_estimator.md)) : la vérité et les mesures du simulateur sont donc cohérentes entre elles, et ce résidu vient de l'EKF2. Sa cause dans l'EKF2 n'est pas analysée.
