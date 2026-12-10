# Journal de vérification

Ce que les contrôles ont trouvé, dans l'ordre. Chaque entrée dit ce qui était faux, comment on l'a vu, et ce qui empêche que ça revienne.

## 2026-12-08 — Tests qui ne pouvaient pas échouer : `doctest::Approx` sur de petites valeurs

`doctest::Approx(b).epsilon(e)` compare à `e * (1 + max(|a|, |b|))` : l'échelle par défaut vaut 1. Pour une densité de bruit de 0,004, une « tolérance de 10 % » acceptait en réalité 0,1 d'écart absolu. Le test d'Allan passait avec une valeur fausse de 36 %. Le même défaut desserrait la phugoïde (tolérance réelle de 0,31 rad/s au lieu de 0,11).

Vu parce qu'un chiffre affiché ne collait pas avec un test vert. Correction : plus aucun `Approx` dans les tests, des tolérances relatives ou absolues explicites (`SimCore/tests/test_util.hpp`).

## 2026-12-08 — Hypothèse fausse dans l'analyse d'Allan

Le test lisait la densité de bruit blanc à τ = 1 s en supposant la marche aléatoire du biais négligeable. Pour l'accéléromètre (K = 0,006 m/s³/√Hz), K²τ/3 = 1,2e-5 contre N²/τ = 1,6e-5 : pas négligeable. Correction : ajustement par moindres carrés de N et K ensemble, sur τ de 0,04 à 60 s. Résultat : N à 1 et 1,4 % près, K à moins de 10 %.

## 2026-12-08 — Mutant survivant : axe « bas » de la rotation ECEF → NED

`Tools/mutation_check.py` inverse l'axe bas de la rotation : aucun test ne le voyait, parce que les tests aller-retour utilisent la même rotation dans les deux sens. Ajout d'un test du sens physique de chaque axe (descendre de 100 m baisse l'altitude de 100 m, aller vers l'est augmente la longitude). 8 mutants sur 8 sont maintenant détectés.

## 2026-12-08 — Hypothèse fausse dans un test : symétrie de l'Iris

Le test de lacet exigeait un roulis nul. Or l'Iris a des bras de 0,22 m à l'avant et de 0,20 m à l'arrière : une commande différentielle en diagonale crée un moment de roulis réel de −0,02·(1,05² − 0,95²)·T. Le test vérifie maintenant ce moment calculé.

## 2026-12-08 — Spirale instable (FA-SIM-001)

Voir `Docs/anomalies/FA-SIM-001.md`. Propriété du jeu de coefficients de référence, pas un défaut de code.

## 2026-12-08 — Erreur GNSS de Gauss-Markov démarrée à zéro

Le processus de Gauss-Markov du GNSS partait de zéro à chaque initialisation : pendant les premières minutes, l'erreur était plus faible que σ, précisément quand PX4 fixe son origine et son point de départ. Elle part maintenant de sa loi stationnaire (SIM-SENS-006, vérifié sur 2000 graines).

## 2026-12-08 — Colonne `gnss` du journal toujours à 1

`truth.csv` écrivait `1` en dur dans la colonne `gnss` au lieu de l'état réel du récepteur : une coupure GNSS commandée par le poste instructeur n'y apparaissait pas. Corrigé en même temps que l'ajout des colonnes `gnss_err_*`.

## 2026-12-08 — Méthode de l'analyse de navigation contrôlée sur un vol idéal

Avant les vols réalistes, `analyze_navigation.py` a été lancé sur un vol `--ideal` : erreur de navigation de 5 mm RMS, décalage d'horloge PX4/host de 2 ms. Ces deux valeurs valident la conversion du repère local de l'EKF2 vers le repère vrai et la convention de temps.

## 2026-12-08 — Latence GNSS non déclarée à PX4 (FA-SIM-004)

Voir `Docs/anomalies/FA-SIM-004.md`. Trouvée sur le premier vol réaliste de l'avion ; les vols `--ideal` précédents avaient le même défaut, masqué par leurs tolérances.

## 2026-12-09 — Avion d'essai au sol en boucle ouverte

Premier lancement de SIM-NAV-003 : vitesse moyenne 8,4 m/s au lieu de 25 et altitude minimale nulle. L'Aerosonde partie au trim, sans autopilote, avait fini au sol (spirale instable, FA-SIM-001). Le test vole maintenant avec un stabilisateur d'essai (roulis nul, altitude constante) qui lit la vérité ; l'estimateur ne la voit jamais. Le test vérifie la vitesse et l'altitude minimale.

## 2026-12-09 — Critère de retard de SIM-PX4-012 : mesurer sa précision

Le vol de mise au point du quadrirotor (graine 1) a donné +20 ms pour une limite de 20 ms. À 5 m/s, 20 ms ne font que 0,1 m, sous le résidu de trajectoire de l'EKF2 (0,16 m).

Premier correctif : ne juger le critère que si « résidu / vitesse » vaut au plus 10 ms. Faux : sur l'avion, 0,6 m de résidu à 25 m/s donnent 23 ms, et le critère n'était plus jugé du tout, y compris sur les journaux de FA-SIM-004 qu'il devait attraper. Le résidu de l'avion est un écart lent de l'EKF2, pas un bruit qui brouille le retard.

Correctif retenu : le retard est recherché séparément sur quatre tronçons successifs du vol ; leur dispersion donne l'erreur type de la mesure, et le critère n'est jugé que si elle vaut au plus 10 ms. Rejoué sur les journaux existants : les vols d'avant FA-SIM-004 échouent (+115 ms, erreur type 2 à 3 ms ; +105 ms sur le quadrirotor, erreur type 7 ms), les vols d'après passent (0 ms sur les avions, −5 à 0 ms sur le quadrirotor, erreur type 3 à 9 ms).

## 2026-12-09 — Estimation comparée à la vérité d'un autre instant

Premier vol de l'avion avec NavEst : 0,10 m d'erreur RMS en capteurs `--ideal`, pour un GNSS à 1 cm près. L'estimation date du dernier échantillon IMU, la vérité de la ligne du journal, jusqu'à 4 ms plus tard. Le journal porte maintenant `nav_t`, et l'analyse interpole la vérité à cet instant.

## 2026-12-09 — Identification de l'avion A : ce que les journaux ne permettent pas

Première tentative : toutes les dérivées par erreur d'équation sur tout le vol A1. Résultat : R² de 0,10 en tangage et 0,31 en roulis, C_ℓ_p et C_m_q positifs, retard optimal des commandes de 260 ms. Les commandes sont des instantanés à 10 Hz d'une boucle à 250 Hz, et l'essentiel du vol est en boucle fermée : les régresseurs sont corrélés aux sorties. Méthode abandonnée au profit d'une identification restreinte à ce que les données soutiennent (segments quasi stationnaires, bilan d'énergie, erreur de sortie sur le vol manuel).

## 2026-12-09 — Autopilote monté de travers

Dérapage apparent de −8 à −12° en palier sur les deux vols : l'autopilote est tourné d'environ 9° en lacet par rapport à l'avion. Tant que ce n'était pas corrigé, la portance identifiée sur l'incidence « assiette − pente » mélangeait virages et paliers (en virage, ce calage fait monter l'assiette de β·sin φ, environ 2,6°). Le calage est maintenant identifié sur le vol d'identification et appliqué tel quel au vol de validation.

## 2026-12-09 — Pilote automatique de test des virages

Premier essai de QTG-03 sur A1 : taux de virage de signe opposé. La boucle de dérapage du pilote automatique de test (gouverne de direction) avait le mauvais signe, et l'avion simulé virait à plat. Corrigé ; la boucle tient maintenant le dérapage mesuré dans le virage du vol.

## 2026-12-09 — Mini-QTG non concluant (FA-SIM-005)

Voir `Docs/qtg/README.md`. Tolérances commitées avant la comparaison (commit `8c1527e`) ; le modèle et le rapport d'identification régénérés par la campagne sont identiques à ceux de ce commit.

## 2026-12-09 — Drapeau de convergence de la montée plein gaz

Le test de fumée de `simcore_qtg` en CI a montré une montée plein gaz déclarée « non convergée » alors que son résultat était juste : la bisection marquait l'échec dès qu'un essai trop raide ne convergeait pas, ce qui est attendu. La convergence est maintenant celle du trim final. La campagne relancée donne les mêmes verdicts (QTG-02 échouait sur l'écart, pas sur ce drapeau).

## 2026-12-09 — Scénarios : deux attendus faux

S02 et S08 échouent (voir `notes/fault_scenarios.md`). S02 : j'attendais de PX4 un message de perte du GNSS sur l'avion, il n'en émet pas et poursuit sa mission à l'estime. S08 : le plancher d'altitude mesurait l'erreur verticale du GNSS, pas la perturbation magnétique. Critères conservés et écarts consignés ; correction de S08 par vol jumeau à faire.

## 2026-12-09 — Test d'actionneur en panne

Premier lancement de SIM-FLT-002 : gaz résiduel de 2,9e-6 au lieu de < 1e-6 après 0,5 s. Le servo a une constante de temps de 40 ms ; partant du gaz de trim (0,77), il reste 0,77·e^(−12,5). Seuil du test corrigé à 1e-4, sans changement du code testé.

## 2026-12-09 — `run_flight_test.sh` sortait toujours en succès

En préparant la CI en boucle fermée : le script finissait par un `echo`, donc avec le code 0, quel que soit le verdict de `analyze_flight.py`. Le premier `closed_loop.yml`, jamais lancé, aurait été vert avec des critères en échec. Le script sort maintenant en erreur si le vol scripté ou un critère échoue (sauf en mode scénario, où c'est `run_scenarios.sh` qui juge, et qui sort lui aussi en erreur si un scénario échoue). Vérifié dans les deux sens : S08, échec connu, donne 1 ; un vol quad passé, dont j'abaisse l'altitude vraie d'un mètre dans une copie du journal, échoue sur SIM-PX4-004 (`Tools/check_flight_gate.py`, lancé à chaque passage de la CI).

## 2026-12-09 — PX4 en CI : `--shallow-submodules`

Premier essai de compilation de PX4 avec `git clone --recursive --shallow-submodules` : échec, `src/drivers/gps/devices doesn't contain commit 0b96958`. Un sous-module cloné en profondeur 1 n'a que la pointe de sa branche, et PX4 épingle un autre commit. Le clone se fait maintenant sans sous-modules ; le build de PX4 initialise lui-même ceux dont la cible SITL a besoin.

## 2026-12-10 — Sortie DIS : premier vol en échec sur la période

Exigences SIM-DIS-001 et 002 commitées avant le code (SRS rév. F). Les tests unitaires ont passé au premier lancement ; quatre mutants (signe de θ, orientation rapportée au NED, ordre des octets, horodatage non décalé) montrent qu'ils savent échouer. Le premier vol a échoué sur SIM-DIS-002 : un intervalle de 49 ms au lieu de 50. L'hôte envoyait son premier PDU à t = 1 ms, puis se calait sur la grille des 50 ms. Corrigé dans l'hôte (premier PDU à 50 ms) ; la tolérance de 2 µs n'a pas bougé. Le critère de position sait aussi échouer : 2 cm ajoutés à X dans une copie des PDU donnent 20,1 mm et FAIL.

`mutation_check.py` ne vérifiait pas que les tests passaient sur le code non muté : un test déjà en échec aurait « tué » tous les mutants de son module. Le script le vérifie maintenant avant de commencer.

## 2026-12-10 — SIM-FW-005 reformulée (FA-SIM-001 close)

Décision de Thomas : reformuler. Le nouveau test compare la valeur propre spirale à l'approximation d'Etkin et Reid sur les mêmes coefficients, à ±10 % (tolérance de la fiche du 8 décembre). J'ai fait le calcul à la main en écrivant la révision G, avant le test : environ 0,082 s⁻¹ contre 0,0892, donc 8 à 9 % d'écart. La marge est mince ; je l'ai gardée telle qu'écrite dans la fiche plutôt que de l'élargir. Mutant ajouté : moment de roulis dû au lacet divisé par deux, la spirale devient stable (−0,022 s⁻¹) et le test échoue.

## 2026-12-10 — FA-SIM-002 : cause confirmée, déjà corrigée chez PX4

Reproduit d'abord avec PX4 d'origine, armé après 5 s : FAIL, référence TECS à 12 m pour une altitude de 150 m, consigne à −5 m/s, avion au sol à t = 37 s. Puis PX4 recompilé avec un correctif de 10 lignes : PASS sur le même vol. Je n'avais pas regardé `main` avant d'écrire le correctif : PX4 avait corrigé la même chose une semaine plus tôt (#29078). Le brouillon d'issue est devenu une demande de report dans la branche 1.18.

Au passage, `run_flight_test.sh` transmet maintenant `FLIGHT_ARGS` au script de vol.

## 2026-12-10 — S08 contre un vol jumeau

SRS rév. H écrite avant le premier vol jumeau, seuils inchangés (3 m, 2 m) ; elle n'a été commitée qu'ensuite, dans un commit à part juste avant le code. Premier passage : PASS, 0,16 m d'écart d'altitude et 2,01 m d'écart horizontal ; les deux vols descendent à 2,5 m, ce qui confirme que l'ancien échec venait du GNSS. Le critère sait échouer : une copie du vol abaissée de 2,5 m après la panne donne 2,66 m et FAIL.
