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
