# FA-SIM-001 — Spirale instable plus rapide que l'exigence SIM-FW-005

- **État** : close le 10 décembre 2026, exigence reformulée (SRS rév. G).

- **Détectée** : 8 décembre 2026, premier calcul de l'analyse modale (`test_flight_analysis.cpp`).
- **Exigence** : SIM-FW-005 (SRS rév. A) — si la spirale est instable, sa constante de temps doit dépasser 20 s.
- **Constat** : à Va = 25 m/s en palier, valeur propre spirale +0,0892 s⁻¹, soit une constante de temps de 11,2 s (doublement en 7,8 s).

## Analyse

Ce n'est pas un défaut de code. Le critère classique de stabilité spirale, issu de l'approximation du mode, est

  Clβ · Cnr − Cnβ · Clr > 0.

Avec le jeu de coefficients de référence (BYU, `aerosonde_parameters.py`) :
(−0,13)(−0,095) − (0,073)(0,25) = 0,01235 − 0,01825 = **−0,0059**. Le critère est négatif : ce sont les coefficients eux-mêmes qui donnent une spirale instable, en particulier le fort Clr = 0,25. Le test vérifie maintenant ce critère explicitement, pour que la cause reste attachée au symptôme.

Les autres modes sont conformes : oscillation d'incidence à 1 % de son approximation, phugoïde à 10 %, roulis à 0,8 %.

## Conséquences

- En vol, PX4 boucle le roulis : une spirale instable de 11 s est rattrapée sans difficulté par le régulateur. Aucun impact attendu sur les vols de la phase 3.
- L'exigence SIM-FW-005 avait été écrite sans connaître la valeur du jeu de référence. Elle est maintenue telle quelle en révision A, et le test est marqué « échec attendu » (`doctest::should_fail`), de sorte qu'une modification du modèle qui le ferait passer sans explication serait remarquée.

## Décision proposée pour la révision B de la SRS

Remplacer « constante de temps > 20 s » par « constante de temps conforme au critère Clβ·Cnr − Cnβ·Clr du jeu de coefficients, à ±10 % ». C'est une vérification de cohérence du modèle, pas une exigence de qualité de vol : un avion réel instable en spirale est courant. Décision à prendre par Thomas.

## Décision (10 décembre 2026)

Thomas a retenu la reformulation. SIM-FW-005 (rév. G) demande maintenant que la valeur propre de la spirale du modèle linéaire complet soit à ±10 % de l'approximation classique λ ≈ −(g/V)·(Lβ·Nr − Lr·Nβ)/(Lβ·Np − Lp·Nβ) (Etkin et Reid, dérivées dimensionnelles en axes avion, produit d'inertie négligé), avec le signe que donne le critère. Le test n'est plus marqué « échec attendu ».

Résultat : 0,0892 s⁻¹ pour le modèle, 0,0819 s⁻¹ pour l'approximation, soit 8,9 % d'écart. La marge sous la tolérance est faible (1,1 point) : l'approximation néglige Jxz et le couplage avec le roulis hollandais. Un nouveau mutant de `mutation_check.py` (moment de roulis dû au lacet divisé par deux) rend la spirale stable et fait échouer le test.
