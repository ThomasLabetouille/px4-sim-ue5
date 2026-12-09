# FA-SIM-005 — Validation sim/réel non concluante sur les vols de l'avion A

- **Détectée** : 9 décembre 2026, première exécution du mini-QTG (SRS rév. D, section 6).
- **Statut** : ouverte. Pas de correction possible sans nouvelles données.
- **Exigences touchées** : QTG-01 (2 vitesses sur 3), QTG-02, QTG-03 en échec sur le vol de validation A2 ; QTG-04 passe mais n'est pas un test valide.

## Constat
Résultats et analyse détaillés : [`Docs/qtg/README.md`](../qtg/README.md). Le modèle identifié sur le vol A1 ne reproduit pas le vol A2 aux tolérances du plan. Le même modèle identifié sur A2 ne reproduit pas non plus A2 au trim.

## Causes établies
1. Les paramètres identifiés sur les deux vols diffèrent de 22 à 24 % (poussée par commande de gaz, C_L_0, C_D_p, efficacité des ailerons). Les deux vols n'ont ni tension de batterie, ni masse, ni centrage enregistrés : ces écarts ne peuvent être ni attribués ni corrigés.
2. La dispersion de la référence elle-même dépasse la tolérance de QTG-01 (0,18 de gaz entre deux paliers distants de 0,6 m/s).
3. Le modèle de poussée identifiable sur ces journaux (T = ρ t2 δ²) ne représente pas la courbe gaz-vitesse de A2.
4. Le critère de QTG-04 n'est pas sensible au gain (les deux mutants passent).

## Causes possibles, non établies
- Vitesse air surestimée d'environ 5 % (cinématique des virages). Elle n'explique qu'une partie de l'écart de QTG-03.
- Commandes journalisées à 10 Hz.

## Décision
Les tolérances ne sont pas relâchées et le QTG n'est pas déclaré réussi. La chaîne d'identification et de validation est conservée telle quelle. `Docs/qtg/README.md` liste les données qui permettraient de conclure. Pour QTG-04, une révision ultérieure de la SRS ajoutera un critère de gain, validé d'abord par ses mutants sur un nouveau jeu de données.
