# ADR-0008 — Le mini-QTG compare un modèle identifié sur un vol à un autre vol du même avion

- Statut : accepté, 9 décembre 2026

## Contexte
Un QTG compare le simulateur à des données de référence de l'avion simulé. L'Aerosonde du simulateur n'a pas de vols publics ; les vols réels disponibles (ceux que drone-nav-estimation rejoue) sont ceux d'un petit avion inconnu, l'« avion A » : ni masse, ni inerties, ni géométrie, ni données constructeur.

## Décision
1. Créer un second avion dans SimCore, `avion_a.json`, identifié sur un vol (A1), et le valider sur l'autre (A2). C'est la démarche d'un paquet de données de simulation construit à partir d'essais en vol, quand le constructeur ne fournit rien.
2. Supposer masse, inerties et géométrie, et n'identifier que les rapports. Écrire les hypothèses dans le fichier du véhicule.
3. N'identifier que ce que les journaux soutiennent (ADR-ci et `Docs/qtg/identification.md`) et prendre le reste de l'Aerosonde, en le marquant comme tel. Une première identification de toutes les dérivées par erreur d'équation a donné des signes contraires à la physique (C_ℓ_p > 0, C_m_q > 0) : elle a été abandonnée plutôt que publiée.
4. Figer règles, tolérances et mutants dans la SRS et les commiter **avant** la première comparaison à A2.
5. Ajouter à SimCore un modèle de poussée identifiable (`thrust_map`), le modèle moteur-hélice de l'Aerosonde ayant trop de paramètres inconnus.

## Conséquences
- Le QTG n'est pas concluant (FA-SIM-005), et c'est consigné sans relâcher les tolérances.
- La chaîne reste utilisable telle quelle sur de meilleures données (liste dans `Docs/qtg/README.md`).
- L'Aerosonde reste validé contre sa référence publiée (QTG-05 : modes propres, section 2 de la SRS).
