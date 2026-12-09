# ADR-0007 — L'estimateur de drone-nav-estimation tourne à côté de l'EKF2

- Statut : accepté, 9 décembre 2026

## Contexte
Le simulateur sait voler avec PX4, mais la seule estimation de navigation à comparer à la vérité était l'EKF2. J'ai déjà un filtre de Kalman à état d'erreur, écrit et validé dans [drone-nav-estimation](https://github.com/ThomasLabetouille/drone-nav-estimation), rejoué sur de vrais vols PX4 puis porté en C++ (Eigen, tailles fixes, sans allocation), et qualifié en `v1.0` dans un dépôt à part. Il reste à le faire tourner en direct, sur les mesures que reçoit l'autopilote.

## Décisions
1. **Copie du code C++, pas de sous-module.** Les fichiers `cpp/` de drone-nav-estimation au commit `5b16198` sont copiés dans `NavEst/`, avec la provenance en tête de fichier. Un sous-module obligerait à publier les modifications dans le dépôt qualifié ; la copie laisse `v1.0` intacte. Le filtre d'origine, au seul espace de noms près, sert de référence dans les tests (`NavEst/tests/reference/`), et SIM-NAV-001 vérifie que la copie modifiée calcule la même chose quand les ajouts sont désactivés.
2. **Trois états de biais GNSS (Gauss-Markov).** La configuration portée en C++ (R3) n'avait pas les états de biais GNSS de l'étape 4 en Python. Je les ajoute, désactivables (`gnss_bias_tau <= 0`). Ils ne rendent pas la position plus juste, puisque rien d'autre que le GNSS ne donne la position absolue ; ils rendent l'incertitude annoncée honnête, ce que l'EKF2 n'est pas (voir `notes/navigation_realistic_sensors.md`).
3. **Horizon retardé et prédicteur de sortie dans un adaptateur (`NavRunner`).** Le filtre de drone-nav-estimation reçoit ses mesures dans l'ordre et à l'instant où elles sont valides ; en direct, le GNSS arrive 120 ms trop tard. L'adaptateur garde le filtre 124 ms en retard et ramène l'estimation au présent par une copie propagée sur les IMU en mémoire, comme l'EKF2. Le filtre lui-même n'est pas modifié pour ça.
4. **Le filtre est réglé sur le modèle de capteurs de SimCore** (`navest::configFor`) : densités de bruit, erreur GNSS de Gauss-Markov. C'est le cas favorable, modèle du filtre égal au modèle du monde. Un vrai récepteur ne donne pas ces paramètres ; l'étape suivante serait de désaccorder volontairement le filtre et de mesurer ce que ça coûte.
5. **Aucune influence sur le vol.** PX4 pilote toujours sur l'EKF2. L'estimateur embarqué est en écoute : on compare, on ne commande pas.

## Conséquences
- Eigen 3.3+ devient une dépendance de compilation (paquet `libeigen3-dev`) ; `-DPX4SIM_BUILD_NAVEST=OFF` permet de s'en passer.
- La CI exécute les tests de NavEst et le test d'allocation.
- Le journal `truth.csv` gagne les colonnes `nav_*` (position dans le repère vrai, écarts types, biais GNSS estimé).
