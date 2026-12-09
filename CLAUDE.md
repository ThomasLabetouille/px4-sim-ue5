# px4-sim-ue5 — consignes pour Claude

Simulateur de drone (quadrirotor et avion) en C++20 : dynamique et capteurs (SimCore), pont lockstep vers PX4 v1.17.0 SITL (PX4Link), estimateur embarqué (NavEst), mini-QTG contre des vols réels, scénarios de pannes, affichage dans Unreal Engine 5.8. Dépôt public : https://github.com/ThomasLabetouille/px4-sim-ue5.

Thomas fait ce projet deux fois : une première passe complète avec Claude, puis une seconde, seul, étape par étape, en s'appuyant sur `Docs/GUIDE_DEUXIEME_PASSE.md`. Tout ajout doit donc aussi alimenter ce guide.

## À lire en début de session

1. `Docs/STATUS.md` : verdict de chaque exigence, ce qui passe et ce qui échoue.
2. `README.md`, section « Pas encore fait » : la liste du travail restant.
3. `Docs/GUIDE_DEUXIEME_PASSE.md` : une étape par lot de travail livré.
4. `Docs/notes/verification_log.md` : les erreurs déjà commises en vérifiant.

## Skills à utiliser

- **readme-voix-authentique** pour toute écriture de doc : README, guide, notes, ADR, rapports d'anomalie. Première personne, pas de pitch, les échecs dits platement.
- **routage-modeles** pour le travail lui-même : attendre une CI ou une campagne de vols → sous-agent Haiku ; exécuter un plan déjà écrit (relancer des vols, reporter des résultats connus dans STATUS et le guide) → sous-agent Sonnet ; concevoir, écrire du code, choisir un critère → Opus. Pas de `sleep` ni de surveillance en boucle dans la conversation principale.
- **protocole-verification-ue5-agent** dès que le travail touche à Unreal (`Unreal/PX4SimUE`), avant de dire qu'une chose marche.

## Règles de vérification du projet

- Une exigence a un identifiant dans `Docs/SRS.md`, une tolérance fixée **avant** la mesure, et une ligne dans `Docs/STATUS.md` avec sa preuve.
- Un échec se garde : rapport `Docs/anomalies/FA-SIM-xxx.md` ou explication dans une note, jamais un seuil élargi après coup sans le consigner dans `verification_log.md`.
- Tout nouveau test doit pouvoir échouer : le vérifier avec `Tools/mutation_check.py` ou un mutant manuel.
- Un succès se prouve par la sortie du test ou du vol (rapport dans `logs/`), pas par une relecture du code.

## Environnement

- Compilation et vols sous Linux/WSL2 : `bash Tools/build_linux.sh` (build dans `~/px4sim-build`), PX4 compilé dans `~/PX4-Autopilot`. Commandes de vol et de campagne : section « Lancer » du README.
- `logs/` et `.scratch/` sont ignorés par git ; les rapports qui comptent sont recopiés dans `Docs/`.
- Commit et push depuis PowerShell dans `D:\Travail\ProjectUnreal\px4-sim-ue5` (git y est configuré avec `http.sslBackend=schannel`). Ne pas faire `git commit` depuis le shell Linux du bureau Cowork : il ne peut pas supprimer ses fichiers `.lock` et bloque les commandes git suivantes.
- La CI (`.github/workflows/ci.yml`) compile, lance les tests unitaires, le test de fumée du QTG et la vérification par mutants. Vérifier qu'elle passe après chaque push.
