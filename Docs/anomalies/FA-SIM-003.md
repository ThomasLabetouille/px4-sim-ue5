# FA-SIM-003 — Avertissement transitoire « Airspeed selector module down » au démarrage de l'avion

- **Détectée** : 8 décembre 2026, vol `plane` à x2.
- **Exigence touchée** : SIM-PX4-003 (« PX4 arme sans avertissement de pré-vol »).

## Constat
PX4 émet « Preflight Fail: Airspeed selector module down » environ 2,3 s après son démarrage, avant que le module `airspeed_selector` soit lancé, puis ses contrôles passent (« pre-arm OK ») sans intervention. Selon les vols, le message arrive avant ou après le début de l'écoute du script de test : le verdict de SIM-PX4-003 varie d'un vol à l'autre sur l'avion. Le quad n'est pas concerné (pas d'anémomètre).

## Analyse
Le message vient de l'ordre de démarrage des modules de PX4, pas d'une mesure du simulateur : l'anémomètre simulé fournit sa pression différentielle dès la première trame. À confirmer en lisant l'ordre de lancement dans `rc.fw_apps` (PX4 v1.17.0).

## Décision proposée (révision B de la SRS)
Préciser SIM-PX4-003 : « aucun contrôle pré-vol en échec au moment de la demande d'armement, et aucun avertissement mettant en cause un capteur simulé ». Les messages transitoires de démarrage seraient listés dans le rapport, sans faire échouer le test. Tant que la révision B n'est pas écrite, SIM-PX4-003 reste en échec intermittent pour l'avion. Décision à prendre par Thomas.
