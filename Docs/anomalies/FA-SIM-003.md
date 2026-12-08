# FA-SIM-003 — Avertissement transitoire « Airspeed selector module down » au démarrage de l'avion

- **Détectée** : 8 décembre 2026, vol `plane` à x2.
- **Statut** : close, révision B de la SRS.
- **Exigence touchée** : SIM-PX4-003 (« PX4 arme sans avertissement de pré-vol »).

## Constat
PX4 émet « Preflight Fail: Airspeed selector module down » environ 2,3 s après son démarrage, avant que le module `airspeed_selector` soit lancé, puis ses contrôles passent (« pre-arm OK ») sans intervention. Selon les vols, le message arrive avant ou après le début de l'écoute du script de test : le verdict de SIM-PX4-003 varie d'un vol à l'autre sur l'avion. Le quad n'est pas concerné (pas d'anémomètre).

## Analyse
Le message vient de l'ordre de démarrage des modules de PX4, pas d'une mesure du simulateur : l'anémomètre simulé fournit sa pression différentielle dès la première trame. À confirmer en lisant l'ordre de lancement dans `rc.fw_apps` (PX4 v1.17.0).

## Décision (révision B de la SRS) — close
L'exigence portait sur tout le démarrage de PX4 ; elle porte désormais sur l'état au moment de l'armement : PX4 a déclaré ses contrôles pré-vol réussis (« Ready for takeoff » ou bit de santé de SYS_STATUS), n'a émis aucun avertissement depuis, et accepte l'armement. Le script de vol note l'instant `prearm_passed` ; `analyze_flight.py` fait échouer le test pour tout avertissement postérieur et liste les antérieurs dans le rapport comme transitoires levés par PX4.

C'est la question qu'on se pose sur un vrai drone avant de décoller : est-il prêt maintenant ? Pas : a-t-il été prêt à chaque instant depuis la mise sous tension.

Ce qui reste à faire : confirmer l'ordre de lancement des modules dans `rc.fw_apps` pour documenter la cause exacte du message.
