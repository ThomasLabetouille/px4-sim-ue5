# ADR-0005 — « Capteurs idéaux » ne veut pas dire « sans bruit »

- Statut : accepté, 8 décembre 2026

## Contexte
Pour mettre en route le pont, le plan demandait des capteurs idéaux. Avec un bruit exactement nul, PX4 v1.17.0 refuse d'armer : « MAG #0 failed: STALE! ». Des échantillons successifs identiques au bit près sont pris pour un capteur bloqué.

## Décision
Le mode `--ideal` garde 10 % du bruit blanc et supprime toutes les erreurs corrélées (biais en marche aléatoire, erreur de Gauss-Markov du GNSS, dérive du baromètre). Les exigences du pont (SIM-PX4-004 et 005) se vérifient dans ce mode.

## Conséquences
Avec les capteurs réalistes, le stationnaire dérive de ±1 m : PX4 suit l'erreur corrélée du GNSS (σ = 1 m vertical, τ = 60 s), comme le ferait un vrai drone. C'est l'objet de la phase 4, pas un défaut du pont.
