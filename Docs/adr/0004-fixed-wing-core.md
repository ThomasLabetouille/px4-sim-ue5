# ADR-0004 — La voilure fixe au cœur, le quadrirotor pour la mise en route

- Statut : accepté, 8 décembre 2026

## Contexte
L'estimateur de drone-nav-estimation et les trois vols réels sont en voilure fixe (Pitot, vent, dérapage).

## Décision
Modèle d'avion de Beard & McLain (2012, chap. 4) avec les coefficients Aerosonde de BYU (`Config/vehicles/aerosonde.json`, source dans le fichier). Le quadrirotor (paramètres de l'Iris de PX4) sert à mettre en route le pont, parce qu'il vole avec un airframe PX4 standard (`10016_none_iris`, inclus par `22001_px4simue5_iris` qui ajoute la latence GNSS, voir FA-SIM-004).

## Conséquences
- Le trim, la linéarisation et les modes propres sont calculés et vérifiés (QTG-05, `test_flight_analysis.cpp`).
- Le jeu de coefficients donne une spirale instable de constante de temps 11 s (FA-SIM-001) : propriété des données, documentée.
- Un airframe PX4 dédié (`Config/px4/airframes/22050_px4simue5_aerosonde`) fixe la correspondance des sorties et les vitesses issues du trim.
