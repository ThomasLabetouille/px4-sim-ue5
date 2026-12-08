# FA-SIM-004 — L'estimation de PX4 retarde de 115 ms : latence GNSS non déclarée à l'EKF2

- **Détectée** : 8 décembre 2026, premier vol de l'avion avec capteurs réalistes.
- **Statut** : corrigée (airframes `22001` et `22050`), vérification par SIM-PX4-012.
- **Exigences touchées** : aucune exigence existante n'échouait. SIM-PX4-012 a été ajoutée pour que ce défaut ne puisse plus passer.

## Constat
En mission, l'erreur de navigation horizontale de l'avion valait 3 m RMS, alors que l'erreur GNSS injectée n'en expliquait que 0,3 à 0,7 m. Le résidu était presque entièrement le long de la trajectoire.

En cherchant le décalage temporel qui superpose le mieux la position EKF2 (corrigée de l'erreur injectée) et la position vraie : 115 ms, pour l'avion à 25 m/s comme pour le quadrirotor en mission, et en capteurs `--ideal` comme réalistes. L'estimation de PX4 décrivait donc la position du véhicule 115 ms plus tôt. À 25 m/s, cela fait 2,9 m.

Les vols `--ideal` précédents passaient leurs exigences : leurs tolérances (2 m pour les waypoints du quadrirotor, qui vole lentement, 30 m pour l'avion) absorbaient l'écart.

## Cause
Le modèle GNSS de SimCore livre chaque mesure 120 ms après son instant de validité (`GnssConfig::latency`, SIM-SENS-004). L'EKF2 recale chaque mesure GNSS de `EKF2_GPS_DELAY` dans le passé avant de la fusionner. En SITL, `ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlinksim` fixe ce paramètre à 10 ms (valeur relue dans les paramètres du ULog), parce que les simulateurs prévus pour ce chemin livrent le GNSS sans retard. L'EKF2 croyait donc chaque mesure plus récente de 110 ms qu'elle ne l'était.

Le contrôle de la convention de temps (topic `vehicle_local_position_groundtruth` contre journal du host, décalage 0 à 2 ms) exclut une erreur dans l'analyse : le retard est bien dans l'estimation de PX4.

## Correction
Les deux airframes du projet déclarent la latence du modèle : `param set EKF2_GPS_DELAY 120`. Il faut `param set` et non `param set-default`, car `px4-rc.mavlinksim` s'exécute après l'airframe et écraserait une valeur par défaut. Le quadrirotor passe de l'airframe PX4 `10016_none_iris` à `22001_px4simue5_iris`, qui l'inclut et ajoute ce réglage.

## Vérification
SIM-PX4-012, dans `Tools/analyze_navigation.py` :
- `EKF2_GPS_DELAY`, lu dans les paramètres du ULog, égal à la latence écrite par le host dans `truth_meta.json` ;
- décalage EKF2/vérité en mouvement (vitesse > 2 m/s) d'au plus 20 ms.

Sur les journaux d'avant la correction, les deux contrôles échouent (10 ms contre 120 ms ; +115 ms). Résultats après correction : voir `STATUS.md`.

## Leçon
Le simulateur et l'autopilote doivent partager le même modèle de temps des capteurs, et ce contrat doit être vérifié automatiquement. Un défaut de 110 ms était invisible tant que les exigences ne portaient que sur la position finale du véhicule.
