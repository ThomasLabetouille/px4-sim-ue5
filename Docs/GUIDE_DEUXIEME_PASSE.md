# Guide de la deuxième passe

Ce dépôt a été construit une première fois d'un bout à l'autre. Ce guide sert à le refaire étape par étape, en écrivant soi-même le code, avec la première passe comme corrigé. Chaque étape renvoie au commit de référence (`git show <commit>`), dit ce qu'il faut savoir expliquer en entretien, et liste les pièges déjà rencontrés pour ne pas y perdre de temps.

Méthode conseillée pour chaque étape : lire l'exigence dans `Docs/SRS.md`, écrire le test d'abord, coder jusqu'à ce qu'il passe, puis seulement comparer avec la première passe.

## Étape 1 — Maths et repères (commit `8def144`)

À écrire : `Vec3`, `Mat3`, `Quat` (convention Hamilton, q_nb du corps vers NED), conversions NED / FRD / Unreal / ECEF / LLA.

À savoir expliquer :
- pourquoi NED → Unreal (n, e, d) → (100n, 100e, −100d) garde les mêmes angles d'Euler (le miroir sur z change la main du repère, exactement comme entre les deux conventions) ;
- la formule ECEF → NED et pourquoi on itère pour ECEF → géodésique.

Piège déjà rencontré : un test aller-retour ne voit pas un axe inversé, puisqu'il utilise la même rotation dans les deux sens. Il faut aussi tester le sens physique de chaque axe (descendre de 100 m baisse l'altitude de 100 m).

## Étape 2 — Corps rigide et RK4 (commits `8def144`, `558b391`)

À écrire : équations de Newton-Euler, RK4 avec réévaluation des forces à chaque étage, renormalisation du quaternion.

À savoir expliquer : le terme gyroscopique ω × Jω ; pourquoi RK4 est d'ordre 4 et comment on le mesure (diviser dt par 2 divise l'erreur par 16) ; pourquoi la solution analytique de la précession d'un corps axisymétrique sert de référence.

## Étape 3 — Véhicules (commit `8def144`)

Quad : poussée kω², couple de traînée des rotors, moteurs du premier ordre. Avion : modèle de Beard & McLain chapitre 4, décrochage par fonction de mélange, hélice du supplément de la 2e édition.

Pièges déjà rencontrés :
- l'Iris n'est pas symétrique (bras 0,22 m devant, 0,20 m derrière) : une commande de lacet crée aussi du roulis, c'est physique ;
- conventions de signe PX4 → livre : PX4 donne un couple positif (roulis droite, cabré, lacet droite), le livre a δe > 0 qui pique et δr > 0 qui fait tourner le nez à gauche.

## Étape 4 — Trim et modes propres (commit `558b391`)

À écrire : Newton sur 6 équations (α, β, δe, δt, δa, δr), jacobienne par différences finies centrées, valeurs propres (Hessenberg + QR de Francis), identification des modes.

À savoir expliquer : pourquoi il faut un aileron au trim (couple de l'hélice) ; les approximations de l'oscillation d'incidence, de Lanchester et du roulis pur ; le critère de stabilité spirale et l'approximation de la valeur propre spirale d'Etkin et Reid (FA-SIM-001, SIM-FW-005 rév. G).

Piège déjà rencontré : une exigence écrite avant de connaître les coefficients (« τ > 20 s ») que le jeu de référence ne peut pas tenir. Une exigence sur un modèle tiré de la littérature porte sur sa cohérence avec ses données, pas sur une qualité de vol souhaitée.

Règle de méthode : écrire les tolérances dans la SRS et les commiter **avant** de lancer le calcul.

## Étape 5 — Capteurs et simulateur (commit `07df9a0`)

À écrire : horloge en microsecondes entières, flux aléatoire par capteur, bruit blanc à partir de la densité (σ = N·√fréquence), marche aléatoire du biais, Gauss-Markov du GNSS, file de latence.

Pièges déjà rencontrés :
- `doctest::Approx(x).epsilon(e)` ajoute une échelle de 1 : pour de petites valeurs, il accepte tout. Écrire les tolérances en relatif ou en absolu, explicitement ;
- l'analyse d'Allan doit ajuster le bruit blanc et la marche aléatoire ensemble, sinon le biais de l'accéléromètre fausse la lecture à τ = 1 s.

## Étape 6 — Pont PX4 (commit `3e19092`)

À lire d'abord : `src/modules/simulation/simulator_mavlink/SimulatorMavlink.cpp` dans PX4 v1.17.0 (masques `fields_updated`, horloge réglée sur `time_usec` de HIL_SENSOR, sorties moteurs dans [0, 1] et gouvernes dans [−1, 1]).

Pièges déjà rencontrés :
- des capteurs parfaitement sans bruit sont refusés par PX4 (« MAG #0 failed: STALE! ») ;
- un horodatage à 0 veut dire « jamais » dans PX4 : décaler l'horloge envoyée ;
- avec les capteurs réalistes, le stationnaire dérive de ±1 m à cause de l'erreur corrélée du GNSS : pour valider le pont, utiliser `--ideal` ;
- PX4 en SITL attend une latence GNSS de 10 ms (`px4-rc.mavlinksim`) : la déclarer dans l'airframe (`param set EKF2_GPS_DELAY 120`), sinon l'estimation retarde de 110 ms (FA-SIM-004). Le défaut ne se voit pas sur la position finale, seulement en comparant l'estimation à la vérité en mouvement.

## Étape 7 — L'avion avec PX4 (commits `3e19092` et suivants)

Airframe : `Config/px4/airframes/22050_px4simue5_aerosonde`. Pièges déjà rencontrés, dans l'ordre :
- la station sol doit envoyer un heartbeat, sinon « No connection to the GCS » bloque l'armement (`NAV_DLL_ACT`) ;
- PX4 refuse une mission d'avion sans atterrissage (`MIS_TKO_LAND_REQ`) ;
- l'avion pique au début de la mission si on décolle dans la première minute (FA-SIM-002). La lecture du ULog avec pyulog (`tecs_status`, `vehicle_local_position.ref_alt`) a donné la cause en quelques minutes. Pour la confirmer : recompiler PX4 avec le correctif de `Config/px4/patches/`, et faire voler l'avion armé après 5 s (`FLIGHT_ARGS="--pre-arm-wait 5"`), avec et sans correctif. Avant d'écrire à PX4, regarder si `main` a déjà corrigé (ici, oui : #29078).

## Étape 8 — Unreal (commits suivants)

Plugin `DroneSimIG` : un `UTickableWorldSubsystem` lit l'état en UDP ; le pawn se place sur la pose reçue ; le mode de jeu construit la scène en C++ (pas d'asset binaire). Le protocole est un seul en-tête partagé avec le host (`PX4Link/include/px4link/ig_protocol.hpp`), dont la taille est vérifiée par `static_assert`.

Vérification sans intervention : `-IgShotAfter=SECONDS -IgShotPath=FILE.png -IgQuitAfter=SECONDS` prend une capture automatique.

## Étape 9 — Capteurs réalistes en vol fermé

À écrire, dans cet ordre :
1. le journal de l'erreur GNSS injectée (`Simulator::gnssCorrelatedError`, colonnes `gnss_err_*` de `truth.csv`) et un fichier `truth_meta.json` (origine vraie, mode des capteurs, latence GNSS) ;
2. l'analyse qui sépare suivi, navigation et erreur injectée (`Tools/analyze_navigation.py`) ; la tester d'abord sur un vol `--ideal`, où l'erreur de navigation doit tomber à quelques millimètres ;
3. les exigences et leurs budgets d'erreur (SRS rév. B), **avant** de lancer les graines de vérification ;
4. `Tools/monte_carlo.sh` sur des graines qui n'ont pas servi à la mise au point.

À savoir expliquer : pourquoi le repère local de l'EKF2 doit être ramené dans le repère vrai par son origine (`ref_lat`, `ref_lon`), elle-même mesurée par le GNSS ; pourquoi un filtre de Kalman qui modélise un bruit corrélé comme blanc devient trop confiant ; pourquoi l'erreur GNSS de Gauss-Markov doit démarrer dans sa loi stationnaire (SIM-SENS-006).

Pièges déjà rencontrés :
- `EKF2_GPS_DELAY` (FA-SIM-004) ;
- un horodatage ULog n'est comparable au journal du host qu'après avoir retiré le décalage de 1 s du lockstep : le vérifier à chaque vol (`vehicle_local_position_groundtruth` contre `truth.csv`) plutôt que de le supposer ;
- les valeurs numpy (`bool_`) ne passent pas dans `json.dump` : convertir.

## Étape 10 — Ton estimateur en direct (NavEst)

Le filtre C++ de drone-nav-estimation est copié dans `NavEst/` (ADR-0007). Dans cet ordre :
1. copier `cpp/` et le compiler dans ce dépôt avec les mêmes options strictes (`-Wconversion -Werror`) ;
2. ajouter les trois états de biais GNSS (port des blocs `gnss_bias` de `eskf.py`), désactivables, puis prouver qu'une fois désactivés le filtre calcule la même chose que l'original (SIM-NAV-001 : l'original, renommé `navcpp_r3`, compilé dans le test) ;
3. écrire l'adaptateur `NavRunner` : tampons circulaires de taille fixe, horizon retardé de 124 ms, prédicteur de sortie ; vérifier l'absence d'allocation (SIM-NAV-002) ;
4. les tests en boucle ouverte avec SimCore seul (SIM-NAV-003 et 004), **en fixant les seuils avant le premier lancement** ; chaque test doit aussi montrer qu'il voit le défaut qu'il garde (fusion à réception, biais non modélisé) ;
5. le brancher dans l'hôte, journaliser `nav_*` avec l'instant de l'estimation (`nav_t`), et comparer à l'EKF2 en Monte Carlo (SIM-NAV-005 et 006).

À savoir expliquer : pourquoi des états de biais GNSS ne rendent pas la position plus juste mais rendent l'incertitude honnête ; ce qu'est une erreur normalisée (e / σ) et pourquoi elle doit valoir 1 ; horizon retardé contre fusion à réception ; pourquoi l'avion de test d'un essai en boucle ouverte a besoin d'un stabilisateur (spirale instable, FA-SIM-001).

Pièges déjà rencontrés :
- l'Aerosonde laissée à elle-même au trim finit au sol en moins de deux minutes : un stabilisateur de test, volant sur la vérité, est nécessaire pour un essai en boucle ouverte ;
- comparer l'estimation à la vérité du même instant : l'estimation date du dernier échantillon IMU, jusqu'à 4 ms avant la ligne du journal (7,5 cm à 25 m/s) ;
- un critère de retard n'a de sens que si la mesure le résout : à 5 m/s, un résidu de 0,16 m brouille le retard de 30 ms.

## Étape 11 — Mini-QTG contre des vols réels

Dans cet ordre :
1. charger un ULog sur une base de temps commune (`Tools/qtg/flight_log.py`) en sachant à quelle fréquence chaque sujet est journalisé ; regarder le vol entier en figure avant toute identification ;
2. identifier, sur un seul vol, **seulement ce que les données soutiennent** ; vérifier les signes physiques de chaque dérivée et les écarts types ;
3. écrire les règles d'extraction, les tolérances et les mutants dans la SRS, et **commiter avant** de regarder le vol de validation ;
4. lancer la campagne ; un test qui passe sur le modèle doit échouer sur un de ses mutants, sinon il n'est pas valide.

À savoir expliquer : erreur d'équation contre erreur de sortie, et pourquoi la première échoue sur des données en boucle fermée ; pourquoi seuls les rapports (force/masse, moment/inertie) sont identifiables ; la cinématique du virage coordonné (r·V = g·tan φ) comme étalonnage de la vitesse air ; la différence entre une référence non répétable et un modèle faux.

Pièges déjà rencontrés :
- l'autopilote de l'avion A est tourné de 9° en lacet : le dérapage apparent en palier le révèle, et il faut le corriger avant d'identifier quoi que ce soit ;
- la tension de batterie peut être absente (0 V) : la poussée par commande de gaz n'est alors pas comparable d'un vol à l'autre ;
- une variance expliquée élevée ne prouve pas un bon gain : le QTG-04 l'a montré.

## Étape 12 — Scénarios de pannes

Dans cet ordre :
1. les crochets de panne de SimCore, et le test qui prouve qu'ils ne touchent à aucun flux aléatoire (SIM-FLT-001) ;
2. les nouvelles commandes du protocole hôte/IG : une panne arrive toujours par le même canal, poste instructeur ou fichier ;
3. le planificateur de pannes du script de vol (pannes datées par rapport aux phases du vol, fin de vol décidée par le scénario) ;
4. les scénarios et leurs critères, **avant** le premier vol ; puis `analyze_scenario.py`.

À savoir expliquer : la différence entre ce que teste un scénario (la réaction de l'ensemble PX4 + simulateur) et ce que teste un test unitaire de panne (le crochet lui-même) ; pourquoi un critère doit être spécifique de la panne ; pourquoi PX4 traite la perte du GNSS différemment sur un avion.

Pièges déjà rencontrés : un critère d'altitude qui mesurait l'erreur verticale du GNSS (S08) ; un attendu calqué sur le quadrirotor et faux pour l'avion (S02).

Puis le vol jumeau (SRS rév. H) : même graine, même calendrier, aucune panne ; aligner les deux vols sur une phase (le début du stationnaire), pas sur le temps absolu, et comparer des déplacements comptés depuis le début de la panne. À savoir expliquer : pourquoi la soustraction retire l'erreur GNSS corrélée alors que les deux vols ne commencent pas au même instant (τ = 60 s, décalage de 0,76 s) ; ce qu'un seul couple de vols ne dit pas (la part de l'écart due à PX4 lui-même).

## Étape 13 — Vols en boucle fermée dans la CI (commit `d249a8d`)

Dans cet ordre :
1. faire sortir les scripts de vol en erreur quand un critère échoue (`run_flight_test.sh`, `run_scenarios.sh`), et le vérifier à la main avant d'écrire une ligne de YAML : un vol qui passe donne 0, un scénario qui échoue donne 1 ;
2. compiler PX4 sur une machine propre (un conteneur Ubuntu 24.04 suffit), puis vérifier qu'un vol complet tourne avec seulement `build/px4_sitl_default/bin` et `etc` : c'est ce qui ira dans le cache ;
3. le workflow : un job qui compile PX4 si le cache est vide, puis des jobs de vol en parallèle qui restaurent le cache et échouent si le cache manque ;
4. les contrôles qui prouvent que la CI peut virer au rouge : sans PX4, un vol et un scénario doivent échouer ; un vol réussi dont on fausse la vérité doit échouer (`Tools/check_flight_gate.py`).

À savoir expliquer : pourquoi un job vert ne prouve rien tant qu'on ne l'a pas vu rouge ; ce que contient le cache et pourquoi la clé porte la version de PX4 et celle d'Ubuntu ; pourquoi S02 et S08 ne sont pas dans la CI ; ce que le lockstep garantit sur un runner lent (le vol est le même, il dure plus longtemps) et ce qu'il ne garantit pas (PX4 n'est pas déterministe d'un vol à l'autre).

Pièges déjà rencontrés :
- `run_flight_test.sh` finissait par un `echo` et sortait donc toujours avec 0 : le premier workflow aurait été vert avec des critères en échec ;
- `git clone --recursive --shallow-submodules` casse le build de PX4 (les commits épinglés ne sont pas les pointes des sous-modules) : cloner sans sous-modules et laisser le build initialiser les siens ;
- un agent n'a pas le droit d'écrire dans `.github/workflows` : la copie du fichier se fait à la main.

## Étape 14 — Sortie DIS

Dans cet ordre :
1. les exigences et leurs cas calculés à la main (SRS rév. F, commitée seule) : à l'équateur cap à l'est, puis à 45° de latitude cap au nord ; faire le calcul sur papier avec les vecteurs nord, est et bas exprimés en ECEF ;
2. l'encodeur, dans une bibliothèque sans réseau (`Interop/`), et un test qui relit les octets à la main, aux décalages de la norme, sans passer par l'encodeur ;
3. les mutants dans `mutation_check.py`, avant de brancher l'hôte ;
4. l'envoi dans l'hôte, puis la vérification en vol avec un décodeur qui n'est pas le tien (Open-DIS) et une conversion ECEF → NED réécrite en Python.

À savoir expliquer : pourquoi le repère NED plat de SimCore se plonge rigidement dans l'ECEF au point de départ, et pourquoi vitesse et attitude tournent donc avec la matrice du départ et pas celle de la position courante ; l'ordre z-y-x des angles DIS et la matrice C = Rx(φ) Ry(θ) Rz(ψ) ; l'horodatage relatif (unités de 3600/2³¹ s depuis le début de l'heure, bit de poids faible à 0) ; pourquoi la vitesse et les angles en float32 suffisent alors que la position ECEF demande des float64.

Pièges déjà rencontrés : le premier PDU parti à t = 1 ms, hors de la grille des 50 ms ; un `pkill -f` dans un script de vol tue aussi tout shell dont la ligne de commande contient le même nom.

## Suite

Restent Cesium (il faut d'abord installer Cesium for Unreal dans UE 5.8) et le rejeu 3D. Ils se font directement dans la deuxième passe.
