# Scénarios de pannes

9 décembre 2026, PX4 v1.17.0, capteurs réalistes, ×2. Exigences : SRS rév. E, section 7. Résumé : [scenarios_summary.md](scenarios_summary.md) ; rapport de chaque scénario dans [`Docs/scenarios/`](../scenarios/).

## Comment une panne arrive dans le simulateur

Une seule entrée : le canal de commande du poste instructeur (UDP 5601). Une touche dans Unreal, ou un fichier de `Config/scenarios/` lu par le script de vol, envoie le même paquet. L'hôte appelle alors le crochet de SimCore correspondant :
- coupure ou saut du GNSS ;
- perturbation magnétique ;
- décalage du baromètre ;
- Pitot bouché ;
- sortie d'actionneur en panne ;
- vent et turbulence.

Aucune panne ne touche aux générateurs aléatoires (SIM-FLT-001) : hors de la fenêtre de panne, un vol avec panne et le même vol sans panne reçoivent les mêmes mesures au bit près.

Le script de vol place chaque panne par rapport à une phase du vol (« 10 s après le début du stationnaire »), puis arrête le vol à l'instant que donne le scénario. `Tools/analyze_scenario.py` juge les critères et rapporte les grandeurs utiles : erreurs de NavEst et de l'EKF2, dérive, vitesse au contact du sol, messages de PX4.

## Résultats

| Scénario | Verdict | Ce qui s'est passé |
| --- | --- | --- |
| S01 quad, GNSS coupé 30 s | PASS | Failsafe de PX4 au bout de 5,2 s : atterrissage sur place, contact à 0,69 m/s, dérive vraie 3,6 m |
| S02 avion, GNSS coupé 60 s | **FAIL** | PX4 n'émet aucun message et poursuit sa mission à l'estime ; vol sain (55 m, 24 m/s) |
| S03 avion, GNSS décalé de 50 m | PASS | Vol sain ; l'EKF2 finit par suivre le saut (51 m d'erreur), NavEst non (17,7 m au pire) |
| S04 quad, moteur 1 arrêté | PASS | Drapeau du détecteur de pannes en 0,77 s (« Attitude failure (roll) ») ; chute à 9,7 m/s |
| S05 avion, moteur arrêté à 60 m | PASS | Plané sans décrochage (16,6 m/s au moins), contact à 0,6 m/s |
| S06 avion, Pitot bouché | PASS | PX4 détecte en 2,2 s (« Airspeed sensor failure detected. Return to launch ») |
| S07 avion, vent 6 m/s et turbulence | PASS | Mission terminée, 23 m/s et 23,7 m au plus bas |
| S08 quad, perturbation magnétique | PASS (rév. H) | Comparé au vol jumeau sans panne : 2,01 m d'écart horizontal, 0,16 m d'écart d'altitude. Les deux vols descendent à 2,5 m |

## Les deux échecs

**S02 : l'attendu était faux pour un avion.** J'attendais de PX4 un message dans les 15 s, comme sur le quadrirotor (S01). Sur l'avion, l'EKF2 continue sur l'estime grâce à la vitesse air et au vent, et PX4 considère sa position comme encore valide : il ne dit rien et finit sa mission. Au retour du GNSS, après 60 s, il est à 11,1 m de la vérité (eph 26,1 m). NavEst, sur les mêmes mesures, est à 7,5 m et en annonçait 28,9. Le critère est conservé : c'est le comportement de PX4, et pas celui que j'attendais. Un opérateur n'en saurait rien pendant une minute.

**S08 : le critère n'était pas spécifique de la panne.** L'altitude vraie descend de 5,9 à 2,5 m pendant le vol, mais l'EKF2 la croit à 5,0 m tout du long. C'est l'erreur verticale du GNSS (σ = 1 m, τ = 60 s), que l'EKF2 suit parce que PX4 prend le GNSS comme référence de hauteur ([navigation_realistic_sensors.md](navigation_realistic_sensors.md)). La descente commence avant la panne magnétique. Le critère d'altitude mesure donc le GNSS, pas la perturbation magnétique. La bonne forme serait une comparaison avec un vol jumeau sans panne : SIM-FLT-001 la rend possible côté capteurs, mais PX4 n'est pas déterministe d'un vol à l'autre (instants d'armement). Le critère est laissé tel quel jusqu'à ce que cette comparaison existe.

**S08 avec vol jumeau (10 décembre, SRS rév. H).** `run_scenarios.sh` fait voler S08 une seconde fois, même graine, même calendrier, sans panne. `analyze_scenario.py` aligne les deux vols sur le début du stationnaire et compare les déplacements vrais comptés depuis le début de la panne. Le jumeau a commencé son stationnaire 0,76 s plus tard en temps simulé : PX4 n'arme pas au même instant. Les deux vols descendent à 2,5 m avec la même erreur GNSS verticale (−2,41 à +0,5 m) ; l'écart d'altitude entre eux reste sous 0,16 m, l'écart horizontal sous 2,01 m (limites 2 et 3 m). Contrôle : 2,5 m de descente ajoutés après la panne dans une copie du vol donnent 2,66 m et FAIL ; sans jumeau, les deux critères échouent.

## Ce que les scénarios montrent de NavEst et de l'EKF2

- **GNSS coupé, quadrirotor posé (S01).** NavEst dérive de 22 m en 30 s en annonçant 19,7 m. Il ne sait pas que l'appareil est au sol : il n'a ni détecteur d'atterrissage ni contrainte de vitesse nulle. L'EKF2, qui reçoit l'état « posé » de PX4, reste à 4,6 m.
- **GNSS coupé, avion en vol (S02).** Les deux filtres naviguent à l'estime grâce au Pitot et au vent. NavEst fait mieux et annonce plus large.
- **Saut du GNSS (S03).** L'EKF2 rejette d'abord les mesures, puis se recale sur le GNSS faussé au bout de quelques secondes. NavEst, sans test d'innovation dans cette configuration, reste à 17,7 m au pire. Je suppose qu'une partie du saut passe dans ses états de biais GNSS ; je ne l'ai pas vérifié.

## Limites

- Un seul vol par scénario. Les critères binaires ne disent rien de la marge.
- Les pannes sont celles du simulateur. L'injection native de PX4 (`SYS_FAILURE_EN`, `failure gps off`), prévue au plan comme seconde source indépendante, n'est pas utilisée.
- S01, S03, S04, S05 et S06 tournent dans la CI à chaque push qui touche au code (`closed_loop.yml`). S08, qui passe maintenant, y entre avec la prochaine version du workflow (un fichier que je ne peux pas modifier moi-même : copie à la main). S02 n'y est pas : c'est un échec connu, et la CI doit pouvoir passer au rouge sur un échec nouveau.
- L'écart horizontal de S08 (2,01 m pour 3 m permis) mêle l'effet de la panne et la différence de trajectoire entre deux vols de PX4 ; un seul couple de vols ne dit pas lequel domine.
