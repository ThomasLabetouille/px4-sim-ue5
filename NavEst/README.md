# NavEst

Estimateur de navigation embarqué, exécuté par `simcore_px4_headless` à côté de l'EKF2 de PX4.

- `include/navcpp/`, `src/eskf.cpp` : le filtre de Kalman à état d'erreur de [drone-nav-estimation](https://github.com/ThomasLabetouille/drone-nav-estimation), `cpp/` au commit `5b16198`, même licence (MIT, même auteur). Seule modification : trois états de biais GNSS de Gauss-Markov, désactivables (repérés « GNSS bias » dans le code).
- `include/navest/`, `src/nav_runner.cpp` : l'adaptateur temps réel (horizon retardé, prédicteur de sortie, tampons de taille fixe) et le réglage sur le modèle de capteurs de SimCore.
- `tests/reference/` : le filtre d'origine, au seul espace de noms près (`navcpp_r3`), pour vérifier que la copie modifiée calcule la même chose quand les ajouts sont désactivés.

Dépendance : Eigen 3.3+. Tests : `navest_tests` (SIM-NAV-001, 003, 004), `navest_alloc_test` (SIM-NAV-002). Décision : [ADR-0007](../Docs/adr/0007-onboard-estimator.md).
