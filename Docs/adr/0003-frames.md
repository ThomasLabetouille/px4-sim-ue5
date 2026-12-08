# ADR-0003 — Conventions de repères

- Statut : accepté, 8 décembre 2026

| Repère | Axes | Unités | Main |
| --- | --- | --- | --- |
| NED | Nord, Est, Bas | m | droite |
| FRD (corps) | Avant, Droite, Bas | m | droite |
| Unreal | X avant/Nord, Y droite/Est, Z haut | cm | gauche |
| ECEF / LLA | WGS84 | m, rad | droite |

NED → Unreal : (n, e, d) → (100 n, 100 e, −100 d). Ce miroir change la main du repère, ce qui est exactement la différence entre les deux conventions : les angles d'Euler se transposent sans changement de signe.

Une seule couche de conversion : `SimCore/include/simcore/frames.hpp` côté host, `UDroneSimIgSubsystem::NedToUnrealCm` côté IG. Chaque axe est testé dans les deux sens et dans son sens physique (`test_math_frames.cpp`) ; un mutant qui inverse l'axe « bas » doit faire échouer la suite (`Tools/mutation_check.py`).
