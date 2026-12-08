# ADR-0006 — Ce que « déterministe » veut dire ici

- Statut : accepté, 8 décembre 2026

| Contexte | Exigence |
| --- | --- |
| SimCore seul, même binaire | identique au bit près (SIM-CORE-007, testé) |
| SimCore, GCC contre MSVC | écart mesuré, non nul : `sin`, `cos`, `log` diffèrent d'une bibliothèque C à l'autre |
| Avec PX4 en lockstep | dispersion mesurée sur plusieurs répétitions |

Moyens : horloge en microsecondes entières ; générateur aléatoire maison (xoshiro256** et Box-Muller), parce que `std::normal_distribution` dépend de l'implémentation ; un flux aléatoire par capteur dérivé de la graine ; compilation sans contraction FMA (`-ffp-contract=off`, `/fp:precise`).
