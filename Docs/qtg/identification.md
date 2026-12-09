# Identification de l'avion A — vol `7ce4abb5-cacd-4732-a302-acd3a265deed.ulg`

Généré par `Tools/qtg/identify.py`. Masse, inerties et géométrie supposées : mass = 2.0, S_wing = 0.4, b = 1.8, c = 0.22, Jx = 0.12, Jy = 0.1, Jz = 0.2, Jxz = 0.0, max_deflection = 0.35.

Autopilote tourné de +9.7° en lacet par rapport à l'avion (dérapage apparent moyen sur 10 paliers du vol, attitude, vitesses angulaires et force spécifique ramenées dans les axes de l'avion avant tout le reste).

Segments quasi stationnaires retenus : 10 paliers, 0 montées plein gaz, 10 virages stabilisés (20 au total). Masse volumique médiane 1.106 kg/m³.

## Portance

Pente théorique (Helmbold, allongement 8.1) : C_L_alpha = 4.920 /rad. C_L_0 = 0.3460 ± 0.018 (moyenne sur les 20 segments).

## Traînée et poussée, bilan d'énergie sur 299 échantillons de 1 s (R² = 0.448)

| Coefficient | Valeur | Écart type |
| --- | --- | --- |
| C_D_p | 0.02043 | 0.0018 |
| thrust_t2 | 4.613 | 0.3 |
| thrust_t1 | 0 | 0 |
| e (classe) | 0.8 | 0 |

## Force latérale, segments (R² = 0.260)

| Coefficient | Valeur | Écart type |
| --- | --- | --- |
| C_Y_0 | -0.00215 | 0.00079 |
| C_Y_beta | -0.05133 | 0.02 |

## Roulis, erreur de sortie sur 15 fenêtres de 3 s en vol manuel (VAF = 83 %)

| Paramètre | Valeur à 16 m/s | Écart type | Coefficient | Valeur |
| --- | --- | --- | --- | --- |
| Lp | -42.60 1/s | 2.5 | C_ell_p | -0.8919 |
| La | 76.99 rad/s² par unité de commande | 4.5 | C_ell_delta_a | 0.2591 |
| L0 | -1.079 rad/s² | 0.14 | C_ell_0 | -0.001271 |

