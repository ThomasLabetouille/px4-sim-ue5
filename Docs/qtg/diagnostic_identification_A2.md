# Identification de l'avion A — vol `178e9452-5ce8-4024-9ef5-1e9ce6da4cd9.ulg`

Généré par `Tools/qtg/identify.py`. Masse, inerties et géométrie supposées : mass = 2.0, S_wing = 0.4, b = 1.8, c = 0.22, Jx = 0.12, Jy = 0.1, Jz = 0.2, Jxz = 0.0, max_deflection = 0.35.

Autopilote tourné de +8.3° en lacet par rapport à l'avion (dérapage apparent moyen sur 7 paliers du vol, attitude, vitesses angulaires et force spécifique ramenées dans les axes de l'avion avant tout le reste).

Segments quasi stationnaires retenus : 7 paliers, 0 montées plein gaz, 13 virages stabilisés (20 au total). Masse volumique médiane 1.132 kg/m³.

## Portance

Pente théorique (Helmbold, allongement 8.1) : C_L_alpha = 4.920 /rad. C_L_0 = 0.2621 ± 0.012 (moyenne sur les 20 segments).

## Traînée et poussée, bilan d'énergie sur 385 échantillons de 1 s (R² = 0.451)

| Coefficient | Valeur | Écart type |
| --- | --- | --- |
| C_D_p | 0.02499 | 0.0017 |
| thrust_t2 | 3.589 | 0.2 |
| thrust_t1 | 0 | 0 |
| e (classe) | 0.8 | 0 |

## Force latérale, segments (R² = 0.069)

| Coefficient | Valeur | Écart type |
| --- | --- | --- |
| C_Y_0 | -0.002533 | 0.00086 |
| C_Y_beta | -0.03043 | 0.026 |

## Roulis, erreur de sortie sur 24 fenêtres de 3 s en vol manuel (VAF = 88 %)

| Paramètre | Valeur à 16 m/s | Écart type | Coefficient | Valeur |
| --- | --- | --- | --- | --- |
| Lp | -37.85 1/s | 1.7 | C_ell_p | -0.7742 |
| La | 60.87 rad/s² par unité de commande | 2.7 | C_ell_delta_a | 0.2001 |
| L0 | -3.330 rad/s² | 0.16 | C_ell_0 | -0.003831 |

