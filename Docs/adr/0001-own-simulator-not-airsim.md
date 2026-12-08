# ADR-0001 — Écrire le simulateur plutôt qu'installer AirSim

- Statut : accepté, 8 décembre 2026

## Contexte
Project AirSim et Colosseum couplent déjà Unreal et PX4. Le fork communautaire d'AirSim a été archivé en avril 2026.

## Décision
Écrire la physique, les capteurs et le pont PX4. Lire AirSim, jMAVSim et le plugin MAVLink de Gazebo Classic comme références, sans en dépendre.

## Conséquences
- Chaque modèle est connu, testé et justifiable ligne par ligne, ce qui est le but du projet.
- Plus de travail : le pont lockstep, les repères et les capteurs sont à écrire et à vérifier.
