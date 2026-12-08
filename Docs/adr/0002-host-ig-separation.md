# ADR-0002 — Séparation host / IG par le réseau

- Statut : accepté, 8 décembre 2026

## Contexte
Dans les simulateurs d'entraînement, le « host » calcule le modèle et l'« image generator » (IG) affiche. Le plan v2 prévoyait SimCore dans un sous-système Unreal, avec CIGI en option.

## Décision
Le host est un exécutable séparé (`simcore_px4_headless`) : physique, capteurs, pont PX4. Unreal est un IG pur qui reçoit l'état par UDP (`PX4Link/include/px4link/ig_protocol.hpp`, partagé tel quel par le plugin) et renvoie les commandes du poste instructeur.

## Conséquences
- Unreal ne calcule rien (SIM-IG-001) ; le rendu ne peut pas changer la trajectoire (SIM-IG-002).
- Le même host tourne avec ou sans Unreal : c'est lui que la CI exécute.
- Le protocole maison est volontairement minimal ; CIGI 4.0 (SISO-STD-013-2014) peut le remplacer sans toucher à la logique d'un côté ni de l'autre.
- Coût : la latence réseau entre host et IG (localhost, négligeable) et un format binaire à versionner (`kVersion`, `static_assert` sur la taille).
