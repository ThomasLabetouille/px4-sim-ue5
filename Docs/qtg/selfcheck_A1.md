# Mini-QTG — vol A1, celui de l'identification (contrôle de cohérence, pas une validation)

Vol de référence : `7ce4abb5-cacd-4732-a302-acd3a265deed.ulg`. Généré par `Tools/qtg/run_qtg.py`.

| Test | Verdict | Mesuré | Tolérance |
| --- | --- | --- | --- |
| QTG-01 trim à 15.7 m/s (4 paliers) | PASS | gaz 0.50 contre 0.52 ; assiette -0.4° contre +0.5° | ±0.05 gaz, ±1.0° |
| QTG-01 trim à 16.2 m/s (4 paliers) | PASS | gaz 0.58 contre 0.55 ; assiette +0.4° contre +1.1° | ±0.05 gaz, ±1.0° |
| QTG-01 trim à 16.9 m/s (4 paliers) | PASS | gaz 0.56 contre 0.55 ; assiette -0.3° contre -0.3° | ±0.05 gaz, ±1.0° |
| QTG-02 | FAIL | aucune fenêtre plein gaz | — |
| QTG-03 virages (10 segments) | FAIL | taux de virage -9.0 % ; gaz -0.003 | ±5 %, ±0.05 gaz |
| QTG-04 roulis, commandes rejouées (15 fenêtres de 3 s) | PASS | VAF sur p 74 % | ≥ 60 % |
