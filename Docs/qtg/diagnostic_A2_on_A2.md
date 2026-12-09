# Mini-QTG — diagnostic : modèle identifié sur A2, comparé à A2

Vol de référence : `178e9452-5ce8-4024-9ef5-1e9ce6da4cd9.ulg`. Généré par `Tools/qtg/run_qtg.py`.

| Test | Verdict | Mesuré | Tolérance |
| --- | --- | --- | --- |
| QTG-01 trim à 15.5 m/s (3 paliers) | FAIL | gaz 0.62 contre 0.52 ; assiette +0.8° contre +0.6° | ±0.05 gaz, ±1.0° |
| QTG-01 trim à 16.6 m/s (3 paliers) | FAIL | gaz 0.66 contre 0.57 ; assiette +0.4° contre +0.7° | ±0.05 gaz, ±1.0° |
| QTG-01 trim à 17.6 m/s (3 paliers) | PASS | gaz 0.70 contre 0.68 ; assiette +0.0° contre +1.0° | ±0.05 gaz, ±1.0° |
| QTG-02 plein gaz à 19.4 m/s (4 s) | FAIL | excès de puissance spécifique 1.68 m/s contre 1.21 m/s (+39 %) | ±10 % |
| QTG-03 virages (13 segments) | FAIL | taux de virage -12.7 % ; gaz +0.027 | ±5 %, ±0.05 gaz |
| QTG-04 roulis, commandes rejouées (24 fenêtres de 3 s) | PASS | VAF sur p 79 % | ≥ 60 % |
