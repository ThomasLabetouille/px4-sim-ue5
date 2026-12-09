# Mini-QTG : SimCore contre deux vols réels

9 décembre 2026. Méthode et tolérances : SRS rév. D, section 6, commitées avant la comparaison au vol de validation (commit `8c1527e`). Rapports générés par `Tools/qtg/campaign.py` ; les journaux sont publics (review.px4.io) et ne sont pas dans le dépôt.

## Résultat

**La validation sim/réel n'est pas concluante.** Sur le vol de validation A2, seuls le trim à basse vitesse et la réponse en roulis passent, et le test de roulis s'avère incapable d'échouer. Les écarts viennent autant des données que du modèle, et la différence entre les deux vols du même avion dépasse déjà les tolérances. Fiche d'anomalie : [FA-SIM-005](../anomalies/FA-SIM-005.md).

| Test | Validation sur A2 | Contrôle sur A1 (vol d'identification) | Test valide (mutants) |
| --- | --- | --- | --- |
| QTG-01 trim, 3 vitesses | 1 sur 3 : à 15,5 m/s ; à 16,6 et 17,6 m/s, gaz 0,04 et 0,12 trop bas, assiette 1,4 et 2,0° trop basse | 3 sur 3 | sans objet (échoue sur le modèle) |
| QTG-02 plein gaz | FAIL : 3,21 m/s d'excès de puissance prédits, 1,21 m/s mesurés (une fenêtre de 4 s) | pas de fenêtre plein gaz | sans objet |
| QTG-03 virage stabilisé | FAIL : taux de virage −15 %, gaz −0,12 | FAIL : taux de virage −9 % | sans objet |
| QTG-04 roulis rejoué | PASS : 75 % de variance expliquée sur 24 fenêtres | PASS : 74 % | **non** : ailerons × 0,5 et amortissement × 2 passent aussi |

Rapports : [validation_A2.md](validation_A2.md), [selfcheck_A1.md](selfcheck_A1.md), [mutants.md](mutants.md), [identification.md](identification.md).

![Validation sur le vol A2](../img/qtg_validation_A2.png)

## Pourquoi

**Les deux vols ne décrivent pas le même avion, à la précision demandée.** Le même modèle identifié sur A2 au lieu de A1 (diagnostic, [diagnostic_identification_A2.md](diagnostic_identification_A2.md)) :

| Paramètre | Identifié sur A1 | Identifié sur A2 | Écart |
| --- | --- | --- | --- |
| calage de l'autopilote en lacet | +9,7° | +8,3° | 1,4° |
| C_L_0 | 0,346 | 0,262 | −24 % |
| C_D_p | 0,0204 | 0,0250 | +22 % |
| poussée par gaz², t2 | 4,61 | 3,59 | −22 % |
| efficacité des ailerons, C_ℓ_δa | 0,259 | 0,200 | −23 % |

22 % de poussée en moins pour la même commande de gaz est ce que donnerait une batterie moins chargée : les journaux n'ont pas la tension (0 V enregistré, pas de module de puissance), donc rien ne permet de la corriger. Un écart de C_L_0 équivaut à une masse ou un centrage différents. Les deux sont plausibles entre deux vols ; aucun n'est mesurable ici.

**Le modèle de poussée et de traînée ne tient pas sur toute l'enveloppe.** Identifié sur A2 et comparé à A2 lui-même ([diagnostic_A2_on_A2.md](diagnostic_A2_on_A2.md)), il échoue encore au trim à 15,5 et 16,6 m/s (gaz 0,09 à 0,10 trop haut). Ses paramètres viennent d'un bilan d'énergie sur tout le vol, dominé par les manœuvres. Le terme de poussée qui décroît avec la vitesse (t1) n'a pas pu être déterminé, l'écart type dépassant la valeur.

**Les données de référence sont dispersées.** Sur A2, deux paliers à 15,0 et 15,6 m/s demandent 0,63 et 0,45 de gaz : 0,18 d'écart pour 0,6 m/s, quand la tolérance est de ±0,05. Avec des fenêtres de 5 s dans l'air réel (rafales, échanges d'énergie), la référence n'est pas répétable à cette précision.

**La vitesse air semble surestimée de 5 %.** Dans un virage coordonné, r·V = g·tan φ ne dépend d'aucun coefficient aérodynamique. Les virages des deux vols donnent une vitesse cinématique de 0,957 (A1, erreur type 0,020) et 0,946 (A2, 0,010) fois la vitesse air du Pitot. C'est une partie de l'écart de QTG-03, pas tout : le modèle reste 15 % sous le vol. Une autre part vient du modèle lui-même : pour tenir le dérapage du vol, la gouverne de direction simulée crée une force latérale (C_Y_δr), et ce coefficient vient de l'Aerosonde, pas de l'identification. À dérapage nul, le modèle tourne déjà 3,5 % sous la cinématique du virage coordonné (`Validation/tests/check_smoke.py`).

**QTG-04 ne sait pas échouer.** Le roulis de cet avion est très amorti (constante de temps d'environ 25 ms) : p suit presque statiquement la commande d'aileron. Diviser l'efficacité des ailerons par deux divise p par deux, ce qui laisse encore 75 % de variance expliquée. Le critère choisi (VAF ≥ 60 %) n'est pas sensible au gain : il faudrait lui ajouter un critère sur la pente p_sim / p_vol. C'est le mécanisme des mutants qui l'a montré, comme il est prévu pour.

## Ce qu'il faudrait pour conclure

Des vols faits pour ça, plutôt que des vols de loisir :
- **journalisation** : actionneurs à 50 Hz au moins (ici 10 Hz, un instantané de la commande à 250 Hz), tension et courant de batterie, vitesse air brute ;
- **avion pesé et centré**, inerties mesurées ou estimées (pendule) ;
- **manœuvres dédiées** : paliers de 30 s à 5 vitesses, montées plein gaz stabilisées de 10 s, virages de 360° à 20 et 30° d'inclinaison, doublets d'ailerons et de profondeur en mode manuel ;
- **étalonnage de la vitesse air** sur des virages ou des allers-retours par vent établi.

Avec ces données, la même chaîne (`identify.py`, `run_qtg.py`, `campaign.py`) donnerait un verdict, et le QTG-04 corrigé pourrait être jugé.
