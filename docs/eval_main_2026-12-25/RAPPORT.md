# Évaluation du 24-25/12/2026 : PR 16 et 17 dans main, puis correctif de la file (PR 18)

Toutes les zones, réglages par défaut, cerveau enchere, 2 parties à la fois. Trois codes :

- **matin** : 17f34da, avant les PR 16 et 17 (`docs/eval_main_2026-12-24/RAPPORT.md`) ;
- **main** : a4336d0, avec les PR 16 et 17. M02 graines 1 à 5, F01 g1 et g2, F02 g1 et g2, F03 g1 ;
- **correctif** : afd91ed, main + PR 18. F01, F02 et F03 graines 1 à 8, plus M02 g1 et g2.

## Récap

| Carte | 20/12 (g1-3) | Matin (g1-3) | Correctif, g1-3 | Correctif, g1-8 | Maximum théorique |
|---|---|---|---|---|---|
| F01 | 90,63 | 95,34 | 95,07 | **95,68** | 96,48 |
| F02 | 85,35 | 76,65 | 85,35 | **85,31** | 85,50 |
| F03 | 93,90 | 95,37 | 94,65 | **92,66** (94,90 sans g7) | 96,85 |

| Carte | 20/12 (g1-5) | Matin (g1-5) | main (g1-5) | Maximum théorique |
|---|---|---|---|---|
| M02 | 94,95 | 95,18 | **95,16** | 96,32 |

M02 avec le correctif : g1 94,27 (main 94,30), g2 95,28 (main 95,28). Moyenne des quatre cartes, toutes graines : **92,20**, maximum
93,79. Le maximum est un calcul par carte, sans tirage : il vaut pour toutes les graines (hypothèses et réserves dans
`docs/eval_main_2026-12-24/RAPPORT.md`).

- F02 est réparée : un seul mort et 19/20 sauvés dans les 8 parties.
- F01 : 14/14 sauvés et tous les drones rentrés dans les 8 parties.
- F03 : 21/21 dans 7 parties sur 8. Les graines 2 et 3 sont plus lentes que le matin (-1,1 point chacune) ; trois graines ne
  suffisent pas à dire si c'est une régression.

## Problèmes trouvés

1. **File et blocage** (PR 17, corrigé dans la PR 18). Un pas de file remettait le compteur de blocage à zéro ; un bouchon
   n'était jamais reconnu. F01 g2 sur main : 89,71, deux drones vivants restés dehors. Avec le correctif : 93,99, tous rentrés.
2. **Faux rouge sans radio** (corrigé ensuite : plus de rouge posé sans radio, voir `docs/BUGS_OUVERTS.md`). Un drone vivant presque immobile 120 pas en vue d'un autre passe en rouge
   (`NOCOM_CONFIRM`, 400 avant le 24/12), et rien ne fait tomber ce rouge. Avec le correctif : 8 cas en 24 parties F, tous sur
   F01 (7 sur g2, 1 sur g3), aucun n'est tombé. Sur g2, un porteur y perd environ 1 500 pas. Sur main, F01 g2 en avait 12.
3. **Porteur coincé contre un mur** (ouvert). F03 g7 : 76,98 avec le correctif, 83,37 sur main, 95,43 le matin. Deux blessés
   restent portés jusqu'à la fin (un seul sur main). Même endroit dans les deux cas, vers (540, -310), au bord d'une zone sans
   GPS : la position estimée du porteur y est fausse d'environ 25 px. La manœuvre de décoincement (`handling.py`, `UNSTICK_FREE`)
   ne joue pas quand un autre drone est à moins de 70 px, ce qui est le cas ici. Lien entre ces trois faits et le blocage :
   probable, pas démontré. La PR 18 n'en est pas la cause ; une partie par code ne permet pas d'écarter les PR 16 et 17.

## Partie par partie

| Partie | Matin du 24 (17f34da) | Avec le correctif | Dernier ramené (pas) | Morts | Faux rouges (tombés) | Vivants dehors à la fin |
|---|---|---|---|---|---|---|
| F01 g1 | 95,10 | 95,27 | 2900 | 0 | 0 (0) | 0 |
| F01 g2 | 95,13 | 93,99 | 3999 | 0 | 7 (0) | 0 |
| F01 g3 | 95,79 | 95,94 | 2779 | 0 | 1 (0) | 0 |
| F01 g4 | - | 96,26 | 2547 | 0 | 0 (0) | 0 |
| F01 g5 | - | 95,71 | 2873 | 0 | 0 (0) | 0 |
| F01 g6 | - | 96,10 | 2771 | 0 | 0 (0) | 0 |
| F01 g7 | - | 96,15 | 2701 | 0 | 0 (0) | 0 |
| F01 g8 | - | 96,01 | 2798 | 0 | 0 (0) | 0 |
| F02 g1 | 85,30 | 85,24 | 4919 | 1 | 0 (0) | 0 |
| F02 g2 | 70,45 | 85,35 | 5191 | 1 | 0 (0) | 0 |
| F02 g3 | 74,20 | 85,45 | 4953 | 1 | 0 (0) | 0 |
| F02 g4 | - | 85,34 | 4713 | 1 | 0 (0) | 0 |
| F02 g5 | - | 85,25 | 5258 | 1 | 0 (0) | 0 |
| F02 g6 | - | 85,39 | 5053 | 1 | 0 (0) | 0 |
| F02 g7 | - | 85,34 | 5324 | 1 | 0 (0) | 0 |
| F02 g8 | - | 85,15 | 5557 | 1 | 0 (0) | 0 |
| F03 g1 | 95,29 | 95,41 | 3123 | 0 | 0 (0) | 0 |
| F03 g2 | 95,57 | 94,43 | 3826 | 0 | 0 (0) | 0 |
| F03 g3 | 95,25 | 94,10 | 4099 | 0 | 0 (0) | 0 |
| F03 g4 | - | 94,95 | 3523 | 0 | 0 (0) | 0 |
| F03 g5 | - | 94,81 | 3483 | 0 | 0 (0) | 0 |
| F03 g6 | - | 95,20 | 3307 | 0 | 0 (0) | 0 |
| F03 g7 | - | 76,98 | 3787 | 0 | 0 (0) | 4 |
| F03 g8 | - | 95,37 | 3259 | 0 | 0 (0) | 0 |

M02 sur main : 94,30 / 95,28 / 95,48 / 95,10 / 95,65, 6/6 sauvés, un mort, aucun faux rouge.

## Données

Dossier du projet : `eval_main_2026-12-24_soir/` (main) et `eval_main_2026-12-24_correctif/` (correctif), témoins de F03 g7 dans
`eval_main_2026-12-24_correctif/temoins_F03_g7/`. Commandes : `JOBS="F01:1 ..." bash perf/eval_main/run_all.sh DOSSIER`,
`perf/eval_main/faux_rouges.py DOSSIER`.
