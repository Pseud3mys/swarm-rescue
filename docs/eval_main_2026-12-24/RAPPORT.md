# Évaluation de main au 24/12/2026 (17f34da), comparée au 20/12 et au maximum théorique

Mêmes cartes, mêmes graines et mêmes zones (toutes) que la série du 20/12 (`docs/eval_main_2026-12-20/RAPPORT.md`, commit
d7483a5). Réglages par défaut, cerveau enchere, 2 parties à la fois, aucune limite de temps réel.

## Récap sur les graines 1 à 3, avec le code corrigé

| Carte | 20/12 | Matin (17f34da) | Code corrigé | Maximum théorique |
|---|---|---|---|---|
| M02 | 94,91 | 95,32 | 95,28 * | 96,32 |
| F01 | 90,63 | 95,34 | 95,34 | 96,48 |
| F02 | 85,35 | 76,65 | **85,35 *** | 85,50 |
| F03 | 93,90 | 95,37 | 95,37 | 96,85 |
| **Moyenne** | 91,20 | 90,67 | **92,84** | 93,79 |

\* Parties rejouées avec la PR 16 (830b6ab) : F02 graines 1 à 3 (85,35 / 85,50 / 85,20) et M02 graines 1 et 2 (95,22 /
94,95). M02 graine 3, F01 et F03 : scores du matin, pas rejoués avec la correction.

**PR 17** (abc9cc6, fiche par drone, posée sur la PR 16), comparée à la PR 16 sur les mêmes graines :

| Partie | Matin | PR 16 | PR 17 |
|---|---|---|---|
| F02 graine 2 | 70,45 | 85,50 | 85,50 |
| F02 graine 3 | 74,20 | 85,20 | 85,20 |
| M02 graine 1 | 95,09 | 95,22 | 95,34 |

Avec ces parties à la place de celles de la PR 16 : M02 95,32, F02 85,35, moyenne des cartes 92,85. Pas de régression ;
l'expiration de l'orange ne s'est déclenchée dans aucune des trois, son effet n'est donc pas mesuré.

La suite du rapport décrit la série du matin, avant correction.

## En bref

- **F01, F03 et M02 montent**, tout le monde est sauvé et tous les drones vivants rentrent. Le plus gros gain est F01
  graine 2 : 84,77 -> 95,13, dix drones rentrés sur dix (cinq le 20/12).
- **F02 baisse nettement** : 85,35 -> 76,65. Graine 1 normale, graines 2 et 3 à 70,45 et 74,20.
- À cause de F02, la moyenne des quatre cartes recule de 0,6 point.

| Carte | Moyenne avant | Moyenne après | Écart | Maximum théorique | Reste jusqu'au maximum | Dernier ramené après (maximum) |
|---|---|---|---|---|---|---|
| M02 (5) | 94.95 | 95.18 | +0.23 | 96.32 | 1.14 | 1392 (842) |
| F01 (3) | 90.63 | 95.34 | +4.71 | 96.48 | 1.14 | 3231 (2538) |
| F02 (3) | 85.35 | 76.65 | -8.70 | 85.50 | 8.85 | 5256 (2971) |
| F03 (3) | 93.90 | 95.37 | +1.47 | 96.85 | 1.48 | 3150 (2267) |
| **Moyenne des cartes** | 91.21 | 90.64 | -0.57 | 93.79 | 3.15 | |

## Le problème de F02 : la zone mortelle n'est pas confirmée

Constaté dans les boîtes noires :

- Graine 2 : cinq morts, dont quatre à la même entrée de la zone mortelle (pas 232, 523, 1492 et 1737). Un témoin
  regarde l'épave pendant 150 pas puis abandonne ; aucune épave n'est jamais confirmée et le soupçon tombe. Ensuite
  deux porteurs font des allers-retours à côté de la zone sans passer : l'un meurt à son bord après 1788 pas de portage,
  l'autre porte encore son blessé à la limite de pas, après 2316.
- Graine 3 : trois morts au même endroit (pas 179, 900 et 964). Aucun témoin, aucune épave confirmée. Exploration
  arrêtée à 89,5 %, les drones restent en file au sud de la zone jusqu'au retour.
- Graine 1, et les trois parties F02 du 20/12 : épave confirmée au plus tard au pas 990, un seul mort.
- Sur M02 la zone est confirmée à chaque partie, mais par moins de drones qu'avant : 1 à 3 confirmations par partie,
  contre 4 à 7 le 20/12.

**Causes** (parties rejouées avec le détail des épaves), corrigées dans `zones.py` (830b6ab) :

- `MUTE_MAX` (0599797, 21/12) : plus de deux muets était lu comme une coupure radio générale. Sur F02, le drone qui
  arrive à la zone n'entend plus personne : il voyait l'épave 15 à 17 pas, sans orange ni rouge, puis entrait. Retiré.
- Un porteur voyait l'épave dans la bulle du soupçon, mais partait avant les 30 pas de silence : preuve perdue. Gardée.
- Le témoin attendait de côté (ffed8cd, 21/12), où le mur de la porte cache l'épave. Il se met dans l'axe s'il arrive du
  même côté que le mort.
- Le soupçon tombait après 600 pas sans preuve : le drone suivant mourait 117 et 365 pas plus tard. Retiré.
- Les muets étaient comparés en nombre aux groupes d'épaves : chaque muet est maintenant jugé à sa dernière position.

Résultat : un seul mort par partie F02, zone confirmée aux pas 560 (graine 2) et 212 (graine 3). Données :
`zone_f02_2026-12-24/` dans le dossier du projet.

## Partie par partie

| Partie | Score avant | Score après | Écart | Sauvés avant | Sauvés après | Rentrés avant | Rentrés après | Plus petite marge (pas) | Pas joués / limite | Morts (drone au pas) |
|---|---|---|---|---|---|---|---|---|---|---|
| M02_g1 | 95.10 | 95.09 | -0.01 | 6/6 | 6/6 | 9/9 | 9/9 | 307 | 2057 / 5000 | d0 à 168 |
| M02_g2 | 95.07 | 95.20 | +0.13 | 6/6 | 6/6 | 9/9 | 9/9 | 313 | 1884 / 5000 | d6 à 169 |
| M02_g3 | 94.57 | 95.68 | +1.11 | 6/6 | 6/6 | 9/9 | 9/9 | 283 | 1857 / 5000 | d6 à 184 |
| M02_g4 | 95.20 | 94.99 | -0.21 | 6/6 | 6/6 | 9/9 | 9/9 | 322 | 2004 / 5000 | d4 à 124 |
| M02_g5 | 94.83 | 94.96 | +0.13 | 6/6 | 6/6 | 9/9 | 9/9 | 444 | 2296 / 5000 | d9 à 124 |
| F01_g1 | 95.68 | 95.10 | -0.58 | 14/14 | 14/14 | 10/10 | 10/10 | 203 | 4145 / 7200 | aucun |
| F01_g2 | 84.77 | 95.13 | +10.36 | 14/14 | 14/14 | 5/10 | 10/10 | 385 | 4355 / 7200 | aucun |
| F01_g3 | 91.45 | 95.79 | +4.34 | 14/14 | 14/14 | 10/10 | 10/10 | 375 | 4010 / 7200 | aucun |
| F02_g1 | 85.20 | 85.30 | +0.10 | 19/20 | 19/20 | 9/9 | 9/9 | 246 | 5130 / 7200 | d7 à 202 |
| F02_g2 | 85.40 | 70.45 | -14.95 | 19/20 | 17/20 | 9/9 | 4/5 | 1107 | 7199 / 7200 | d9 à 232, d8 à 523, d1 à 1492, d2 à 1737, d6 à 6833 |
| F02_g3 | 85.44 | 74.20 | -11.24 | 19/20 | 17/20 | 9/9 | 7/7 | 420 | 7151 / 7200 | d3 à 179, d5 à 900, d8 à 964 |
| F03_g1 | 95.08 | 95.29 | +0.21 | 21/21 | 21/21 | 10/10 | 10/10 | 537 | 3736 / 7200 | aucun |
| F03_g2 | 92.03 | 95.57 | +3.54 | 21/21 | 21/21 | 10/10 | 10/10 | 245 | 3209 / 7200 | aucun |
| F03_g3 | 94.60 | 95.25 | +0.65 | 21/21 | 21/21 | 10/10 | 10/10 | 607 | 3723 / 7200 | aucun |

« Rentrés » : drones vivants dans la zone de retour à la fin. « Marge » : pas entre l'entrée définitive du dernier drone
et la fin de la partie.

**Durée** : la limite est bien de 7200 pas sur les cartes F et 5000 sur M02. Une partie s'arrête avant quand tous les
drones sont dans la zone de retour, sans mission, depuis 200 pas (700 s'ils ne sont pas tous garés).

## M02 (5 parties)

| Partie | Score | Sauvés | Morts | Pas du dernier ramené | Pas joués | Explo % | Santé rendue % | Vie perdue |
|---|---|---|---|---|---|---|---|---|
| M02_g1 | 95.09 | 6/6 | 1 | 1431 | 2058 | 100.0 | 89.8 | 1 |
| M02_g2 | 95.20 | 6/6 | 1 | 1397 | 1885 | 100.0 | 90.0 | 1 |
| M02_g3 | 95.68 | 6/6 | 1 | 1158 | 1858 | 100.0 | 90.0 | 0 |
| M02_g4 | 94.99 | 6/6 | 1 | 1479 | 2005 | 100.0 | 89.8 | 1 |
| M02_g5 | 94.96 | 6/6 | 1 | 1496 | 2297 | 100.0 | 89.8 | 1 |
| **Moyenne** | **95.18** | 6.0 | 1.0 | 1392 | 2021 | 100.0 | 89.9 | 1 |

## F01 (3 parties)

| Partie | Score | Sauvés | Morts | Pas du dernier ramené | Pas joués | Explo % | Santé rendue % | Vie perdue |
|---|---|---|---|---|---|---|---|---|
| F01_g1 | 95.10 | 14/14 | 0 | 3416 | 4146 | 100.0 | 99.2 | 3 |
| F01_g2 | 95.13 | 14/14 | 0 | 3433 | 4356 | 100.0 | 99.5 | 2 |
| F01_g3 | 95.79 | 14/14 | 0 | 2845 | 4011 | 100.0 | 98.8 | 5 |
| **Moyenne** | **95.34** | 14.0 | 0.0 | 3231 | 4171 | 100.0 | 99.2 | 3 |

## F02 (3 parties)

| Partie | Score | Sauvés | Morts | Pas du dernier ramené | Pas joués | Explo % | Santé rendue % | Vie perdue |
|---|---|---|---|---|---|---|---|---|
| F02_g1 | 85.30 | 19/20 | 1 | 4886 | 5131 | 100.0 | 89.0 | 4 |
| F02_g2 | 70.45 | 17/20 | 5 | 5255 | 7200 | 100.0 | 39.8 | 4 |
| F02_g3 | 74.20 | 17/20 | 3 | 5628 | 7152 | 89.5 | 69.0 | 5 |
| **Moyenne** | **76.65** | 17.7 | 3.0 | 5256 | 6494 | 96.5 | 65.9 | 4 |

## F03 (3 parties)

| Partie | Score | Sauvés | Morts | Pas du dernier ramené | Pas joués | Explo % | Santé rendue % | Vie perdue |
|---|---|---|---|---|---|---|---|---|
| F03_g1 | 95.29 | 21/21 | 0 | 3281 | 3737 | 100.0 | 99.2 | 3 |
| F03_g2 | 95.57 | 21/21 | 0 | 2938 | 3210 | 100.0 | 98.2 | 7 |
| F03_g3 | 95.25 | 21/21 | 0 | 3231 | 3724 | 100.0 | 98.8 | 5 |
| **Moyenne** | **95.37** | 21.0 | 0.0 | 3150 | 3557 | 100.0 | 98.7 | 5 |


## Maximum théorique (modèle oracle)

Repris de `docs/comparaison.md` § 2 et 3 (07/12) et `docs/serie_e9db78b_2026-12-04.md` § 5, pas recalculé.

- Hypothèses : carte et blessés connus au pas 0, trajets parfaits, aucun bouchon ni choc, 10 drones, tous les blessés
  atteignables sauvés (F02 : 19 sur 20), exploration 100 %, un drone perdu par zone mortelle (F02 et M02).
- Zones : calculé avec la zone mortelle contournée sur F02 et M02. F01 et F03 n'ont pas de zone mortelle, même avec
  toutes les zones ; leurs zones sans radio ou sans GPS ne changent rien pour ce modèle. Limites de 7200 et 5000 pas.
  La comparaison est donc valable.
- Réserve : les vitesses (3,3 / 3,4 / 2,4 px par pas) sont celles de l'ancien agent `swarm`. Si agent_slam finit 12 à
  17 % plus tôt avec les siennes, le maximum monte d'environ 0,4 à 0,6 point sur F01 et F03 et de 0,2 à 0,3 sur M02.
  Il ne change pas sur F02, où la vitesse ne compte pas (un blessé inatteignable).

## À surveiller

Murs faux en fin de partie sur M02 : 3,7 % en moyenne (1,4 à 4,9), contre 1,7 % le 20/12. Sur l'image finale de la
graine 2, aucun faux mur dans les pièces.

## Données

Dossier du projet, `eval_main_2026-12-24/` : `parties/` (sorties et boîtes noires), `videos/` (debug et simulateur,
graines 1 et 2 de chaque carte). Commandes : `perf/eval_main/run_all.sh`, `resume.py`, `comparer.py`.
