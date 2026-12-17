# Écart dynamique des garés (branche claude/project-thread-lmvxh7), 2026-12-17

Voir `docs/routes_base.md`. Parties : `--brain enchere --walltime 100000 --steps 0`, vidéo debug pour M02 s7, F01 s11, F03 s7.

| Partie | avant l7qhz3 (main 28d8553) | main actuel (2213317) | cette branche |
|---|---:|---:|---:|
| M02 graine 3 (3 zones) | 95,62 | 92,58 | 94,60 |
| M02 graine 7 | 93,38 | 92,33 | 94,33 |
| M02 graine 11 | 94,98 | 92,81 | 95,45 |
| F01 graine 11 (NO_COM) | 93,68 | 92,30 | 94,25 |
| F03 graine 7 (NO_GPS) | 94,37 | 92,13 | **83,47** (20/21 sauvés, 0 écart porteur dans la partie : à analyser) |
| F02 | non rejouée | | |

`sanszones/` : première série M02 sans zones (les zones n'étaient pas passées au banc), 98,0 chaque fois, sans vie perdue.
Pas d'analyse ni de queue de dépose faites (demande d'Alexandre : commit d'abord).

## Correction après retour d'Alexandre (écart qui ne bougeait pas sur MapDepose01)

MapDepose01 (centre et murs de F01) : 20 « écart impossible » et un point de dépose éloigné. Causes trouvées :
- marge de 80 px autour du centre de secours pour les points d'écart : aucun point libre dans le couloir (retirée) ;
- couloir de 44 px (36 px maintenant), règle « même côté de la route » (remplacée par : on ne se rapproche pas de la route
  en chemin), grille calée sur les places (remplacée par une grille de 36 px calée sur le centre des places) ;
- la « foule » de `Hand._drop_point` comptait les garés (+210 px par garé près d'une face) : les porteurs évitaient les
  faces proches du centre, là où sont les places. Seuls comptent maintenant les drones qui portent ou bougent.

| Partie | avant correction | après |
|---|---:|---:|
| MapDepose01 graine 7 | 96,75 (2 pv, 20 écarts impossibles) | 96,94 (0 pv, 1 écart impossible) |
| MapDepose01 graines 3 / 11 | | 95,66 / 95,40 |
| M02 graine 7 | 94,33 | 94,93 |
| F01 graine 11 | 94,25 (16 pv perdus) | 94,52 (5 pv perdus) |

Les 16 pv de F01 avant correction : 9 pv en porteurs collés à un mur loin de la base (y ≈ 525), dont 6 pour un seul drone
bloqué ~150 pas à (-307, 525) (blessé contre le mur, le drone tourne). Hors parking, à traiter à part.
