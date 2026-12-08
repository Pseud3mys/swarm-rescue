# Scores des autres équipes (page des résultats de la compétition), pour comparaison

Score = 50 % blessés sauvés + 20 % exploration + 20 % santé des drones rentrés (zone de retour) + 10 % vitesse ;
vitesse > 0 seulement si 100 % sauvés et exploration > 97 % (`ScoreManager.compute_score`, repris par
`perf/record_debug.py` : `summary.score`, et `summary.walltime_cut` = pas et score si la limite de temps réel avait
coupé la partie).

## Évaluation intermédiaire du 29/01/2026 : carte ouverte (`MapOpen01`, reconstruite d'après la capture)

Moyenne de 3 parties. 2700 pas au plus ; temps réel 540 s au plus (soit 5 pas/s : 0,2 s par pas).

| Équipe | sans zones | avec zones (sans radio + mortelle) |
|---|---|---|
| 102 | 49,43 (50 % / 96 / 26 / 0) | 25,86 (17 % / 82 / 6 / 0) |
| 105 | 61,38 (75 % / 100 / 20 / 0) | 14,90 (2 % / 45 / 23 / 0, plantage 100 %) |
| 106 | 78,66 (92 % / 100 / 64 / 0) | 35,28 (30 % / 53 / 49 / 0) |
| 112 | 54,13 (49 % / 88 / 61 / 0) | 25,05 (19 % / 55 / 22 / 0) |
| 119 | 70,97 (94 % / 100 / 20 / 0) | **60,20** (74 % / 92 / 24 / 2) |

(entre parenthèses : sauvés / exploration / santé rendue / vitesse)

## Finales 2025-26 (`MapFinal_2025_26_01/02/03`)

Moyenne de 2 parties. 7200 pas au plus ; temps réel 24 min (1440 s) par partie.

| Équipe | 01 | 01 sans radio | 02 | 02 mortelle | 03 | 03 sans GPS | Évaluation |
|---|---|---|---|---|---|---|---|
| 102 | 35,5 | 29,4 | 37,9 | 23,0 | 46,0 | 35,8 | 34,6 |
| 105 | 24,2 | 24,5 | 21,9 | 18,0 | 34,7 | 29,2 | 25,4 |
| 106 | **85,2** | **79,6** | **83,9** | **64,8** | **84,9** | **51,1** | **74,9** |
| 112 | 82,2 | 78,4 | 80,5 | 54,0 | 63,8 | 50,4 | 68,2 |
| 117 | 21,1 | 23,9 | 62,4 | 23,1 | 60,6 | 14,9 | 34,3 |
| 119 | 70,8 | 61,9 | 68,0 | 46,5 | 80,2 | 47,3 | 62,4 |

Détail des meilleurs (sauvés / exploration / vitesse / santé rendue → score) :

| Configuration | 106 | 112 | 119 |
|---|---|---|---|
| 01 sans zones | 96,4 / 99,1 / 10,6 / 80,3 → 85,2 | 96,4 / 96,9 / 1,6 / 72,0 → 82,2 | 96,4 / 99,8 / 9,9 / 8,3 → 70,8 |
| 01 sans radio | 89,3 / 94,2 / 6,0 / 77,5 → 79,6 | 96,4 / 99,0 / 3,0 / 50,4 → 78,4 | 78,6 / 98,8 / 0 / 14,3 → 61,9 |
| 02 sans zones | 92,5 / 99,7 / 0 / 88,4 → 83,9 | 95,0 / 100 / 0 / 65,0 → 80,5 | 87,5 / 100 / 0 / 21,1 → 68,0 |
| 02 mortelle | 70,0 / 92,0 / 0 / 57,0 → 64,8 | 72,5 / 88,8 / 0 / 0 → 54,0 | 60,0 / 82,6 / 0 / 0 → 46,5 |
| 03 sans zones | 97,6 / 99,8 / 2,0 / 79,6 → 84,9 | 85,7 / 100 / 0 / 4,8 → 63,8 | 100 / 100 / 20,2 / 40,8 → 80,2 |
| 03 sans GPS | 59,5 / 97,6 / 0 / 9,1 → 51,1 | 61,9 / 97,2 / 0 / 0 → 50,4 | 52,4 / 99,6 / 0 / 5,8 → 47,3 |

À retenir : la santé rendue (20 %) départage les meilleurs (106 : 57 à 88 ; 119 : 0 à 41) : drones **vivants et
dans la zone de retour** à la fin. Le temps réel est une vraie limite : 1440 s pour 7200 pas = 0,2 s par pas.

## Comparaison de notre agent

Notre agent (`e9db78b`, 2026-12-04) sur ces scénarios, avec le maximum possible et les bornes de vitesse : `docs/serie_e9db78b_2026-12-04.md` (§ 4 et 5). Il passe devant 106 sur les 6 configurations des finales (une graine chacune).

## Évaluations intermédiaires 2026-27 (rendu du 2026-12-07)

Deux tests séparés, avec les limites de 2025-26 (celles de 2026-27 ne sont pas publiées) :

| Test | Plan | Limites | Notre agent (graine 42, une partie) |
|---|---|---|---|
| 1, navigation | `config/intermediate1_eval_plan.yml` | 2700 pas, 270 s | sans zones 97,0 ; sans GPS 97,0 (moins de 60 s utilisées) |
| 2, coordination | `config/intermediate2_eval_plan.yml` | 2700 pas, 540 s | sans zones 72 à 92 (estimé) ; sans radio + mortelle 72,5 (estimé) |

Intermédiaire 1 du 05/12/2025, meilleure équipe : 91,13 sans zones, 43,06 sans GPS (cartes non précisées sur le site).

Vitesse sur MapIntermediate02 : 4,5 à 5 pas/s sur la machine de dév. L'agent rentre selon la limite de **pas** seulement :
une coupure par le temps réel laisse les drones dehors (santé rendue 10 à 20 %).

## Intermédiaire 1, résultats officiels (page « Leaderboard FRA », lue le 2026-12-08)

Nous sommes l'équipe 21. Moyenne de 10 parties. 2700 pas, 270 s. Maximum atteignable environ 98 (sauvetage vers 540 pas).

| | sauvés / exploration / santé / vitesse → score | rang | meilleur |
|---|---|---|---|
| sans zones | 100 / 96 / 100 / 51 → 94,41 | 8 sur 15 | 97,99 (équipe 8) |
| sans GPS | 100 / 97 / 100 / 59 → 95,39 | 8 sur 15 | 97,87 (équipe 5) |

En local (graines 0-4) : 96,4 à 97,1, exploration 97,0 à 99,5, sauvetage en 764 à 826 pas. Trou principal : coin
bas droit (vers x=345, y=-210), vu au lidar (300 px) mais jamais approché à moins de 200 px (rayon du score).
Outil : `perf/explo_trous.py` ; parties dans `debug_export/intermediaire1_explo_2026-12-08/`.
