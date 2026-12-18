> Version rédigée et complète (versions du code, commandes, problèmes trouvés, à faire) : `docs/serie_e9db78b_2026-12-04.md`.

# Comparaison avec le challenge (finales 2025-26) et avec le maximum possible, commit e9db78b, 2026-12-04

Autres équipes : `perf/COMPETITION.md` (moyenne de 2 parties officielles). Nous : **une partie, une graine**, sur cette
machine (01 g11, 02 et 03 g7). **106 a le meilleur score du challenge sur les 6 configurations.**

## 1. Scores, toutes configurations

| Configuration | Max possible | Nous | **106 (meilleur partout)** | 112 | 119 | 102 | 105 | 117 | Nous − 106 |
|---|---|---|---|---|---|---|---|---|---|
| 01 sans zones | 96,48 | **92,47** | **85,2** | 82,2 | 70,8 | 35,5 | 24,2 | 21,1 | +7,3 |
| 01 sans radio | 96,48 | **93,68** | 79,6 | 78,4 | 61,9 | 29,4 | 24,5 | 23,9 | +14,1 |
| 02 sans zones | 87,50 | **86,98** | **83,9** | 80,5 | 68,0 | 37,9 | 21,9 | 62,4 | +3,1 |
| 02 mortelle | 85,50 | **85,22** | 64,8 | 54,0 | 46,5 | 23,0 | 18,0 | 23,1 | +20,4 |
| 03 sans zones | 96,85 | **94,47** | **84,9** | 63,8 | 80,2 | 46,0 | 34,7 | 60,6 | +9,6 |
| 03 sans GPS | 96,85 | **94,68** | 51,1 | 50,4 | 47,3 | 35,8 | 29,2 | 14,9 | +43,6 |
| M02 toutes zones (hors challenge) | 96,32 | 95,08 | | | | | | | |

« Évaluation » officielle des finales : 106 74,9 ; 112 68,2 ; 119 62,4 ; 102 34,6 ; 117 34,3 ; 105 25,4.

## 2. Détail par composante

« Meilleur du challenge » : la meilleure valeur de chaque composante parmi 106, 112 et 119 (seules équipes détaillées).

| Configuration | Qui | Sauvés % | Exploration % | Santé rendue % | Vitesse | Score |
|---|---|---|---|---|---|---|
| 01 sans radio | Max possible | 100 | 100 | 100 | 64,8 | 96,48 |
| | **Nous** | 100 | 99,0 | 94,3 | 50,3 | **93,68** |
| | 106 | 89,3 | 94,2 | 77,5 | 6,0 | 79,6 |
| | Meilleur du challenge | 96,4 (112) | 99,0 (112) | 77,5 (106) | 6,0 (106) | 79,6 (106) |
| 02 mortelle | Max possible | 95 | 100 | 90 | 0 | 85,50 |
| | **Nous** | 95 | 99,8 | 88,8 | 0 | **85,22** |
| | 106 | 70,0 | 92,0 | 57,0 | 0 | 64,8 |
| | Meilleur du challenge | 72,5 (112) | 92,0 (106) | 57,0 (106) | 0 | 64,8 (106) |
| 03 sans GPS | Max possible | 100 | 100 | 100 | 68,5 | 96,85 |
| | **Nous** | 100 | 99,2 | 98,8 | 50,9 | **94,68** |
| | 106 | 59,5 | 97,6 | 9,1 | 0 | 51,1 |
| | Meilleur du challenge | 61,9 (112) | 99,6 (119) | 9,1 (106) | 0 | 51,1 (106) |
| 01 sans zones | Max possible | 100 | 100 | 100 | 64,8 | 96,48 |
| | **Nous** | 100 | 98,3 | 93,5 | 41,0 | **92,47** |
| | 106 | 96,4 | 99,1 | 80,3 | 10,6 | 85,2 |
| 02 sans zones | Max possible | 95 | 100 | 100 | 0 | 87,50 |
| | **Nous** | 95 | 99,4 | 98,0 | 0 | **86,98** |
| | 106 | 92,5 | 99,7 | 88,4 | 0 | 83,9 |
| 03 sans zones | Max possible | 100 | 100 | 100 | 68,5 | 96,85 |
| | **Nous** | 100 | 99,0 | 97,2 | 52,1 | **94,47** |
| | 106 | 97,6 | 99,8 | 79,6 | 2,0 | 84,9 |

Score = 50 % sauvés + 20 % exploration + 20 % santé rendue + 10 % vitesse (vitesse seulement si tout est sauvé).

## 3. Nous contre les bornes

| Carte | Max possible | Nous | Part du max | Écart (points) : sauvés / exploration / santé / vitesse |
|---|---|---|---|---|
| M02 | 96,32 | 95,08 | 98,7 % | 1,24 : 0 / 0,10 / 0,04 / 1,09 |
| 01 sans radio | 96,48 | 93,68 | 97,1 % | 2,80 : 0 / 0,20 / 1,14 / 1,45 |
| 02 mortelle | 85,50 | 85,22 | 99,7 % | 0,28 : 0 / 0,04 / 0,24 / non comptée |
| 03 sans GPS | 96,85 | 94,68 | 97,8 % | 2,17 : 0 / 0,16 / 0,24 / 1,76 |
| 01 sans zones | 96,48 | 92,47 | 95,8 % | 4,01 : 0 / 0,34 / 1,30 / 2,38 |
| 02 sans zones | 87,50 | 86,98 | 99,4 % | 0,52 : 0 / 0,12 / 0,40 / non comptée |
| 03 sans zones | 96,85 | 94,47 | 97,5 % | 2,38 : 0 / 0,20 / 0,56 / 1,64 |

Dernier sauvetage (pas) :

| Carte | Transport seul (borne) | Modèle qui explore et rapporte (radio 250, 8 graines) | Nous | Nous / borne | Nous / modèle |
|---|---|---|---|---|---|
| M02 | 842 | 981 | 1385 | 1,64 | 1,41 |
| 01 | 2538 | 3120 | 3579 | 1,41 | 1,15 |
| 02 mortelle | 2971 | 4611 | 5392 | 1,81 | 1,17 |
| 03 sans GPS | 2267 | 2988 | 3538 | 1,56 | 1,18 |
| 01 sans zones | 2538 | 3120 | 4246 | 1,67 | 1,36 |
| 03 sans zones | 2267 | 2988 | 3449 | 1,52 | 1,15 |
| 02 sans zones | (borne sans zone mortelle non calculée) | | 3877 | | |

**Hypothèses du maximum :** tous les blessés atteignables sauvés (02 : 19/20) ; exploration 100 % ; un drone perdu par
zone mortelle, les autres rentrés intacts ; dernier sauvetage à la borne « transport seul » de `perf/modele` (carte et
blessés connus au pas 0, vitesse mesurée sur le vrai agent). Modèle hors simulateur (trajectoires parfaites, aucun
bouchon ni faux blessé) : `debug_export/reference/serie_finale.txt`.

## 4. Temps de calcul

| Partie | Total | Moyenne par pas | Pas > 0,2 s | Limite officielle 1440 s |
|---|---|---|---|---|
| 01 | 1367 s | 0,232 s | 33 % | pas atteinte (marge 73 s) |
| 02 | 1211 s | 0,216 s | 25 % | pas atteinte |
| 03 | 1397 s | 0,368 s | 45 % | pas atteinte (marge 43 s) |

Mesuré avec 2 parties en parallèle (hors écriture vidéo) ; la 03 a tourné en partie à côté de la partie « information
parfaite », ce qui a pu la ralentir. La moyenne dépasse 0,2 s par pas : nos parties tiennent dans
les 1440 s parce qu'elles finissent avant 7200 pas.

**Attention :** la 01 sans zones finit plus tard que la 01 sans radio (4246 contre 3579) : le 14ᵉ blessé arrive au pas 4246
(13ᵉ au pas 2901), avec 26 points de vie perdus (23 avec la zone). Une graine, à vérifier.

## 5. Information parfaite (02 mortelle, g7, `perf/oracle_run.py`)

Carte vraie, blessés libres et zone mortelle connus d'avance, radio infinie ; vrai agent. L'exploration n'a plus de
sens (87,6 %, aucune mission EXPLORE) : seuls comptent les sauvetages.

| | Normal (02 mortelle) | Information parfaite | Borne transport seul |
|---|---|---|---|
| Blessés sauvés | 19/20 | 19/20 | 19/20 |
| 5ᵉ sauvetage (pas) | 1608 | 1282 | |
| 10ᵉ | 2610 | 1914 | |
| 15ᵉ | 3972 | 3088 | |
| Dernier (19ᵉ) | 5392 | 4330 | 2971 |
| Instant moyen d'un sauvetage | 2664 | 2018 | |
| Dernier / borne | 1,81 | 1,46 | 1,00 |
| Points de vie perdus | 5 | 4 | |
| Drones morts | 1 | 0 | |

Savoir tout d'avance gagne 1062 pas sur le dernier sauvetage (20 %) et 646 pas sur l'instant moyen (24 %). Il reste
1359 pas entre cette partie et la borne : exécution, trafic et répartition des tâches, pas la recherche. Missions
GOTO_WOUNDED : 134 contre 63 CARRY (normal : 80 et 60) ; ce sont des changements de cible, pas des trajets ratés : non interprété.

## Réserves

- **Temps de calcul des parties sans zone et de l'information parfaite : non valides.** Le PC s'est mis en veille
  pendant la série (durées totales de plusieurs jours dans les journaux) : `timing` et `walltime_cut` y sont faux. Les
  scores et les instants de sauvetage ne sont pas touchés (le code de l'agent ne lit pas l'horloge). Seule la 03 sans
  zones a un temps propre : 614 s, 0,166 s par pas.

- Une graine contre une moyenne de 2 parties.
- Les cartes du dépôt peuvent différer de celles de l'évaluation (blessés mobiles, positions de départ, zones).
- Les autres équipes ont été évaluées sur la machine des organisateurs.
