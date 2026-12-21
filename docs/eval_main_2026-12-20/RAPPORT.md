# Évaluation de agent_slam sur main (toutes zones, réglages par défaut)

## M02 (5 parties)

| Partie | Score | Sauvés | Morts | Pas du dernier ramené | Pas joués | Explo % | Santé rendue % | Vie perdue |
|---|---|---|---|---|---|---|---|---|
| M02_g1 | 95.10 | 6/6 | 1 | 1424 | 1854 | 100.0 | 89.8 | 1 |
| M02_g2 | 95.07 | 6/6 | 1 | 1465 | 1872 | 100.0 | 90.0 | 0 |
| M02_g3 | 94.57 | 6/6 | 1 | 1641 | 2292 | 100.0 | 89.2 | 3 |
| M02_g4 | 95.20 | 6/6 | 1 | 1349 | 1998 | 100.0 | 89.5 | 2 |
| M02_g5 | 94.83 | 6/6 | 1 | 1557 | 2281 | 100.0 | 89.8 | 1 |
| **Moyenne** | **94.95** | 6.0 | 1.0 | 1487 | 2059 | 100.0 | 89.7 | 1 |

## F01 (3 parties)

| Partie | Score | Sauvés | Morts | Pas du dernier ramené | Pas joués | Explo % | Santé rendue % | Vie perdue |
|---|---|---|---|---|---|---|---|---|
| F01_g1 | 95.68 | 14/14 | 0 | 2787 | 7200 | 100.0 | 97.8 | 9 |
| F01_g2 | 84.77 | 14/14 | 0 | 3441 | 7200 | 100.0 | 47.8 | 11 |
| F01_g3 | 91.45 | 14/14 | 0 | 5222 | 6151 | 100.0 | 93.5 | 26 |
| **Moyenne** | **90.63** | 14.0 | 0.0 | 3817 | 6850 | 100.0 | 79.7 | 15 |

## F02 (3 parties)

| Partie | Score | Sauvés | Morts | Pas du dernier ramené | Pas joués | Explo % | Santé rendue % | Vie perdue |
|---|---|---|---|---|---|---|---|---|
| F02_g1 | 85.20 | 19/20 | 1 | 5092 | 5337 | 100.0 | 88.5 | 6 |
| F02_g2 | 85.40 | 19/20 | 1 | 5038 | 7090 | 100.0 | 89.5 | 2 |
| F02_g3 | 85.44 | 19/20 | 1 | 4605 | 5023 | 100.0 | 89.8 | 1 |
| **Moyenne** | **85.35** | 19.0 | 1.0 | 4912 | 5817 | 100.0 | 89.3 | 3 |

## F03 (3 parties)

| Partie | Score | Sauvés | Morts | Pas du dernier ramené | Pas joués | Explo % | Santé rendue % | Vie perdue |
|---|---|---|---|---|---|---|---|---|
| F03_g1 | 95.08 | 21/21 | 0 | 3174 | 7131 | 100.0 | 97.5 | 10 |
| F03_g2 | 92.03 | 21/21 | 0 | 4868 | 5280 | 100.0 | 94.0 | 24 |
| F03_g3 | 94.60 | 21/21 | 0 | 3811 | 4137 | 100.0 | 99.5 | 2 |
| **Moyenne** | **93.90** | 21.0 | 0.0 | 3951 | 5516 | 100.0 | 97.0 | 12 |


## Main mis à jour (commit c6a6212, allègement mémoire), toutes zones

| Partie | Score | Sauvés | Morts | Pas du dernier ramené | Santé rendue % |
|---|---|---|---|---|---|
| M02_g1 | 93.56 | 6/6 | 1 | 1193 | 79.8 |
| M02_g2 | 95.44 | 6/6 | 1 | 1229 | |
| M02_g3 | 95.01 | 6/6 | 1 | 1368 | |
| **Moyenne M02** | **94.67** | | | 1263 | |
| G01_g1 | 79.93 | 31/31 | 5 | 13822 | 45.8 |

Vidéos : main_maj/videos/G01_g1_debug.mp4 (46 Mo), G01_g1_sim.mp4 (469 Mo). Boîtes noires et sorties : main_maj/.

## Contenu du dossier

- `parties/` : sortie du banc de chaque partie (main d'avant c6a6212) et boîtes noires `.bb.jsonl.gz` ; `main_maj/` : idem pour le main mis à jour (c6a6212).
- `videos/` : vidéos de debug (F01 g1-g2, F02 g1-g2, F03 g1-g2, M02 g1-g2) et vidéos simulateur de M02 ; `main_maj/videos/` : debug G01.
- Vidéos simulateur des grandes cartes (100 à 470 Mo, au-dessus de la limite de 100 Mo de GitHub) : seulement dans le dossier du projet (`eval_main_2026-12-20/videos/`).
- Scripts : `perf/eval_main/` (`run_all.sh`, `run_maj.sh`, `run_grande*.sh`, `resume.py`). Limite : la référence essaim n'a qu'une partie par carte (graines 7 ou 11).
