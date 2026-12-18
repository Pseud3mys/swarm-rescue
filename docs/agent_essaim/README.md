# Référence stable de l’agent `swarm`

Cette archive est la **base de comparaison long terme** pour l’agent réel `swarm` : elle rassemble la série complète
jouée du 4 décembre 2026 et ses journaux, boîtes noires, vidéos et sorties console.

- Identifiant de la série : `e9db78b_2026-12-04` (nom du dossier de run).
- Version de comportement évaluée : commit `a846c3b`.
- Archive complète : [`baseline_stable_swarm_e9db78b_2026-12-04/`](baseline_stable_swarm_e9db78b_2026-12-04/).
- Analyse et résultats détaillés : [`docs/serie_e9db78b_2026-12-04.md`](../serie_e9db78b_2026-12-04.md).
- Copie de travail d’origine, ignorée par git : `debug_export/run_e9db78b_2026-12-04/`.

## Scores de référence par carte

Scores officiels rapportés par `record_debug`. Chaque configuration n’a qu’une graine ; ce sont des points de
comparaison, pas des moyennes statistiques.

| Carte | Configuration | Graine | Sauvés | Exploration | Santé rendue | Vitesse | Score |
|---|---|---:|---:|---:|---:|---:|---:|
| `MapMedium02` (M02) | Toutes zones | 7 | 6/6 | 99,5 % | 89,8 % | 72,3 | **95,08** |
| `MapFinal_2025_26_01` (F01) | Sans radio | 11 | 14/14 | 99,0 % | 94,3 % | 50,3 | **93,68** |
| `MapFinal_2025_26_02` (F02) | Zone mortelle | 7 | 19/20 | 99,8 % | 88,8 % | 0 | **85,22** |
| `MapFinal_2025_26_03` (F03) | Sans GPS | 7 | 21/21 | 99,2 % | 98,8 % | 50,9 | **94,68** |
| `MapFinal_2025_26_01` (F01) | Sans zones | 11 | 14/14 | 98,3 % | 93,5 % | 41,0 | **92,47** |
| `MapFinal_2025_26_02` (F02) | Sans zones | 7 | 19/20 | 99,4 % | 98,0 % | 0 | **86,98** |
| `MapFinal_2025_26_03` (F03) | Sans zones | 7 | 21/21 | 99,0 % | 97,2 % | 52,1 | **94,47** |

Le score combine les blessés sauvés, l’exploration, la santé rendue et la vitesse. Sur F02, un blessé est
inatteignable dans le centre de secours ; le score de vitesse est donc nul. Voir le rapport de série pour la formule,
les comparaisons au challenge et aux bornes, ainsi que les réserves.

## Comment comparer un nouveau run

1. Reprendre la même carte, les mêmes zones et, pour une comparaison directe, la même graine.
2. Comparer le score total **et** ses composantes ; une configuration différente n’est pas une comparaison à l’identique.
3. Rejouer plusieurs graines avant de conclure : cette référence n’en contient qu’une par configuration.
4. Ajouter les nouveaux runs dans un dossier daté distinct et ne remplacer cette référence qu’après validation d’une
   nouvelle version stable.

Cette référence concerne l’agent `swarm`, pas les expérimentations de `agent_slam`. Les résultats de ce dernier sont
consignés séparément dans les notes datées, par exemple [`docs/serie_f314194_2026-12-14.md`](../serie_f314194_2026-12-14.md).
