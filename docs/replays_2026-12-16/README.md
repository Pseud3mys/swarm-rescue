# Validation de la fusion des étapes 1 à 5 du plan d'unification (2026-12-16)

Branche d'intégration `claude/project-thread-b5dxhz`, depuis `main` @ `4e5aafc`, fusion dans l'ordre :
`3ptknr` (conduite, route, trafic, étapes 1-2, avec la règle C), `v1j6g2` (couverture, frontières, étape 3),
`fz95eh` (socle comm, étape 4), `gbaqlb` (zones, étape 5). Ensuite : retrait de `config.comm_budget`, canal `zcell`
(étape 4 point 4, à la place de `("in", …)`), et `COV_BODY` branché sur les soupçons de `zones.py` (`body_visited`).
Les étapes 6 et 7 ne sont pas commencées.

Toutes les parties : `--brain enchere`, `--walltime 100000`. Vidéos debug dans `videos/`, boîtes noires
(`.bb.jsonl.gz`, lisibles avec `perf/slam/bb.py`) et logs texte à côté.

| Partie | Carte | Zones | Graine | Score | Sauvés | Morts | Dernier sauvetage | Réf. |
|---|---|---|---:|---:|---:|---:|---:|---|
| `m02_fusion` (vidéo) | MapMedium02 | NO_COM, NO_GPS, KILL | 7 | 94.37 | 6/6 | 1 | 1737 | main 93.54 |
| `m02_s7_sansvideo` | MapMedium02 | NO_COM, NO_GPS, KILL | 7 | 95.26 | 6/6 | 1 | 1344 | main 93.54 |
| `m02_s11_sansvideo` | MapMedium02 | NO_COM, NO_GPS, KILL | 11 | 95.11 | 6/6 | 1 | 1395 | main 93.30 |
| `f01_fusion` (vidéo) | MapFinal_2025_26_01 | NO_COM | 11 | 92.27 | 14/14 | 0 | 3838 | 93.73 (série du 14/12) |
| `f02_fusion` (vidéo) | MapFinal_2025_26_02 | NO_COM, NO_GPS, KILL | 7 | 85.35 | 19/20 | 1 | 5494 | 85.20 |
| `f03_fusion` (vidéo) | MapFinal_2025_26_03 | NO_GPS | 7 | 94.27 | 21/21 | 0 | 3872 | 86.79 |

Notes :
- M02 : la seule mort est le premier drone entré dans la KillZone (pas ~150-200) ; épave confirmée ~30 pas après,
  reçue par tous. La chute à 77.57 vue sur `3ptknr` seul (graine 7, porteur bloqué en « depose ») ne se reproduit pas.
- MapBouchon01 graine 7 (sans vidéo) : 90.73, 14/14, aucune paire de drones à moins de 30 px.
- Avec la vidéo debug, un processus monte à ~4,3 Go vers le pas 4000 : quatre parties en parallèle saturent 16 Go.
