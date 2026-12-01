## Étape 4 : passages et prudence des zones mortelles (29 novembre 2026)  ·  AVANT la mise à jour collisions

**Ce qui a été fait depuis l'étape 3** (5 commits) :
- **Zones mortelles** : prudence avant preuve (ralentir vers un drone vu non annoncé), épave reconnue à chaque pas, zone provisoire puis confirmée.
- **Passages** (`keypoints`) : classes « un / deux / large » mesurées sur la carte, règle de passage par classe et par sens, marge réduite.
- Travail du TD SLAM (rendu).

**État de l'agent : c'est le code de la nuit du 29/11**, la référence AVANT la mise à jour collisions (finales 2025-26, cartes 01 / 02 / 03, toutes zones, score officiel). Sur les mêmes parties que la série finale : F01 sans radio g11 75,8 (131 points de vie perdus), F02 toutes zones g7 82,5 (60), F03 toutes zones g7 91,1 (56). Résultats complets : `debug_export/ref_avant_collision__nuit_2026-11-29_finales`.

Commits : `git log --oneline etape-3-taches-zones..etape-4-passages-zones-mortelles`. Historique par thème : `docs/HISTORIQUE.md`.
