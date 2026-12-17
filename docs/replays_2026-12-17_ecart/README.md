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
