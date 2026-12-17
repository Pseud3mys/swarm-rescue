# Vidéos de la fusion des 4 branches + décoincement du porteur (2026-12-17)

Code : main après fusion de d7vaxx (file, glisser à droite, décoincement), lmvxh7 (parking, écart), tjnu6l (zones diffusées), PR 2 (régions partagées).
Lancement : `--brain enchere --walltime 100000 --steps 0`, `SWARM_RESCUE_USE_SHADERS=false`, sous `xvfb-run`, vidéo `--debug-video`.

| Partie | Résultat |
|---|---|
| F01 graine 11, 3 zones | 13/14 sauvés, vie perdue 6, 4002 pas |
| F02 graine 7, 3 zones | 19/20 sauvés, vie perdue 1, 1 mort, 5386 pas |
| F03 graine 7, 3 zones | 21/21 sauvés, vie perdue 5, 3424 pas |
| G01 graine 7, 3 zones | 31/31 sauvés, vie perdue 2, 5 morts, 9729 pas |
| G01 graine 7, sans zone | tuée par manque de mémoire vers le pas 6000 (pas de vidéo ici) |
