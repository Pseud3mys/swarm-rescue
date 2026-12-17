# Validation de la fusion des 4 branches (2026-12-17) : main = les 3 premières, cpaqiu écartée (régression)

Branche d'intégration `claude/project-thread-6dvmx6`, depuis `main` @ `28d8553`, fusion dans l'ordre :
`oosj3s` (missions IDLE / RETOUR), `l7qhz3` (routes annoncées, garés qui s'écartent ; conflit body.py : constantes
`RETURN` gardées + `_shift`), `n3aexg` (visées fantômes ; conflit d'import enchere.py), `cpaqiu` (blessés en poids dans la
route, règle porteur coupée, sans conflit).

Tests : `tests/agent_slam` 120/120. Parties : `--brain enchere --walltime 100000 --steps 0`, `SWARM_RESCUE_USE_SHADERS=false`
sous `xvfb-run` (libEGL à installer pour la vidéo debug : `apt-get install libegl1 libgl1`). Parties reproductibles.

## Fusion contre main (même graine, même carte, mêmes zones)

| Partie | main | fusion | bisection |
|---|---:|---:|---|
| M02 graine 7 | 93,38 | 92,33 | oosj3s 95,16 ; l7qhz3 93,38 ; n3aexg 93,38 ; cpaqiu 95,20 ; oosj+l7 93,16 |
| M02 graine 11 | 94,98 | 92,81 | oosj+l7(+n3) 95,18 ; cpaqiu 95,41 |
| M02 graine 3 | 95,62 | 92,58 | cpaqiu 94,80 |
| M02 graine 5 | 94,68 | 92,64 | oosj+l7+n3 93,11 |
| M02 graine 9 | 94,67 | 94,11 | oosj+l7+n3 95,06 |
| M02 graine 13 | 92,69 | 93,44 | oosj+l7+n3 93,26 |
| **M02 moyenne (6)** | **94,34** | **92,99** | |
| F01 graine 11 | 93,68 | 92,30 | |
| F02 graine 7 | n/a | 85,49 | (réf. veille 85,43) |
| F03 graine 7 | 94,37 | 92,13 | cpaqiu seule 95,73 |
| G01 graine 7 (NO_COM, KILL) | non rejouée | 59,87 : 26/31 sauvés, 10 morts | |

## Lecture

- La fusion perd ~1,3 pt sur M02 (5 graines sur 6), 1,4 sur F01, 2,2 sur F03. Aucune branche seule ne le fait (cpaqiu
  seule : M02 95,1 en moyenne sur 3 graines, F03 95,73) : c'est une interaction.
- Les parties perdent de la santé de blessé (santé rendue 79 % au lieu de 89 %) et `cpaqiu` dans la fusion ralentit F03
  (dernier sauvetage 5626 au lieu de 3983).
- `SLAM_SOFT=0` (poids de blessés non vus coupés) sur la fusion : 93,36 / 94,59 / 92,41 (graines 7, 11, 3), moyenne
  93,45 : ça n'explique qu'une partie.
- Suspect à étudier : `cpaqiu` (avoid.py : `rest_step`, `soft_bodies`) en présence des missions IDLE/RETOUR et des routes
  annoncées de `l7qhz3` (déplacement lent des garés).
- Le bruit d'une graine est de ±1,5 pt (une santé de blessé = 10 pts de santé rendue) : seule la moyenne compte.

Vidéos debug dans `videos/` (m02 s7, f01 s11, f02 s7, f03 s7, g01 s7), boîtes noires et logs à côté, bisection dans
`bisect/`, contrôles main dans `main/`.
