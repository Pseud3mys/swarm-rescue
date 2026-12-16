# Validation de la fusion des étapes 6 et 7 du plan d'unification (2026-12-16)

Branche d'intégration `claude/project-thread-jfc1v9`, depuis `main` @ `88f7ab9`, fusion dans l'ordre :
`c8q0i6` (étape 7 : socle cerveau `brains/common.py`, LOCK rendu au même pas, `request_replan`, parking toujours dans
la zone de retour, dépose qui change de face), puis `4bpbao` (étape 6 : blessés `Present` / `Absent`).

Conflits, tous dans `body.py` :
- bloc « ma cible prise par un autre » (lecture de `w.state`) et `_heard_taken` (canal `"vide"`) : retirés, comme le
  fait l'étape 6 ; c'est `_on_absent` qui redécide et coupe l'approche, et il passe maintenant par `request_replan()`
  (étape 7) au lieu d'écrire `nav._last_plan` ;
- fin de main : gardés de l'étape 7 les événements `drop_blocked` et `_hand_event` (LOCK rendu au cerveau), gardé de
  l'étape 6 le reste (plus de `held` / `posed` / `posed_at` / `world.saved` : la piste est hors du suivi pendant le
  portage, l'`Absent("taken")` de la saisie suffit à la livraison).

Tests : `tests/agent_slam` 81/81. Reste de la suite : 552 réussis, 6 échecs qui existaient déjà sur `main` (3 tests
shader vs CPU et le banc shader, sans GPU ; `matplotlib` importé par l'environnement ; `drone.py` lit `is_dead`).

Toutes les parties : `--brain enchere --walltime 100000 --steps 0`, `SWARM_RESCUE_USE_SHADERS=false` sous `xvfb-run`
(sans GPU, les uid lus par le shader sont faux d'un, voir `INSTALL.md`). Contrôle : `main` @ `88f7ab9` rejoué ainsi
redonne exactement 95.26 et 95.11 sur M02, les parties sont reproductibles et les références comparables.
Vidéos debug dans `videos/`, boîtes noires (`.bb.jsonl.gz`, `perf/slam/bb.py`) et logs texte à côté.

| Partie | Carte | Zones | Graine | Score | Sauvés | Morts | Dernier sauvetage | Réf. (fusion 1-5) | Visées imaginaires |
|---|---|---|---:|---:|---:|---:|---:|---|---:|
| `m02_e67` (vidéo) | MapMedium02 | NO_COM, NO_GPS, KILL | 7 | 94.96 | 6/6 | 1 | 1521 | 94.37 (vidéo) | 0 |
| `m02_s7_sansvideo` | MapMedium02 | NO_COM, NO_GPS, KILL | 7 | 95.51 | 6/6 | 1 | 1246 | 95.26 | 0 |
| `m02_s11_sansvideo` | MapMedium02 | NO_COM, NO_GPS, KILL | 11 | 94.80 | 6/6 | 1 | 1574 | 95.11 | 0 |
| `f01_e67` (vidéo) | MapFinal_2025_26_01 | NO_COM | 11 | 94.77 | 14/14 | 0 | 3295 | 92.27 | 7 |
| `f02_e67` (vidéo) | MapFinal_2025_26_02 | NO_COM, NO_GPS, KILL | 7 | 85.43 | 19/20 | 1 | 5743 | 85.35 | 21 |
| `f03_e67` (vidéo) | MapFinal_2025_26_03 | NO_GPS | 7 | 94.94 | 21/21 | 0 | 3604 | 94.27 | 10 |

Notes :
- M02 graine 11 : −0.31. Les deux branches seules donnaient déjà 94.82 (étape 6) et 94.83 (étape 7) : ce n'est pas la
  fusion. Le dernier blessé arrive plus tard (1574 au lieu de 1395) ; moyenne M02 sur les deux graines inchangée
  (95.16 contre 95.19).
- Finales : toutes en hausse ou égales ; F01 14/14 sans mort, arrêt anticipé au pas 3517 ; F03 santé rendue 99.8 %.
- Toutes les parties s'arrêtent en avance (« tous rentrés / sans mission »), F02 comprise (pas 6831).
- Mémoire : une finale sans vidéo monte déjà à ~4 Go ; trois en parallèle saturent 16 Go (deux au plus).
