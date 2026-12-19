# Suivi multicible et chaîne orange / rouge des zones de mort (2026-12-18)

Branche `claude/project-thread-fhmam7`. Option : `SLAM_CIBLES=2` (chaîne unique orange / rouge sur l'état de vie des
pistes, `agent_slam/cibles.py` + `zones.py`) ; sans elle (`SLAM_CIBLES=1`, défaut), l'ancienne détection.
Lancement : `perf/slam/swarm_bench.py --map X --steps N --seed S --zones ... --bb ... --debug-video ...`,
`SWARM_RESCUE_USE_SHADERS=false`, `QT_QPA_PLATFORM=offscreen`, sous `xvfb-run -a`, 2 parties à la fois au plus.

`MapKill04` (carte de test, `perf/test_maps.py`) : base à l'ouest, deux couloirs de 120 px, zone sans radio
(100..260) puis zone mortelle 15 px plus loin (275..395) ; les drones arrivent à ~8,7 px/pas, une épave glisse ~170 px.

## Résultat final (commit `16485af`)

| Partie | Sauvés | Morts | Score | Faux rouges | Fichiers |
|---|---|---|---|---|---|
| MapKill04 graine 7, avec la chaîne | 4/4 | 3 | 90,03 | 0 | `k04_chaine_s7.*` |
| MapKill04 graine 8, avec la chaîne | 4/4 | 3 | 89,96 | 0 | `k04_chaine_s8.*` |
| M02 graine 11, 3 zones, avec la chaîne | 6/6 | 1 | 94,74 | 1 | `m02z_chaine.*` |
| MapKill04 graine 7, sans la chaîne (`985cab4`) | 4/4 | 4 | 88,43 | | `k04_sans_chaine_s7.*` |
| MapKill04 graine 8, sans la chaîne (`985cab4`) | 4/4 | 7 | 81,93 | | `k04_sans_chaine_s8.*` |
| M02 graine 11, 3 zones, sans la chaîne (`985cab4`) | 6/6 | 1 | 95,25 | | `m02z_sans_chaine.*` |
| F02 graine 7, zone mortelle, sans la chaîne (`985cab4`) | 14/20 | 1 | 54,97 | | `logs/f02_s7_sans_chaine.txt` |
| F02 graine 7, zone mortelle, avec la chaîne (`70b6574`, ancien) | 12/20 | 2 | 47,66 | | `logs/f02_s7_chaine_70b6574.txt` |

F02 n'a pas été rejouée sur le code final. Les parties d'une même graine divergent dès les premiers pas entre les
deux réglages : une seule partie par cas est du bruit (2 à 3 morts d'écart d'une graine à l'autre).

Mesures sur le code final (`scripts/sens.py`, `scripts/vie_eval.py`) :
- M02 : 59 pas-drone en témoin ; oranges sur des vivants arrêtés sans radio : 171 épisodes, au plus 131 pas
  (disque de 60 px) ; 1 faux rouge (pas 1097, D6 sur D0, probablement une confirmation radio, pas vérifié).
- MapKill04 : 0 orange de plus de 23 pas sur un vivant, 0 faux rouge. Les premiers morts n'ont aucun témoin ;
  graine 8, le 3e mort suit un drone mort à 3,7 px/pas dont la glissade n'est pas reconnue.

## Historique des parties (même carte, code de la branche à chaque commit)

| Commit | MapKill04 g7 | MapKill04 g8 | M02 g11 zones | Changement |
|---|---|---|---|---|
| `4bd28d1` | 4 morts | 4 morts | | chaîne V2 initiale (+ balise à la piste la plus proche, propulsion alignée) |
| `88b9cbd` | 4 | 5 | 6/6, 1 mort | rouge par immobilité à 60 pas (au lieu de 150) |
| `70b6574` | 7 | 8 | 6/6, 1 mort | glissade dès 4 px/pas, fusion de main (fusion des blessés v2 par défaut) |
| `985cab4` | 4 | 5 | | orange de glissade sur tout le trait, tenu 600 pas |
| `003cc80` | 5 | 2 | 6/6, 2 morts | témoin sans radio, orange en 3 pas, bulles gardées au rouge, boîte noire `zw` |
| `e5f4d6a` | 3 | 4 | | tas d'épaves, doublons de pistes, témoin à droite qui bat, vu rouler = orange lent |
| `95424e1` | 3 | | | orange dès le 1er pas sur un drone jamais vu rouler |
| `bcb528b` | 5 | 3 | 5/6, 1 mort, 9 faux rouges | rouge glissade 40 / vu rouler 90, centre de secours exempté |
| `16485af` | 3 | 3 | 6/6, 1 mort, 1 faux rouge | immobilité seule = orange (60 px), jamais rouge ; témoin seulement pour une glissade |

## Défauts trouvés en route (boîtes noires)

- Personne ne restait valider sans radio : le témoin ne partait qu'avec la radio ; l'observateur faisait demi-tour.
- Un orange d'immobilité attendait 15 pas observés : à 8,7 px/pas, on entrait dans la zone avant.
- Les oranges expiraient 150 pas après la dernière vue et ne couvraient que l'épave (170 px au-delà de la zone).
- Tas d'épaves (moins de 35 px) : le centre de la piste saute, une piste neuve passait « vivante » et levait l'orange ;
  une épave voisine gelait le compte des pas observés.
- Témoin au milieu du couloir sans radio : pris pour mort par le suivant, qui devenait témoin à son tour (en chaîne).
- Deux pistes pour un même drone garé : la balise allait à l'une, l'autre passait orange.
- M02 : le témoin d'une coupure traversait la zone mortelle pour aller derrière la coupure ; porteurs bloqués sans
  radio pris pour des épaves (9 faux rouges, 5/6 sauvés).

## Boîte noire

Nouveau dans `perf/slam/bb.py` : `zw` (épaves possibles et rouges de chaque drone, chaque pas : x, y, pas observés,
orange, rouge, glissade, alerte, nb bulles gardées, premier pas, dernier pas), `zd` à chaque changement, et dans
`zl` les lignes `orange (glissade|immobile|alerte)`, `orange levé (vivant)`, `orange expiré`.
`python perf/slam/bb.py journal PARTIE --quoi orange` les liste ; `scripts/trace.py PARTIE DRONE T0 T1 PAS` suit un drone.
