# Outils de debug et de mesure : par où commencer

Tout se lance **depuis la racine du dépôt**, sans fenêtre (le simulateur tourne en `headless`). Il faut `opencv`,
`numpy`, `ffmpeg` (pour les vidéos) et l'environnement du simulateur (`INSTALL.md`). Une partie complète à 10 drones prend
5 à 50 minutes ; **pas plus de 3 parties avec vidéo en parallèle** (un processus monte à ~4 Go, `docs/replays_2026-12-16/README.md`).

Deux familles d'outils, une par agent (`agent_slam` est l'agent soumis depuis le 24/12 ; `swarm` est gardé comme référence). Les scripts de `perf/slam/` ne servent qu'à `agent_slam` ; ceux de `perf/` (à plat)
ne servent qu'à l'agent `swarm` et aux modèles. Les outils du graphe de code (`codegraph/`) servent aux deux.

| Je veux... | Agent `agent_slam` (nouveau) | Agent `swarm` (ancien essaim) |
|---|---|---|
| **jouer une partie, score officiel** | `python perf/slam/swarm_bench.py --map MapMedium02 --n 0 --steps 0 --brain enchere` | `python perf/record_debug.py --map MapMedium02 --seed 7 --steps 0 --idle 200 --no-video` |
| **jouer beaucoup de parties vite, comparer des réglages** | `python perf/slam/serie_rapide.py --graines 1-12 --var SLAM_TASTE=0,0.2` ([`BANC_RAPIDE.md`](BANC_RAPIDE.md)) ; une seule partie : `swarm_bench.py --rapide` | - |
| **la vidéo de debug** (écran de l'agent : carte de chaque drone, routes, blessés suivis, zones ; aide d'un porteur en vert clair, lettre A) | `--debug-video nom.mp4` (`slam_view.py`) ; se remplit pendant la partie et se lit en route | par défaut `record_debug.py` (`debug_view.py`, un `.avi` par partie) |
| **la boîte noire** (état interne de chaque drone à chaque pas) | écrite à chaque partie (`--bb nom`, `--bb non` pour l'éteindre) : `NOM.bb.jsonl` | `--bb` (`bb_*.npz` ; `--bb-maps-all` pour la carte de chaque drone) |
| **relire une partie** sans la rejouer | `python perf/slam/bb.py resume|journal|morts|fantomes|video PARTIE` | `perf/replay_bb.py bb_*.npz --map <Carte>` (vidéo), `perf/map_lag.py`, `perf/explo_fin.py` |
| **comprendre un embouteillage** | `python perf/slam/bouchons.py PARTIE` (temps perdu, où, qui bloque qui, quelle règle) | `perf/collision_why.py`, `perf/hits_context.py` |
| **comparer deux parties** | `python perf/slam/bb.py resume` sur chacune, puis `docs/serie_*` | `perf/compare_runs.py A.json B.json`, `perf/tableau_points.py` |
| **une fenêtre en direct** | pas disponible (vidéo seulement) | `SWARM_DEBUG=1` avec le lanceur du simulateur (`drone.py`, `DEBUG_VIEW`) |

Cartes : `MapMedium02` (M02, 6 blessés, 5000 pas), `MapFinal_2025_26_01/02/03` (F01 à F03, 7200 pas), `MapGrande01`, `MapDoors01`,
`MapBouchon01`... (`src/swarm_rescue/maps/`). Zones : `--zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE` (aucune, une ou
plusieurs). Toujours donner la graine (`--seed 7` ou `11`) et en jouer plusieurs avant de conclure
(`docs/ESSAIM_ETAT.md` § 4, règles de travail).

## 1. `agent_slam` : le banc `perf/slam/swarm_bench.py`

```bash
# une partie complète, M02, 3 zones, avec la vidéo de debug et la boîte noire (le cerveau de production est « enchere »)
python perf/slam/swarm_bench.py --map MapMedium02 --zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE --seed 7 --steps 0 \
    --brain enchere --debug-video m02_s7.mp4
# la même sans vidéo (beaucoup plus rapide), boîte noire seule
python perf/slam/swarm_bench.py --map MapFinal_2025_26_01 --zones NO_COM_ZONE --seed 11 --steps 0 --brain enchere --bb f01_s11
```

- `--steps 0` : jusqu'à la fin de la partie ; `--idle-stop N` arrête quand tous les drones sont sans mission depuis N pas.
- `--walltime S` : limite de temps réel en secondes, pour la partie **et** pour les drones. Sans lui, aucune limite (plusieurs parties à la fois : le temps réel n'y veut rien dire). `SLAM_WALLTIME=0` la coupe aussi pour `MyDroneEval`.
- Sorties dans `debug_export/slam/` (hors git) : vidéo, `NOM.bb.jsonl`. Les parties de référence archivées sont dans git sous
  `docs/replays_*/` (`*.bb.jsonl.gz`, lisibles **directement** par `bb.py` sans décompresser).
- Fin de partie : score officiel, sauvés, vie perdue, morts, et les compteurs de règles (E / F / S / C).
- Réglages : variables d'environnement `SLAM_*` (table : [`docs/REGLAGES_SLAM.md`](REGLAGES_SLAM.md)).

### Lire une boîte noire : `perf/slam/bb.py`

```bash
python perf/slam/bb.py resume   docs/replays_2026-12-14/m02_f314.bb.jsonl.gz     # morts, sauvés, missions, événements
python perf/slam/bb.py journal  PARTIE --t0 800 --t1 1200 -d 3                   # événements internes, dans l'ordre
python perf/slam/bb.py morts    PARTIE      # zone mortelle : morts, coupures, témoins, épaves confirmées
python perf/slam/bb.py fantomes PARTIE      # blessés imaginaires visés (cible sans vrai blessé libre)
python perf/slam/bb.py video    PARTIE --t0 1000 --t1 1400 --every 2   # vidéo refaite : vérité + ce que fait chaque drone
python perf/slam/bouchons.py    PARTIE --top 12                        # bouchons ; --detail 849:962 pour un épisode
```

La boîte noire contient une ligne par pas (vérité, pose estimée, mission, cible, commande, règle de trafic active,
événements, blessés connus, disques de zones). Son format est décrit en tête de `perf/slam/bb.py`.

**Erreur de position : `est` moins `vrai`** (même drone, même ligne), jamais `est` moins `dr` : `dr` date d'après le
déplacement du pas, `est` d'avant, et l'écart contiendrait un pas de vitesse (jusqu'à 10 px). `bb.read()` ajoute `vrai` aux
boîtes noires d'avant le 2026-12-25 ; un script qui lit le JSON lui-même prend `dr` de la ligne t - 1. `bb.py resume` donne
l'erreur, avec et sans GPS.

### Les autres bancs de `perf/slam/` (un mécanisme à la fois, souvent sans simulateur complet)

| Script | Ce qu'il mesure |
|---|---|
| `retour.py` | durée de retour à la base et fin de partie (`docs/fin_de_partie.md`) |
| `banc_drones/` (`enregistre.py`, `rejoue.py`, `rejoue_zones.py`, `arret.py`...) | suivi des drones et zones : enregistre une partie puis la rejoue sans simulateur |
| `perf/portage2/pair_bench.py` | portage à deux (`pair.py`) : banc à part, `MapPortage01` |
| `record.py` + `replay.py` + `table.py` | enregistre une partie de l'ancien agent, puis rejoue plusieurs estimateurs de pose (SLAM) dessus ; tableau des résultats |
| `snapshots.py`, `video.py`, `fly.py`, `drive.py` | vues PNG de la carte et de la sémantique ; vidéo d'un vol à un drone ; vol de bout en bout ; conduite sur une boucle de points |
| `ctl_bench.py`, `pilot_bench.py` | contrôleur et pilotes (physique exacte / vrai simulateur) |
| `route_bench.py`, `semantic_bench.py`, `regions_bench.py` | route en deux passes contre Dijkstra ; carte sémantique ; régions partagées |
| `hand_bench.py`, `wall_bench.py`, `wallmsg_bench.py` | manœuvres de blessé ; pose au mur et lecture de la carte des murs (éteints en production) |
| `zone_bench.py`, `traffic_bench.py`, `multi_bench.py`, `lanes_png.py` | zones spéciales ; trafic entre drones ; com bas niveau et recalage croisé (banc seul) ; voies hors ligne |

Bilan chiffré des bancs et essais ratés : [`perf/slam/RESULTATS.md`](../perf/slam/RESULTATS.md).

## 2. Agent `swarm` et modèles : `perf/`

Détail complet des scripts, commandes et durées : [`perf/README.md`](../perf/README.md). Les plus utiles :

```bash
python perf/record_debug.py --map MapMedium02 --seed 7 --steps 0 --idle 200 --no-video        # partie complète, journal seul
python perf/record_debug.py --map MapFinal_2025_26_01 --zones NO_COM_ZONE --seed 11 --steps 0 --bb --out debug_export/x
python perf/replay_bb.py debug_export/x/bb_run_seed11.npz --map MapFinal_2025_26_01 --t0 2000 --t1 3000   # vidéo après coup
python perf/compare_runs.py A.json B.json           # k-ième sauvetage, attentes, hésitations, morts : PIRE / mieux
python perf/tableau_points.py                       # points officiels : modèle réel (V8) contre agent réel
python perf/bench.py --steps 300                    # temps de calcul par pas et qualité de la carte (avant / après un changement)
python perf/options.py                              # vérifie docs/OPTIONS.md contre le code
python perf/oracle_run.py ...                       # agent oracle : carte vraie et blessés connus (mêmes options que record_debug)
python perf/modele_ref.py compare                   # modèle réel (hors simulateur, une minute pour 4 cartes)
```

Une série de parties se range dans un dossier daté de `docs/` avec son README (exemple : `docs/replays_2026-12-16/README.md`).
La référence de comparaison de l'ancien agent est `docs/agent_essaim/` (scores par carte, boîtes noires, vidéos, `lancer.py`
qui rejoue la série).

## 3. Les graphes de code : `codegraph/` et `docs/carte_agent/`

`docs/carte_agent/` est un graphe **de l'agent `agent_slam` seul**, à la fonction (664 nœuds, 17 sous-systèmes, flux d'appel, de rappel, de
données et de radio) : `graphe_agent.html` à ouvrir dans un navigateur, `sh docs/carte_agent/outil/generer.sh` pour le refaire
(`docs/carte_agent/LISEZMOI.md`). `codegraph/` couvre tout le dépôt :


```bash
python -m codegraph.build                    # (re)construit le graphe et la page codegraph/carte.html (a besoin d'internet à l'ouverture)
python -m codegraph.query overview -l 1      # parties du dépôt, docs d'entrée, travail récent
python -m codegraph.query context <nom>      # fichier, Classe.méthode, doc.md::Section : qui l'appelle, ce qu'il appelle, docs, commits
python -m codegraph.query impact <nom>       # ce qui casse si on le change ;  refs <nom> : références à la manière de grep
python -m codegraph.query docs | check       # docs rangées par boîte ; vérifications (références mortes, docs orphelines)
python codegraph/v1/agent_graph.py           # graphe cliquable de l'agent swarm (capteurs -> commande), 0 écart attendu
```

Détail : [`codegraph/README.md`](../codegraph/README.md). Dépendances : `networkx`, `numpy` (+ `igraph`, `leidenalg` recommandés).

## 4. Pièges connus

- Une partie n'est **pas reproductible au pixel près** d'un lancement à l'autre (F01 g11 : 94,64 puis 93,74 avec le même code) :
  comparer sur au moins 3 graines et lire santé rendue et vitesse à part (`docs/ESSAIM_ETAT.md`, ordres de grandeur du score).
- Avec la vidéo, ne pas lancer plus de 3 parties en parallèle (mémoire) ; les temps de calcul mesurés en parallèle sont faussés.
- `debug_export/` n'est pas dans git : ce qui doit rester doit être copié dans `docs/replays_<date>/` (`.bb.jsonl.gz`, `.txt`, vidéo).
