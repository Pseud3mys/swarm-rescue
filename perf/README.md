# perf/ : mesurer vite le temps de calcul et la qualité (pour humains et agents IA)

Point d'entrée du projet : `docs/README.md` (agents, outils) ; état de `swarm` et pistes : `docs/ESSAIM_ETAT.md`. Noms : **modèle / agent** (hors simulateur
ou simulateur) x **oracle / réel** (carte connue au pas 0 ou à chercher), voir `docs/ESSAIM_ETAT.md` § 1. Modèle réel : `perf/modele/ETAT.md`.

À lancer depuis la racine du dépôt avec le venv (`.venv312\Scripts\python.exe`). Tout est **sans fenêtre** (le
simulateur tourne en `headless`, la fenêtre de debug est rendue hors écran). Les scripts ne modifient pas le code :
les réglages se changent en ligne de commande (`--set champ=valeur`, champs de `src/swarm_rescue/solutions/swarm/config.py`).

## Scripts

| Script | Usage | Durée (10 drones) |
|---|---|---|
| `bench.py` | temps par pas (drones / debug / simulateur) + qualité (pose, carte, exploration). Une ligne `RESULT {json}` à comparer avant / après | ~1 min / 300 pas |
| `bench.py --profile` | + cProfile : top des fonctions **de la solution** (cumul et temps propre) | ~1,5 min / 300 pas |
| `bench.py --debug` | + coût de la fenêtre de debug (chemin `update()` réel, comme en direct) | +10 % |
| `record_debug.py` | vidéo de l'écran de debug + journal des missions (hésitations) + événements « libre écrit dans un mur » | ~6 min / 1000 pas |
| `hesitations.py log.json` | changements de mission / cible, allers-retours A→B→A | instantané |
| `map_screenshots.py [Carte ...]` | capture de chaque carte au pas 0 avec toutes les zones -> `map_data/screenshots/` | ~1 min / toutes |
| `trace_replans.py` | **pourquoi** les drones changent de tâche : raison de chaque replan, conflits, cohérence des plans entre drones (taille d'équipe vs vrai réseau radio, rôles divergents), meneurs en double, sauvetages ; `--set` / `--comms` pour tester un réglage | ~2 min / 700 pas |
| `record_debug.py --no-video --steps 0 --idle 600` | partie complète sans vidéo (journal seul) ; `--idle N` arrête si rien ne progresse pendant N pas, **sauf** si un drone porte ou qu'un blessé connu reste à chercher | 5-10 min / partie |
| `record_debug.py --comm-range 0`, `--bb --bb-maps-all` | portée radio infinie (ou autre, en px) ; carte et versions de carte de chaque drone | voir ci-dessus |
| `oracle_run.py` (mêmes options que `record_debug.py`) | **agent oracle** : partie de l'agent avec la carte vraie, les blessés libres et la zone mortelle connus d'avance, plus de lidar dans la carte ; à lancer avec `--comm-range 0` ; l'exploration n'a plus de sens (comparer les instants de sauvetage). Résultats : `docs/serie_e9db78b_2026-12-04.md` § 6 | comme une partie normale |
| `map_lag.py <bb>` | retard de versions, frontières et cases divergentes, drone par drone (`--bb-maps-all`) | sans simulation |
| `explo_fin.py "<dossier>/bb_*.npz"` | explorations de fin de partie, reprises de zones | sans simulation |
| `fusion_offline.py <bb> <carte>` | réglages des murs disputés, d'après le lidar enregistré | ~10 min, puis cache |
| `inatteignables.py <bb>` | blessés et frontières que le choix des tâches ne voit pas au gonflage normal (`--bb-maps-all`) | sans simulation |
| `reference.py <Carte> [--zones] [--speed bonne mesuree] [--k 2 3 4 6] [--log partie.json]` | 1re génération du modèle (02/12). Sert encore : **modèle oracle** (tout connu au pas 0, fonction `borne`), vitesses mesurées sur l'agent (`SPEED`), constantes et lecture des cartes reprises par `perf/modele/` | ~10 min pour 4 cartes |
| `modele_essaim.py compare / cherche / video / transport [cartes]` | 2e génération (02/12), remplacée par `modele_ref.py` ; encore appelée « ancien » par `modele_ref.py compare` | sans simulation |
| `modele_ref.py compare / cherche / video / log [cartes]` | **modèle réel** actuel (paquet `perf/modele/`, versions V0 à V8, stable V8 ; état : `perf/modele/ETAT.md`). `compare` donne le dernier sauvé rapporté au modèle oracle (« dernier/oracle ») et sa décomposition par blessé ; `log` écrit un journal au format de `record_debug` ; vidéos dans `debug_export/modele/` | ~1 min les 4 cartes |
| `tableau_points.py [--versions V6 V8] [--drones 6]` | points du score officiel par poste (sauvés, explo, santé rendue, vitesse) : versions du modèle réel (défaut : la stable, V8 ; 3 graines) contre le dernier journal de l'agent réel dans la même configuration de zones, et écart à la première version citée ; écrit `debug_export/reference/points.md` | ~3 min |
| `graphe_temporel.py [--f02 --ouvrir]` | graphe temporel des communications d'une partie (modèle réel ou agent réel) : contacts, groupes, propagation de l'information, latence trouveur -> porteur, meilleurs postes de relais | sans simulation |
| `compare_runs.py A.json B.json` (ou `--a motif --b motif`) | comparaison large de deux parties ou séries (agent ou modèle) : k-ième sauvetage, découverte, attente, orphelins, temps mort, occupation par tranche, distance, hésitations, exploration, morts ; écarts PIRE / mieux classés | instantané |
| `options.py` | contrôle `docs/OPTIONS.md` contre le code | instantané |
| `report_run.py`, `analyze_run.py` | rapport d'une ou plusieurs parties : missions, hésitations, embouteillages, blessés orphelins ; tranches sans les drones morts | instantané |
| `batch.py` | série d'expériences enchaînées une à la fois, rapport Markdown (sauvés, morts, santé des vivants, chocs) | heures |
| `time_budget.py log --map M --base x y` | temps, chemin et vitesse **par rôle** ; aller chercher / porter comparés au plus court chemin sur la **vraie** carte (temps perdu) | ~1 min |
| `network_anim.py log --map M` | réseau radio par tranche de 250 pas (réseaux, isolés, degré) + animation | ~1 min |
| `zone_events.py log` | zones spéciales sans vidéo : morts, suspects, vérification, confirmation, fausses alertes | instantané |
| `pose_errors.py log` | erreur de position et calibrage (erreur / sigma), avec / sans GPS, radio, en portant | instantané |
| `chokes_map.py --map M` | passages (`keypoints`) sur la **vraie** carte, sans simulation : classes « un » / « deux » / « large », image dans `debug_export/chokes/` | ~10 s |
| `opportunity.py` | trajets à vide, occasions manquées de prise de blessé, dégagement des couloirs | ~1 min |

```powershell
python perf/bench.py                                         # MapMedium02, 300 pas, graine 7
python perf/bench.py --map MapFinal_2025_26_02 --steps 300   # grande carte (1700x1100)
python perf/bench.py --zones NO_GPS_ZONE                     # zone sans GPS du simulateur (GPS + boussole coupés)
python perf/bench.py --set sm_trim=0 --set int_move_px=0     # même partie, autre réglage
python perf/bench.py --profile
python perf/record_debug.py --tag apres --out debug_export/videos
python perf/hesitations.py debug_export/videos/log_apres_seed7.json
python perf/trace_replans.py --steps 700 --seed 11 --quiet --comms meta_period=1
```

Règles spéciales codées à la main (où regarder quand un comportement surprend) : `src/swarm_rescue/solutions/swarm/MECANISMES.md`.

**Avant un gros changement de code** : `python perf/bench.py --steps 300` avant et après (même graine), comparer
`drones_total_ms`, `pos_err`, `wall_bad_pct`, `explo`. Une seule graine est bruitée (la trajectoire diverge dès
que le code change) : pour une conclusion sur la qualité, 2 graines minimum (`--seed 7`, `--seed 11`) et 1000 pas.
Rester court (300 pas) pour le temps de calcul : il est stable d'une graine à l'autre à ±10 %.

Plusieurs runs en parallèle faussent les temps (CPU partagé) mais pas la qualité.

## Temps de calcul : conclusions du 2026-11-23 (MapMedium02, 10 drones, machine de dev)

Plus récent (série e9db78b, `docs/serie_e9db78b_2026-12-04.md`, § 7.5) : F03 sans zones, partie seule, **0,166 s par pas**
(limite 0,2) ; les autres mesures de cette série sont faussées par le parallélisme ou la mise en veille. Le tableau
ci-dessous date d'avant le mode tasks et la mise à jour collisions : ordres de grandeur seulement.

Temps par pas de simulation, tous drones confondus (`bench.py --debug`, 150-300 pas) :

| poste | ms/pas | part |
|---|---|---|
| **code des drones** (`Brain.timing`) | 125-185 | **~60-70 %** |
| &nbsp;&nbsp;plan (replanification, plan d'équipe, A*) | 50-70 | |
| &nbsp;&nbsp;map (perception, recalage scan, amers) | 45-65 | |
| &nbsp;&nbsp;est (gossip entrant, EKF) | 18-30 | |
| &nbsp;&nbsp;ctl (contrôle, paquet radio sortant) | 12-25 | |
| simulateur (physique, capteurs, boucle arcade dont ~15 % de `sleep` interne) | 50-120 | ~20-30 % |
| fenêtre de debug en direct | 25-45 | ~10-15 % |

- **Grande carte (1700x1100)** : même ordre au début, mais `plan` grandit avec la carte explorée (77 ms vs 50 ms
  à 150 pas) : grilles de planification et topologie sur toute la carte. Le debug n'y est pour rien (~35 ms).
- **Le coût des drones est diffus** : pas de point chaud unique. Plus gros postes au profileur : `teamplan.plan`
  (~68 ms par appel, recalculé par CHACUN des drones du réseau), `comms._lagging` (gossip, beaucoup de petits
  tableaux numpy), `scanmatch._match`, `perception.integrate`, `pathing.solve`. Un gain important demanderait un
  changement de structure (ex. plan d'équipe calculé une fois par réseau et diffusé), pas des micro-optimisations.
- Micro-optimisations faites : `gridmap.world_to_cell` (np.minimum/np.maximum au lieu de np.clip : 2x), `comms._lagging`
  (ensemble Python au lieu de np.isin). Règle : sur des tableaux de ~10 éléments, numpy coûte surtout son appel.
- **Fenêtre de debug** : ~2/3 du coût est la repeinte Qt (`processEvents`), le reste `ScatterPlotItem.setData`.
  Un seul morceau dessiné par pas (grand panneau 1 pas sur 3, petits panneaux à tour de rôle).
- Intégration des scans conditionnée au mouvement (`int_move_px`, `int_turn_deg`, `int_max_period`) :
  -40 % d'appels à `perception.integrate`, carte au moins aussi précise.

Qualité (2 graines, 1000 pas, avec / sans zone GPS) : rejet des 20 % pires correspondances du recalage
(`sm_trim`) + intégration au mouvement → murs à > 8 px du vrai mur 6-8 % → 1-6 %, pose inchangée (dans le bruit).
Cellules libres en plein mur : épisodes ponctuels (drone tourné par un choc, cap faux 12° pendant 70 pas) →
correction `rot_drift_*` dans `estimator.predict` (à remplacer à terme par un état de perturbation ω_ext).

## Historique : enchères, puis mode tasks (2026-11-23)

Les essais du 23/11 (mode `bids` par enchères, retiré ; naissance du mode `tasks`, par défaut depuis) sont dans
l'historique git (`git show 8b22767:perf/README.md`, sections « Allocation par enchères », « Mode tasks », « Analyse
par étapes ») et résumés dans `docs/HISTORIQUE.md` (étape 3). À retenir : l'enchère doit être le coût de chemin PUR
(avec des bonus, toutes les enchères tombaient à 0) ; le mode tasks change moins souvent de tâche que le plan (80
contre 114 changements en 300 pas) pour des sauvetages aussi rapides.
