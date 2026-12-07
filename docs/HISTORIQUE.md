# Historique du développement de l'agent

Les commits sont regroupés en **5 étapes** (un tag git chacune), puis classés par **thème** dans leur étape. Les messages complets : `git log --oneline <tag>`. Généré par script le 2026-12-01 (rien n'a été réécrit).

| Étape | Tag | Dernier commit | Période |
|---|---|---|---|
| Navigation et planification en réseau (8-9 octobre) | `etape-1-navigation-planification` | `ac8e26e` | 08/10 - 09/10 (6 commits) |
| Estimation de position, blessés mobiles, v6.0.0 (16-23 octobre) | `etape-2-estimation-blesses-mobiles` | `6122ab5` | 16/10 - 23/10 (13 commits) |
| Mode tâches, suivi des drones, premières zones (23-24 novembre) | `etape-3-taches-zones` | `8b22767` | 23/11 - 24/11 (24 commits) |
| Passages et prudence des zones mortelles (29 novembre) | `etape-4-passages-zones-mortelles` | `a08cfdb` | 29/11 - 29/11 (5 commits) |
| Mise à jour collisions (30 novembre - 1er décembre) | `etape-5-maj-collisions` | `a537521` | 30/11 - 01/12 (71 commits) |

Comparaison avant / après la mise à jour collisions : `etape-4-passages-zones-mortelles` (avant) et `etape-5-maj-collisions` (après) ; résultats dans `debug_export/ref_avant_collision__*` et `ref_apres_collision__*`, bilan dans `git show f50a90f:docs/bilan_collisions_2026-12-01.md` (supprimé le 2026-12-07).

## Navigation et planification en réseau (8-9 octobre)

Premier agent : navigation, contrôleur, planification globale en réseau, blessé traîné derrière le drone.

Tag : `etape-1-navigation-planification` sur `ac8e26e`.

### Exploration, tâches, routes, estimation (2)

- `051ddd2` 09/10 16:00 : desctiver passage de relais
- `ac8e26e` 09/10 16:24 : amélioration performance et traine de blessé mieux géré derriere le drone

### Outils, mesure, analyse (1)

- `7cd273e` 09/10 14:35 : ajout debug et amélioration contoller

### Divers (3)

- `cab4d24` 08/10 14:47 : inital nav and planning
- `7d77617` 09/10 13:58 : ajout classe drone claude
- `00496ae` 09/10 15:36 : ajout de la planication en réseau global

## Estimation de position, blessés mobiles, v6.0.0 (16-23 octobre)

Fusion carte et amers avec covariance, EKF et recalage, blessés mobiles et fixes (amers), attribution des missions, v6.0.0.

Tag : `etape-2-estimation-blesses-mobiles` sur `6122ab5`.

### Exploration, tâches, routes, estimation (6)

- `6223a44` 16/10 16:10 : modif attribution mission
- `dfd1686` 20/10 14:05 : ajout gestion de blessé mobil et suppression
- `b3142b0` 20/10 15:08 : correction EKF et recalage amer
- `09c5ca5` 20/10 15:27 : Correction estimation et ajout classificiaiton blessé et blessé fixe comme amer
- `19a3927` 23/10 15:36 : fix: gestion blessé en exploration, tour en trop pour eviter mur. AJOUT log debug auto
- `6122ab5` 23/10 17:18 : attribution relais excessive corrigé.

### Outils, mesure, analyse (2)

- `7cfb573` 23/10 15:35 : suppr du git les cartes debug
- `aac7be3` 23/10 16:53 : hysterisis update. + mix debug maps

### Documentation et graphe de l'agent (1)

- `64729f4` 20/10 15:36 : positionnement doc update

### Structure du code (3)

- `e9c15de` 20/10 17:34 : v6.0.0
- `8a5d4db` 23/10 15:42 : Merge v6.0.0 (origin/main) dans main
- `3e33811` 23/10 15:52 : launcher : compatibilité v6 en local

### Divers (1)

- `e5620b7` 16/10 15:03 : fusion carte et maer avec covariance

## Mode tâches, suivi des drones, premières zones (23-24 novembre)

Allocation par enchères puis tâches à un seul élu, outils de mesure et de debug, suivi des drones sans radio, zones sans radio et zones mortelles, estimation honnête.

Tag : `etape-3-taches-zones` sur `8b22767`.

### Évitement, freinage, base et dépose (4)

- `28706b1` 23/11 14:37 : enchères : progression, voies par l'enchère, comparaison au même point
- `6285249` 23/11 18:33 : sorties de debug hors d'OneDrive : %USERPROFILE%/swarm_debug (SWARM_DEBUG_DIR)
- `ddda2c0` 23/11 18:35 : Revert "sorties de debug hors d'OneDrive : %USERPROFILE%/swarm_debug (SWARM_DEBUG_DIR)"
- `fa6d34d` 23/11 20:03 : suivi des drones (sémantique + lidar), évitement sans radio, options d'essai (zones mortelles, poches d'inconnu, traces)

### Zones sans radio / mortelles, topologie (5)

- `e1cf67a` 23/11 14:50 : map_data/screenshots : capture de chaque carte au pas 0 avec toutes les zones (perf/map_screenshots.py)
- `bd5e0e0` 23/11 16:30 : tasks : engagement sur la tâche, zone atteinte écartée, trace partagée, parking
- `d5e7141` 23/11 17:30 : tasks : reprise après un pas de consensus, zone sans engagement, bonus de taille plafonné
- `8616919` 24/11 00:14 : zones : détection sans radio (demi-tour, points d'entrée/sortie orientés), voisins tus = suspects diffusés, tâche de vérification ("v"), épave…
- `6af7d90` 24/11 00:36 : zones mortelles : épave vue = mort (même sans témoin), prudence immédiate diffusée, zone qui suit les murs, ralentissement réactif

### Exploration, tâches, routes, estimation (6)

- `d41a44a` 23/11 13:02 : carte : recalage tronqué, intégration au mouvement, rotation subie
- `ee175d4` 23/11 13:02 : debug : légende et titres cohérents avec les missions et symboles dessinés
- `fe1cf36` 23/11 14:18 : allocation par enchères (option alloc_mode=bids) + points d'articulation radio
- `0660910` 23/11 15:13 : tâches à un seul élu : identité stable, règle d'arbitrage unique, consensus sans replan
- `5ab8ab2` 23/11 19:02 : options route_avoid_radius (neutre, 0 par défaut) et narrow_yield (voie unique, désactivée : aucun passage à un drone sur les cartes)
- `8b22767` 24/11 01:23 : estimation de position : incertitude honnête (recalage sur la carte des autres tous les 30 pas, plancher 4 px

### Outils, mesure, analyse (5)

- `e8823c9` 23/11 12:06 : TD SLAM : TP GraphSLAM avec ICP (TODO icp.py, script d'experiences, rapport)
- `c9ebc76` 23/11 13:02 : perf : outils de mesure + micro-optimisations
- `aa963d5` 23/11 13:04 : TD SLAM : section 6 (agent Swarm Rescue) + figures
- `8ba251f` 23/11 17:45 : v_carry 2.5 -> 3.2 : fin de partie -8 à -10 % (grande carte, graines 7 et 11), santé identique
- `58179c4` 23/11 18:32 : dump_maps : n'efface plus que ses propres fichiers (un run en direct effaçait toutes les sorties de perf/ dans debug_export)

### Documentation et graphe de l'agent (2)

- `2dae124` 23/11 15:51 : nettoyage : paramètres inutilisés, code mort, doc
- `0e10db8` 23/11 17:55 : doc : mécanismes et résultats de l'analyse par étapes (mode tasks)

### Structure du code (1)

- `819fcc5` 23/11 15:51 : retrait de .pythonrobotics (jamais utilisé)

### Divers (1)

- `54d5750` 23/11 13:45 : diagnostic des décisions : trace des replans, inventaire des règles à la main

## Passages et prudence des zones mortelles (29 novembre)

Zones mortelles (prudence avant preuve), passages un / deux / large. Code de la nuit du 29/11 : DERNIER état AVANT la mise à jour collisions.

Tag : `etape-4-passages-zones-mortelles` sur `a08cfdb`.

### Évitement, freinage, base et dépose (1)

- `b069117` 29/11 19:16 : zones mortelles : prudence avant preuve (ralentir vers un drone vu non annoncé), épave reconnue à chaque pas (moyennes de position), zone…

### Zones sans radio / mortelles, topologie (1)

- `a08cfdb` 29/11 21:40 : passages (keypoints) : classes un / deux / large, zones mesurées sur la carte, règle de passage par classe et par sens (activée)

### Outils, mesure, analyse (3)

- `a929ada` 29/11 20:53 : TD SLAM : rendu PDF, section 6 à jour (filtre recalibré, agent en mode tasks)
- `0392b41` 29/11 21:06 : TD SLAM : section 6 réécrite en rendu (travail additionnel au fil du cours), PDF refait
- `23647e6` 29/11 21:10 : TD SLAM : section 6 en prose continue, plus courte

## Mise à jour collisions (30 novembre - 1er décembre)

Évitement entre drones (serrer à droite), contrôleur (freinage, glissement), voies, places de dépose, zones sans radio / mortelles, exploration, partage de carte, outils d'analyse.

Tag : `etape-5-maj-collisions` sur `a537521`.

### Évitement, freinage, base et dépose (25)

- `53c4be7` 30/11 11:39 : retrait du passage de relais entre porteurs (handoff, désactivé
- `2b1218d` 30/11 12:47 : évitement v3 et routes selon le rôle (options activées) : garde-fou des murs dans le contrôleur (freinage et glissement, esquives comprises)
- `42f5dce` 30/11 13:27 : évitement v3 : on ne cède qu'à un drone qui bouge (deux drones à l'arrêt s'attendaient jusqu'à 150 pas : 42 % du temps rangés)
- `2fdcc55` 30/11 15:26 : évitement : sans radio, ne céder qu'à un drone qui a vraiment avancé sur ~10 pas
- `c19041f` 30/11 17:08 : évitement sans radio : on ne cède qu'à un porteur (blessé porté vu collé à lui), sinon départage sans identité (seul celui qui va en haut à droite…
- `a862242` 30/11 17:31 : zone mortelle : trajets des drones vivants en couloirs sûrs continus, départ à la place de la bulle de soupçon, marge de 15 px avant le dernier…
- `f09a65a` 30/11 18:05 : évitement sans radio : retour à « les deux cèdent » (le porteur ne cède jamais), le moins de chocs mesuré
- `d99ba6c` 01/12 00:27 : évitement : déblocage des porteurs (on cède à un porteur presque arrêté, porteur bloqué qui dégage, porteurs sans radio qui se suivent),…
- `55b8aa4` 01/12 00:58 : évitement à deux questions (sur le chemin d'un prioritaire à sa vitesse normale -> je lui laisse la place, au dernier moment utile, pas pour un…
- `1f3b2f4` 01/12 01:32 : évitement : taille réelle du drone (rayon 14 px, contacts mesurés 26-33 px)
- `17cd183` 01/12 02:18 : croisements : serrer à droite comme réponse de base (les deux drones, tous rôles, porteur compris, en continuant vers sa cible
- `4f09b9a` 01/12 02:29 : évitement : un drone vivant n'est jamais un obstacle à attendre (régulateur : seulement les drones qui veulent aller dans mon sens, d'après leur…
- `55fade8` 01/12 02:42 : zones sans radio : plafond 5 drones
- `0f6ef70` 01/12 02:47 : porteur qui tracte : cap qui suit la marche en continu, déplacement surtout dans l'axe du blessé
- `cf801c4` 01/12 03:08 : base : places des drones garés choisies d'avance hors des axes d'arrivée des porteurs (pendant la partie
- `0fa81df` 01/12 03:37 : fin de partie : place de remplacement seulement dans la boîte des positions de départ (zone de retour)
- `eb94757` 01/12 14:31 : stationnement : place de remplacement toujours dans la boîte des positions de départ (zone de retour)
- `6d67542` 01/12 14:43 : stationnement : axes d'arrivée fixes retirés (rien de mesurable sur les 5 parties comparées, deux bugs)
- `94b1612` 01/12 14:48 : stationnement : une place de remplacement doit être traversable (cost_to se rabattait sur la case voisine : place dans le mur, relais F01 contre…
- `8d04e1e` 01/12 14:49 : stationnement : retrait de la règle « rester sur la place déjà prise » (pas forcément optimale)
- `9aba208` 01/12 16:01 : couloir à une seule voie : pas de décalage de voie si deux drones n'y tiennent pas côte à côte (on reste au milieu)
- `8ce081d` 01/12 16:26 : but injoignable : la case de remplacement (à moins de 6 cases) doit être du même côté des murs que le but (un blessé dans le couloir du haut de la…
- `bdb943d` 01/12 18:49 : freinage : un mur longé (points hors de la bande balayée formant une droite parallèle à la marche) ne limite que la vitesse de côté
- `cbc8382` 01/12 19:40 : couloir à une seule voie : pas de voie du tout (une voie même de décalage nul faisait zigzaguer la route d'une case à l'autre sur des bords…
- `b51fb92` 01/12 21:09 : places de dépose : plusieurs porteurs déposent en même temps, chacun à sa place le long des faces du centre de secours que voit le capteur…

### Zones sans radio / mortelles, topologie (13)

- `23961e6` 30/11 12:17 : retour de fin de partie en mode tasks : durée du trajet sur une grille de distances depuis la zone de retour (comme la grille d'équipe du mode…
- `9eed56e` 30/11 16:10 : zones rouges : rognées seulement par un drone passé vivant à l'intérieur (elles ne font que rétrécir)
- `0a9776e` 30/11 18:01 : zones sans radio partagées (zones.py) : portes regroupées par les passages publiés (links, union-find), drones comptés dedans ou en route
- `ad5cc25` 30/11 18:14 : carte topologique unifiée (v1, sans changement de comportement) : une seule carte par drone (keypoints / topo), arbre depuis la base, clé partagée…
- `b465b81` 01/12 03:51 : suivi des drones sans radio : option track_precise (direction prise au lidar au lieu de la direction sémantique à ~10°, filtre 0,4 / 0,1, centre à…
- `6942544` 01/12 13:43 : suivi des drones sans radio : suivi précis par défaut, option track_precise retirée (série de nuit : M02 1 mort au lieu de 4, F01 sans radio g11…
- `09c82bb` 01/12 13:56 : zones mortelles : le départ de la goutte d'eau ignore les murs à 20 px de l'épave (l'épave, vue au lidar, était gravée comme mur et emmurait le…
- `05233e4` 01/12 14:01 : zone mortelle confirmée : second départ seulement là où une coupure a été captée (soupçon : un voisin à portée radio l'a entendu se taire en marche
- `518f388` 01/12 14:04 : journal des zones (record_debug : zone_why) : chaque drone note la création, la levée (et sa règle : épave confirmée, expiré, il reparle, preuve…
- `dfdc9da` 01/12 14:11 : zones : une épave possible n'est ignorée que dans la bulle d'une entrée de zone sans radio confirmée (même taille que la bulle orange : 55 px…
- `ec068e8` 01/12 15:39 : zones mortelles : les passages sûrs (trajets de drones vivants dans la goutte d'eau) sont diffusés (état publié safe, en ajout seulement, relayé)…
- `e242ed2` 01/12 18:52 : zones sans radio : entrées / sorties. Passages et liens en mémoire fusionnée, republiée en entier (plus de limite à 8)
- `a568551` 01/12 20:22 : zones sans radio : pas de demi-tour sur le prolongement de la ligne d'une entrée connue (zones.on_line : même orientation, 150 px le long

### Exploration, tâches, routes, estimation (8)

- `fe21c41` 30/11 13:21 : conception du paquet A (exploration, connexité, postes) : coût d'un drone isolé, branches de la topologie, deux rôles explorer / chercher
- `ca2e965` 30/11 18:40 : couverture sémantique (couche unique world.seen_t / near) : cases vues le long des rayons lidar jusqu'au premier obstacle et à portée fiable du…
- `d508dbf` 30/11 18:40 : routes : guide stable, sans surcoût dépendant des autres drones (route_agent_cost, carrier_lanes désactivés) : dans un couloir commun les routes…
- `73913a4` 30/11 20:22 : couverture : retour au disque plein par défaut (semantic_cover=False)
- `4f65370` 30/11 20:32 : choix des tâches : coût des autres drones remis (route_agent_cost ne retire plus que celui du tracé de la route
- `a9b1dcb` 01/12 15:11 : frontières : on juge la région inconnue derrière (au moins 3 cases à plus de 16 px des murs), plus la largeur de la frontière
- `9157e4e` 01/12 15:25 : partage de carte : (1) je propose aussi les pièces que je détiens au-delà de ma version (reçues hors séquence) : à versions égales personne ne les…
- `d66ef29` 01/12 15:31 : nettoyage : geom._truncate importe Route (le suiveur plantait en mode plan / conn_tasks)

### Partage de carte et suivi des drones (1)

- `cfbf937` 30/11 11:45 : suivi des drones (tracker) : boucles de fusion et d'association en nombres simples au lieu de vecteurs numpy de 2 éléments

### Outils, mesure, analyse (13)

- `12a08a9` 30/11 10:30 : évaluation : score officiel et temps par pas dans les journaux, MapOpen01 (carte intermédiaire), plan de nuit
- `a150818` 30/11 11:21 : boîte noire (record_debug --bb : état interne par drone et par pas, durée des pas, lidar, carte) et vidéo reconstruite après coup (replay_bb)
- `04e113d` 30/11 11:31 : minutage fin du pas (14 sections : radio, estimation, amers, suivi des drones, zones, passages, perception, recalage, carte, couverture,…
- `0024d02` 30/11 12:08 : replay_bb : conventions de l'écran de debug (couleur et lettre = mission, table _ROLE importée), titres par drone (mission, pv, erreur de pose,…
- `1ebb2bf` 30/11 18:09 : record_debug / night_plan : arrêt automatique par défaut (tous les drones vivants rentrés, 200 pas sans progrès)
- `8d34a8d` 30/11 19:07 : perf/compare_refs.py : tableau avant / après collisions (score, blessés, durée, pv perdus, morts) par partie comparable
- `c6ab0f8` 30/11 23:24 : perf/compare_deep.py : comparaison détaillée avant / après par thème (vitesse de sauvetage, exploration, chocs par mode, porteur contre porteur,…
- `86520d8` 01/12 03:51 : série de nuit après collisions : 10 parties de référence + variantes (opp_cost F02, track_precise M02, track_precise et nouvelle file F01)
- `ac7f141` 01/12 03:53 : série de nuit : 8 parties (4 cartes, graines utiles à la comparaison, variantes), attente d'une place libre (au plus 3 parties à la fois)
- `d91f64d` 01/12 03:54 : compare_refs / compare_deep : après = série de nuit du 2026-12-01 (étapes intermédiaires rangées dans debug_export/etapes_collisions_2026-11-30)
- `d536ef2` 01/12 03:55 : bilan du travail sur les collisions : mécaniques ajoutées, temps perdu et causes, à retenir
- `8eb8e22` 01/12 21:05 : record_debug : arrêt automatique dès que tous les blessés sont sauvés et tous les drones vivants rentrés (un blessé « vu » resté dans une carte ne…
- `a537521` 01/12 21:16 : série de nuit finale : M02, F01 / F02 / F03 aux graines de comparaison et à une graine nouvelle (13), option exploration sur F02, vidéos debug +…

### Documentation et graphe de l'agent (9)

- `10441f1` 30/11 11:51 : graphe explorable de l'agent : capteurs -> commande (docs/agent_graph.html)
- `da42f5c` 30/11 12:50 : graphe de l'agent : évitement v3 (brain_avoid), recherche des blessés mobiles, grille de retour
- `4827445` 01/12 02:48 : graphe de l'agent : descriptions à jour (voies, grilles de choix et de route, frontières, route diffusée à venir, zones orange levées, plafond…
- `2a654e8` 01/12 03:56 : doc : suivi précis (track_precise) dans MECANISMES et le graphe de l'agent
- `ceb0ce8` 01/12 03:59 : graphe de l'agent : option drop_queue_place
- `c07254f` 01/12 19:19 : doc : zones sans radio en entrées / sorties dans le graphe de l'agent (passages, entrées, zones, région d'une entrée, comptage
- `9196d57` 01/12 19:19 : ZONES.md : la référence de la mesure M02 est 8ce081d (HEAD au moment du test), pas 5ce4bb7
- `0c65aa6` 01/12 19:52 : paquet A : constat de la partie complète M02 g7 (94,24, 6/6, 1 mort) : phase « tell » qui attend 140 pas au dernier point d'un voisin parti avec…
- `ebefd2f` 01/12 20:22 : paquet A : constat « tell » de la partie complète corrigé (a568551)

### Structure du code (2)

- `86fda4c` 30/11 11:28 : brain.py découpé par sujet (méthodes déplacées telles quelles, résultats identiques) : boucle et décision (brain.py), monde (brain_world), tâches…
- `5ce4bb7` 01/12 15:39 : brain_avoid : factorisation sans changement de comportement (drones connus par message _radio_positions, drones vus non annoncés _unannounced,…

## Après l'étape 5 : corrections, options, modèle hors simulateur (2 au 7 décembre, pas de tag)

Écrit à la main le 2026-12-07 (le reste de ce fichier a été généré par script). Dernier changement de comportement de
l'agent : `a846c3b` ; la série `run_e9db78b_2026-12-04` mesure ce code (`docs/serie_e9db78b_2026-12-04.md`).

### Agent (corrections du 2 décembre, détail : `git show b7b7828:docs/recap_2026-12-02.md`, supprimé le 2026-12-07)

- `2691267` 02/12 13:14 : fausses frontières, places de dépose, porteur par du connu, RELAY -> IDLE pour les drones garés
- `71dd7b3` 02/12 15:54 : frontières : un mur vu certain par au moins deux drones reste une barrière
- `c205b26` 02/12 16:45 : blessés sur le passage, fusion des doublons de blessés (30 px), mode plan garé comme tasks, classe « fixe » retirée
- `df8fbda` 02/12 17:09 : mission VERIFY commune aux deux modes ; tâches de connectivité, relais en chaîne et suiveurs retirés du code
- `f05118d` 02/12 17:29 : options actives codées en dur, options mortes retirées ; `docs/OPTIONS.md` et `perf/options.py`
- `a846c3b` 02/12 17:39 : dépose : la règle des 150 pas se déclenche toujours (M02 5/6 -> 6/6)

### Outils et cartes de test

- `33c85fa` 02/12 10:58 : `record_debug --comm-range`, `--bb-maps-all`, `perf/map_lag.py`
- `1d9454d` 02/12 11:25 : cartes de test MapDepose01 et MapBlocs01
- `d74bec5`, `8c9ec75` 02/12 : vidéos de debug et replays en H.264 (ffmpeg) ; carte MapBlesse01
- `70eb3f3` 07/12 : `perf/oracle_run.py` (agent oracle) et note de la série e9db78b

### Modèle hors simulateur (état : `perf/modele/ETAT.md`)

- `b7b7828` 02/12 19:04 : `perf/reference.py` (modèle oracle, alors appelé borne « transport seul ») et `perf/modele_essaim.py`
- `e9db78b` 04/12 17:01 : paquet `perf/modele/` (modèle réel, alors appelé modèle de référence), `perf/compare_runs.py`
- `8112dda`, `a3355d8`, `3b0885c` 04/12 : versions V0 à V6, `perf/graphe_temporel.py`, `perf/tableau_points.py`, série à 6 drones
- `e203cf1` 07/12 : option « finir la pièce » (V7), section « Pour reprendre » d'ETAT.md

### Documentation

- `fe684aa` 02/12 : récap du 02/12 et paquet A (proposition, jamais codée) ; `70eb3f3` 07/12 : paquet A en un seul fichier
- `92e3d72` 03/12 : rapport du TD SLAM (`TD_slam/`, sans lien avec l'agent)
