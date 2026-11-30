# Mécanismes codés « à la main » (règles spéciales au-dessus des algorithmes de base)

> Vérifié contre le CODE le 2026-11-24 (noms de fonctions, paramètres de `config.py`, seuils en dur). La documentation
> est dispersée (`README.md` de ce dossier, `perf/README.md`, docstrings) et le `README.md` peut avoir des sections en
> retard (résultats chiffrés, réglages) : en cas de doute, le code et `config.py` font foi. Mettre à jour ce fichier
> quand on ajoute / retire une règle spéciale.

Inventaire pour explorer le code vite et savoir où regarder quand un comportement surprend. Algorithmes de base :
EKF (`estimator.py`), recalage scan → carte (`scanmatch.py`), grille log-odds (`perception.py`, `gridmap.py`),
gossip (`comms.py`), Dijkstra / frontières (`pathing.py`), topologie (`topo.py`), allocation d'équipe (`teamplan.py`),
suivi de route (`controller.py`). Tout ce qui suit est une règle ajoutée par-dessus, avec des seuils réglés à la main.

Le cerveau d'un drone (`Brain`) est réparti par sujet (méthodes `brain._x` citées ci-dessous : chercher dans ces
fichiers) : `brain.py` (boucle du pas, décision, replanification, route), `brain_world.py` (corps mobiles, fantômes,
blessés, couverture), `brain_tasks.py` (allocation des tâches, consensus, coût d'opportunité, tronçons),
`brain_zones.py` (zones sans radio, voisins tus, épaves, zones mortelles), `brain_motion.py` (asservissement, évitement,
passages étroits, stationnement), `brain_plan.py` (mode « plan », gardé comme référence), `brain_debug.py` (boîte noire), `geom.py` (petites fonctions de géométrie).

Colonne « piste » : ce qui pourrait la remplacer par un mécanisme général (voir `perf/README.md` pour mesurer).
Diagnostic des décisions : `python perf/trace_replans.py --steps 600 --quiet` (raisons des replans, conflits,
cohérence des plans entre drones, voies en double, sauvetages).

## Coordination entre drones (qui fait quoi)

| Mécanisme | Où | Ce qu'il fait | Piste |
|---|---|---|---|
| Voies d'exploration « réservées » | `brain._refresh_explore` (`claim_penalty` si une frontière est à < `frontier_spacing` de la cible d'un autre meneur) | pénalité **symétrique** : deux meneurs sur la même voie la quittent ensemble puis reviennent | enchères au niveau du plan (essai direct : conflits x4, sauvetages retardés) |
| Frontières d'autres réseaux | `teamplan._frontier_points` (`claim_penalty`, `claim_radius`) | surcoût des frontières visées par des drones hors de mon réseau | annuaire des tâches (réservations à bail) |
| Hystérésis de voie / binôme / tâche | `teamplan.plan` (`lane_sticky_*`, `sticky_gain/bonus`, `keep` des voies), `brain._refresh_explore` (`switch_gain`) | garder sa tâche si l'autre n'est pas nettement meilleure | normal dans une enchère (marge du tenant) |
| Réseau connexe deviné | `network.py`, `teamplan.component` (`comp_fresh` 30 pas, `comp_link` 240 px) | équipe du plan = états reçus récents + liens entendus / prévus par la distance | mesuré faux dans 2/3 des plans ; appartenance par accusés de réception |
| Plan d'équipe recalculé par chaque drone | `brain._replan` → `teamplan.plan` | même algorithme sur des vues différentes → 13-17 % de rôles divergents | plan = proposition de postes + enchères |
| Réserve pour blessés, drone posté à la base | `teamplan.plan` (`reserve_w` ; `n_base` = 1 si au moins 6 drones libres, en dur) | un nouveau blessé change le budget de rôles → redistribution (`wounded-change`) | allocation incrémentale |
| Petit réseau | `teamplan.plan` (`small_net`, `small_net_wounded_cost`) | isolé / binôme : pas de dépose, réserve seulement pour un blessé proche | |
| Explorateur prioritaire sur relais | `teamplan.plan` (`relay_budget`) | les relais ne sont pris que parmi les non-explorateurs | |
| Suiveur | `teamplan.plan` étape 4, `brain._refresh_follow`, `_no_follow` | drone libre le plus proche du meneur ; un autre suiveur plus proche → je laisse 60 pas | |
| Meneur attend son suiveur | `brain._control` | ralentit si le suiveur décroche (radio) | |
| Priorité de passage | `brain._yield_dir`, `_prio` | porteur > receveur > va-chercher > explorateur/suiveur > relais, puis id ; on s'écarte de la route annoncée d'un plus prioritaire ; attente bornée | |

| Tâches à un seul élu (`alloc_mode = "tasks"`, défaut depuis le 2026-11-23 ; `"plan"` reste disponible) | `tasks.py`, `brain._tasks_assign`, `_resolve_conflicts`, `_bid` | blessés libres et zones à explorer (frontières regroupées à < `frontier_spacing`) générés au fil de l'eau ; identité stable ; enchère = coût de chemin PUR (les bonus ne servent qu'à l'ordre de mes choix) ; tâche perdue = suivante de ma liste sans recalcul ; rien à prendre = relais si point d'articulation, sinon base | état 2026-11-23 (300 pas) : 80 changements contre 114 au plan, sauvetage aussi rapide, mais meneurs voisins x2 ; relais numérotés et suiveurs pas encore en tâches |
| Engagement (mode tasks) | `brain._tasks_assign` | je garde un blessé / une dépose / un suivi tant qu'il existe et qu'on ne me surenchérit pas ; une zone à explorer n'engage pas | allers-retours ÷3 |
| Reprise après consensus (mode tasks) | `brain._resolve_conflicts` (`_lost_t`) | tâche perdue reprise au contrôle suivant (3 pas), le temps de recevoir les annonces | clignotements < 10 pas : 29 -> 4 |
| Bonus de taille plafonné (mode tasks) | `tasks.build` (`frontier_size_cap`) | une grande frontière ne passe plus devant un blessé proche | 9 sauvés à t=1300 au lieu de 6 |
| Zone atteinte écartée (mode tasks) | `brain._replan_reason` | zone atteinte qui reste une frontière (inconnu inobservable) bannie 300 pas pour ce drone | plus de boucle à 5 drones |
| Trace partagée | `brain.step` (`_trail`, `_near_t`), `AgentState.trail` | amas suspects approchés marqués pour tout l'essaim, même hors réseau | visites inutiles 25 -> 14 |
| Parking (mode tasks) | `brain._tasks_assign` | sans tâche : SA place de départ (plus d'agglutinement) | |
| Règle d'arbitrage unique | `tasks.mine` / `tasks.claims` | coût de chemin jusqu'à CETTE tâche, puis id ; tenant gardé sauf battu, `claim_margin` pour prendre ; bail `lease` ; enchère qui monte si le drone n'avance plus | utilisée aussi par `_resolve_conflicts` en mode plan (blessé, dépose, suiveur) ; voies du mode plan : encore `_refresh_explore` |
| Point d'articulation du réseau radio | `network.articulation_points`, `brain._real_cut` (liens `heard` des états < `lease` pas), `cut_penalty` | (mode tasks) partir loin coûte à un drone qui relie deux parties ; sans tâche, il reste en place : relais émergent | |

## Zones spéciales (détail : `ZONES.md`)

| Mécanisme | Où | Ce qu'il fait |
|---|---|---|
| Demi-tour sur une zone sans radio nouvelle | `brain._nocom_watch`, `_probe` | radio perdue loin de toute entrée connue (150 px) : je ressors, publie l'entrée orientée (`gates`), et vais jusqu'à un voisin pour la transmettre |
| Pénalité devant une entrée sans radio | `tasks.build` (`nocom_cost`, `nocom_range`) | les zones à explorer derrière une entrée connue passent après les autres |
| Suspect | `brain._watch_silences` (200 px, 0,3 px/pas, `lease`) | voisin entendu qui se tait d'un coup en marchant ; pas près d'une entrée sans radio connue ; expire 600 pas |
| Vérification | `tasks.build` (`verify_delay` 30, `verify_bonus` 80, `verify_back` 60) | un drone proche va voir depuis l'extérieur |
| Épave | `brain._detect_kills`, `_still` (10 + 10 positions, 10 px ; `kill_confirm` 40 ; 50 px « annoncé ») | drone vu, non annoncé, immobile, alors qu'il manque quelqu'un -> zone mortelle |
| Prudence | `brain._control` (`_unclaimed` : 150 / 80 px ; masque à 20-60 px devant ; `_watch_until`) | ralentir vers une épave possible ; ralentir / reculer devant une zone ; le témoin s'arrête pour confirmer |
| Forme des zones | `pathing.disc_mask` (provisoire, cercle `kill_radius`), `pathing.kill_mask` (confirmée), `brain_zones._detect_kills` | confirmée : goutte d'eau (murs) partant de l'épave ET de 50 px après le dernier point où le drone mort a été entendu (là où était la bulle de soupçon) ; rognée par les **trajets** des drones vivants (couloirs continus de 30 px), seulement là où ils passent DANS la zone rouge, gardés en mémoire : la zone ne fait que rétrécir. Le trajet du drone mort compte jusqu'à 15 px avant son dernier point entendu (limite de la zone) |
| Rester hors des zones rouges | `pathing.frontiers`, `brain_avoid._yield_place`, `brain_motion._control` (`sortie-zone`) | aucune cible d'exploration dedans ; l'esquive ne s'y range ni ne les traverse ; un drone sans blessé qui s'y retrouve en ressort d'abord par sa trace |

## Blessés

| Mécanisme | Où | Ce qu'il fait |
|---|---|---|
| Meneur qui prend un blessé proche | `brain._take_nearby_wounded` (`explore_take_dist`) | évite qu'il explore l'ombre lidar du blessé en gênant celui qui vient le chercher |
| Dépose devant la porte | `teamplan.drop_task`, `_drop_point`, `_at_door` | un meneur qui quitte une pièce finie y dépose d'abord le blessé, un autre le ramène |
| Coût d'opportunité (mode tasks) | `brain._tasks_assign`, `_my_work`, `_base_dist` (`opp_cost`) | **en essai** : enchère sur un blessé + retour base → ma zone à explorer (0 pour un drone libre) ; dans MON ordre de choix, un blessé m'engage aussi à le porter jusqu'à la base. Effet attendu (émergent) : les explorateurs loin de la base continuent d'explorer, les drones libres transportent |
| Transport par tronçons (mode tasks) | `brain._leg_drop` (`leg_drop`, `leg_min_rest`, `leg_margin`) | **en essai** : le porteur dépose à l'entrée d'un passage de sa route (de son côté, un peu à l'écart) si un drone de son réseau attend sans tâche et que son temps libéré (porter K → base + base → ma zone − K → ma zone) dépasse l'attente du blessé de 100 pas ; sans zone à explorer, rien à gagner (pas de ping-pong) ; qui reprend le blessé : l'enchère, coût d'opportunité compris |
| Réservation d'un blessé jusqu'à l'arrivée annoncée | `tasks.claims` | la réservation d'un drone parti chercher un blessé vaut jusqu'à son heure d'arrivée annoncée (+ bail, 600 pas au plus), pas seulement 10 pas : sorti de portée radio (pièce isolée), il n'est pas mort ; sans ça un drone à 700 px partait chercher le même blessé |
| Stationnement : laisser passer les porteurs | `brain._park_spot`, `_park_blocking` (`park_make_way`, `park_clear`, `park_horizon`, `park_gap`, `park_speed`) | activé (v2 : porteurs proches dans le temps, places visées par les autres, au pas) : la zone de retour est collée au centre de secours sur toutes les cartes ; un drone garé (ou qui rentre en fin de partie) dont la place est à moins de 50 px de la route annoncée d'un porteur se gare à côté (en fin de partie : 80 px au plus, pour rester dans la zone), puis reprend sa place |
| Tourner autour du porteur | `brain._control` | blessé caché derrière le porteur (sémantique arrêtée au 1er drone) : orbite à ~50 px |
| Approche finale | `brain._approach` | droit dessus, rayons vers lui ignorés (répulsion), vitesse jamais nulle |
| Saisie ratée, cible vide | `brain._control` | on réessaie ; arrivé sans rien voir 25 pas → oubli + bannissement 600 pas ; injoignable → bannissement 300 pas |
| Dépose au centre de secours | `brain._control` | pince fermée, blessé tourné VERS le centre, on fonce à vue ; collé longtemps sans sauvetage → rotation sur place (le blessé balaie le centre) |
| Cap du porteur | `brain._control` | blessé DERRIÈRE dans le sens de la marche, DEVANT à l'approche du centre ; rotation bornée |
| Verdict de dépose | `brain.step` (`drop_check_steps`) | sauvé jusqu'à preuve du contraire ; revu → non sauvé |
| Contrôle négatif (blessé parti) | `brain._check_vanished` | tous les rayons passent plus loin que lui + rien vu → 4 constats → retiré |
| Doublons à la saisie | `brain` (saisie) | blessés connus à < 80 px non vus = doublons du blessé saisi |
| Classe fixe / mobile, pierres tombales | `world.motion_class`, `world.mark_gone` | mobile dès 20 px ; « pris » masque les pistes des autres |
| Blessé fixe = amer sans GPS | `brain._wounded_landmarks` | recalage EKF sur un blessé immobile |

## Déplacement

| Mécanisme | Où | Ce qu'il fait |
|---|---|---|
| Répulsion lidar, plafond de vitesse par dégagement, freinage | `controller._repulsion`, `_clearance_cap`, `command` | évitement local |
| Garde-fou des murs | `controller._guard`, `command` (`wall_guard`, `guard_dist` 16 px) | toute commande, esquives comprises, freine selon l'espace libre ; à moins de 16 px d'un obstacle on retire la vitesse vers lui (on glisse). Un contact coûte 1 pv quelle que soit la vitesse (30 pas de délai) |
| Évitement v3 : qui cède | `brain_avoid._conflicts`, `_rank_first` (`yield_v3`, `yield_horizon` 40, `yield_sep`, `yield_hold` 20, `yield_min_speed`, `prio_explore_first`, `yield_eta_tiebreak`) | conflit seulement si collision PRÉVUE ; un seul cède : porteur > dépose > explorateur > va-chercher > relais, puis le plus près de son but, puis l'identifiant ; on ne cède qu'à un drone qui bouge (vraiment : ~10 pas pour un drone vu sans radio) ; en retour de fin de partie, seulement aux porteurs |
| Évitement v3 : sans radio | `brain_avoid._conflicts` (`anon_one_yields`, `_i_yield`, `anon_pass_speed`) | drone vu sans message qui bouge vraiment : je cède (un porteur ne cède jamais) ; deux drones sans blessé qui se croisent cèdent tous les deux (le moins de chocs mesuré : F01 sans radio 58 pv, contre 110 à 207 avec un seul qui cède). En option (`anon_one_yields`) : un seul cède (porteur vu collé au blessé porté, sinon départage par les positions) et l'autre ralentit |
| Évitement v3 : où se ranger | `brain_avoid._yield_place`, `_yield_v3` (`yield_search` 100 px, `yield_speed_v3`, `queue_max_wait` 40) | place libre la plus proche hors du couloir de l'autre, loin des murs, hors des passages étroits et des zones rouges (Dijkstra local) ; sinon recul, sinon arrêt ; attente rangée 40 pas au plus. Remplace la règle de passage et l'esquive (gardées si `yield_v3` = 0) |
| Sens de circulation | `pathing.PlanGrid.solve` (`traffic_rule`, `traffic_cost`), `brain_motion._narrow_mask` (`world.lane_mask`) | dans les couloirs et passages « deux » / larges, rouler sur la moitié gauche coûte plus (arêtes orientées, pente de la distance aux murs) : chacun garde sa droite, sans communication |
| Voies des porteurs (désactivé, même raison) | `brain_avoid._lane_cost` (`carrier_lanes`, `lane_cost`, `lane_px`, `lane_horizon`) | sans blessé, surcoût dans les passages étroits que traverseront les porteurs |
| Coût de proximité des murs, gonflage, repli serré | `pathing.PlanGrid` (`wall_cost_cells` 32 px, `wall_cost_cells_carry` 48 px en portant, `inflate_cells*`), `brain._replan` (`inflates`, `brain_avoid._grid_params`) | rester au milieu des couloirs ; gonflage 1 case (0 en repli serré, 1 en portant : avant 2 / 1 / 3, les passages étroits étaient fermés aux porteurs) |
| Carte topologique unique | `topo.TopoMap` via `keypoints.chokepoints` (`root_xy` = base), `brain_motion._narrow_mask` (tous les 20 pas) -> `world.topo` ; `geom.pos_key` | arbre depuis la base ; chaque région a une clé PARTAGÉE par position (sa porte d'entrée depuis la base ; la base : ("base",)) et sa branche (ancêtre de premier niveau) : deux drones désignent la même pièce sans rien diffuser de plus que la carte ; attributs calculés au même endroit (`annotate`) : classe de passage, zone sans radio, zone rouge, ancienneté de la dernière observation. Rien n'en dépend encore (pas de changement de comportement) |
| Zones sans radio partagées | `zones.py` (`group_gates`, `count_drones`), `brain_zones._nocom_watch` (`links`), `tasks.build` (`nocom_count`) | portes regroupées par les passages publiés (entrée, sortie) ; drones comptés dedans (tus entrés par une porte) ou en route (cible derrière une porte) ; surcoût x (1 + comptés) ; rejeu hors ligne `perf/nocom_offline.py` |
| Passages (points clés) | `keypoints.chokepoints` (`narrow_px`, `wide_px`), `brain._narrow_mask` (tous les 20 pas, `world.chokes`) | portes et couloirs tirés de la carte topologique, classés par largeur : « un » (< 50 px, pas de croisement), « deux » (< 70 px, pas de porteur face à un autre), « large » ; entrées alignées sur l'axe ; debug : zones violet / bleu clair / vert clair, `perf/chokes_map.py` sur la vraie carte |
| Règle de passage (si `yield_v3` = 0) | `brain._narrow_yield` (`narrow_yield`, `narrow_max_wait`) | un drone plus prioritaire va traverser le passage devant moi en sens inverse (« un » : toujours ; « deux » : si l'un de nous porte) → j'attends à l'entrée (jusqu'à 150 pas) ou je recule si j'y suis ; prime sur l'esquive latérale ; même sens : file d'attente |
| Coût autour des autres drones | `pathing.extra_cost_from_agents`, `brain._agent_cost` (`route_agent_cost`, désactivé) | désactivé : la route dépendait de celles des autres, qui dépendaient d'elle (routes qui changeaient sans cesse dans un couloir commun). La route est un guide stable (carte, sens de circulation) ; les autres drones sont gérés par l'évitement local |
| Blocage → manœuvre de dégagement | `brain._control`, `_start_recovery` | presque immobile 60 pas → recul à l'opposé de l'obstacle, ±40° alterné |
| Route bloquée | `brain._route_blocked` | les 150 px suivants traversent un mur connu → replan |
| Retour en fin de partie | `brain._time_to_go_home`, `_home_grid` (`home_window`, `home_margin`) | rentrer quand le temps restant ≈ trajet (vrai chemin depuis la zone de retour) + marge |
| Amas suspects | `pathing.frontiers` (`blob_*`), `brain._mark_near` | petit tas « mur » de la taille d'un blessé = frontière tant qu'aucun drone n'est passé près |

## Estimation et carte

| Mécanisme | Où | Ce qu'il fait |
|---|---|---|
| Choc en rotation, odomètre seul en portant | `estimator._rot_increment` (`rot_shock_deg`, `rot_model_sigma_carry`) | le modèle de commande ne vaut plus |
| Rotation subie en contact | `estimator._rot_increment` (`rot_drift_*`, `contact_range`) | cumul de la rotation ignorée, réinjectée au-delà de 5° ; essayé : deux régimes (modèle / odomètre) sans seuil, meilleur sur banc mais pire dans le jeu en portant sans GPS (couple persistant du blessé) -> retiré |
| Choix des références de recalage | `brain.step`, `scanmatch.py`, `landmarks.py` | pose sur les murs des AUTRES tous les `sm_pose_period` (30) pas, plancher `sm_floor_xy` (4 px) ; cap sur ma carte seulement si très incertain ; coins « essaim moins moi », pas avec GPS (`lm_use_with_gps`) : calibrage err/sigma 1,9 -> 1,5 (`perf/pose_errors.py`) |
| Mon blessé porté hors du lidar | `brain._bodies` (`mask_own_carry`) | invisible au sémantique une fois saisi : ses points servaient de murs au recalage et à ma carte |
| Une détection par drone | `tracker.update` | rayons sémantiques d'un même drone fusionnés (2,5 rayons) : plus de pistes fantômes |
| Règles anti-effacement de murs | `perception.ScanIntegrator` | marge / sin(incidence), cellules certaines, rayons fiables, impacts lointains poids 1, corps mobiles masqués |
| Intégration conditionnée au mouvement | `brain._moved_since_scan` | 6 px / 4° / au plus tard 10 pas |
| Impacts fantômes des blessés | `brain._clear_phantoms` | effacer de ma couche les impacts gravés avant reconnaissance |
