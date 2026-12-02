"""Tous les paramètres de l'agent au même endroit, du plus général (qui fait quoi dans l'équipe) au plus particulier
(filtres, capteurs). Tout en bas : les valeurs mesurées sur le SIMULATEUR (dynamique, bruit des capteurs), à ne pas
régler mais à revérifier si la version du simulateur change (drone_base.py, definitions.py, constants.py,
drone_sensors.py).

Unités : px, pas de simulation ; « coût » = longueur de chemin en cellules (8 px) pondérée par le coût du terrain
(sauf mention px).
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Params:
    # ================================================================================== ÉQUIPE : QUI FAIT QUOI
    # ---- mode d'allocation ---------------------------------------------------------------------------------------
    # "plan" = chacun applique sa ligne du plan d'équipe ; "tasks" = tâches à un seul élu (blessés, zones à explorer)
    # générées au fil de l'eau, une règle d'arbitrage unique (tasks.py), sans plan global
    alloc_mode: str = "tasks"
    replan_period: int = 30          # l'allocation doit suivre les cartes et objets gossipés, pas seulement les blocages
    switch_gain: float = 0.75          # une nouvelle cible doit coûter < 75 % de l'actuelle pour la remplacer

    # ---- réservations / enchères (tasks.py ; aussi _resolve_conflicts en mode plan) ------------------------------
    lease: int = 10
    claim_margin: float = 40.0         # px
    stall_bid_rate: float = 5.0        # px par pas : l'enchère monte quand le chemin restant ne baisse plus (> 10 pas)
    frontier_size_cap: int = 30        # cellules : (mode tasks) le bonus de taille d'une zone est plafonné (un blessé proche
                                       # passe devant toute frontière)
    zone_size: float = 160.0
    # ---- essais (désactivés par défaut, cf. perf/batch.py) ---------------------------------------------------------
    unk_min_cells: int = 0             # poche d'inconnu plus petite que ça : pas de frontière (0 = toutes)
    trail_gain: float = 0.0            # px : (mode tasks) préférence ajoutée à une zone près des traces récentes des autres
    trail_radius: float = 150.0        # px
    kill_detect: bool = True           # voisin muet dont l'épave reste VUE au même endroit -> zone mortelle probable
    kill_radius: float = 75.0          # px : zone bloquée autour de l'épave (sans traverser les murs, pathing.kill_mask),
                                       # et disques orange (épave possible, soupçon). Zones des cartes : 90 x 80 à 120 x 110 px
                                       # (110 avant le 01/12 : zone rouge ~3 fois la vraie sur M02)
    kill_confirm: int = 40             # pas d'observation de l'épave immobile avant de conclure (prudence dès 20 pas)
    # ---- zone sans communication (cf. ZONES.md) -------------------------------------------------------------------
    nocom_probe: bool = True           # radio perdue loin de toute entrée connue : demi-tour jusqu'à la retrouver, puis
                                       # annonce du point d'entrée orienté (champ gates de l'état publié)
    nocom_probe_max: int = 100         # pas : abandon du demi-tour
    nocom_cap: int = 5                 # plafond : au plus ça de drones dans une même zone sans radio (dedans ou en route) ;
                                       # au-delà, ses zones à explorer ne sont plus proposées (sauf à ceux déjà dedans). 0 = aucun
    # entrées de zone sans radio (zones.py) : une seule notion de « près d'une entrée »
    nocom_merge_px: float = 30.0       # px : deux passages plus proches (tournés du même côté) = la même entrée, de proche
                                       # en proche (ils dessinent la ligne de la limite)
    nocom_bubble_r: float = 55.0       # px : bulle juste après un passage (la bulle orange d'une coupure : rayon ...
    nocom_bubble_ahead: float = 50.0   # ... autour du point à ça vers l'intérieur)
    nocom_front: float = 20.0          # px : rectangle d'une entrée, devant la ligne (court : la zone mortelle voisine)
    nocom_depth: float = 300.0         # px : ... derrière la ligne (portée lidar : un drone garé dedans reste vu vivant)
    nocom_margin: float = 40.0         # px : ... de chaque côté de la ligne (s'élargit avec les passages fusionnés)
    nocom_line_px: float = 150.0       # px : perdre la radio sur le prolongement de la ligne d'une entrée connue (même
                                       # orientation, à moins de nocom_front de la ligne, jusqu'à ça le long) : même limite,
                                       # pas de demi-tour (la zone n'est pas fusionnée pour autant : liens seulement)
    nocom_silent_max: int = 600        # pas : un drone tu depuis plus longtemps n'est plus compté dedans (état périmé)
    nocom_room: float = 150.0          # px : murs des deux côtés de la ligne plus près que ça : le rectangle couvre le couloir
                                       # (centré sur lui) au lieu des passages + nocom_margin
    verify_bonus: float = 80.0         # (mode tasks, en coût de chemin comme wounded_bonus) vérifier un voisin tu
                                       # (tâche ("v", o)) : un drone proche la prend, pas tout l'essaim (avant : 10000)
    verify_delay: int = 30             # pas de silence avant de créer la tâche (un demi-tour revient en ~15-25 pas)
    verify_back: float = 20.0          # px : poste d'observation hors du disque kill_radius autour du point de coupure,
                                       # avec cette marge (puis plus loin si injoignable) : au plus un mort par zone
    burgard_gain: float = 0.0          # px : (mode tasks) préférence ajoutée par zone d'un autre explorateur recouvrante
    burgard_range: float = 300.0       # px : portée du recouvrement (lidar)
    conn_tasks: bool = False           # (mode tasks) tâches de connectivité : meneur isolé à garder, pont entre groupes
    conn_pref: float = 1000.0          # px : elles passent après les zones libres et les blessés
    relay_hold: bool = False           # relais émergent (point d'articulation du réseau radio : je reste sur place, et
                                       # cut_penalty pour en partir) : désactivé, remplacé plus tard par un vrai rôle relais
    cut_penalty: float = 250.0         # px : un point d'articulation du réseau radio qui partirait au-delà de comp_link

    # ---- plan d'équipe (teamplan.py) : réseau, voies d'exploration, relais, base ---------------------------------
    comp_fresh: int = 30               # pas : état d'un drone assez récent pour le compter dans MON réseau connexe
    comp_link: float = 240.0           # px : lien prévu entre deux drones (positions annoncées extrapolées)
    max_lanes: int = 6                 # voies d'exploration (meneurs) au plus
    lane_share: float = 0.5            # part des drones libres d'un réseau qui mènent une voie d'exploration (le reste :
                                       # relais nécessaires, suiveurs, blessés, base ; les drones en trop explorent aussi)
    frontier_spacing: float = 150.0    # px : deux binômes ne visent pas des frontières plus proches que ça
    frontier_size_gain: float = 2.0    # une grande frontière passe devant une petite un peu plus proche
    wounded_bonus: float = 80.0        # un blessé passe devant une frontière (en coût de chemin)
    explore_switch_penalty: float = 60.0  # teamplan (étape 5) : surcoût d'un blessé pour un drone qui explore :
                                          # il ne quitte sa voie que si c'est nettement rentable
    plan_wounded_first: bool = False   # (mode plan, essai) blessés libres attribués AVANT les voies d'exploration, au moindre coût
    claim_radius: float = 200.0        # px : frontière déjà prise par un drone d'un AUTRE réseau (sa cible / position)
    claim_penalty: float = 120.0       # surcoût de ces frontières (en coût de chemin)
    lane_region_bonus: float = 60.0    # exploration en profondeur : on finit la pièce où l'on est avant d'en changer
    lane_sticky_radius: float = 150.0  # px : on garde sa voie d'exploration si la frontière visée est encore là
    lane_sticky_bonus: float = 80.0    # (40 : meneur et suiveur d'un binôme s'échangeaient les rôles)
    sticky_radius: float = 60.0        # px : même tâche si la cible a bougé de moins que ça
    sticky_gain: float = 0.6           # hystérésis : coût de la tâche déjà annoncée x 0.6 ...
    sticky_bonus: float = 20.0         # ... moins ce bonus (5 : les relais et la base tournaient à chaque plan)
    explore_refresh: int = 10          # pas : un meneur recible la frontière ouverte la plus proche de lui
    plan_relays: bool = False          # (mode plan) relais en chaîne base -> meneur. Désactivés : ils ne font que tenir la radio
                                       # (utiles seulement à portée normale ; un vrai rôle relais viendra)
    relay_snap_cells: int = 8          # un relais peut être décalé de 8 cellules (64 px) pour sortir des passages :
                                       # la radio traverse les murs, il n'a pas besoin d'être sur le chemin
    relay_spacing: float = 200.0       # px : écart entre maillons de la chaîne (avant décalage) ...
    relay_link_max: float = 235.0      # ... et écart max après décalage (radio 250 px)
    follow_dist: float = 70.0          # px : le suiveur se tient à cette distance derrière le meneur
    pair_max: float = 160.0            # px : au-delà, le meneur attend son suiveur
    follow_replan: int = 12            # pas : rafraîchissement de la route du suiveur
    drop_offset: float = 40.0          # px : dépose du blessé derrière la porte, côté pièce parente
    small_net: int = 3                 # réseau de moins de N drones libres (isolé, binôme) ...
    small_net_wounded_cost: float = 50.0   # ... : il ne quitte sa voie que pour un blessé à moins de ce coût (~400 px)
    topo_period: int = 40              # pas : la carte topologique est reconstruite à cette cadence (~8 ms)
    topo_room_core: float = 48.0       # px : noyau de pièce = libre à plus de ça d'un mur connu (topo.py).
                                       # Les cartes du dépôt ont des ouvertures de 70-170 px : 36 (prototype) fusionnait
                                       # tout sur MapMedium02 ; 48 validé sur la vérité terrain (56 fusionne le hall)

    # ================================================================================== MISSIONS
    # ---- blessés : approche, saisie, dépose, retour --------------------------------------------------------------
    explore_take_dist: float = 90.0    # px : un meneur aussi près d'un blessé libre le prend lui-même
    grasp_close_dist: float = 60.0     # px : pince fermée dès cette distance (la saisie se fait au contact)
    approach_min_speed: float = 1.0    # px/pas : vitesse mini de l'approche finale (heurter un blessé ne coûte rien)
    approach_mask_deg: float = 30.0    # rayons lidar ignorés autour de la cible (sinon la répulsion nous en écarte)
    grasp_clear_radius: float = 80.0   # px : à la saisie, les blessés connus non vus autour du saisi sont des doublons
    carry_track_period: int = 15       # pas : la piste du blessé porté suit le porteur
    carry_heading_gain: float = 0.3    # porteur : le cap suit la direction de marche en continu (lissage par pas)
    tow_lat_ratio: float = 1.7         # porteur : déplacement de côté au plus 1,7 x celui dans l'axe du blessé (~60°)
    tow_max_err: float = 60.0          # deg : contrainte d'axe seulement si le cap est à moins de ça de la direction voulue
                                       # (sinon, départ ou grand virage : on avance en tournant)
    rescue_approach_dist: float = 120.0  # centre de secours vu plus près : on fonce dessus à vue (le blessé est sauvé au contact)
    rescue_approach_speed: float = 1.2
    rescue_spin_dist: float = 30.0     # centre plus près que ça ...
    rescue_spin_after: int = 60        # ... depuis N pas sans sauvetage : on tourne sur place (secours si le cap ne suffit pas)
    drop_check_steps: int = 20         # après une dépose, un blessé encore visible n'est PAS sauvé
    drop_self_ban: int = 300           # pas : après une dépose devant une porte, le déposeur ne reprend pas ce blessé
    # blessés sur ma route (brain_shift.py)
    wounded_cost: float = 10.0         # surcoût par case au contact d'un blessé libre (routes seulement ; 0 = désactivé). Le
                                       # traverser « coûte » ~500 px : on fait un détour plus court que ça
    wounded_avoid: float = 34.0        # px : le surcoût tombe à 0 à cette distance (contact : 14 + 12 = 26)
    wounded_shift: bool = True         # explorateur devant un blessé immobile, aucun chemin ne passe : le poser à côté, continuer
    shift_detour: float = 500.0        # px : un chemin plus long que ça ne compte pas comme un contournement
    shift_far: float = 800.0           # coût de chemin max jusqu'à l'endroit où le poser
    shift_max: int = 200               # pas : au plus pour le saisir, et au plus en le portant (sinon posé sur place)
    shift_wait: int = 80               # pas : un autre drone arrive le prendre avant ça : j'attends
    leg_drop: bool = False             # transport par tronçons (brain._leg_drop) : dépose à l'entrée d'un passage si un
                                       # drone libre du réseau le reprend et que l'essaim y gagne du temps
    leg_min_rest: float = 250.0        # px : pas de dépose si la base est à moins de ça (sur ma route)
    info_cost: bool = False            # mode tasks : préférence pour les tâches qui ramènent à portée radio, en proportion
                                       # des cases connues pas encore transmises (carte perdue si je meurs seul)
    info_w: float = 0.15               # px de préférence par case non transmise (3000 cases, une grande pièce : 450 px)
    info_cap: int = 3000
    info_range: float = 220.0          # px : une tâche à moins de ça d'un drone connu ou de la base me ramène à portée
    info_fresh: int = 150              # pas : position d'un autre drone encore utilisable comme point de contact
    opp_cost: bool = False             # mode tasks : enchère sur un blessé + retour base -> mon travail (zone à explorer)
    leg_margin: float = 100.0          # pas : gain minimal (portage + retour évités - attente du blessé)
    wounded_claim_time: int = 300      # pas : blessé réservé par le dernier état connu d'un drone hors de mon réseau
    home_window: int = 2500            # pas avant la fin à partir desquels on évalue le retour au départ
    home_speed_frac: float = 0.6       # vitesse moyenne de retour (freinages, virages, croisements) / v_cruise
    home_margin: int = 120             # pas de marge
    # ---- passage de relais du blessé (désactivé) -----------------------------------------------------------------
    # ---- blessés imaginaires (pistes périmées, blessés mobiles) --------------------------------------------------
    vanish_check_dist: float = 110.0   # px : un blessé connu plus près que ça, en vue directe (lidar) et absent ...
    vanish_checks: int = 4             # ... à N contrôles consécutifs (un pas sur deux) est retiré de la carte

    # ================================================================================== CHEMINS (pathing.py)
    route_avoid_radius: float = 0.0    # px : surcoût de route autour des autres drones seulement à moins de ça (et état
                                       # récent) ; 0 = tous, même lointains ou périmés (ancien comportement)
    inflate_cells: int = 1             # gonflage DUR des obstacles (cellules de 8 px) : la taille du drone, pas plus. Le coût
                                       # de proximité (wall_cost_*) garde les routes au milieu quand il y a la place ; dans un
                                       # passage étroit, la répulsion locale du contrôle gère les murs. Avant 2 (et 3 en
                                       # portant) : les goulots de 30-40 px étaient fermés -> porteurs x2,4 de chemin
                                       # (MapFinal_2025_26_02 : centre -> base 2050 px au lieu de 850 ; perf/time_budget.py)
    inflate_cells_tight: int = 0       # repli si le but est injoignable
    inflate_cells_carry: int = 1       # porteur : le blessé suit dans la trace, même largeur utile
    wall_cost_cells: float = 4.0       # coût de proximité des murs jusqu'à 4 cellules (32 px) : reste au milieu des couloirs
                                       # (6 = 48 px : routes 1,3 à 1,4 fois plus longues que le plus court chemin)
    wall_cost_cells_carry: float = 6.0 # porteur : 48 px (le blessé suit derrière, virages plus larges)
    wall_cost: float = 6.0             # surcoût max (collé au mur)
    los_wall_cells: float = 3.0        # les raccourcis en ligne droite ne passent pas à moins de 3 cellules d'un mur
    contested_wall: int = 8            # (frontières seulement) mur disputé : une couche y voit un mur au moins aussi sûr ...
    contested_k: float = 2.0           # ... et les preuves de vide de toutes < k x les preuves de mur : barrière pour juger
                                       # ce qui reste à explorer, même si la somme l'a troué (0 = désactivé). Routes : non
    contested_sure: int = 12           # ... ou bien : au moins contested_n couches y voient un mur CERTAIN (>= map_lock), quelle
    contested_n: int = 2               # que soit la quantité de vide écrite (le seuil k seul basculait pour 1 point d'écart
                                       # entre deux cartes : un explorateur perdait sa zone, un autre la prenait)
    unknown_cost: float = 2.5          # coût d'un pas en terrain inconnu (planification optimiste)
    frontier_min_cells: int = 3        # cases profondes (> frontier_wall_px des murs) au moins dans la région inconnue derrière
    frontier_wounded_clear: float = 52.0   # px : pas de frontière collée à un blessé connu (son ombre lidar)
    # amas suspects (pathing.frontiers) : petit tas « mur » isolé de la taille d'un blessé (diamètre 24 px = 3 cellules)
    blob_max_cells: int = 16           # cellules occupées au plus
    blob_max_side: int = 5             # cellules : côté max de sa boîte englobante
    check_near: float = 140.0          # px : amas réglé quand un drone est passé à moins de ça (capteur sémantique
                                       # 200 px, 35 rayons : un blessé y est vu à coup sûr)
    semantic_cover: bool = False       # couverture par rayons lidar (ca2e965) ; False = disque plein (avant) : les amas
                                       # suspects collés aux obstacles restaient non couverts -> revisites

    # ================================================================================== CONTRÔLE (controller.py, brain)
    v_cruise: float = 4.0              # px/pas (vitesse max théorique ~11 px/pas)
    v_carry: float = 3.2              # px/pas en portant (max physique ~3,6) ; 2,5 -> 3,2 : fin de partie -8 à -10 %, même santé
    brake_frac: float = 0.7            # part de l'accélération max réservée au freinage
    lookahead: float = 45.0            # px : point visé sur la route, au plus (ligne droite à pleine vitesse)
    lookahead_min: float = 20.0        # px : au moins (virages lents)
    lookahead_time: float = 8.0        # pas : point visé = vitesse prévue x ce temps
    wall_margin: float = 14.0
    brake_look: float = 60.0           # px : obstacles pris en compte par la contrainte de freinage (controller)
    slide_frac: float = 0.3            # freinage qui enlève plus de 70 % de la vitesse voulue : glisser le long de l'obstacle
    guard_push: float = 1.0            # px/pas : recul quand un obstacle est plus près que guard_dist
    vel_time_const: float = 6.0        # pas : constante de temps de l'asservissement de vitesse
    rot_gain: float = 3.0              # rotation = gain x erreur de cap (0,176 rad/pas pour 1 : gain 3 -> ~50 % par pas)
    narrow_px: float = 25.0            # px : cellule « un drone » = libre à moins de ça d'un mur connu
    wide_px: float = 35.0              # px : demi-largeur sous laquelle un porteur ne croise pas un autre drone (keypoints)
    park_make_way: bool = True         # drones garés (zone de retour, collée au centre de secours) : laisser passer les porteurs
    park_clear: float = 50.0           # px : un drone garé s'écarte si la route annoncée d'un porteur passe plus près
    park_horizon: int = 200            # pas : seuls les porteurs qui arrivent bientôt font s'écarter
    park_gap: float = 45.0             # px : une place d'écart loin des autres drones ET des places qu'ils visent
    park_speed: float = 1.5            # px/pas : vitesse pour se garer / s'écarter (près de sa place)
    # ---- évitement v3 (brain_avoid.py) : un seul drone cède par conflit, vers une place libre ; garde-fou des murs
    guard_dist: float = 20.0           # px (lidar, depuis le centre) : on freine pour s'arrêter à cette distance (corps : 12-17 px)
    yield_horizon: int = 40            # pas : prévision des positions (routes annoncées, sinon vitesse vue)
    prudence: float = 0.5              # CURSEUR GLOBAL : 0 = partie rapide (des chocs), 1 = partie lente (sans perte de vie).
                                       # Toutes les marges en dérivent (safety_tau, brake_use, lat_margin, ctl_lag), via la
                                       # vitesse (réaction) et l'énergie cinétique (freinage v² / 2a)
    pred_growth: float = 0.2           # px par pas d'horizon : incertitude de la prévision
    carry_swing: float = 6.0           # px : en portant, le blessé traîné derrière n'élargit sur les côtés que de son balancement
    carry_tail: float = 30.0           # px : longueur du blessé derrière un porteur (le suivre : écart en plus)
    yield_closing_px: float = 10.0     # px : rapprochement minimal prévu (plus court qu'aujourd'hui d'au moins ça)
    carry_unblock: bool = True         # porteur bloqué (< 15 px en carry_unblock_steps) par un drone devant : il dégage sa
    carry_unblock_steps: int = 60      # route lui aussi (le passage étroit n'est pas un parking)
    anon_carrier_follow: bool = True   # sans radio, deux porteurs : le plus loin du centre de secours ralentit et suit
    carry_follow_speed: float = 1.0    # px/pas
    mouth_px: float = 40.0             # px : pas de place pour attendre à moins de ça de l'entrée d'un passage
    yield_sweep_len: float = 150.0     # px : chemin restant d'un drone prioritaire pris en compte
    prio_stuck_px: float = 15.0        # un prioritaire qui avance de moins de ça en prio_stuck_steps pas, à plus de
    prio_stuck_steps: int = 60         # prio_near px de moi, est bloqué ailleurs : on ne l'attend pas
    prio_near: float = 60.0
    keep_dist: float = 80.0            # px : régulateur de distance, drones devant moi sur ma route jusqu'à cette distance
    yield_min_speed: float = 0.5       # px/pas : on ne cède qu'à un drone qui bouge (deux drones à l'arrêt s'attendaient)
    yield_search: float = 100.0        # px : rayon de recherche d'une place où se ranger
    yield_speed_v3: float = 2.0        # px/pas : vitesse pour aller se ranger
    # places de dépose (brain_drop) : plusieurs porteurs déposent en même temps, chacun à sa place le long des faces du
    # centre de secours que voit le capteur sémantique ; réservées par radio ; attente à distance si toutes sont prises
    drop_off: float = 34.0             # px : distance de la place à la surface vue du centre (sur le rayon qui l'a vue)
    drop_gap: float = 100.0            # px : écart entre deux places
    drop_reach: float = 22.0           # px : arrivé à ma place à moins de ça, je fonce sur la face
    drop_half: float = 20.0            # px : demi-largeur libre exigée entre la place et la face (drone 14 + blessé, jeu)
    drop_give_up: int = 150            # pas près de ma place (60 px) sans sauvetage : j'en change
    drop_wait: float = 170.0           # px du centre : sans place, j'attends à cette distance
    yield_eta_tiebreak: bool = True    # priorité égale : le plus près de son but passe d'abord (file des porteurs à la base)
    yield_eta_margin: float = 20.0     # pas : écart d'arrivée en dessous duquel on départage par l'identifiant
    prio_explore_first: bool = True    # l'explorateur passe avant le drone qui va chercher un blessé
    route_agent_cost: bool = False     # routes : surcoût autour des positions / routes annoncées des autres. Non : la route
                                       # dépendait de celles des autres, qui dépendaient d'elle : elles ne se stabilisaient
                                       # pas dans un couloir commun. Les autres drones : évitement local seulement.
    carrier_lanes: bool = False        # routes : surcoût dans les passages étroits que traverseront les porteurs
    lane_cost: float = 3.0             # surcoût par case (coût de base 1, murs jusqu'à +6)
    lane_px: float = 24.0              # px : demi-largeur de la voie d'un porteur
    lane_horizon: int = 300            # pas : routes des porteurs prises en compte
    traffic_rule: bool = True          # sens de circulation : dans les couloirs et passages « deux » / larges, chacun roule
                                       # sur la moitié DROITE de son sens de marche (coût de route orienté, même règle partout)
    route_simplify_px: float = 6.0     # px : simplification des routes (Douglas-Peucker), écart maximal au chemin calculé
    map_wall_bias: float = 4.0         # px : la grille (8 px) épaissit chaque mur d'environ une demi-case (couloir de 88 px
                                       # vu à 80) ; ajouté par côté aux largeurs lues sur la carte (voies, croisement possible)
    lane_hw_max: float = 60.0          # px : voies de circulation là où la demi-largeur locale est au plus ça
    lane_max: float = 22.0             # px : décalage maximal de la ligne de voie par rapport au milieu
    lane_wall_gap: float = 6.0         # px : marge au mur (en plus du rayon) de la ligne de voie
    alive_px: float = 30.0             # px : un drone vivant passé à moins de ça d'une épave possible la lève
    frontier_wall_px: float = 16.0     # px : une région inconnue vaut d'être explorée si elle a des cases plus loin que ça de tout mur
    frontier_center_cells: float = 4.0 # cible de frontière : dégagement compté jusqu'à 4 cases
    frontier_center_gain: float = 2.0  # coût de chemin (cases) échangé contre une case de dégagement
    traffic_cost: float = 1.0          # voies : surcoût par case x écart à la ligne de voie (0 sur la voie, 4 au plus)
    # ---- recherche des blessés mobiles (brain_tasks._search)
    search_idle: bool = False          # (paquet A, à revoir) sans tâche : revoir les blocs vus il y a longtemps (blessés mobiles)
    search_cell: float = 120.0         # px : taille d'un bloc de recherche
    search_stale: int = 600            # pas : un bloc vu depuis plus longtemps redevient intéressant
    search_gain: float = 1.0           # px de préférence par pas d'ancienneté
    search_cap: int = 1500             # pas : ancienneté plafonnée
    recover_steps: int = 30            # durée de la manœuvre de dégagement après un blocage
    recover_carry_turn: float = 60.0   # deg : en portant, rotation bornée pendant le dégagement (sens alterné)

    # ================================================================================== CARTE (perception.py, gridmap.py)
    resolution: float = 8.0
    chunk: int = 16
    ev_free: int = -1
    ev_hit: int = 3
    max_pose_sigma_for_mapping: float = 14.0
    map_margin_cell: float = 1.0       # rayons libres arrêtés à map_margin_cell cellules du mur (/ sin incidence)
    map_margin_k: float = 0.0          # rayons libres arrêtés avant l'impact de k x (décalage dû à la pose) / sin(incidence)
    map_margin_max: float = 60.0       # px
    map_lock: int = 12                 # |log-odds| de MA couche à partir duquel une cellule est certaine (mur / vide) :
                                       # seuls des rayons fiables la contredisent
    map_rel_range: float = 200.0       # px : rayon fiable = impact continu, à moins de ça ...
    map_rel_sin: float = 0.5           # ... et incidence franche (sin de l'angle rayon / mur)
    map_far_buffer: float = 16.0       # px : un rayon sans impact n'écrit pas de libre dans les 2 cellules avant sa portée
    map_far_hit: float = 250.0         # px : impact plus loin que ça : poids 1 (décalage latéral dû au cap)
    # intégration d'un scan seulement si le drone a bougé depuis le dernier scan intégré (relais, base, drone bloqué :
    # rien de neuf à voir, et des scans répétés du même point partagent la même erreur de pose -> surconfiance)
    int_move_px: float = 6.0           # px parcourus ...
    int_turn_deg: float = 4.0          # ... ou degrés tournés ...
    int_max_period: int = 10           # ... sinon au plus tard tous les N pas (la scène bouge : drones, blessés)
    # capteur sémantique (drone_semantic_sensor.py) -> pistes d'objets : distance + N(2.5, 1) (biais +2,5 px,
    # écart-type 1 : np.random.normal(2.5) prend 2.5 comme MOYENNE), angle exact mais discrétisé (35 rayons, 10,3°) ;
    # la distance va jusqu'à la SURFACE du blessé (rayon 12)
    sem_dist_bias: float = 2.5
    sem_sigma_r: float = 2.0
    sem_sigma_b: float = 0.05          # rad (~3° : écart-type d'une erreur uniforme de ±5°)
    wounded_radius: float = 12.0

    # ================================================================================== RECALAGE SCAN -> CARTE (scanmatch.py)
    sm_enabled: bool = True
    sm_field_period: int = 10          # pas : champs lissés de la carte recalculés à cette cadence
    sm_pose_period: int = 30           # pas : recalage en position (les autres pas : cap seul). L'erreur de la carte
                                       # des autres change peu d'un recalage à l'autre : tous les 6 pas, la même erreur
                                       # comptait comme des mesures indépendantes (perf/pose_errors.py : err/sigma 1,9)
    sm_occ_sat: float = 10.0           # log-odds : mur « sûr » (saturation du champ d'occupation)
    sm_min_points: int = 30
    sm_min_score: float = 0.5          # occupation moyenne aux impacts après recalage
    sm_max_dth: float = 8.0            # deg : correction max acceptée
    sm_max_dxy: float = 15.0           # px
    sm_res_floor: float = 0.15         # plancher de l'écart-type des résidus (occupation, sans unité)
    sm_trim: float = 0.2               # part des impacts au plus grand résidu ignorés à chaque itération (zones neuves,
                                       # objets mobiles non masqués) ; 0 = tous
    sm_n_eff: int = 10                # points réellement indépendants (erreurs de carte corrélées)
    sm_floor_xy: float = 4.0           # px : plancher de la mesure (la carte des autres a l'erreur de pose de ceux qui
                                       # l'ont tracée : ~4-5 px avec GPS)
    sm_floor_th: float = 0.7           # deg
    sm_own_floor_th: float = 1.5       # deg : cap recalé sur MA carte alors que la boussole marche
    sm_own_min_sth: float = 1.5        # deg : sans GPS, cap recalé sur MA carte seulement au-delà de cette incertitude

    # ================================================================================== ESTIMATEUR DE POSE (estimator.py)
    gps_meas_sigma: float = 0.7        # bruit blanc résiduel sur le GPS (tout le gros du bruit est dans le biais)
    compass_meas_sigma: float = math.radians(0.7)
    mask_own_carry: bool = True        # retirer du lidar MON blessé porté (invisible au sémantique) : recalage, carte
    lm_use_with_gps: bool = False      # avec GPS : pas de recalage sur les coins (leur position vient des poses de
                                       # l'essaim, les miennes comprises : compté deux fois, filtre trop confiant)
    landmark_sigma_r: float = 2.5
    landmark_sigma_b: float = math.radians(1.5)
    gate_chi2: float = 11.0
    accel_model_trust: float = 0.15    # écart-type d'accélération non modélisée (px/pas^2)
    # modèle de mouvement de l'EKF (mesuré, cf. estimator.py) : bien plus précis que l'odomètre hors chocs
    rot_model_sigma: float = math.radians(0.12)        # rotation = commande x ang_per_cmd (résidu mesuré 0,07°)
    rot_model_sigma_carry: float = math.radians(2.0)   # en portant : couple du blessé (résidu mesuré 1,9°)
    rot_shock_deg: float = 4.0         # écart modèle / odomètre au-delà duquel on suit l'odomètre (choc)
    # rotation SUBIE lente (poussé par un drone / un porteur : ~2,5°/pas, sous rot_shock_deg) : en contact, la rotation
    # que le filtre ignore (odomètre - cap retenu) est cumulée ; au-delà de rot_drift_deg elle est réinjectée, l'odomètre
    # est suivi seul rot_follow_steps pas et l'incertitude du cap gonflée (boussole et recalage reprennent la main)
    rot_drift_deg: float = 5.0
    rot_drift_decay: float = 0.8
    rot_follow_steps: int = 5
    contact_range: float = 40.0        # px : obstacle (lidar) plus près que ça = contact possible
    # vitesse = frottement + accel x commande : résidu mesuré 0,06 px/pas (odomètre 0,30), MAIS en rejouant l'EKF sur
    # des parties enregistrées, faire confiance au modèle dégrade la POSITION (petit biais intégré ; en portant, le blessé
    # traîné tire le drone de côté et corrompt le cap) : odomètre dominant. Le modèle sert à la vitesse du contrôle.
    vel_model_sigma: float = 5.0
    vel_model_sigma_carry: float = 5.0
    vel_model_sigma_blind: float = 0.4 # odomètre coupé
    odo_th_coupling: bool = True       # la mesure odométrique (direction du déplacement, bruit 8°) corrige aussi le cap
    shock_vel_var: float = 1.0         # px² : incertitude ajoutée à la vitesse quand l'odomètre contredit le modèle

    # ================================================================================== SIMULATEUR (ne pas régler)
    # Valeurs MESURÉES ou lues dans le simulateur : à revérifier seulement si sa version change.
    # ---- dynamique du drone (unités : px, pas de simulation) -----------------------------------------------------
    # Un pas de simulation = 10 micro-pas pymunk de 0,1 s (playground.step), soit 1 s de physique ;
    # la force n'est appliquée que pendant le 1er micro-pas (pymunk la remet à zéro). Valeurs mesurées
    # en boucle ouverte sur le vrai simulateur (forward = 1, rotation = 1).
    accel_per_cmd: float = 0.55        # px/pas^2 pour forward = 1 (300 N / 50 kg * 0.1 s ~ 0.6, moins le frottement)
    accel_per_cmd_carry: float = 0.18  # en portant : blessé de 100 kg accroché au drone de 50 kg -> masse x3
    drag: float = 0.95                 # SPACE_DAMPING par seconde de physique = par pas
    ang_per_cmd: float = 0.176         # rad/pas pour rotation = 1 (ANGULAR_VELOCITY * ANGULAR_SPEED_RATIO * 1 s)
    robot_radius: float = 14.0         # px : corps du drone = enveloppe de son image 24 x 24 (12 px côtés, 17 px coins) ; contacts
                                       # mesurés entre 26 et 33 px de centre à centre (10 sous-estimait : chocs malgré le garde-fou)
    # ---- bruit des capteurs (drone_sensors.py) -------------------------------------------------------------------
    gps_phi: float = 0.98
    gps_sigma: float = 5.0
    compass_phi: float = 0.98
    compass_sigma: float = math.radians(4.0)
    odom_sigma_dist: float = 0.2
    odom_sigma_alpha: float = math.radians(8.0)
    odom_sigma_theta: float = math.radians(1.0)
    lidar_sigma: float = 2.5           # drone_lidar.py : N(0, 2.5) sur TOUS les rayons (y compris sans impact : 300 + bruit)
    lidar_max_range: float = 300.0

    # ---- réglages dérivés du curseur `prudence` (pas des champs : un seul réglage à toucher)
    @property
    def safety_tau(self) -> float:
        """Temps de réaction gardé (pas) : suivre un drone, partir se ranger. 1 (rapide) à 6 (prudent)."""
        return 1.0 + 5.0 * self.prudence

    @property
    def brake_use(self) -> float:
        """Part du freinage maximal sur laquelle on compte : 1 (rapide) à 0,5 (prudent : distance de freinage doublée)."""
        return 1.0 - 0.5 * self.prudence

    @property
    def lat_margin(self) -> float:
        """Marge de croisement au-delà du contact (px) : 2 (rapide) à 8 (prudent)."""
        return 2.0 + 6.0 * self.prudence

    @property
    def ctl_lag(self) -> float:
        """Retard compté pour la boucle de vitesse devant un obstacle (pas) : 1 (rapide) à 3 (prudent)."""
        return 1.0 + 2.0 * self.prudence
