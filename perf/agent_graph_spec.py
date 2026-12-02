"""Couche écrite à la main du graphe de l'agent (perf/agent_graph.py la complète avec le code lu par l'AST).

À tenir à jour quand l'agent change : `python perf/agent_graph.py` signale les références mortes, les drapeaux
inconnus et les fonctions de brain.py qu'aucun nœud ne couvre.

Nœud :
  id, lane (colonne), title, sub (une ligne sous le titre), kind (couleur, cf. KINDS),
  text   : ce que fait l'étape, en clair (les chiffres viennent de config.py / du code) ;
  when   : quand elle s'active, en clair (les conditions EXACTES sont extraites du code et affichées à côté) ;
  refs   : fonctions "module.Classe.méthode" ou "module.fonction" (vérifiées à chaque génération) ;
  flags  : paramètres de config.py qui l'allument : "nom" (booléen) ou "nom==valeur" ; état lu dans config.py ;
  params : paramètres à mettre en avant ; markers : [{"kind": "mission" | "reason" | "ctl" | "src", "value": ...}]
           -> la page liste tous les endroits du code qui produisent ce marqueur, avec leurs conditions ;
  goto   : vue qui détaille ce nœud.
Lien : (source, cible, étiquette) ou (source, cible, étiquette, {"back": True}) pour un retour (pas suivant).
"""

KINDS = {
    "sensor": "Capteur brut",
    "prep": "Prétraitement",
    "estim": "Estimation",
    "percep": "Perception",
    "store": "Mémoire partagée",
    "watch": "Veille",
    "event": "Événement",
    "decide": "Décision",
    "mission": "Comportement",
    "control": "Pilotage",
    "output": "Sortie",
    "off": "Désactivé / autre mode",
}

LANES = {}   # (les colonnes sont dans chaque vue)

COVER_MODULES = ("brain", "brain_*", "drone", "geom")

# ============================================================================ vue 1 : flux de données
FLUX_LANES = [
    {"id": "capteurs", "title": "Capteurs bruts"},
    {"id": "entree", "title": "Entrée, prétraitement"},
    {"id": "estim", "title": "Estimation de pose"},
    {"id": "percep", "title": "Perception"},
    {"id": "memoire", "title": "Mémoire partagée"},
    {"id": "veille", "title": "Veille"},
    {"id": "decision", "title": "Décision"},
    {"id": "missions", "title": "Comportements"},
    {"id": "arbitrage", "title": "Arbitrage du pas"},
    {"id": "manoeuvres", "title": "Manœuvres"},
    {"id": "asserv", "title": "Asservissement"},
    {"id": "sortie", "title": "Sortie"},
]

FLUX_NODES = [
    # ---------------------------------------------------------------- capteurs
    dict(id="lidar", lane="capteurs", kind="sensor", title="Lidar", sub="181 rayons · 300 px · σ 2,5 px",
         text="Distances autour du drone, dans son repère. Un rayon sans impact vaut environ 300 px plus le bruit. "
              "None quand le lidar est coupé.",
         refs=["drone.SwarmDrone.control"]),
    dict(id="semantic", lane="capteurs", kind="sensor", title="Capteur sémantique",
         sub="blessés · centre · drones · < 200 px",
         text="Une détection par rayon qui touche une entité : type, distance jusqu'à la SURFACE, angle (≈10°), "
              "saisi ou non. La vue s'arrête au premier drone : un blessé derrière son porteur est caché.",
         refs=["drone.SwarmDrone.control", "drone._kind"]),
    dict(id="gps", lane="capteurs", kind="sensor", title="GPS", sub="biais AR(1) · coupé en zone sans GPS",
         text="Position bruitée, biais lent (AR(1)) estimé par l'EKF. None dans une zone sans GPS.",
         refs=["drone.SwarmDrone.control"]),
    dict(id="compass", lane="capteurs", kind="sensor", title="Boussole", sub="cap · biais AR(1)",
         text="Cap bruité avec biais lent. Coupée avec le GPS.", refs=["drone.SwarmDrone.control"]),
    dict(id="odom", lane="capteurs", kind="sensor", title="Odomètre", sub="(distance, α, Δθ) du pas",
         text="Déplacement mesuré pendant le pas, dans le repère du drone au pas précédent. ≈1° de bruit par pas "
              "sur la rotation.", refs=["drone.SwarmDrone.control"]),
    dict(id="body", lane="capteurs", kind="sensor", title="État du drone", sub="pince · santé · zone de retour",
         text="Blessé saisi ou non (grasped_wounded_persons), santé, présence dans la zone de retour, limite de pas "
              "de la partie (misc_data).", refs=["drone.SwarmDrone.control", "drone.SwarmDrone.__init__"]),
    dict(id="radio", lane="capteurs", kind="sensor", title="Radio", sub="paquets des voisins < 250 px · comm_ok",
         text="Messages reçus des drones à portée (la portée ne dépend que de la distance, pas des murs). "
              "comm_ok = mon émetteur fonctionne (False dans une zone sans radio).",
         refs=["drone.SwarmDrone.control"]),
    # ---------------------------------------------------------------- entrée
    dict(id="frame", lane="entree", kind="prep", title="SensorFrame", sub="drone.py : seul contact avec le simulateur",
         text="SwarmDrone.control construit l'instantané du pas : sémantique filtré (wounded / rescue / drone, "
              "distance 0 = mur ignoré), capteurs coupés → None, messages reçus, comm_ok. Puis Brain.step(frame) "
              "renvoie la commande. Le cerveau est créé au premier pas.",
         refs=["drone.SwarmDrone.control", "drone.SwarmDrone._ensure_brain", "brain.Brain.__init__",
               "brain.Brain.step"]),
    dict(id="contact", lane="entree", kind="prep", title="Contact", sub="obstacle < contact_range",
         text="Un mur, un drone ou un blessé assez près pour pousser le drone ou le faire tourner. L'EKF ne croit "
              "plus le modèle de rotation (rotation subie).",
         refs=["brain.Brain._contact"], params=["contact_range"]),
    dict(id="bodies", lane="entree", kind="prep", title="Corps mobiles connus", sub="depuis la mémoire",
         text="Autres drones (position annoncée extrapolée, état de moins de 5 pas ; rayon 20 + 2σ + 1,5 × âge, "
              "+25 px pour un porteur), blessés libres connus, et MON blessé porté (mask_own_carry). Couvre la "
              "portée du lidar au-delà des 200 px du sémantique.",
         refs=["brain.Brain._bodies"], flags=["mask_own_carry"]),
    dict(id="raymask", lane="entree", kind="prep", title="Masque des rayons", sub="rayons tombés sur un corps mobile",
         when="un pas sur deux, lidar présent",
         text="Les rayons qui touchent un drone ou un blessé (vu au sémantique, ou connu en mémoire) ne doivent pas "
              "devenir des murs. Ce masque sert au recalage scan → carte et à l'intégration dans la carte.",
         refs=["perception.dynamic_ray_mask", "perception._mask_bodies"]),
    # ---------------------------------------------------------------- estimation
    dict(id="ekf_pred", lane="estim", kind="estim", title="EKF : prédiction",
         sub="x, y, θ, v, biais GPS et boussole",
         when="chaque pas",
         text="Vitesse = drag · v + accel · R(θ) · commande du pas précédent ; l'odomètre mesure ce déplacement. "
              "Rotation : fusion du modèle de commande et de l'odomètre ; odomètre seul en cas de choc "
              "(> rot_shock_deg), en portant, et pendant une rotation subie au contact. Une vitesse filtrée à part "
              "sert au pilotage.",
         refs=["estimator.PoseEKF.predict", "estimator.PoseEKF._rot_increment", "estimator.PoseEKF._update_odom",
               "estimator.PoseEKF._predict_velocity"], params=["rot_shock_deg", "accel_per_cmd", "drag"]),
    dict(id="ekf_abs", lane="estim", kind="estim", title="EKF : GPS et boussole", sub="mesure = vrai + biais",
         when="chaque pas où le capteur répond",
         text="Biais AR(1) dans l'état. Mesure GPS rejetée si Mahalanobis² > 18,4 (réacceptée après 20 rejets). "
              "Tant qu'aucun GPS n'a été reçu, l'EKF n'est pas initialisé et le pas renvoie une commande nulle.",
         refs=["estimator.PoseEKF.update_gps", "estimator.PoseEKF.update_compass", "estimator.PoseEKF._maybe_init",
               "estimator.PoseEKF._update", "estimator.PoseEKF._apply"]),
    dict(id="landmarks", lane="estim", kind="estim", title="Amers : coins de murs", sub="SLAM par coins partagés",
         when="lidar présent ; tous les 2 pas sans GPS, 4 avec",
         text="Coins extraits du scan, associés aux coins de l'essaim (Mahalanobis, abstention si ambigu). Recalage "
              "sur l'estimation de l'essaim MOINS la mienne ; sur la mienne seulement sans GPS. Avec GPS : "
              "seulement des coins convergés vus par d'autres. Un nouveau coin est publié à sa 2e observation.",
         refs=["landmarks.LandmarkTracker.process", "landmarks.extract_corners", "landmarks.LandmarkTracker._candidate",
               "estimator.PoseEKF.update_landmark"], params=["lm_use_with_gps"]),
    dict(id="scanmatch", lane="estim", kind="estim", title="Recalage scan → carte", sub="type Hector SLAM",
         when="un pas sur deux ; pose tous les sm_pose_period pas, cap sur ma carte si sans GPS et cap incertain",
         text="Champ d'occupation lissé et Gauss-Newton sur (x, y, cap). Sur les murs des AUTRES drones : pose "
              "complète (information indépendante). Sur ma carte : cap seul, sans GPS et cap incertain "
              "(> sm_own_min_sth). Fait AVANT d'écrire le scan dans la carte. Rayons masqués exclus.",
         refs=["scanmatch.ScanMatcher.match", "scanmatch.ScanMatcher._match", "scanmatch.ScanMatcher._fields",
               "estimator.PoseEKF.update_pose", "estimator.PoseEKF.update_heading"],
         flags=["sm_enabled"], params=["sm_pose_period", "sm_own_min_sth"]),
    dict(id="pose", lane="estim", kind="estim", title="Pose estimée", sub="x, y, θ, vitesse, covariance, σ",
         text="Lue par toute la suite du pas. σ (écart-type de position) décide si le scan est écrit dans la carte "
              "(max_pose_sigma_for_mapping) et si ma position marque les zones approchées.",
         refs=["estimator.PoseEKF.pose"], params=["max_pose_sigma_for_mapping"]),
    # ---------------------------------------------------------------- perception
    dict(id="intgate", lane="percep", kind="percep", title="Intégrer ce scan ?", sub="bougé 6 px · tourné 4° · 10 pas",
         text="Oui si le drone a bougé, tourné, ou au plus tard tous les int_max_period pas. Immobile, il répéterait la "
              "même erreur de pose et la carte deviendrait trop sûre d'elle.",
         refs=["brain.Brain._moved_since_scan"], params=["int_move_px", "int_turn_deg", "int_max_period"]),
    dict(id="integrate", lane="percep", kind="percep", title="Lidar → carte", sub="lancer de rayons, règles anti-effacement",
         when="scan accepté et σ de pose < max_pose_sigma_for_mapping",
         text="Preuve libre le long du rayon, occupée à l'impact, dans MA couche. Impact seulement à plus de 3σ sous "
              "la portée max ; marge avant l'impact = cellule / sin(incidence) ; cellules certaines "
              "(|log-odds| ≥ map_lock) contredites seulement par des rayons fiables ; impacts lointains poids 1 ; "
              "poids réduit quand la pose dérive ; rayons masqués : rien derrière l'objet.",
         refs=["perception.ScanIntegrator.integrate", "perception.ScanIntegrator._free_margin", "perception._surface",
               "gridmap.ChunkedMap.add_evidence"],
         params=["ev_hit", "ev_free", "map_lock", "map_far_hit", "map_rel_range"]),
    dict(id="phantoms", lane="percep", kind="percep", title="Impacts fantômes", sub="tous les 20 pas",
         text="Un blessé vu au lidar avant d'être reconnu (300 px contre 200) a laissé un « mur » dans ma couche : "
              "effacé une fois par blessé connu.",
         refs=["brain.Brain._clear_phantoms", "gridmap.ChunkedMap.clamp_max"]),
    dict(id="semobs", lane="percep", kind="percep", title="Objets vus", sub="blessés, centre de secours",
         when="chaque pas",
         text="Détection → position monde (surface + rayon du blessé, biais retiré). Rayons regroupés à 25 px. "
              "Piste de Kalman avec covariance (incertitude de ma pose en plancher). Un blessé porté par un autre est "
              "ignoré : son porteur gère la piste. Renvoie `seen`, ce qui est visible à ce pas.",
         refs=["perception.observe_semantic", "world.WorldModel.observe_object", "fusion.meas_point_cov",
               "fusion.kalman_update"], params=["sem_dist_bias", "wounded_radius"]),
    dict(id="vanish", lane="percep", kind="percep", title="Blessé disparu ?", sub="contrôle négatif",
         when="un pas sur deux (t impair)",
         text="Blessé connu à moins de vanish_check_dist, tous les rayons qui couvrent son disque passent plus loin, "
              "et le sémantique ne le voit pas → après vanish_checks constats consécutifs, retiré.",
         refs=["brain.Brain._check_vanished", "world.WorldModel.mark_gone"],
         params=["vanish_checks", "vanish_check_dist"]),
    dict(id="tracker", lane="percep", kind="percep", title="Drones voisins vus", sub="sans radio : sémantique + lidar",
         when="chaque pas",
         text="Détections « drone » fusionnées (une par drone), distance recalée au lidar, association au plus "
              "proche, filtre alpha-bêta. Sert à l'évitement sans radio et à la détection des épaves.",
         refs=["tracker.DroneTracker.update", "tracker.DroneTracker.visible", "tracker.DroneTracker._bearing"]),
    dict(id="near", lane="percep", kind="percep", title="Zones approchées", sub="world.near",
         when="un pas sur deux",
         text="Cases passées à moins de check_near d'un drone : moi (si σ < max), et positions et traces annoncées "
              "par tous les autres. Un petit amas « mur » de la taille d'un blessé reste une frontière tant que "
              "personne n'est passé près.",
         refs=["brain.Brain._mark_near", "brain_world.WorldMixin._cover"], params=["check_near"]),
    # ---------------------------------------------------------------- mémoire
    dict(id="gossip_in", lane="memoire", kind="store", title="Réception (gossip)", sub="début de chaque pas",
         text="Paquets reçus fusionnés : états des drones (le plus récent gagne), pistes d'objets et tuiles de carte "
              "(la révision la plus haute gagne, par propriétaire). Ordre, doublons et pertes sans effet (CRDT). "
              "`heard` = voisins entendus ce pas.",
         refs=["comms.Gossip.ingest", "comms.extract_packets", "world.WorldModel.merge_agent",
               "world.WorldModel.merge_object", "gridmap.ChunkedMap.apply_patch", "world.WorldModel.advance_known"]),
    dict(id="w_map", lane="memoire", kind="store", title="Carte d'occupation", sub="une couche log-odds par drone",
         text="Vue = SOMME des couches (sources indépendantes), recalculée seulement sur les tuiles modifiées. Chaque "
              "drone n'écrit que sa couche et relaie celles des autres telles quelles.",
         refs=["gridmap.ChunkedMap.view", "gridmap.ChunkedMap._commit", "gridmap.ChunkedMap.export_patch"]),
    dict(id="w_obj", lane="memoire", kind="store", title="Objets", sub="blessés · centre · coins · zone de retour",
         text="Une piste par objet et par drone. À la lecture : association entre drones (Mahalanobis, ordre "
              "déterministe) et fusion par somme d'informations : mêmes objets chez tous. États en treillis : vu < "
              "porté < sauvé < pris ici.",
         refs=["world.WorldModel.objects_view", "world.fuse_tracks", "world._fuse_group", "world.WorldModel.motion_class",
               "world.WorldModel.set_state", "world.WorldModel.move_track", "world.WorldModel.add_track"]),
    dict(id="w_agents", lane="memoire", kind="store", title="États des autres", sub="AgentState par drone",
         text="Position, vitesse, mission, route (partie à venir : 8 points serrés sur 200 px, avec heure de passage), tâche et enchère, voisins "
              "entendus, trace, zones mortelles, suspects, épaves, entrées de zone sans radio.",
         refs=["world.WorldModel.others", "world.WorldModel.merge_agent"]),
    # ---------------------------------------------------------------- veille
    dict(id="kills", lane="veille", kind="watch", title="Zones mortelles", sub="épave vue, immobile, non annoncée",
         when="chaque pas, avec ma radio",
         text="Piste du tracker que personne n'annonce, immobile pendant kill_confirm pas alors qu'un drone s'est tu "
              "→ épave → zone (goutte d'eau depuis l'épave, arrêtée aux murs et aux endroits sûrs). Provisoire : "
              "disque kill_radius devant un suspect ou sur une épave possible ; levé par une preuve de vie sur place "
              "(trace d'un drone vivant) ou dans la région d'une entrée sans radio connue (zones.in_entry). Passages sûrs "
              "diffusés (safe) : la zone converge chez tous vers la plus petite. Écrit world.kill_mask, bloqué par la "
              "planification.",
         refs=["brain.Brain._detect_kills", "brain.Brain._still", "pathing.kill_mask", "pathing.disc_mask",
               "brain_zones.ZonesMixin._alive_at", "brain_zones.ZonesMixin._in_nocom_entry", "brain_zones.ZonesMixin._zlog", "brain_zones.ZonesMixin._zlog_shape"],
         flags=["kill_detect"], params=["kill_confirm", "kill_radius"]),
    dict(id="nocom", lane="veille", kind="watch", title="Zones sans radio", sub="passages, entrées, zones, demi-tour",
         when="chaque pas ; changement de comm_ok ; zones tous les 10 pas",
         text="Ma radio coupe / revient : passage = dernière position avec radio, orienté vers l'intérieur (réutilisé "
              "à moins de 30 px) ; sortie ailleurs : lien entrée -> sortie. Passages et liens : mémoire fusionnée, "
              "republiée en entier. Entrées (passages de proche en proche), zones (entrées reliées par un lien), région "
              "d'une entrée (bulle + rectangle derrière la ligne, centré sur le couloir), drones dedans / en route. "
              "Hors de la région d'une entrée connue et du prolongement de sa ligne : demi-tour (« out ») jusqu'à retrouver "
              "la radio, puis « tell » : route de la base jusqu'à être entendu. Drone tu depuis plus de "
              "nocom_silent_max pas : plus compté dedans.",
         refs=["brain.Brain._nocom_watch", "zones.entries_of", "zones.group", "zones.in_entry", "zones.route_enters",
               "zones.count_drones", "zones.zone_at", "zones.describe", "zones.on_line"],
         flags=["nocom_probe"], params=["nocom_probe_max", "nocom_merge_px", "nocom_bubble_r", "nocom_front",
                                        "nocom_depth", "nocom_margin", "nocom_room", "nocom_cap", "nocom_line_px",
                                        "nocom_silent_max"]),
    dict(id="silences", lane="veille", kind="watch", title="Voisins qui se taisent", sub="suspects → vérification",
         when="tous les 5 pas",
         text="Un voisin proche (< 200 px) qui marchait se tait d'un coup, hors de la région d'une entrée sans radio "
              "connue → suspect (zone provisoire kill_radius). Après verify_delay pas : tâche de vérification, poste "
              "hors de ce disque (verify_back). Il reparle → levé.",
         refs=["brain.Brain._watch_silences"], params=["verify_delay"]),
    dict(id="chokes", lane="veille", kind="watch", title="Passages", sub="un · deux · large",
         when="tous les 20 pas",
         text="Tirés de la carte topologique (pièces, couloirs, interfaces) : « un » (< 50 px, pas de croisement), "
              "« deux » (< 70 px, pas de porteur face à un autre), « large ». Rangés dans world.chokes avec un "
              "masque des cases étroites. La même carte topologique (arbre depuis la base, clés partagées par "
              "position, branches, attributs : passage, zone sans radio, zone rouge, ancienneté) est world.topo.",
         refs=["brain.Brain._narrow_mask", "keypoints.chokepoints", "geom.pos_key", "topo.TopoMap.annotate", "topo.TopoMap.branches"], params=["narrow_px", "wide_px"]),
    # ---------------------------------------------------------------- décision
    dict(id="carryevt", lane="decision", kind="event", title="Saisie / lâcher", sub="f.carrying change",
         text="Prise : piste « pris ici » à l'endroit de la saisie, état porté, doublons voisins oubliés. Lâcher : "
              "dépose devant une porte (reste à prendre) ou au centre (sauvé jusqu'à preuve du contraire, verdict "
              "après drop_check_steps). Lève l'événement carry-change.",
         refs=["brain.Brain._clear_around_grasp", "brain.Brain._forget_wounded_near", "brain.Brain._end_carry"],
         params=["drop_check_steps", "carry_track_period"]),
    dict(id="triggers", lane="decision", kind="decide", title="Replanifier ?", sub="une raison, dans un ordre fixe",
         when="chaque pas",
         text="Renvoie une raison (drapeau en attente, fin de partie, pas de route, période, nombre de blessés "
              "changé, route bloquée, arrivé) ou rien. La vue Décision détaille l'ordre et les conditions.",
         refs=["brain.Brain._replan_reason", "brain.Brain._time_to_go_home", "brain.Brain._home_grid", "brain.Brain._route_blocked"],
         markers=[{"kind": "reason"}], goto="decision"),
    dict(id="conflicts", lane="decision", kind="decide", title="Consensus sur ma tâche", sub="tous les 3 pas",
         when="tous les 3 pas, sans blessé porté",
         text="Un autre tient-il mieux ma tâche (coût de chemin, puis identifiant ; marge claim_margin) ? Battu : "
              "j'attends le contrôle suivant que les annonces arrivent, puis je prends la suivante de ma liste, "
              "sans recalcul.",
         refs=["brain.Brain._resolve_conflicts", "brain.Brain._bid", "tasks.claims", "tasks.mine",
               "brain.Brain._my_task", "tasks.task_of"], params=["claim_margin", "lease", "stall_bid_rate"]),
    dict(id="replan", lane="decision", kind="decide", title="Replanification", sub="qui fait quoi maintenant",
         text="Dans l'ordre : fin de partie → RETURN ; dépose en cours → la finir ; sans blessé (mode tasks) → "
              "allocation de tâches ; en portant → CARRY vers le centre de secours (gonflage porteur, normal, puis "
              "serré).",
         refs=["brain.Brain._replan", "brain.Brain._route_for", "brain.Brain._set_route", "brain.Brain._speed",
               "missions.MissionPlanner.candidates", "missions.MissionPlanner.rescue_point",
               "missions.MissionPlanner.ban", "missions.MissionPlanner._banned"], goto="decision"),
    dict(id="tasks", lane="decision", kind="decide", title="Allocation de tâches",
         sub="une tâche par drone · enchère = coût de chemin",
         text="Liste de MES tâches (blessés libres, vérifications, zones à explorer = frontières regroupées) triée "
              "par préférence (coût de chemin AVEC les autres drones) ; une zone sans radio qui a déjà nocom_cap drones "
              "n'est plus proposée (sauf à ceux qui y sont) ; je prends la première que la règle me donne. Je garde un blessé tant qu'on ne me "
              "surenchérit pas. Rien à prendre : je reste si je relie deux parties du réseau radio, sinon je vais à "
              "ma place de départ.",
         refs=["brain.Brain._tasks_assign", "brain_tasks.TasksMixin._search", "brain_avoid.AvoidMixin._lane_cost",
               "brain_avoid.AvoidMixin._grid_params", "tasks.build", "tasks.wounded_id", "tasks.zone_id",
               "brain.Brain._real_cut", "network.build_network", "network.articulation_points",
               "brain.Brain._park_spot", "brain.Brain._carrier_routes", "brain.Brain._route_gap"],
         flags=["alloc_mode==tasks"], params=["wounded_bonus", "frontier_spacing", "zone_size", "cut_penalty",
                                              "frontier_size_cap", "nocom_cap"], goto="decision"),
    dict(id="plangrid", lane="decision", kind="decide", title="Coûts + Dijkstra", sub="PlanGrid sur la carte fusionnée",
         text="Murs fermés puis gonflés (inflate_cells), zones mortelles bloquées, coût de proximité des murs, inconnu "
              "traversable à coût élevé (planification optimiste). Voies de circulation tirées de la géométrie (couloirs "
              "et portes : ligne de voie à droite du milieu, arêtes orientées). Le coût autour des autres drones ne sert "
              "qu'à CHOISIR la tâche (grille de choix), pas à tracer la route (grille de route). Un Dijkstra donne le "
              "coût de TOUTES les cibles ; frontières = libre au bord d'une région inconnue qui vaut d'être "
              "explorée (au moins 3 cases à plus de 16 px des murs : pas une bande le long d'un mur ni un pixel isolé, "
              "mais une ouverture étroite oui ; cible dégagée), plus les amas suspects pas encore approchés. Route simplifiée sans couper "
              "(Douglas-Peucker).",
         refs=["pathing.PlanGrid.__init__", "pathing.PlanGrid.solve", "pathing.PlanGrid.route_to",
               "pathing.PlanGrid.frontiers", "pathing.PlanGrid._simplify", "pathing.PlanGrid.cost_to",
               "pathing.extra_cost_from_agents", "brain_shift.ShiftMixin._wounded_cost", "brain_shift.ShiftMixin._free_wounded",
               "brain.Brain._agent_cost"],
         params=["inflate_cells", "wall_cost", "unknown_cost", "frontier_min_cells", "traffic_cost", "lane_hw_max",
                 "lane_max", "map_wall_bias", "route_simplify_px", "frontier_wall_px", "route_agent_cost"]),
    dict(id="planmode", lane="decision", kind="off", title="Mode plan d'équipe", sub="ancienne allocation",
         text="Plan d'équipe recalculé par chaque drone (voies, binômes, réserve, dépose devant les portes). Actif "
              "seulement avec alloc_mode = \"plan\".",
         refs=["teamplan.TeamPlanner.plan", "brain.Brain._refresh_explore", "brain.Brain._take_nearby_wounded",
               "brain.Brain._wounded_near", "brain.Brain._refresh_follow"],
         flags=["alloc_mode==plan"]),
    dict(id="trial", lane="decision", kind="off", title="Options en essai", sub="désactivées par défaut",
         text="Transport par tronçons (_leg_drop), coût d'opportunité, "
              "information non transmise, stationnement qui laisse passer les porteurs. Chaque drapeau indique son "
              "état actuel dans config.py.",
         refs=["brain.Brain._leg_drop", "brain.Brain._base_dist", "brain.Brain._my_work",
               "brain.Brain._park_blocking"],
         flags=["leg_drop", "opp_cost", "info_cost", "park_make_way"]),
    # ---------------------------------------------------------------- comportements
    dict(id="m_explore", lane="missions", kind="mission", title="EXPLORE", sub="aller à une zone à explorer",
         text="Cible = point de frontière de la zone gagnée. Réévalué tous les explore_refresh pas (la frontière "
              "recule). Zone atteinte qui reste une frontière : bannie 300 pas pour moi.",
         markers=[{"kind": "mission", "value": "EXPLORE"}], params=["explore_refresh"]),
    dict(id="m_goto", lane="missions", kind="mission", title="GOTO_WOUNDED", sub="aller chercher un blessé",
         text="Route vers le blessé, puis approche finale à vue et saisie (Manœuvres).",
         markers=[{"kind": "mission", "value": "GOTO_WOUNDED"}]),
    dict(id="m_carry", lane="missions", kind="mission", title="CARRY", sub="porter au centre de secours",
         text="Route vers le centre (ou la zone de retour s'il est inconnu), vitesse v_carry, blessé derrière soi "
              "dans le sens de la marche.",
         markers=[{"kind": "mission", "value": "CARRY"}], params=["v_carry"]),
    dict(id="m_drop", lane="missions", kind="mission", title="DROP", sub="prendre puis déposer à un point",
         text="Blessé pris par un meneur tout proche (devient un sauvetage complet), dépose devant une porte (mode "
              "plan), tronçon (leg_drop), ou blessé écarté de mon passage quand aucun chemin ne passe (brain_shift : "
              "explorateur seulement, puis il reprend sa zone).",
         refs=["brain_shift.ShiftMixin._shift_check", "brain_shift.ShiftMixin._shift_dest",
               "brain_shift.ShiftMixin._ahead"],
         params=["wounded_shift", "shift_detour", "shift_far", "shift_max", "shift_wait"],
         markers=[{"kind": "mission", "value": "DROP"}]),
    dict(id="m_relay", lane="missions", kind="mission", title="RELAY", sub="vérifier · transmettre",
         text="Un poste choisi : tâche de vérification d'un suspect, et « tell » (porter une entrée sans radio : route de la base jusqu'à être entendu).",
         markers=[{"kind": "mission", "value": "RELAY"}]),
    dict(id="m_return", lane="missions", kind="mission", title="RETURN", sub="fin de partie",
         text="Quand le temps restant approche la durée du trajet plus une marge : retour à ma place dans la zone de "
              "retour (seuls les drones dedans comptent).",
         markers=[{"kind": "mission", "value": "RETURN"}], params=["home_window", "home_margin"]),
    dict(id="m_follow", lane="missions", kind="off", title="FOLLOW", sub="binôme (inactif)",
         text="Suivre un meneur à distance radio (mode plan, ou tâche de connectivité conn_tasks). Inactif avec la "
              "configuration par défaut.",
         refs=["brain._truncate"],
         markers=[{"kind": "mission", "value": "FOLLOW"}],
         flags=["conn_tasks", "alloc_mode==plan"]),
    dict(id="m_idle", lane="missions", kind="mission", title="IDLE", sub="sans tâche : garé",
         text="Sans tâche : garé à ma place de départ, je m'écarte devant les porteurs. Aussi : état de départ, ou après "
              "une tâche abandonnée (sans cible), jusqu'à la prochaine replanification.",
         markers=[{"kind": "mission", "value": "IDLE"}]),
    # ---------------------------------------------------------------- arbitrage
    dict(id="arb", lane="arbitrage", kind="control", title="Qui pilote ce pas ?", sub="Brain._control",
         when="chaque pas",
         text="Part de la route de la mission, puis chaque règle peut imposer une direction (override_dir), une "
              "attente (hold), une vitesse ou un cap. Les règles plus bas dans le code écrasent celles du dessus. "
              "La vue Pilotage les montre dans l'ordre.",
         refs=["brain.Brain._control"], markers=[{"kind": "ctl"}], goto="controle"),
    # ---------------------------------------------------------------- manœuvres
    dict(id="ctl_target", lane="manoeuvres", kind="control", title="Approche et saisie", sub="blessé visé vu < 90 px",
         text="Droit dessus, rayons vers lui ignorés, vitesse jamais nulle ; pince fermée sous grasp_close_dist. "
              "Arrivé sans rien voir 25 pas : oubli + bannissement 600 pas (300 si injoignable). Saisie ratée après "
              "40 pas : on réessaie.",
         refs=["brain.Brain._approach"], params=["grasp_close_dist", "approach_mask_deg"]),
    dict(id="ctl_rescue", lane="manoeuvres", kind="control", title="Dépose au centre", sub="en portant",
         text="Pince fermée. Centre vu à moins de rescue_approach_dist : on fonce dessus, freinage coupé, blessé "
              "tourné vers le centre. Collé trop longtemps sans sauvetage : rotation sur place.",
         refs=["brain._wrap_angle"], params=["rescue_approach_dist", "rescue_spin_dist", "rescue_spin_after"]),
    dict(id="ctl_yield", lane="manoeuvres", kind="control", title="Rencontres entre drones", sub="serrer à droite · place · ralentir",
         text="brain_avoid : rencontre si les trajectoires prévues (son chemin restant à sa vitesse normale ; sans radio "
              "sa trace) passent à moins du contact réel + marge (prudence). En face, ou un plus prioritaire me rattrape : "
              "les DEUX serrent à droite en continuant vers leur cible (le moins prioritaire ralentit un peu plus). Place "
              "à rejoindre seulement si le croisement est impossible (largeur entre les murs lue sur la carte). Dépose : "
              "ordre de passage par la priorité (radio), le second ralentit. De côté : le moins prioritaire ralentit pour passer après. Drone garé ou immobile sur mon "
              "chemin : contourné par la droite (un drone vivant n'est jamais un obstacle à attendre). Priorité : "
              "porteur > dépose > retour (fin de partie) > explorateur > va-chercher > relais, puis le plus près de son "
              "but, puis l'identifiant.",
         refs=["brain_avoid.AvoidMixin._yield_v3", "brain_avoid.AvoidMixin._conflicts",
               "brain_avoid.AvoidMixin._rank_first", "brain_avoid.AvoidMixin._my_future",
               "brain_avoid.AvoidMixin._their_path", "brain_avoid.AvoidMixin._right_dir",
               "brain_avoid.AvoidMixin._can_pass", "brain_avoid.AvoidMixin._around",
               "brain_avoid.AvoidMixin._keep_distance", "brain_avoid.AvoidMixin._yield_place",
               "brain_avoid._dist_to_polyline", "brain_avoid._point_at",
               "brain.Brain._prio", "brain.Brain._my_dir",
               "brain_avoid.AvoidMixin._a_brake", "brain_avoid.AvoidMixin._anon_carriers",
               "brain_avoid.AvoidMixin._busy_paths", "brain_avoid.AvoidMixin._carrier_path", "brain_avoid.AvoidMixin._radio_positions", "brain_avoid.AvoidMixin._unannounced", "brain_avoid.AvoidMixin._carried_seen", "brain_avoid._is_carrier",
               "brain_avoid.AvoidMixin._carry_blocked", "brain_avoid.AvoidMixin._contact_dist",
               "brain_avoid.AvoidMixin._drone_positions", "brain_avoid.AvoidMixin._hit_step",
               "brain_avoid.AvoidMixin._pass_dir", "brain_avoid.AvoidMixin._progressing",
               "brain_avoid.AvoidMixin._side_room", "brain_avoid.AvoidMixin._wall_room",
               "brain_avoid._ahead", "brain_avoid._closing", "brain_avoid._track_heading",
               "geom.stop_speed", "geom._closest_on_polyline"],
         flags=["prio_explore_first", "yield_eta_tiebreak"],
         params=["yield_horizon", "prudence", "yield_search", "keep_dist", "drop_off", "drop_gap"],
         markers=[{"kind": "ctl", "value": "droite"}, {"kind": "ctl", "value": "esquive"},
                  {"kind": "ctl", "value": "rangé"}, {"kind": "ctl", "value": "file"}]),
    dict(id="ctl_recover", lane="manoeuvres", kind="control", title="Blocage → dégagement", sub="immobile 60 pas",
         text="On devrait avancer mais on a bougé de moins de 10 px en 60 pas : recul à l'opposé de l'obstacle le "
              "plus proche, ±40° alterné, pendant recover_steps pas ; zone d'exploration bannie 400 pas ; "
              "replanification à la fin.",
         refs=["brain.Brain._start_recovery"], params=["recover_steps"]),
    dict(id="ctl_caution", lane="manoeuvres", kind="control", title="Prudence", sub="épave · zone mortelle · radio",
         text="Épave possible devant (< 150 px) : vitesse réduite. Zone mortelle à 20 px devant : recul ; plus loin : "
              "vitesse × 0,4. Épave en vue non confirmée : arrêt pour la regarder. Zone sans radio nouvelle : "
              "ressortir annoncer l'entrée.",
         refs=[]),
    # ---------------------------------------------------------------- asservissement
    dict(id="follower", lane="asserv", kind="control", title="Suivi de route", sub="point visé · freinage · glisser",
         when="chaque pas",
         text="Point visé sur la route à (vitesse prévue x lookahead_time), entre lookahead_min et lookahead px. Vitesse "
              "limitée par la distance de freinage (fin de route, virages, obstacle dans le couloir du drone). Vers chaque "
              "obstacle vu au lidar : vitesse d'approche limitée pour s'arrêter à guard_dist (v² / 2a) ; si presque tout "
              "est retiré, glisser le long de l'obstacle. Un mur longé (points parallèles à la marche, hors de la bande balayée) "
              "ne freine pas la marche, seulement le déplacement de côté ; passage étroit : garde réduite à la marge réelle. "
              "En portant : déplacement surtout dans l'axe du blessé.",
         refs=["controller.PathFollower.command", "controller.PathFollower._carrot", "controller.PathFollower._project",
               "controller.PathFollower._clearance_cap", "controller.PathFollower._brake_guard",
               "controller.PathFollower.remaining", "controller.PathFollower.set_route"],
         params=["lookahead", "lookahead_min", "lookahead_time", "v_cruise", "brake_frac", "guard_dist", "slide_frac",
                 "tow_lat_ratio", "tow_max_err"]),
    # ---------------------------------------------------------------- sortie
    dict(id="command", lane="sortie", kind="output", title="Commande", sub="forward · lateral · rotation · grasper",
         text="Renvoyée au simulateur. Gardée comme last_cmd : la prédiction de l'EKF du pas suivant l'utilise.",
         refs=["schema.Command.as_dict"]),
    dict(id="publish", lane="sortie", kind="output", title="Publication", sub="mon état + paquet radio",
         text="AgentState (mission, route, tâche, enchère, trace, zones…) puis paquet : résumé (vecteurs de "
              "versions), objets changés, tuiles qui manquent aux voisins (budget partagé). Diffusé au pas SUIVANT : "
              "define_message_for_all est appelé avant control.",
         refs=["world.WorldModel.publish_self", "comms.Gossip.build_packet", "comms.Gossip._lagging",
               "comms.Gossip._fair_share", "brain.Brain.outgoing", "drone.SwarmDrone.define_message_for_all"]),
    dict(id="journal", lane="sortie", kind="output", title="Boîte noire", sub="debug, mesures",
         text="Ligne d'état interne par pas (perf/record_debug.py --bb), temps de calcul par étape, vue de debug.",
         refs=["brain.Brain._bb_row", "drone.SwarmDrone.display"]),
]

FLUX_EDGES = [
    ("lidar", "frame", "distances"), ("semantic", "frame", "détections"), ("gps", "frame", "position"),
    ("compass", "frame", "cap"), ("odom", "frame", "déplacement"), ("body", "frame", "pince, santé, zone"),
    ("radio", "frame", "messages, comm_ok"),
    ("frame", "gossip_in", "inbox"),
    ("frame", "contact", "lidar, drones vus"), ("contact", "ekf_pred", "contact"),
    ("frame", "ekf_pred", "odomètre, pince"), ("frame", "ekf_abs", "GPS, boussole"),
    ("frame", "landmarks", "lidar"), ("frame", "raymask", "lidar, sémantique"),
    ("frame", "semobs", "sémantique"), ("frame", "tracker", "sémantique + lidar"),
    ("frame", "vanish", "lidar"), ("frame", "nocom", "comm_ok"), ("frame", "carryevt", "pince"),
    ("frame", "follower", "lidar (freinage)"),
    ("w_agents", "bodies", "drones annoncés"), ("w_obj", "bodies", "blessés connus"),
    ("bodies", "raymask", "corps"),
    ("ekf_pred", "pose", ""), ("ekf_abs", "pose", ""), ("landmarks", "pose", "recalage"),
    ("scanmatch", "pose", "recalage"),
    ("w_obj", "landmarks", "coins de l'essaim"), ("landmarks", "w_obj", "mes coins"),
    ("raymask", "scanmatch", "rayons fiables"), ("w_map", "scanmatch", "murs des autres / ma carte"),
    ("pose", "intgate", ""), ("intgate", "integrate", "oui"), ("pose", "integrate", "pose, σ"),
    ("raymask", "integrate", "rayons à ignorer"), ("integrate", "w_map", "ma couche"),
    ("w_obj", "phantoms", "blessés connus"), ("phantoms", "w_map", "efface"),
    ("pose", "semobs", ""), ("semobs", "w_obj", "pistes"),
    ("w_obj", "vanish", ""), ("vanish", "w_obj", "retiré"),
    ("pose", "tracker", ""), ("w_agents", "near", "positions, traces"), ("near", "plangrid", "amas réglés"),
    ("gossip_in", "w_map", "tuiles"), ("gossip_in", "w_obj", "pistes"), ("gossip_in", "w_agents", "états"),
    ("tracker", "kills", "pistes muettes"), ("w_agents", "kills", "qui s'est tu"),
    ("kills", "plangrid", "kill_mask"), ("kills", "ctl_caution", "épaves, zones"), ("kills", "publish", "kills, épaves"),
    ("nocom", "publish", "gates"), ("nocom", "tasks", "zones (plafond)"), ("nocom", "ctl_caution", "demi-tour"),
    ("w_agents", "silences", "silences"), ("silences", "tasks", "vérifications"),
    ("w_map", "chokes", "vue fusionnée"), ("chokes", "ctl_yield", "passages"),
    ("carryevt", "w_obj", "états du blessé"), ("carryevt", "triggers", "carry-change"),
    ("triggers", "replan", "raison"),
    ("w_agents", "conflicts", "tâches, enchères"), ("conflicts", "tasks", "battu → suivante"),
    ("replan", "tasks", "sans blessé"), ("w_map", "plangrid", "vue fusionnée"),
    ("w_agents", "plangrid", "routes annoncées"), ("plangrid", "tasks", "coûts, frontières"),
    ("plangrid", "replan", "routes"), ("w_obj", "tasks", "blessés libres"),
    ("tasks", "m_explore", "zone"), ("tasks", "m_goto", "blessé"), ("tasks", "m_relay", "rien / vérif."),
    ("replan", "m_carry", "en portant"), ("replan", "m_return", "fin de partie"), ("replan", "m_drop", "dépose"),
    ("replan", "m_idle", "abandon"), ("planmode", "m_follow", ""), ("trial", "m_drop", "tronçon"),
    ("m_explore", "arb", "route"), ("m_goto", "arb", "route"), ("m_carry", "arb", "route"), ("m_drop", "arb", "route"),
    ("m_relay", "arb", "route"), ("m_return", "arb", "route"), ("m_follow", "arb", "route"), ("m_idle", "arb", ""),
    ("semobs", "arb", "seen : visible à ce pas"), ("pose", "arb", "pose"),
    ("arb", "ctl_target", "GOTO / DROP"), ("arb", "ctl_rescue", "en portant"), ("arb", "ctl_yield", "toujours"),
    ("arb", "ctl_recover", "pas de progrès"), ("arb", "ctl_caution", "toujours"),
    ("w_agents", "ctl_yield", "routes, priorités"), ("tracker", "ctl_yield", "drones sans radio"),
    ("arb", "follower", "route seule"),
    ("ctl_target", "follower", "direction imposée"), ("ctl_rescue", "follower", "direction, cap"),
    ("ctl_yield", "follower", "esquive / attente"), ("ctl_recover", "follower", "recul"),
    ("ctl_caution", "follower", "vitesse, recul"), ("pose", "follower", "pose, vitesse"),
    ("follower", "command", ""), ("arb", "publish", "mission, route, tâche"),
    ("command", "ekf_pred", "commande du pas précédent", {"back": True}),
    ("publish", "radio", "reçu par les voisins au pas suivant", {"back": True}),
    ("arb", "journal", ""),
]

# ============================================================================ vue 2 : décision
DEC_LANES = [
    {"id": "sources", "title": "Qui lève l'événement"},
    {"id": "raisons", "title": "Raisons de replanifier (ordre du code)"},
    {"id": "branches", "title": "_replan : branches dans l'ordre"},
    {"id": "alloc", "title": "Allocation de tâches"},
    {"id": "res", "title": "Mission obtenue"},
]


def _reason(v, title, sub, text, prio):
    return dict(id=f"r_{v}", lane="raisons", kind="event", title=f"{prio}. {title}", sub=sub, text=text,
                refs=["brain.Brain._replan_reason"], markers=[{"kind": "reason", "value": v}])


DEC_NODES = [
    dict(id="s_carry", lane="sources", kind="event", title="Saisie / lâcher", sub="Brain.step",
         text="f.carrying change → drapeau carry-change.", refs=["brain.Brain.step"],
         markers=[{"kind": "reason", "value": "carry-change"}]),
    dict(id="s_stuck", lane="sources", kind="event", title="« stuck » (repli)", sub="lancé de nombreux endroits",
         text="Cible disparue, saisie impossible, fin de dégagement, tâche de dépose créée, sortie de zone sans radio, "
              "meneur perdu… La liste exacte, avec les conditions, est extraite du code.",
         markers=[{"kind": "reason", "value": "stuck"}]),
    dict(id="s_conflict", lane="sources", kind="event", title="« conflict »", sub="mode plan seulement",
         text="Tâche perdue au consensus en mode plan.", markers=[{"kind": "reason", "value": "conflict"}]),
    dict(id="s_suspect", lane="sources", kind="event", title="« suspect »", sub="_watch_silences",
         text="Une tâche de vérification apparaît ou disparaît.", markers=[{"kind": "reason", "value": "suspect"}]),
    dict(id="s_tick", lane="sources", kind="event", title="Horloge et état", sub="t, route, carte, objets",
         text="Les autres raisons sont calculées par _replan_reason à partir du pas courant, de la route, des blessés "
              "connus et de la carte.", refs=["brain.Brain._replan_reason"]),

    _reason("(drapeau : carry-change / stuck / conflict / suspect)", "Drapeau en attente", "consommé une fois",
            "Un drapeau levé ailleurs (colonne de gauche) passe en premier. Rien du tout pendant un « tell » "
            "(je porte une entrée sans radio à un voisin).", 1),
    _reason("make-way", "make-way", "garé sur la route d'un porteur",
            "Mode tasks, tous les 5 pas, si le stationnement laisse passer les porteurs (park_make_way).", 2),
    _reason("homing", "homing", "fin de partie",
            "Tous les 10 pas, une seule fois : temps restant ≤ trajet / (home_speed_frac · v_cruise) + home_margin. "
            "En mode tasks la grille d'équipe n'est pas calculée : le trajet est estimé à 1,5 × la distance à vol "
            "d'oiseau.", 3),
    _reason("no-route", "no-route", "pas de route depuis 10 pas", "Route absente depuis au moins 10 pas.", 4),
    _reason("leader-changed", "leader-changed", "suiveur", "FOLLOW : mon meneur n'explore plus.", 5),
    _reason("period", "period", "toutes les replan_period", "Dernière replanification il y a replan_period pas.", 6),
    _reason("wounded-change", "wounded-change", "nombre de blessés libres changé", "Contrôlé tous les 5 pas.", 7),
    _reason("blocked", "blocked", "route coupée", "Tous les 6 pas : les 150 px suivants traversent un mur connu ou "
            "une zone mortelle.", 8),
    _reason("arrived", "arrived", "RETURN arrivé", "But à moins de 22 px. Une zone EXPLORE atteinte ne replanifie "
            "pas : elle est bannie 300 pas pour moi et la réévaluation périodique choisit la suivante.", 9),

    dict(id="b_homing", lane="branches", kind="decide", title="Fin de partie", sub="_homing, sans blessé",
         text="Route vers ma place de départ (décalée si un porteur passe, mais seulement dans la boîte des positions "
              "de départ : rester DANS la zone de retour), gonflage normal puis serré.",
         refs=["brain.Brain._park_spot"], markers=[{"kind": "src", "value": "homing"}]),
    dict(id="b_drop", lane="branches", kind="decide", title="Dépose en cours", sub="mission DROP",
         text="Aller au blessé (sans lui) ou au point de dépose (avec). Blessé disparu ou cible bannie → IDLE. "
              "Injoignable → bannie 400 pas.", markers=[{"kind": "src", "value": "drop"}]),
    dict(id="b_tasks", lane="branches", kind="decide", title="Sans blessé, mode tasks", sub="_tasks_assign(recompute)",
         text="Toute l'allocation passe par la liste de tâches.", flags=["alloc_mode==tasks"],
         refs=["brain.Brain._tasks_assign"]),
    dict(id="b_carry", lane="branches", kind="decide", title="En portant", sub="missions.candidates",
         text="CARRY vers MA PLACE DE DÉPOSE (brain_drop : places le long des faces du centre vues au capteur "
              "sémantique, réservées par radio ; toutes prises : j'attends à distance), sinon vers le centre de secours "
              "(sinon la zone de retour, sinon EXPLORE pour le trouver). Gonflage porteur, puis normal, puis serré.",
         refs=["missions.MissionPlanner.candidates", "brain_drop.DropMixin._drop_slot", "brain_drop.DropMixin._drop_taken",
               "brain_drop.DropMixin._drop_slots_update", "brain_drop.DropMixin._drop_observe", "brain_drop.DropMixin._drop_face",
               "brain_drop.DropMixin._slot_open", "brain_drop.DropMixin._drop_watch"],
         params=["inflate_cells_carry", "inflate_cells_tight", "drop_off", "drop_gap", "drop_reach", "drop_wait"],
         markers=[{"kind": "src", "value": "carry"}]),
    dict(id="b_plan", lane="branches", kind="off", title="Mode plan", sub="team.plan + repli individuel",
         text="Mode plan (référence, alloc_mode=plan) : voies, blessés au moindre coût (avant les voies si plan_wounded_first) ; relais "
              "désactivés (plan_relays) ; suiveurs supprimés ; le reste IDLE, garé comme en mode tasks.",
         refs=["teamplan.TeamPlanner.plan"], flags=["alloc_mode==plan"]),

    dict(id="a_build", lane="alloc", kind="decide", title="Construire ma liste", sub="tasks.build",
         text="Blessés libres (préférence −wounded_bonus), vérifications (−verify_bonus), zones = frontières "
              "regroupées à moins de frontier_spacing, bonus de taille plafonné, plafond par zone sans radio (nocom_cap). "
              "Coût = longueur de MON chemin (Dijkstra) : c'est l'enchère.",
         refs=["tasks.build", "tasks._connectivity"], params=["wounded_bonus", "verify_bonus", "frontier_spacing",
                                                             "frontier_size_cap", "nocom_cap"]),
    dict(id="a_pref", lane="alloc", kind="decide", title="Préférences à moi", sub="ne changent pas l'enchère",
         text="Point d'articulation du réseau qui partirait loin : +cut_penalty / nombre de liens (seulement relay_hold, désactivé). Ma tâche actuelle : "
              "−claim_margin (pas de clignotement). Coût d'opportunité et information non transmise : en essai.",
         refs=["brain.Brain._real_cut"], flags=["opp_cost", "info_cost", "relay_hold"], params=["cut_penalty", "claim_margin"]),
    dict(id="a_rule", lane="alloc", kind="decide", title="La règle unique", sub="tasks.mine",
         text="Libre → à moi. Je la tiens → je la garde si (mon coût, mon id) < (enchère, id) du meilleur autre. Je ne "
              "la tiens pas → il faut battre son enchère de claim_margin. Blessé, dépose, suivi engagent : je les "
              "essaie en premier.",
         refs=["tasks.mine", "tasks.claims"]),
    dict(id="a_idle", lane="alloc", kind="decide", title="Rien à prendre", sub="tasks-idle",
         text="Garé à ma place de départ (IDLE). Relais émergent (rester sur place) : seulement relay_hold, désactivé.",
         markers=[{"kind": "src", "value": "tasks-idle"}]),
    dict(id="a_conflict", lane="alloc", kind="decide", title="Battu au consensus", sub="tous les 3 pas",
         text="Attendre un contrôle (3 pas), puis la suivante LIBRE de ma liste, sans recalcul.",
         refs=["brain.Brain._resolve_conflicts"]),
    dict(id="a_refresh", lane="alloc", kind="decide", title="Réévaluation périodique", sub="EXPLORE, explore_refresh",
         text="Sans replanification, un explorateur recalcule sa liste tous les explore_refresh pas (la frontière "
              "recule) ; le tenant garde sa marge.", params=["explore_refresh"]),

    dict(id="o_explore", lane="res", kind="mission", title="EXPLORE", markers=[{"kind": "mission", "value": "EXPLORE"}]),
    dict(id="o_goto", lane="res", kind="mission", title="GOTO_WOUNDED",
         markers=[{"kind": "mission", "value": "GOTO_WOUNDED"}]),
    dict(id="o_relay", lane="res", kind="mission", title="RELAY", sub="vérif. · tell",
         markers=[{"kind": "mission", "value": "RELAY"}]),
    dict(id="o_carry", lane="res", kind="mission", title="CARRY", markers=[{"kind": "mission", "value": "CARRY"}]),
    dict(id="o_return", lane="res", kind="mission", title="RETURN", markers=[{"kind": "mission", "value": "RETURN"}]),
    dict(id="o_drop", lane="res", kind="mission", title="DROP", markers=[{"kind": "mission", "value": "DROP"}]),
    dict(id="o_idle", lane="res", kind="mission", title="IDLE", markers=[{"kind": "mission", "value": "IDLE"}]),
]

DEC_EDGES = [
    ("s_carry", "r_(drapeau : carry-change / stuck / conflict / suspect)", "carry-change"),
    ("s_stuck", "r_(drapeau : carry-change / stuck / conflict / suspect)", "stuck"),
    ("s_conflict", "r_(drapeau : carry-change / stuck / conflict / suspect)", "conflict"),
    ("s_suspect", "r_(drapeau : carry-change / stuck / conflict / suspect)", "suspect"),
    ("s_tick", "r_make-way", ""), ("s_tick", "r_homing", ""), ("s_tick", "r_no-route", ""),
    ("s_tick", "r_leader-changed", ""), ("s_tick", "r_period", ""), ("s_tick", "r_wounded-change", ""),
    ("s_tick", "r_blocked", ""), ("s_tick", "r_arrived", ""),
    ("r_homing", "b_homing", "_homing = True"),
    ("r_period", "b_tasks", ""), ("r_no-route", "b_tasks", ""), ("r_wounded-change", "b_tasks", ""),
    ("r_blocked", "b_tasks", ""), ("r_arrived", "b_tasks", ""), ("r_make-way", "b_tasks", ""),
    ("r_leader-changed", "b_plan", ""),
    ("r_(drapeau : carry-change / stuck / conflict / suspect)", "b_drop", ""),
    ("r_(drapeau : carry-change / stuck / conflict / suspect)", "b_tasks", ""),
    ("r_(drapeau : carry-change / stuck / conflict / suspect)", "b_carry", "en portant"),
    ("b_homing", "o_return", ""), ("b_drop", "o_drop", "route"), ("b_drop", "o_idle", "blessé parti"),
    ("b_carry", "o_carry", ""),
    ("b_tasks", "a_build", ""), ("a_build", "a_pref", ""), ("a_pref", "a_rule", "liste triée"),
    ("a_conflict", "a_rule", "liste gardée"), ("a_refresh", "a_build", "recalcul"),
    ("a_rule", "o_explore", "zone"), ("a_rule", "o_goto", "blessé"), ("a_rule", "o_relay", "vérification"),
    ("a_rule", "a_idle", "aucune"), ("a_idle", "o_idle", "garé"),
    ("b_plan", "o_explore", ""), ("b_plan", "o_goto", ""),
]

# ============================================================================ vue 3 : pilotage (_control)
CTL_LANES = [
    {"id": "blesse", "title": "Blessé (ordre du code)"},
    {"id": "coord", "title": "Coordination"},
    {"id": "secu", "title": "Sécurité"},
    {"id": "cap", "title": "Cap, vitesse"},
    {"id": "out", "title": "Commande"},
]

CTL_NODES = [
    dict(id="c_verdict", lane="blesse", kind="control", title="Verdict de dépose", sub="_pending_drop",
         text="Après une dépose au centre : blessé encore vu à < 70 px → non sauvé (redevient libre) ; disparu à "
              "l'échéance → sauvé.", params=["drop_check_steps"]),
    dict(id="c_approach", lane="blesse", kind="control", title="Approche finale", sub="GOTO / DROP sans blessé",
         text="Cible vue à < 90 px : droit dessus (_approach), pince fermée sous grasp_close_dist. Cible plus connue "
              "→ stuck. Arrivé sans rien voir 25 pas → oubli + ban. Saisie ratée 40 pas → on relâche et réessaie.",
         refs=["brain.Brain._approach", "brain.Brain._forget_wounded_near"], params=["grasp_close_dist"]),
    dict(id="c_dropdoor", lane="blesse", kind="control", title="Lâcher au point de dépose", sub="DROP en portant",
         text="À moins de 25 px de dest : pince ouverte, la piste reste à prendre."),
    dict(id="c_rescue", lane="blesse", kind="control", title="Fonce sur le centre", sub="en portant",
         text="Centre vu < rescue_approach_dist : direction imposée, freinage coupé ; collé trop longtemps → spin.",
         params=["rescue_approach_dist", "rescue_spin_after"]),
    dict(id="c_leader", lane="coord", kind="control", title="Meneur attend son suiveur", sub="EXPLORE",
         text="Un suiveur annoncé plus loin que pair_max → hold.", params=["pair_max"]),
    dict(id="c_yield", lane="coord", kind="control", title="Serrer à droite / place / file", sub="droite · esquive · rangé · file",
         text="Rencontre en face : les deux serrent à droite. Croisement impossible : le moins prioritaire rejoint une "
              "place et attend (fin 3 pas après le conflit). Drone dans mon sens devant moi : je règle ma vitesse sur lui.",
         refs=["brain_avoid.AvoidMixin._yield_v3", "brain_avoid.AvoidMixin._keep_distance"],
         markers=[{"kind": "ctl", "value": "droite"}, {"kind": "ctl", "value": "esquive"},
                  {"kind": "ctl", "value": "rangé"}, {"kind": "ctl", "value": "file"}]),
    dict(id="c_recover", lane="secu", kind="control", title="Dégagement", sub="dégagement",
         text="Moins de 10 px en 60 pas alors qu'on devrait avancer → recul ±40° pendant recover_steps ; fin → stuck.",
         refs=["brain.Brain._start_recovery"], markers=[{"kind": "ctl", "value": "dégagement"}],
         params=["recover_steps"]),
    dict(id="c_watch", lane="secu", kind="control", title="Regarder l'épave", sub="_watch_until",
         text="Épave possible en vue, pas encore confirmée : arrêt (sauf en portant)."),
    dict(id="c_probe", lane="secu", kind="control", title="Ressortir (zone sans radio)", sub="_probe « out »",
         text="Direction imposée vers 30 px avant l'entrée, jusqu'à retrouver la radio.", flags=["nocom_probe"]),
    dict(id="c_caution", lane="secu", kind="control", title="Ralentir / reculer", sub="épave, kill_mask",
         text="Épave possible devant à < 150 px : vitesse selon la distance. kill_mask à 20 px : recul ; à 40-60 px : "
              "× 0,4."),
    dict(id="c_heading", lane="cap", kind="control", title="Cap du porteur", sub="theta_ref",
         text="Blessé DERRIÈRE dans le sens de la marche, DEVANT à l'approche du centre ; le cap suit la marche en "
              "continu (lissé) ; rotation bornée pendant un dégagement.", params=["carry_heading_gain"]),
    dict(id="c_follow", lane="cap", kind="control", title="PathFollower.command", sub="route ou direction imposée",
         text="override_dir s'il y en a une, sinon le point visé sur la route ; freinage par obstacle (sauf coupé).",
         refs=["controller.PathFollower.command"], markers=[{"kind": "ctl", "value": "route"}]),
    dict(id="c_spin", lane="cap", kind="control", title="Rotation forcée", sub="spin",
         text="Dépose au centre bloquée : rotation = 1, le blessé balaie le centre."),
    dict(id="c_cmd", lane="out", kind="output", title="Command", sub="forward · lateral · rotation · grasper",
         refs=["schema.Command.as_dict"]),
]

CTL_EDGES = [
    ("c_verdict", "c_approach", "puis"), ("c_approach", "c_dropdoor", "puis"),
    ("c_dropdoor", "c_rescue", "sinon, en portant"),
    ("c_rescue", "c_leader", "puis"), ("c_leader", "c_yield", "puis"),
    ("c_yield", "c_recover", "puis"), ("c_recover", "c_watch", "puis"), ("c_watch", "c_probe", "puis"),
    ("c_probe", "c_heading", "puis"), ("c_heading", "c_caution", "puis"), ("c_caution", "c_follow", "vitesse"),
    ("c_approach", "c_follow", "direction imposée"), ("c_rescue", "c_follow", "direction, freinage coupé"),
    ("c_leader", "c_follow", "hold"), ("c_yield", "c_follow", "serrer à droite / place / vitesse"),
    ("c_recover", "c_follow", "recul"), ("c_watch", "c_follow", "hold"), ("c_probe", "c_follow", "direction"),
    ("c_heading", "c_follow", "theta_ref"),
    ("c_follow", "c_spin", ""), ("c_follow", "c_cmd", ""), ("c_spin", "c_cmd", "rotation = 1"),
]

VIEWS = [
    {"id": "flux", "title": "Flux", "long": "Des capteurs à la commande",
     "intro": "Un pas de simulation, de gauche à droite : capteurs bruts, estimation, carte et objets, mémoire "
              "partagée par radio, décision, comportement, pilotage, commande. Cliquer un nœud montre ce qu'il fait, "
              "quand il s'active (conditions lues dans le code), ses paramètres et son code. « Chemin » surligne tout "
              "ce qui l'alimente et tout ce qu'il influence.",
     "lanes": FLUX_LANES, "nodes": FLUX_NODES, "edges": FLUX_EDGES},
    {"id": "decision", "title": "Décision", "long": "Quelle mission, et quand elle change",
     "intro": "_replan_reason renvoie la première raison vraie, dans l'ordre de la colonne 2. _replan essaie ses "
              "branches dans l'ordre de la colonne 3. Les conditions exactes de chaque raison et de chaque mission "
              "sont extraites du code.",
     "lanes": DEC_LANES, "nodes": DEC_NODES, "edges": DEC_EDGES},
    {"id": "controle", "title": "Pilotage", "long": "Qui pilote ce pas (Brain._control)",
     "intro": "Les règles s'appliquent dans l'ordre du code ; une règle plus bas écrase la direction ou l'attente "
              "fixée plus haut. Tout finit dans PathFollower.command.",
     "lanes": CTL_LANES, "nodes": CTL_NODES, "edges": CTL_EDGES},
]

# Fonctions déroulées dans la vue « Un pas » (arbre d'appels avec conditions)
OUTLINES = ["drone.SwarmDrone.control", "brain.Brain.step"]
