"""Paramètres de agent_slam, commentés. Le code fait foi ; le pourquoi des choix est dans README.md.

Unités : px, rad, pas de simulation.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass

# ====================================================================== TABLE PHYSIQUE UNIQUE (importée partout)
# Simulateur, mesuré : v' = DRAG v + ACC u, |u| <= 1. Ne pas redéfinir ailleurs : importer d'ici.
DRAG = 0.95                # traînée par pas
ACC = 0.55                 # px/pas² pour une poussée de 1, à vide
ACC_CARRY = 0.18           # px/pas² en portant (drone 50 + blessé 100 : 0,55 / 3 arrondi par défaut, prudent)
V_MAX = 11.0               # px/pas : vitesse limite à vide (ACC / (1 - DRAG))
V_MAX_CARRY = 3.6          # px/pas : vitesse limite en portant (ACC_CARRY / (1 - DRAG))
ACC_PAIR = 0.275           # px/pas² : blessé porté à deux (2 x 0,55 x 50 / 200, perf/portage2/ETAT.md)
V_MAX_PAIR = 5.5           # px/pas : vitesse limite à deux porteurs
ROT_MAX = 0.176            # rad/pas pour une commande de rotation de 1
# Géométrie (px)
DRONE_R = 14.0             # corps du drone (12 px sur les côtés, 17 aux coins)
DRONE_SIDE = 12.5          # demi-côté du corps, un carré aux coins coupés...
DRONE_CORNER = 16.4        # ... et ce qu'il atteint aux coins (forme du simulateur)
SAFE_R = DRONE_R + 4.0     # centre du drone -> impact lidar gardé libre (filtres de sécurité)
WOUNDED_R = 12.0           # rayon d'un blessé (obstacle de route, pas dans la carte)
CARRIER_LEVER = 26.0       # centre du drone -> centre du blessé tenu
CARRIER_MATCH_R = 45.0     # un blessé porté vu à moins de ça d'un drone : ce drone est porteur
DRONE_SPAN = 2.0 * 13.0    # deux demi-largeurs de drone (deux drones côte à côte)

# ====================================================================== CÔTÉ DU BLESSÉ EN PORTANT (carry_side.py)
# « devant » : blessé devant, le drone pousse (ancien défaut, demi-tour sur place après la saisie si besoin) ;
# « derriere » : remorque (le drone avance à reculons, nez vers le blessé) jusqu'à la fin, bancs ;
# « auto » (défaut depuis le 20/12) : à la saisie le côté sans rotation, puis bascule derrière -> devant en marche dès que la place le permet.
CARRY_SIDE = os.environ.get("SLAM_CARRY_SIDE", "auto")
FLIP_SWEEP = CARRIER_LEVER + WOUNDED_R + 2.0   # px : rayon balayé par le blessé pendant la bascule (40)
FLIP_WIDTH = float(os.environ.get("SLAM_FLIP_WIDTH", "70"))   # px : largeur de couloir (mur à mur) minimale
FLIP_LEN = float(os.environ.get("SLAM_FLIP_LEN", "100"))      # px de route presque droite devant pour basculer
FLIP_CROWD_R = float(os.environ.get("SLAM_FLIP_CROWD_R", "80"))   # px : autres drones comptés autour
FLIP_CROWD = int(os.environ.get("SLAM_FLIP_CROWD", "1"))      # autant ou plus d'autres drones : bascule retardée
FLIP_RELAX = float(os.environ.get("SLAM_FLIP_RELAX", "350"))  # px de route restante : en deçà, tronçon plus court et
                                                              # virage permis (pas de bascule forcée à l'étroit)
PAIR = os.environ.get("SLAM_PAIR", "1") == "1"   # binôme (pair.py) : une aide au repos pousse le blessé d'un porteur
FLIP_AT = float(os.environ.get("SLAM_FLIP_AT", "0"))          # px de route restante : bascule cherchée seulement
                                                              # en deçà (0 : au plus tôt, demande d'Alexandre)


@dataclass
class Params:
    # ================================================================== SIMULATEUR (mesuré ou lu, ne pas régler)
    accel_per_cmd: float = ACC         # px/pas² pour une commande de 1 (table physique ci-dessus)
    accel_per_cmd_carry: float = ACC_CARRY  # en portant (masse x3)
    drag: float = DRAG                 # v = drag v + accel u
    ang_per_cmd: float = ROT_MAX       # rad/pas pour une commande de rotation de 1
    robot_radius: float = DRONE_R      # px : corps du drone (12 px sur les côtés, 17 aux coins)
    gps_phi: float = 0.98              # biais GPS AR(1)
    gps_sigma: float = 5.0
    compass_phi: float = 0.98          # biais boussole AR(1)
    compass_sigma: float = math.radians(4.0)
    odom_sigma_dist: float = 0.2
    odom_sigma_alpha: float = math.radians(8.0)
    odom_sigma_theta: float = math.radians(1.0)
    lidar_sigma: float = 2.5
    lidar_max_range: float = 300.0

    # ================================================================== PRÉVISION (predict.py, repris de swarm/)
    gps_meas_sigma: float = 0.7
    compass_meas_sigma: float = math.radians(0.7)
    gate_chi2: float = 11.0
    landmark_sigma_r: float = 2.5
    landmark_sigma_b: float = math.radians(1.5)
    accel_model_trust: float = 0.15
    rot_model_sigma: float = math.radians(0.12)
    rot_model_sigma_carry: float = math.radians(2.0)
    rot_shock_deg: float = 4.0
    rot_drift_deg: float = 5.0
    rot_drift_decay: float = 0.8
    rot_follow_steps: int = 5
    contact_range: float = 40.0
    vel_model_sigma: float = 5.0
    vel_model_sigma_carry: float = 5.0
    vel_model_sigma_blind: float = 0.4
    shock_vel_var: float = 1.0

    # ================================================================== CARTE 3 PX (gridmap.py, submap.py)
    res: float = 3.0                   # px par case
    lo_hit: float = 0.9                # log-odds ajouté par un impact
    lo_free: float = -0.4              # log-odds ajouté par un passage libre
    lo_min: float = -6.0               # saturation : une case peut encore changer (murs qui disparaissent)
    lo_max: float = 8.0
    lo_occ: float = 1.0                # case occupée au-delà
    free_margin: float = 4.5           # px : le libre s'arrête avant l'impact (bruit lidar 2,5 px)
    free_fan_px: float = 80.0          # px : libre en éventail plein jusque-là, puis seulement le long des rayons
    far_buffer: float = 16.0         # px : rayon sans impact -> libre jusqu'à portée max - ça
    drone_hide_px: float = 18.0        # px : cases noires effacées autour d'un drone vu à ce pas (corps : 12 à 17 px)
    wounded_hide_px: float = 14.0      # px : idem autour d'un blessé vu à ce pas
    wounded_crumb_px: float = 24.0     # px : et jusque-là, les petits groupes noirs isolés (restes de lui, pas un mur)
    open_solid: float = 3.0            # log-odds : case de mur sûre...
    open_age: int = 100                # ... depuis autant de pas : mur établi
    open_hits: int = 3                 # scans dont un rayon traverse nettement un mur établi : case ouverte
    open_min_px: float = 30.0          # px : longueur minimale d'un passage ouvert
    open_thick: float = 12.0           # px : un rayon reste au plus ça dans le mur traversé (sinon il le rase)
    hit_max: float = 300.0 - 3 * 2.5   # rayon plus long = pas d'impact
    hit_min: float = 8.0               # px : plus court = corps du drone ou erreur
    body_mask_px: float = 18.0         # px : demi-largeur du masque autour d'un blessé / drone vu par le sémantique

    # ================================================================== SOUS-CARTES (submap.py)
    submap_scans: int = 60             # scans insérés dans une sous-carte avant qu'elle soit finie
    submap_half: float = 450.0         # px : demi-côté de la grille d'une sous-carte
    insert_move_px: float = 8.0        # on insère un scan si le drone a bougé de ça...
    insert_turn_deg: float = 3.0       # ... ou tourné de ça...
    insert_max_period: int = 10        # ... ou au moins tous les N pas

    # ================================================================== COM (net.py, slam_comm.py ; README § 10)
    comm_q: float = 0.4                # log-odds par cran de la sous-carte compressée (= un passage libre)
    comm_pose_period: int = 20         # pas entre deux publications des corrections de sous-cartes
    comm_active_period: int = 5        # pas entre deux envois d'une sous-carte en cours (voisin à portée)
    comm_pose_px: float = 1.0          # correction publiée si elle a bougé de plus de ça...
    comm_pose_deg: float = 0.2         # ... ou tourné de plus de ça
    comm_w: float = 1.0                # poids d'une sous-carte reçue (1 = comme les miennes)
    # décalage par drone (4c.3) : recalage d'une sous-carte reçue sur une des miennes
    # COUPÉ (mesuré à 10 drones sur m02 : 2,9 -> 2,8 px d'erreur, jusqu'à 9 % de murs faux, 7-19 ms/pas) ; à
    # reprendre seulement pour des cartes sans GPS
    xreg_per_step: int = 0             # recalages croisés par pas au plus
    xreg_xy: float = 30.0              # px : fenêtre de recherche (deux biais GPS opposés)
    xreg_th: float = math.radians(4.0)
    xreg_min_pts: int = 30             # murs utilisables au moins
    xreg_max_pts: int = 200
    xreg_min_overlap: float = 0.3      # part de ses murs sur des murs à moi, avant recalage
    xreg_min_score: float = 0.55
    xreg_gate: float = 15.0            # px : déplacement du centre de ses murs au plus, par rapport à la pose prévue
    xreg_max_sig: float = 6.0          # px : direction la moins bien fixée (incertitude gonflée par le nombre de murs)
    xreg_far: int = 8                  # sous-cartes d'écart au-delà desquelles un décalage voisin est peu sûr
    xreg_w_raw: float = 1.0            # poids d'une sous-carte reçue dont le décalage n'est pas mesuré
    # recalage entre drones sans GPS (slam_comm.cross_link) : la sous-carte d'un drone mieux placé, recalée sur ma
    # sous-carte de référence, donne la position absolue de mon nœud d'ancrage
    xd_on: bool = True
    xd_period: int = 10                # pas entre deux essais au plus
    xd_retry: int = 60                 # pas avant de réessayer la même sous-carte reçue
    xd_radius: float = 200.0           # px : sous-carte reçue candidate (centre à moins de ça de mon ancre)
    xd_max_links: int = 3              # liens par sous-carte à moi
    xd_better: float = 0.7             # sa variance de position doit être sous cette part de la mienne
    xd_min_pts: int = 40               # murs comparables au moins
    xd_min_score: float = 0.5
    xd_win: tuple = (15.0, 45.0)       # px : fenêtre de recherche, entre ces bornes selon la dérive possible
    # _slide_cov : sert aussi au recalage du scan sur ma propre sous-carte (slam.py)
    xd_slide_k: float = 25.0           # netteté : poids exp(-k x perte de score) d'un décalage possible
    xd_slide_unknown: float = 0.3      # poids d'un mur qui tombe dans mon inconnu (il ne dément qu'à moitié)
    pos_var_gps: float = 16.0          # px² : variance de ma position avec GPS
    pos_var_dist: float = 0.25         # px² par px parcouru sans GPS

    # ================================================================== RECALAGE (scanmatch.py)
    sm_blur_cells: float = 1.0         # lissage du champ de vraisemblance (cases)
    sm_h0: float = 4.0                 # impacts : plancher de normalisation du champ (un impact isolé pèse peu)
    sm_iters: int = 4                  # Gauss-Newton, niveau fin
    sm_iters_coarse: int = 4           # niveau grossier
    sm_max_points: int = 100           # impacts utilisés au plus
    sm_coarse_sig: float = 3.0         # px : au-delà (ou après un échec), Gauss-Newton commence au niveau grossier
    sm_coarse_sig_th: float = math.radians(1.5)
    sm_min_points: int = 25
    sm_min_score: float = 0.35         # score moyen minimal d'un recalage accepté
    sm_prior_xy: float = 2.0           # px : poids de la pose prévue dans le recalage (écart-type)
    sm_prior_th: float = math.radians(3.0)
    sm_floor_xy: float = 3.0           # px : plancher de l'écart-type renvoyé (haut : corrections progressives)
    sm_slide_win: float = 24.0         # px : décalages essayés pour savoir ce que les murs fixent (_slide_cov)
    sm_floor_th: float = math.radians(1.0)
    sm_n_eff: float = 20.0             # points indépendants équivalents (impacts voisins corrélés)
    sm_skip_period: int = 2            # recalage tous les N pas quand le suivi est sûr (à chaque pas en portant,
                                       # après un choc ou un échec : le modèle de rotation ne tient plus le cap)
    sm_skip_sig_th: float = math.radians(0.8)
    # recherche par grille (après un choc ou un recalage raté)
    csm_xy: float = 18.0               # px : demi-fenêtre en position
    csm_th: float = math.radians(10.0) # demi-fenêtre en angle
    csm_dth: float = math.radians(1.0) # pas en angle
    csm_bad_streak: int = 3            # recalages ratés de suite avant recherche par grille

    # ================================================================== GRAPHE (posegraph.py, slam.py)
    use_graph: bool = True             # False : étape 1 (GPS et boussole dans le filtre, pas de graphe)
    render_move_px: float = 1.5        # sous-carte replaquée dans la carte globale si sa correction a bougé de ça...
    render_turn_deg: float = 0.3       # ... ou tourné de ça (avant : 0,3 px et 0,05°)
    global_insert: bool = False        # carte globale tenue à chaque scan (sinon : render_map à la demande)
    node_period: int = 10              # pas entre deux nœuds
    opt_period: int = 20               # pas entre deux optimisations (et après chaque fermeture de boucle)
    opt_window: int = 40               # nœuds libres d'une optimisation de routine (les plus anciens sont fixés)
    opt_full_period: int = 400         # pas entre deux optimisations complètes...
    loop_full_m2: float = 25.0         # ... ou fermeture qui contredit le graphe (Mahalanobis²) : complète
    gps_meas_sigma_graph: float = 1.0  # px : bruit blanc résiduel du GPS (le gros est dans le biais)
    compass_meas_sigma_graph: float = math.radians(0.5)
    seq_sig_xy: float = 0.5            # px : lien entre nœuds successifs, base...
    seq_sig_xy_dist: float = 0.01      # ... plus ça x distance parcourue...
    seq_sig_xy_fail: float = 0.4       # ... plus ça par pas sans recalage
    seq_sig_th: float = math.radians(0.15)
    seq_sig_th_fail: float = math.radians(1.0)    # par pas sans recalage (odomètre seul)
    loop_period: int = 20              # pas entre deux essais de fermeture de boucle
    loop_radius: float = 250.0         # px : sous-cartes candidates (ancre à moins de ça)
    loop_skip: int = 2                 # les N sous-cartes les plus récentes ne sont pas candidates
    loop_xy: float = 30.0              # px : fenêtre de recherche
    loop_th: float = math.radians(6.0)
    loop_min_score: float = 0.55       # score moyen minimal d'une fermeture
    loop_max_sig: float = 3.0          # px : direction la moins bien fixée ; au-delà, ambigu (couloir, arc)
    loop_cauchy: float = 3.0           # pondération robuste (en écarts-types)


    # ================================================================== CARTE SÉMANTIQUE (semantic.py)
    sem_period: int = 40               # pas entre deux recalculs
    sem_block_cells: int = 16          # cases f par côté de bloc (16 x 6 = 96 px) : seuls les blocs changés sont refaits
    sem_block_new: int = 4             # bloc refait s'il a au moins ça de cases nouvellement vues...
    sem_block_flips: int = 8           # ... ou ça de cases passées de libre à mur ou l'inverse (bruit, petites corrections)
    sem_core_margin_cells: int = 4     # cases f autour des blocs changés dont les passages sont refaits
    sem_pool: int = 2                  # squelette et régions en cases de 2 x 3 = 6 px (largeurs mesurées en 3 px)
    sem_pass_min: float = 14.0         # px : demi-largeur sous laquelle on ne passe pas (rayon du drone ; squelette ignoré)
    sem_door_max: float = 60.0         # px : demi-largeur maximale d'un point critique (porte ou entrée de couloir)
    sem_rise: float = 6.0              # px : de chaque côté, la distance au mur doit remonter d'au moins ça...
    sem_rise_frac: float = 0.25        # ... ou de cette fraction de la demi-largeur, si c'est plus
    sem_side_px: float = 90.0          # px : longueur de squelette regardée de chaque côté d'un point candidat
    sem_corr_len: float = 60.0         # px : un côté qui reste étroit sur cette longueur est un couloir
    sem_min_area: float = 3000.0       # px² : région plus petite recollée à sa voisine
    sem_corr_elong: float = 3.0        # aire / largeur² au-delà : couloir...
    sem_corr_cv: float = 0.35          # ... si la largeur varie peu le long du squelette (écart-type / moyenne)
    sem_width_one: float = 50.0        # px : passage « un » (un seul drone à la fois) sous cette largeur...
    sem_width_two: float = 70.0        # ... « deux » sous celle-ci, « large » au-delà
    sem_tip_wall: float = 45.0         # px : longueur de mur droit regardée derrière un bout de mur
    sem_tip_max: float = 300.0         # px : prolongement maximal d'un bout de mur jusqu'au mur perpendiculaire
    sem_zone_merge: float = 30.0       # px : deux passages de bord de zone plus proches sont le même
    sem_zone_door: float = 25.0        # px : un bord de zone à moins de ça d'une porte est cette porte
