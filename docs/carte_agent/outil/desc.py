D='''avoid.py::_right|Vecteur tourné vers la droite du sens de marche.
base.py::Navigator.update|Un pas de SLAM, puis pose, position et corps suivis mis à jour.
base.py::Navigator.due|Faut-il refaire la route (pas de route, ou délai passé) ?
base.py::Navigator.replan|Rend la carte, met à jour le planificateur et recalcule la route.
base.py::Navigator.clear_goal|Oublie le but et la route.
base.py::Navigator.set_goal|Pose un but atteignable et trace la route.
base.py::Navigator.cost_to|Coût de route jusqu'à un point, ou rien s'il est hors d'atteinte.
base.py::Navigator.frontiers|Demande les frontières au planificateur, en mesurant le temps.
base.py::Navigator._command|Choisit le contrôleur (pilotes, courbe, prédictif) et sort la commande du pas.
base.py::Navigator._command_curve|Commande par ligne lissée (option « courbe »).
base.py::Navigator._command_pilots|Choisit le pilote, puis applique évitement, poussée et sécurité.
body.py::Body.goal|But courant de la navigation.
body.py::Body.time_ms|Temps de calcul par poste.
body.py::Body._radio_in|Lit la radio, distribue les données reçues et publie les miennes.
body.py::Body._see_rescue|Repère le centre de secours, vu par moi ou annoncé par un autre.
body.py::Body._stuck|Détecte un drone qui n'avance plus et met sa cible de côté.
body.py::Body._hand_event|Prévient le cerveau d'un événement de la main.
body.py::Body.banned|Ce point est-il mis de côté pour l'instant ?
body.py::Body._end_yield|Fin de l'écart devant un porteur : prépare le retour à ma place.
body.py::Body.set_mission|Pose un but et la mission qui va avec.
brains/__init__.py::make|Crée le cerveau demandé par son nom.
brains/auction.py::AuctionBase.generate_tasks|Liste des tâches possibles (vide ici, définie par chaque cerveau).
brains/auction.py::AuctionBase.execute_task|Lance une tâche (définie par chaque cerveau).
brains/auction.py::AuctionBase.execute_carry|Donne l'ordre de portage : poser à un point, ou livrer.
brains/auction.py::AuctionBase.is_same_task|Deux tâches sont-elles la même ?
brains/auction.py::AuctionBase.is_held|Est-ce la tâche que je tiens déjà ?
brains/auction.py::AuctionBase.lease_for|Durée de vie d'une offre.
brains/auction.py::AuctionBase.on_item|Reçoit l'offre d'un autre drone et la met dans mon repère.
brains/auction.py::AuctionBase._publish|Annonce mon offre par radio, si elle a changé ou vieilli.
brains/auction.py::AuctionBase.suspend|Rend la tâche et note la raison.
brains/auction.py::AuctionBase.choose_carry|Choisit quoi faire du blessé porté (livrer, poser).
brains/auction.py::AuctionBase.offer_nothing|Annonce que je ne prends aucune tâche.
brains/common.py::EndOfGameBudget.remaining_steps|Pas restants, selon la limite de pas et le temps réel.
brains/common.py::EndOfGameBudget.active|Une limite de fin de partie est-elle connue ?
brains/common.py::EndOfGameBudget.steps_for|Pas nécessaires pour parcourir une distance, marge comprise.
brains/common.py::StartSpread.__call__|Départ étalé : fait attendre chaque drone son tour.
brains/common.py::StartSpread.__call__.gap|Distance au drone voisin le plus proche.
brains/enchere.py::EnchereBrain.rekey_remote|Recalcule la clé d'une tâche reçue sur ma propre grille.
brains/enchere.py::EnchereBrain.is_same_task|Même blessé ou même frontière, à une distance près ?
brains/enchere.py::EnchereBrain.is_held|Est-ce le blessé ou la frontière que je tiens déjà ?
brains/enchere.py::EnchereBrain.decide|Décision du pas : départ, retour, enchères, lancement de la mission.
brains/enchere.py::EnchereBrain.execute_task|Part explorer la frontière ou chercher le blessé gagné.
carry_side.py::front_reached|Le blessé est-il revenu devant, dans le sens de la route ?
carry_side.py::_lookup|Dégagement lu dans la grille à des points donnés.
control.py::_arc|Segments et longueurs cumulées d'une route.
curve.py::shape.room|Dégagement aux points de la ligne.
diffuse.py::enabled|Zones diffusées actives ? (variable SLAM_ZDIFF)
diffuse.py::ZoneField.cell|Case de la grille des zones pour un point.
diffuse.py::ZoneField._walls|Murs épaissis, qui arrêtent la diffusion.
diffuse.py::ZoneField._body|Cases où un corps de drone est déjà passé.
diffuse.py::ZoneField._kill|Forme de la zone mortelle autour des disques suspects.
diffuse.py::ZoneField._nocom|Forme de la zone sans radio, diffusée depuis les cellules vécues et les passages.
diffuse.py::ZoneField.in_kill|Ce point est-il en zone mortelle ?
diffuse.py::ZoneField.in_nocom|Ce point est-il en zone sans radio ?
drone.py::_kind|Type d'objet vu par le sémantique : blessé, secours, drone.
drone.py::SlamDrone._make_brain|Crée l'agent (Body) avec son cerveau.
drone.py::SlamDrone._read_frame|Rassemble tous les capteurs du pas dans un Frame.
drone.py::SlamDrone.define_message_for_all|Entrée du simulateur, côté radio : perçoit puis renvoie le paquet à émettre.
drone.py::SlamDrone.control|Entrée du simulateur, côté commande : fait agir l'agent et renvoie les moteurs.
explore.py::Explorer.kind|Nom de la phase d'exploration du banc.
explore.py::Explorer.step|Un pas de l'explorateur de banc à un drone.
explore.py::Explorer._mark|Marque les murs déjà revus.
explore.py::Explorer._targets|Cibles : frontières, puis murs mal vus.
explore.py::Explorer._decide|Choisit la prochaine cible du banc.
frontiers.py::pieces|Découpe les frontières en morceaux stables, qui servent de tâches.
gridmap.py::Grid.is_compacted|La grille est-elle rangée en mémoire compacte ?
gridmap.py::Grid.has_cov|A-t-elle une couche de couverture ?
gridmap.py::Grid.has_hits|A-t-elle une couche d'impacts ?
gridmap.py::Grid.L|Grille d'occupation, décompactée au besoin.
gridmap.py::Grid.L.setter|Remplace la grille d'occupation.
gridmap.py::Grid.hits|Impacts lidar par case, décompactés au besoin.
gridmap.py::Grid.hits.setter|Remplace la couche d'impacts.
gridmap.py::Grid.cov_cls|Couche de couverture : lidar, sémantique, corps passé.
gridmap.py::Grid.cov_cls.setter|Remplace la couche de couverture.
gridmap.py::Grid.cov_t|Dernier pas où chaque case a été vue.
gridmap.py::Grid.cov_t.setter|Remplace la couche des dates de vue.
gridmap.py::Grid._uncompact_if_needed|Décompacte la grille avant une écriture.
gridmap.py::Grid.shape|Taille de la grille.
gridmap.py::Grid.cell_center|Position du centre d'une case.
handling.py::Hand._set|Change l'état de la main et le note.
handling.py::Hand._wounded_at|Position prévue du blessé visé.
handling.py::Hand._step|Aiguillage de la main selon son état : approche, saisie, portage, dépose, départ.
handling.py::Hand._fell_near|Un blessé neuf vu tout près : celui que je viens de perdre ?
handling.py::Hand._approach|Rejoint le blessé visé jusqu'à la distance de prise.
handling.py::Hand._grasp|Se tourne vers le blessé et ferme la pince.
handling.py::Hand._face|Rotation pour regarder le blessé.
handling.py::Hand._turn_to|Rotation vers un cap voulu.
handling.py::Hand._route_left|Longueur et virages restants sur la route.
handling.py::Hand._carry|Portage : suit la route, choisit le côté et déclenche la dépose.
handling.py::Hand._on_rescue|Le blessé est-il sur le centre de secours ?
handling_wall.py::WallDrop._wall_reset|Remet à zéro la pose au mur.
handling_wall.py::WallDrop._wall_look|Cherche dans la carte un poste au mur où poser.
isolated.py::IsolatedFilter.apply.box|Cases de la grille autour d'un petit corps.
motion.py::_fit_line|Droite ajustée à des points du lidar.
motion.py::safety.solve|Ramène la commande dans les limites de sécurité.
net.py::Item.expired|La donnée est-elle périmée ?
net.py::Net._maybe_purge|Lance le ménage de temps en temps.
net.py::Net._put|Range une donnée dans le magasin, par émetteur et révision.
net.py::Net._held|Dernière révision détenue pour un émetteur.
net.py::Net.take_new|Sort les données nouvellement reçues.
net.py::Net.dispatch.is_ready|L'abonné est-il prêt à recevoir ?
net.py::Net.build|Fabrique le paquet du pas : balise, résumé, données manquantes chez les voisins.
pair.py::to_body|Vecteur du monde vers le repère du drone.
pair.py::thrust|Poussée nécessaire pour atteindre une vitesse.
pair.py::Pair.heard_carrier|Reçoit l'état d'un porteur (position, blessé, route).
pair.py::Pair.heard_helper|Reçoit l'offre ou l'état d'une aide.
pair.py::Pair._carrier_end|Porteur : fin du binôme, remet les réglages.
pair.py::Pair.tasks|Quels porteurs puis-je aider, et à quel coût ?
pair.py::Pair._direct|Le porteur est-il en liaison radio directe et fraîche ?
pair.py::Pair._say|Aide : annonce mon état au porteur.
pair.py::Pair.stop_helping|Aide : arrête d'aider et le dit.
parking.py::_key|Ordre de priorité entre deux drones pour une place.
pilots.py::to_body|Vecteur du monde vers le repère du drone.
pilots.py::resample|Découpe une ligne à pas régulier.
pilots.py::_lookup|Dégagement lu dans la grille à des points donnés.
pilots.py::Line.at|Point, direction et vitesse à une distance donnée sur la ligne.
pilots.py::Load.pivot|Point où la pince tient le blessé.
pilots.py::Load.center|Centre du blessé tenu.
pilots.py::Load.update|Centre du blessé tenu, au pas courant.
pilots.py::Pilot.reset|Oublie la ligne en cours (rien à faire ici).
pilots.py::Pilot.want|Vitesse voulue (définie par chaque pilote).
pilots.py::Pilot.track|Suivi, puis poussée.
pilots.py::Ancien.want|Suivi simple d'origine (motion.follow).
pilots.py::Rapide.reset|Oublie la ligne tracée.
pilots.py::Rapide._build|Trace la ligne de course et son profil de vitesse.
pilots.py::Rapide.want|Vitesse voulue sans blessé, le long de la ligne de course.
pilots.py::_pull|Tend la corde : supprime les points inutiles de la route.
pilots.py::_visible|Passage direct entre deux points, avec assez de dégagement ?
pilots.py::Porteur.reset|Oublie la ligne tracée.
pilots.py::Porteur._line|Ligne lissée et profil de vitesse avec un blessé.
pilots.py::Porteur._room|Place libre devant le blessé tenu.
pilots.py::Porteur.want|Vitesse et cap voulus, blessé devant.
pilots.py::Remorque._steer|Cap quand le blessé est derrière, et bascule vers l'avant.
pilots.py::Remorque._room|Place libre devant le drone (le blessé est derrière).
posegraph.py::inverse|Inverse d'une transformation plane.
posegraph.py::PoseGraph.add_node|Ajoute une pose au graphe, avec GPS et boussole s'il y en a.
posegraph.py::PoseGraph._last_with|Dernière pose qui avait cette mesure.
posegraph.py::PoseGraph.add_edge|Ajoute une contrainte entre deux poses.
posegraph.py::PoseGraph.optimize.nid|Indice d'une pose dans le système à résoudre.
predict.py::PoseEKF.update_gps|Corrige la position avec le GPS.
predict.py::PoseEKF.update_compass|Corrige le cap avec la boussole.
predict.py::PoseEKF.pose|Pose estimée du pas, avec son incertitude.
route.py::cost_of|Coût d'une case : dégagement, inconnu, portage.
route.py::RoutePlanner.cell|Case de la grille de route pour un point.
route.py::RoutePlanner.center|Centre d'une case de route.
route.py::RoutePlanner._cost_block|Coûts d'un bloc de la grille.
route.py::RoutePlanner._node|Numéro de nœud d'un bord de bloc.
route.py::RoutePlanner._flush|Marque les blocs changés à recalculer.
route.py::RoutePlanner.plan|Calcule le champ de coûts depuis la position du drone.
route.py::RoutePlanner._costs|Coût de route pour une liste de cases.
route.py::RoutePlanner._clusters|Regroupe des cases voisines et trouve la plus proche.
route.py::RoutePlanner.coarse_cells.local|Case d'un bloc remise dans la grille.
route.py::RoutePlanner._keep_right.frame|Sens de marche et droite en chaque point.
routes.py::yield_plan.path_ok|Le chemin d'écart est-il libre et sans croisement ?
routes.py::DeliveryRoutes.forget_old|Oublie les routes de porteurs périmées.
scanmatch.py::Field.get|Champ de recalage lissé, refait quand la carte a changé.
scanmatch.py::Field.clear|Oublie le champ.
scanmatch.py::_Levels.__getitem__|Construit le niveau de détail à la demande.
scanmatch.py::_build|Lisse les impacts en champ de recalage.
scanmatch.py::_project|Place les points du scan selon une pose.
schema.py::Pose.pos|Position (x, y).
schema.py::Pose.sigma|Incertitude de position.
semantic.py::SemanticMap.update.find|Racine d'un groupe de cases (union-find).
semantic.py::SemanticMap._window.in_core|Le milieu du passage est-il dans la fenêtre ?
semantic.py::SemanticMap._inherit_regions|Garde les numéros de région d'une mise à jour à l'autre.
semantic_comm.py::SemanticComm.comm_in.move|Position reçue mise dans mon repère.
semantic_cuts.py::Cuts._critical|Cherche les étranglements du squelette : portes et passages.
semantic_cuts.py::_side_label|Région trouvée d'un côté du passage.
semantic_cuts.py::_cut_len|Longueur d'un passage.
semantic_cuts.py::_seg_dist|Distance d'un point à un segment.
semantic_regions.py::RegionGraph._from_root|Distances depuis la base dans le graphe des régions.
semantic_regions.py::RegionGraph._components|Nombre de morceaux séparés du graphe.
semantic_regions.py::_enc_tags|Étiquettes de région prêtes à émettre.
semantic_regions.py::RegionShare._share_init|Prépare le partage des régions.
semantic_regions.py::RegionShare.reg_out|Régions à émettre.
semantic_regions.py::RegionShare._cells|Cases couvertes par des points.
semantic_regions.py::RegionShare._grown|Élargit un ensemble de cases d'une case.
semantic_regions.py::RegionShare._fuse|Fusionne mes régions et celles des autres.
semantic_regions.py::RegionShare._fuse.find|Racine d'un groupe de régions (union-find).
semantic_regions.py::RegionShare._graph|Construit le graphe des régions et de leurs passages.
slam.py::Slam.step|Un pas de SLAM : prévision, recalage, suivi des corps, insertion.
slam.py::Slam._frontend|Recale le scan sur la sous-carte de référence.
slam.py::Slam._add_node|Ajoute la pose du pas au graphe.
slam.py::Slam._optimize|Optimise le graphe de poses.
slam.py::Slam._drain_finished|Termine les sous-cartes en attente.
slam.py::Slam._contact|Un obstacle est-il au contact ?
slam.py::Slam._should_insert|A-t-on assez bougé pour insérer un scan ?
slam_comm.py::_payload_size|Taille d'une donnée à émettre.
slam_comm.py::_decode_crop|Décode une sous-carte reçue.
slam_comm.py::SlamComm._correction|Correction de pose d'une sous-carte.
slam_comm.py::SlamComm._xreg_one|Recale une sous-carte reçue sur ma carte (coupé : xreg_per_step = 0).
slam_comm.py::SlamComm.cross_link|Sans GPS, corrige ma pose avec la carte d'un drone mieux placé.
slam_comm.py::SlamComm._link_candidate|Choisit la sous-carte reçue la plus utile pour me recaler.
slam_comm.py::SlamComm._register_remote|Recale les murs d'une sous-carte reçue sur ma sous-carte.
slam_comm.py::SlamComm._slide_cov|Incertitude du recalage : les décalages qui collent presque aussi bien.
slam_comm.py::SlamComm._remote_crop|Contenu d'une sous-carte reçue.
slam_comm.py::SlamComm._remote_L|Occupation d'une sous-carte reçue, dans sa boîte.
slam_comm.py::_apply|Applique une transformation à des points.
submap.py::Submap.dist|Distance au centre de la sous-carte.
submap.py::SubmapSet.insert|Insère le scan et ouvre une nouvelle sous-carte au besoin.
tracks.py::drone_objects.adiff|Écart entre deux angles.
tracks.py::drone_objects.far|Écart entre deux impacts.
tracks.py::Track.at|Position prévue de la piste à un pas donné.
tracks.py::Track.measure|Met la piste à jour avec une mesure.
tracks.py::Tracker._new|Crée une piste.
tracks.py::Tracker.wounded|Pistes de blessés non perdues.
wallmap.py::_view|Point libre d'où regarder une place au mur.
wallmap.py::LecteurCarte.step|Lit les blessés posés au mur (coupé : read_walls = False).
wallmsg.py::droite_de|Vecteur tourné vers la droite.
wallmsg.py::faces.split|Coupe une suite de points en faces droites.
wfusion.py::maha2|Écart entre deux positions, compté en incertitudes.
world.py::World.comm_in.move|Position reçue mise dans mon repère.
world.py::World.wrecks|Épaves annoncées par les autres.
zones.py::Suspect.ahead|Point juste devant le dernier endroit connu du drone muet.
zones.py::NoComModel.add_inside|Note une cellule vécue sans radio.
zones.py::NoComModel._in_lobe|Est-ce dans la zone supposée derrière un passage ?
zones.py::NoComModel._in_cells|Est-ce près d'une cellule vécue sans radio ?
zones.py::Zones.heard|Reçoit la balise d'un voisin.
zones.py::Zones.step|Un pas de surveillance : entrées et sorties, silences, épaves, soupçons.
zones.py::Zones._cross|Enregistre un passage d'entrée ou de sortie de zone.
zones.py::Zones._alive_r|Rayon d'une preuve de vie, plus large sans GPS.
zones.py::Zones._relayed_near|Un drone a-t-il été annoncé vivant près de là ?
zones.py::Zones._nearest|Suis-je le drone libre le plus proche ?
zones.py::Zones._resolved|Ce soupçon est-il levé ?
zones.py::Zones._refresh_suspects|Lève les soupçons résolus et fusionne ceux reçus.'''
D=dict(l.split('|',1) for l in D.split('\n'))
SS=[ # id, nom, bande, but, fichiers
('boucle','Boucle de l’agent','Socle',"Enchaîne les étapes du pas : lire les capteurs, écouter, décider, conduire, répondre au simulateur.",'drone.py body.py base.py schema.py config.py'),
('loc','Localisation','Percevoir',"Sait où est le drone, même sans GPS : prévision, recalage du lidar, graphe de poses.",'predict.py scanmatch.py submap.py posegraph.py slam.py slam_comm.py'),
('carte','Carte, couverture et portes','Percevoir',"Assemble la carte des murs, ce qui a été vu, et les portes qui s’ouvrent.",'gridmap.py map_events.py isolated.py'),
('corps','Suivi des corps','Percevoir',"Suit les blessés et les drones vus au sémantique et au lidar.",'tracks.py wfusion.py'),
('sem','Carte sémantique','Percevoir',"Découpe la carte en régions et passages, et garde les cellules de zones.",'semantic.py semantic_cuts.py semantic_comm.py semantic_regions.py'),
('radio','Radio','Partager',"Transporte les données entre drones, avec relais et rattrapage.",'net.py'),
('monde','Mémoire commune','Partager',"Garde ce que l’essaim sait : blessés, secours, épaves, frontières fermées.",'world.py'),
('zones','Zones dangereuses','Survivre',"Devine les zones mortelles, sans radio et sans GPS, et les drones perdus.",'zones.py diffuse.py'),
('front','Frontières','Décider',"Transforme le bord de la carte connue en cibles d’exploration.",'frontiers.py'),
('cerveau','Cerveau et enchères','Décider',"Répartit blessés et frontières par enchères, et gère la fin de partie.",'missions.py brains/common.py brains/auction.py brains/enchere.py brains/solo.py brains/__init__.py'),
('route','Route','Bouger',"Calcule le chemin et les coûts sur la carte.",'route.py'),
('conduite','Conduite','Bouger',"Suit la route vite et sans toucher les murs, avec ou sans blessé.",'pilots.py motion.py control.py curve.py'),
('trafic','Trafic entre drones','Bouger',"Évite les autres drones : file, priorité à droite, dégagement.",'avoid.py'),
('main','Main : saisie et dépose','Porter',"Approche, saisit, porte et dépose le blessé.",'handling.py carry_side.py'),
('pair','Portage à deux','Porter',"Un drone libre pousse le blessé d’un porteur.",'pair.py'),
('mur','Blessé posé comme signe','Porter',"Pose un blessé contre un mur et sait relire ce signe.",'wallmap.py wallmsg.py handling_wall.py'),
('base','Parking et passage','À la base',"Range les drones rentrés et libère la route des porteurs.",'parking.py routes.py'),
('banc','Bancs hors jeu','Hors jeu',"Agent et explorateur à un drone, utilisés seulement par les bancs de mesure.",'explore.py brain.py'),
]
F2S={f:s[0] for s in SS for f in s[4].split()}
O={}
def put(s,f,cls,names):
    for n in names.split(): O[f'{f}::{cls}.{n}']=s
put('base','body.py','Body','_heard_park _return_box _heard_route _announce_route _home_spots _nudged _home_group _claims _spot_where _heard_spot _announce_spot go_home _park_drive _free_pt _end_yield _yield_check')
put('zones','body.py','Body','_watch_zones _leave_nocom')
put('sem','body.py','Body','_base_point _heard_opening')
put('corps','body.py','Body','_ghosts _on_absent')
put('main','body.py','Body','_hand_step _on_hand _hand_event take deliver drop_at take_ok')
put('cerveau','body.py','Body','banned set_mission go_idle on_item wounded')
put('front','body.py','Body','frontiers')
put('front','base.py','Navigator','frontiers frontier_pieces')
put('route','base.py','Navigator','due replan request_replan request_replan_at set_goal clear_goal cost_to')
put('conduite','base.py','Navigator','rotation command _command _command_curve _command_pilots')
put('trafic','base.py','Navigator','room')
put('carte','slam.py','Slam','_is_wall _project_patch _cov_source_data _other_cov_roi _has_novelty render_map take_dirty _update_cov body_visited _plaque_cov _plaque')
SHORT_S=dict(boucle='Boucle',loc='Localisation',carte='Carte',corps='Corps',sem='Sémantique',radio='Radio',monde='Mémoire',zones='Zones',front='Frontières',cerveau='Cerveau',route='Route',conduite='Conduite',trafic='Trafic',main='Main',pair='À deux',mur='Signes',base='Parking',banc='Bancs')
A='SlamComm.comm_out';I='SlamComm.comm_in';w='world.py::World.';sc='semantic_comm.py::SemanticComm.';b='body.py::Body.';p='pair.py::Pair.'
RADIO=[ # canal, sens, émetteurs, récepteurs
('sub','sous-carte',['slam_comm.py::'+A],['slam_comm.py::'+I]),('pose','correction de pose',['slam_comm.py::'+A],['slam_comm.py::'+I]),
('bloc','passages d’un bloc',[sc+'comm_out'],[sc+'comm_in']),('zcell','cellules de zone',[sc+'comm_out'],[sc+'comm_in']),('reg','régions',['semantic_regions.py::RegionShare.reg_out'],[sc+'comm_in']),
('w_pres','blessé présent',[w+'_presents_out'],[w+'comm_in']),('w_abs','blessé absent',[w+'apply_absent'],[w+'comm_in']),
('drone','état du drone',[w+'comm_out'],[w+'comm_in']),('secours','centre de secours',[w+'comm_out'],[w+'comm_in']),('epave','épave',[w+'comm_out'],[w+'comm_in']),('home','place de départ',[w+'comm_out'],[w+'comm_in']),
('porte','passage de zone',[w+'_zones_out'],[w+'comm_in']),('soupcons','soupçons de zone mortelle',[w+'_zones_out'],[w+'comm_in']),
('closed','frontière fermée',[w+'add_closed'],[w+'comm_in']),('opening','porte ouverte',[w+'note_openings'],[w+'comm_in',b+'_heard_opening']),
('route','route du porteur',[b+'_announce_route'],[b+'_heard_route']),('park','place d’un drone écarté',[b+'_yield_check',b+'_end_yield'],[b+'_heard_park']),('spot','place de parking prise',[b+'_announce_spot'],[b+'_heard_spot']),
('binome','état du porteur',[p+'carrier_step'],[p+'heard_carrier']),('aide','offre ou état de l’aide',[p+'offer',p+'_say',p+'stop_helping'],[p+'heard_helper']),
('cerveau','offre d’enchère',['brains/auction.py::AuctionBase._publish'],['brains/auction.py::AuctionBase.on_item']),
('balise','position et vitesse, chaque pas',[b+'radio_out'],[b+'_radio_in']),('paquet','paquet complet',['net.py::Net.build'],['net.py::Net.ingest'])]
