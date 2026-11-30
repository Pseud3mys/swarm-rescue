"""Orchestrateur : SensorFrame -> Command, un pas à la fois. Aucune dépendance au simulateur.

Ordre d'un pas :  radio -> estimation (EKF + amers) -> perception (carte, objets) ->
                  mission + chemin (sur événement) -> asservissement -> publication de l'état aux voisins.
Chaque étape est dans son propre module ; ce fichier ne contient que la logique de séquencement
et les règles d'événements (quand replanifier, détection de blocage, saisie / dépose).
"""
from __future__ import annotations

import math
import os
import time
from collections import deque
from dataclasses import replace
from typing import Optional

import numpy as np

from .comms import Gossip, GossipConfig, extract_packets
from . import tasks as tasks_mod
from .network import articulation_points, build_network
from .config import Params
from .controller import PathFollower
from . import fusion
from .estimator import PoseEKF
from .gridmap import FREE_THR, OCC_THR
from .landmarks import LandmarkTracker
from .missions import MissionPlanner
from . import keypoints
from . import traffic
from .pathing import PlanGrid, disc_mask, extra_cost_from_agents, kill_mask
from .perception import ScanIntegrator, dynamic_ray_mask, observe_semantic
from .scanmatch import ScanMatcher
from .schema import Command, Mission, MissionKind, ObjKind, ObjState, Packet, Route, SensorFrame
from .teamplan import TeamPlanner
from .world import WorldModel
from .monitoring import MissionMonitor
from .tracker import DroneTracker


class Brain:
    def __init__(self, me: int, size_area, params: Optional[Params] = None, t_limit: Optional[int] = None):
        self.p = p = params or Params()
        self.me = me
        self.t_limit = t_limit          # pas de fin de partie (misc_data) : retour à la zone de départ avant
        self._homing = False
        self._home_xy = None            # ma position de départ (dans la zone de retour)
        self.world = WorldModel(me, size_area, p.resolution, p.chunk)
        self.gossip = Gossip(self.world, GossipConfig())
        self.monitor = MissionMonitor(os.environ.get("SWARM_MONITOR"))
        self.ekf = PoseEKF(p)
        self.landmarks = LandmarkTracker(self.world, self.ekf, p, min_gap=30)
        self.scan = ScanIntegrator(self.world, p)
        self.matcher = ScanMatcher(self.world, p)
        self.planner = MissionPlanner(self.world, p)
        self.team = TeamPlanner(self.world, p, self.planner)
        self.follower = PathFollower(p)

        self.mission = Mission(MissionKind.IDLE)
        self.route: Optional[Route] = None
        self.theta_ref: Optional[float] = None
        self.last_cmd = Command()
        self._packet: Optional[Packet] = None
        self._last_plan = -10 ** 9
        self._plan_reason = ""         # drapeau d'événement en attente (consommé par _replan_reason)
        self.last_reason = "start"
        self.bb_on = False                       # boîte noire activée par perf/record_debug.py --bb
        self._was_carrying = False
        self._grasp = 0
        self._grasp_since = 0
        self._stuck = 0
        self._sighting_t = -10 ** 9
        self._arrived_t: Optional[int] = None
        self._home_set = False
        self.tracker = DroneTracker(radius=self.p.robot_radius)   # drones voisins vus (sémantique + lidar), sans radio
        self._prog = None                        # (pas, chemin restant, mission) au dernier progrès (enchères)
        self._t_now = 0
        self._kills: dict = {}                   # origine du drone disparu -> (x, y, r) zone mortelle probable
        self._comm_prev = True                   # radio au pas précédent
        self._ok_hist = deque(maxlen=2)          # (x, y) : mes dernières positions AVEC radio
        self._phist = deque(maxlen=10)           # (x, y) : mes 10 dernières positions (sens de marche)
        self._gates: list = []                   # mes points d'entrée / sortie de zone sans radio (x, y, ux, uy)
        self._fresh: set = set()                 # voisins entendus (état récent) à mon dernier contrôle
        self._suspects: dict = {}                # origine -> (t, x, y, ux, uy) : s'est tu d'un coup en marchant
        self._probe = None                       # zone sans radio nouvelle : ["out" | "tell", point d'entrée, u, t0]
        self._watch_until = -1
        self._unclaimed: list = []               # positions des drones vus non annoncés (épaves possibles)                   # j'observe une épave possible (_detect_kills) : arrêt
        self._wreck: list = []                   # pistes immobiles non annoncées : [début, dernière vue, position]
        self._trail = deque(maxlen=30)           # ma trace récente (t, x, y), publiée (amas suspects réglés pour tous)
        self._near_t: dict = {}                  # origine -> pas du dernier état d'un autre drone marqué dans world.near
        self._task: tuple = ()                   # tâche exclusive tenue (tasks.py), publiée avec son enchère
        self._task_bid = None                    # (coût au choix, chemin restant au choix)
        self._narrow = None                      # (pas, masque des cellules « un drone ») : voie unique
        self._lost_t = None                      # pas où ma tâche a été vue perdue (reprise au contrôle suivant)
        self._task_list = self._task_grid = None
        self._task_cut = False
        self._last_int = None                    # (x, y, cap, t) du dernier scan intégré à la carte
        self._carry_key = None
        self._pending_drop = None      # (clé de piste, échéance, instant de dépose)
        self._nudge = 0
        self._n_free_wounded = 0
        self._hist: deque = deque(maxlen=7)            # (t, position) tous les 10 pas : détection d'absence de progrès
        self._recover_until = -1
        self._recover_dir = None
        self._recover_theta = None      # porteur : cap visé pendant le dégagement (rotation bornée)
        self._n_recover = 0
        self._carry_since = 0
        self._handoff = None            # porteur : {"peer", "since", "ack"} passage de relais en cours
        self._handoff_ban: dict = {}    # receveur -> pas jusqu'auquel on ne le sollicite plus
        self._handoff_release = False   # le lâcher en cours est un passage de relais (pas une dépose)
        self._recv_since = 0
        self._wait_since = None         # début de l'attente en file (même sens, drone devant)
        self._narrow_wait = False       # l'attente vient de la règle de passage (attente max plus longue)
        self.n_narrow = {"attend": 0, "recule": 0}   # pas passés à céder un passage (journal perf/record_debug.py)
        self._base_grid = None          # (pas, PlanGrid depuis le centre de secours) : coût d'opportunité
        self.carry_log = []             # portages : grandeurs connues au départ + durée réelle (perf/carry_pred.py)
        self._carry_pred = None         # portage en cours : {"t0": ..., grandeurs de traffic.route_features}
        self._shared_cells = 0          # cases connues de ma carte à mon dernier contact radio
        self.unshared = 0               # cases connues depuis, pas encore transmises (info non partagée)
        self.unshared_max = 0
        self.n_legs = 0                 # déposes à un point clé (transport par tronçons, journal perf/record_debug.py)
        # Pince = PivotJoint fixé dans le repère du drone : le blessé reste du côté où on l'a saisi.
        # Il devient invisible aux capteurs une fois saisi, mais cet angle (repère drone) reste valable.
        self._wounded_bearing = None    # relèvement (repère drone) du blessé visé pendant l'approche
        self._carry_bearing = math.pi   # relèvement du blessé porté (repère drone)
        self._rc_close_since = None
        self._no_wait_until = -1
        self._last_follow = -10 ** 9
        self._cleared: set = set()      # blessés dont les impacts lidar ont été effacés de ma couche
        self._drop_release = False      # le lâcher en cours est une dépose volontaire devant une porte
        self._take_full = False         # DROP pris par le meneur sur un blessé proche : après la saisie, sauvetage complet
        self._last_explore = -10 ** 9
        self._disc = None               # disque de rayon check_near (cf. _mark_near)
        self._lane = None               # dernière cible d'exploration (voie reprise après une dépose devant une porte)
        self._dropped = None            # (position, instant) de ma dernière dépose devant une porte, annoncée (mission.dest)
        self.mission_src = "start"
        self._no_follow: dict = {}      # meneur -> pas jusqu'auquel je ne le suis plus (un autre suiveur est mieux placé)
        self._wl_last: dict = {}        # blessé fixe -> dernier recalage de l'EKF dessus
        self._vanish: dict = {}         # blessé connu (clé de groupe) -> constats d'absence consécutifs
        self.timing = {"est": 0.0, "map": 0.0, "plan": 0.0, "ctl": 0.0, "n_plan": 0}

    # ------------------------------------------------------------------ interface
    def outgoing(self) -> Optional[Packet]:
        return self._packet

    def step(self, f: SensorFrame) -> Command:
        p, w, t = self.p, self.world, f.t
        self._t_now = t
        T = time.perf_counter
        t0 = T()
        self.gossip.ingest(extract_packets(f.inbox), t)

        # ---- estimation
        self.ekf.predict(f.odom, f.gps is not None, f.compass is not None,
                         (self.last_cmd.forward, self.last_cmd.lateral), self.last_cmd.rotation,
                         accel=p.accel_per_cmd_carry if f.carrying else p.accel_per_cmd, carrying=f.carrying,
                         contact=self._contact(f))
        self.ekf.update_gps(f.gps, f.compass)
        self.ekf.update_compass(f.compass)
        if not self.ekf.initialized:
            return Command()
        # amers : recalage dès qu'un coin connu est revu sans GPS ; avec GPS, entretien + recalage sur les coins convergés
        if f.lidar is not None and t % (2 if f.gps is None else 4) == 0:
            self.landmarks.process(t, f.lidar, f.angles)
        pose = self.ekf.pose()
        self.tracker.update(t, pose, f.semantic, f.lidar, f.angles)
        if p.kill_detect:                            # à chaque pas : une épave doit être reconnue avant qu'on y arrive
            self._detect_kills(t, pose, f)
        self._nocom_watch(t, pose, f)
        if t % 20 == 0:
            self._narrow_mask(t)                     # goulots (keypoints) : passage, debug
        if self.theta_ref is None:
            self.theta_ref = pose.theta
        t1 = T()

        # ---- perception
        if not self._home_set and f.in_return_area:
            w.observe_object(ObjKind.RETURN_AREA, pose.pos, t)
            self._home_set = True
            self._home_xy = pose.pos.copy()
        if f.lidar is not None and t % 2 == 0:       # un scan sur deux suffit (on bouge de < 5 px par pas)
            mask = dynamic_ray_mask(f.lidar, f.angles, f.semantic, pose, self._bodies(t))
            # recalage sur la carte AVANT d'y graver ce scan. Le modèle de mouvement de l'EKF tient le cap à ~0,1°/pas :
            # se recaler sur SA carte (dont l'orientation garde le biais de boussole de son passé) le dégradait (mesuré).
            # Seuls cas utiles : la carte des AUTRES drones (indépendante, tous les sm_pose_period pas : coût), et, sans
            # GPS, ma carte quand le cap est vraiment incertain (en portant : odomètre seul, ~1°/pas)
            gps_mode = f.gps is not None
            use_own = not gps_mode and math.sqrt(max(float(pose.cov[2, 2]), 0.0)) > math.radians(p.sm_own_min_sth)
            if p.sm_enabled and (use_own or t % p.sm_pose_period == 0):
                fix = self.matcher.match(t, pose, f.lidar, f.angles, mask, compass_ok=f.compass is not None,
                                         want_pose=t % p.sm_pose_period == 0, use_own=use_own)
                if fix is not None and (self.ekf.update_pose(fix[1], fix[2]) if fix[0] == "pose"
                                        else self.ekf.update_heading(fix[1], fix[2])):
                    pose = self.ekf.pose()
            if self._moved_since_scan(pose, t):
                if self.scan.integrate(pose, f.lidar, f.angles, mask) > 0:
                    self._last_int = (pose.x, pose.y, pose.theta, t)
        if t % 2 == 0:                                # amas suspects réglés par moi et mon réseau (cf. pathing)
            if pose.sigma < p.max_pose_sigma_for_mapping:
                self._mark_near(pose.pos)
                if t % 10 == 0:
                    self._trail.append((t, float(pose.x), float(pose.y)))
            # positions des AUTRES, de tout l'essaim et quel que soit l'âge de l'état : sa position et sa trace récente
            # (ce qu'il a approché hors de mon réseau). Avant : seulement les états de moins de 2 pas -> les amas déjà
            # vérifiés par un drone éloigné restaient des frontières (27 % des zones choisies en mode tasks)
            for a in w.others():
                last = self._near_t.get(a.origin, -1)
                if a.t <= last or a.pos_sigma >= p.max_pose_sigma_for_mapping:
                    continue
                for tt, x, y in a.trail:
                    if tt > last:
                        self._mark_near((x, y))
                self._mark_near(a.pos)
                self._near_t[a.origin] = a.t
        seen = observe_semantic(w, pose, f.semantic, t, p)
        self._wounded_landmarks(t, f, seen)
        if t % 2 == 1:
            self._check_vanished(t, pose, f, seen)
        if t % 20 == 0:
            self._clear_phantoms()
        t2 = T()

        # ---- mission / chemin
        if f.carrying != self._was_carrying:
            self._plan_reason = "carry-change"
            if f.carrying:                                         # prise : la piste du blessé passe à CARRIED (sur place)
                self._carry_bearing = self._wounded_bearing if self._wounded_bearing is not None else math.pi
                a = pose.theta + self._carry_bearing
                gp = pose.pos + 25.0 * np.array((math.cos(a), math.sin(a)))   # le blessé saisi est là
                tr = w.nearest_own(ObjKind.WOUNDED, gp, 80.0)
                if tr is None:
                    tr = w.observe_object(ObjKind.WOUNDED, gp, t, ObjState.SEEN)
                w.add_track(ObjKind.WOUNDED, tr.pos, t, ObjState.TAKEN, tr.cov)   # "pris ici" : efface sa position
                self._carry_key = tr.key
                self._carry_since = t
                self._carry_pred = {"t0": t}
                w.set_state(tr.key, ObjState.CARRIED, t)
                self._clear_around_grasp(t, gp, seen)
                if self._take_full and self.mission.kind == MissionKind.DROP:
                    self.mission = Mission(MissionKind.IDLE)   # pris par le meneur : on le porte jusqu'au centre
                self._take_full = False
            elif self._handoff_release:
                self._end_carry(t, "relais")                            # passé à un autre drone : sa piste prend le relais
                self._handoff_release = False
                self._carry_key = None
            elif self._drop_release and self._carry_key is not None:   # déposé exprès devant la porte : reste à prendre
                self._drop_release = False
                w.move_track(self._carry_key, pose.pos + 25.0 * np.array((math.cos(pose.theta + self._carry_bearing),
                                                                          math.sin(pose.theta + self._carry_bearing))), t)
                w.set_state(self._carry_key, ObjState.SEEN, t)
                xy = w.objects[self._carry_key].pos
                self._carry_key = None
                # Je reprends ma voie d'exploration, en annonçant ma dépose (dest de la mission, diffusée) : le plan
                # d'équipe, le même chez tous, ne me redonne pas ce blessé (teamplan, étape 5) ; un autre viendra.
                # Sans ça j'étais le plus proche et je le reprenais au pas suivant : la dépose ne servait à rien.
                self._dropped = ((float(xy[0]), float(xy[1])), t)
                self._end_carry(t, "dépose")
                self.mission = Mission(MissionKind.EXPLORE, self._lane, t, -1, self._dropped[0])
                if self.p.alloc_mode == "tasks":   # tronçon déposé : nouvelle allocation (qui le reprend : enchère,
                    self._plan_reason = "stuck"    # coût d'opportunité compris, cf. _tasks_assign)
                    self._task, self._task_bid = (), None   # ma part du transport est faite : je ne tiens plus ce
                                                            # blessé (sinon, tâche tenue = prioritaire : je le reprenais)
            elif self._carry_key is not None:                      # dépose : verdict après quelques pas (cf. _control)
                # Sauvé jusqu'à preuve du contraire : resté « porté » sans porteur, la piste était libre pour les planners
                # (teamplan._wounded, missions.candidates) et je repartais chercher le blessé que je venais de livrer
                w.set_state(self._carry_key, ObjState.RESCUED, t)
                self._end_carry(t, "base")
                self._pending_drop = (self._carry_key, t + self.p.drop_check_steps, t)
                self._carry_key = None
            self._grasp = 1 if f.carrying else 0
            self._was_carrying = f.carrying
        if f.carrying and self._carry_key is not None and t % p.carry_track_period == 0:
            a = pose.theta + self._carry_bearing                # la piste suit le blessé, donc le porteur
            w.move_track(self._carry_key, pose.pos + 25.0 * np.array((math.cos(a), math.sin(a))), t)
        self._handoff_logic(t, pose, f)
        if self.p.leg_drop and f.carrying and self.p.alloc_mode == "tasks" and t % 25 == 0:
            self._leg_drop(t, pose, f)
        if t % 3 == 0 and not f.carrying:
            self._resolve_conflicts(t, pose)
        reason = self._replan_reason(t, pose, f, seen)   # (aussi dans la boîte noire)
        if reason:
            self.last_reason = reason
            self._replan(t, pose, f)
        elif self.mission.kind in (MissionKind.FOLLOW, MissionKind.RECEIVE) and t - self._last_follow >= p.follow_replan:
            self._refresh_follow(t, pose, f)
        elif self.mission.kind == MissionKind.EXPLORE and not f.carrying and t - self._last_explore >= p.explore_refresh:
            if p.alloc_mode == "tasks":                  # la frontière recule : réévaluer MA liste (le tenant garde sa marge)
                self._tasks_assign(t, pose, recompute=True)
            else:
                self._refresh_explore(t, pose, f)
        if self._carry_pred is not None and "L" not in self._carry_pred and f.carrying \
                and self.mission.kind == MissionKind.CARRY and self.route is not None and len(self.route.pts) >= 2:
            rp = self.planner.rescue_point()       # portage : ce qu'on sait au départ (mesure de l'estimateur de trafic)
            self._carry_pred.update(traffic.route_features(self.route.pts, getattr(w, "chokes", None), w.others(), t,
                                                           None if rp is None else tuple(rp), self.me))
            self._carry_pred["t_plan"] = t
        if t % 10 == 0:                            # information pas encore transmise (cases connues depuis le contact)
            v = w.map.view()
            n = int(np.count_nonzero((v >= OCC_THR) | (v <= FREE_THR)))
            if self.gossip.heard:
                self._shared_cells = n
            self.unshared = max(n - self._shared_cells, 0)
            self.unshared_max = max(self.unshared_max, self.unshared)
        t3 = T()

        # ---- asservissement
        cmd = self._control(t, pose, f, seen)
        self.last_cmd = cmd
        t4 = T()

        # ---- publication
        w.publish_self(t, pose.pos, pose.vel, f.health, self.mission,
                       self.route.waypoints() if self.route is not None else (), self.gossip.heard, pose.sigma,
                       self._bid(pose), self._task if self.p.alloc_mode == "tasks" else self._my_task(),
                       tuple(self._trail), tuple((o,) + v for o, v in self._kills.items()), tuple(self._gates[-8:]),
                       tuple((o,) + v for o, v in self._suspects.items()),
                       tuple((round(float(e[2][0]), 1), round(float(e[2][1]), 1), e[1]) for e in self._wreck
                             if e[1] - e[0] >= 20 and self._still(e)))
        self._packet = self.gossip.build_packet(t)
        self.monitor.observe(self, t)
        for k, a, b in (("est", t0, t1), ("map", t1, t2), ("plan", t2, t3), ("ctl", t3, t4)):
            self.timing[k] += b - a
        if self.bb_on:                              # boîte noire : seulement si perf/record_debug.py --bb (coût 7 %)
            self._bb_row(t, pose, f, cmd, reason, (t1 - t0, t2 - t1, t3 - t2, t4 - t3))
        return cmd

    def _bb_row(self, t, pose, f, cmd, reason, dts) -> None:
        # boîte noire (perf/record_debug.py --bb) : état interne à ce pas ; nombres et courtes chaînes seulement
        m, r = self.mission, self.route
        lid = np.asarray(f.lidar, float) if f.lidar is not None else None
        sect = [float("nan")] * 8
        if lid is not None and lid.size:
            for k, part in enumerate(np.array_split(lid, 8)):      # secteurs de 45 degrés, depuis l'arrière (repère drone)
                sect[k] = float(np.nanmin(part)) if part.size else float("nan")
        w = self.world
        self.bb = dict(
            est_x=float(pose.x), est_y=float(pose.y), est_th=float(pose.theta), sig=float(pose.sigma),
            vx=float(pose.vel[0]), vy=float(pose.vel[1]), gps=f.gps is not None, comm=bool(f.comm_ok),
            carry=bool(f.carrying), kind=m.kind.name, tgt_x=float(m.target[0]) if m.target is not None else float("nan"),
            tgt_y=float(m.target[1]) if m.target is not None else float("nan"), src=str(self.mission_src),
            task=str(self._task) if self._task else "", bid=float(self._bid(pose)) if self._task else float("nan"),
            route_rem=float(self.follower.remaining(pose.pos)) if r is not None else float("nan"),
            ctl=str(getattr(self, "ctl_mode", "?")), replan=str(reason or ""),
            fwd=float(cmd.forward), lat=float(cmd.lateral), rot=float(cmd.rotation), grasp=int(cmd.grasper),
            lid_min=float(np.nanmin(lid)) if lid is not None and lid.size else float("nan"),
            **{f"lid{k}": v for k, v in enumerate(sect)},
            heard=len(self.gossip.heard), fresh=sum(1 for a in w.others() if t - a.t <= 10),
            wounded_seen=sum(1 for o in w.objects_view(ObjKind.WOUNDED) if o.state == ObjState.SEEN),
            unshared=int(getattr(self, "unshared", 0)),
            ms_est=1e3 * dts[0], ms_map=1e3 * dts[1], ms_plan=1e3 * dts[2], ms_ctl=1e3 * dts[3])

    # ------------------------------------------------------------------ carte : objets mobiles
    def _contact(self, f) -> bool:
        """Obstacle (mur, drone, blessé) assez près pour me pousser / me faire tourner."""
        if f.lidar is not None and len(f.lidar):
            r = np.asarray(f.lidar, float)
            r = r[np.isfinite(r)]
            if r.size and float(r.min()) < self.p.contact_range:
                return True
        return any(d.kind == "drone" and 0.0 < d.distance < self.p.contact_range for d in f.semantic)

    def _moved_since_scan(self, pose, t) -> bool:
        """Scan à intégrer ? Oui si le drone a bougé (int_move_px) ou tourné (int_turn_deg) depuis le dernier scan
        intégré, ou si celui-ci date de int_max_period pas. Immobile (relais, base), il ne voit rien de neuf ; ses scans
        répétés partagent la même erreur de pose et rendraient la carte surconfiante."""
        if self._last_int is None:
            return True
        p = self.p
        x, y, th, t0 = self._last_int
        return (t - t0 >= p.int_max_period or math.hypot(pose.x - x, pose.y - y) >= p.int_move_px
                or abs((pose.theta - th + math.pi) % (2 * math.pi) - math.pi) >= math.radians(p.int_turn_deg))

    def _bodies(self, t) -> list:
        """Corps mobiles connus à ne pas graver comme murs : autres drones (position annoncée extrapolée, porteurs avec
        leur blessé) et blessés connus. Couvre le lidar au-delà des 200 px du capteur sémantique."""
        out = []
        for a in self.world.others():
            age = t - a.t
            if age > 5 or a.health <= 0:
                continue
            xy = (a.pos[0] + a.vel[0] * age, a.pos[1] + a.vel[1] * age)
            rad = 20.0 + 2.0 * a.pos_sigma + 1.5 * age
            if a.mission.kind == MissionKind.CARRY:
                rad += 25.0                                     # le blessé pend derrière le porteur
            out.append((xy, rad))
        for o in self.world.objects_view(ObjKind.WOUNDED):
            if o.state == ObjState.SEEN:
                out.append((o.pos, 14.0 + 2.0 * o.sigma))
        if self.p.mask_own_carry and self._was_carrying and self._carry_bearing is not None:
            # MON blessé porté : invisible au sémantique (saisi) et absent des corps connus -> ses points lidar (20-37 px)
            # servaient de murs au recalage et à ma carte
            pose = self.ekf.pose()
            a = pose.theta + self._carry_bearing
            out.append(((pose.x + 25.0 * math.cos(a), pose.y + 25.0 * math.sin(a)), 20.0))
        return out

    def _clear_phantoms(self) -> None:
        """Les blessés vus par le lidar avant d'être reconnus (portée 300 px contre 200) ont laissé des impacts dans MA
        couche : on les efface une fois par blessé connu (je ne touche qu'à ma couche, propriétaire unique)."""
        m = self.world.map
        for o in self.world.objects_view(ObjKind.WOUNDED):
            if o.state == ObjState.CARRIED:
                continue
            k = (int(o.pos[0] // 16), int(o.pos[1] // 16))
            if k in self._cleared:
                continue
            self._cleared.add(k)
            r = 13.0 + 1.5 * o.sigma                            # pas plus : un mur peut toucher le blessé
            g = np.arange(-r, r + 1e-6, m.res / 2)
            gx, gy = np.meshgrid(g, g, indexing="ij")
            inside = gx ** 2 + gy ** 2 <= r * r
            ix, iy = m.world_to_cell(np.stack((o.pos[0] + gx[inside], o.pos[1] + gy[inside]), axis=1))
            m.clamp_max(self.me, ix, iy, 0)

    # ------------------------------------------------------------------ blessés fixes comme amers
    def _wounded_landmarks(self, t, f, seen) -> None:
        """Sans GPS : un blessé FIXE (vu longtemps sans bouger, cf. world.motion_class) est un amer comme un coin :
        recalage de l'EKF sur la distance et le relèvement mesurés. Position de référence : celle des AUTRES drones
        s'ils l'ont vu (indépendante), sinon la mienne, figée depuis qu'il est classé fixe (cf. observe_object)."""
        p, w = self.p, self.world
        if f.gps is not None or not seen["wounded_rb"]:
            return
        view = w.objects_view(ObjKind.WOUNDED)
        for key, rng, brg, n in seen["wounded_rb"]:
            if w.motion_class(key) != "fixed" or t - self._wl_last.get(key, -10 ** 9) < p.wounded_lm_gap:
                continue
            o = next((o for o in view if key in o.sources), None)
            if o is None or o.state != ObjState.SEEN or w.wounded_class(o) != "fixed":
                continue
            if o.others_pos is not None:
                ref, cov = o.others_pos, fusion.cov_unpack(o.others_cov)
            else:
                own = w._own.get(key)
                if own is None:
                    continue
                ref, cov = own[0], own[1]
            if self.ekf.update_landmark(ref, rng, brg, sigma_r=p.sem_sigma_r, sigma_b=p.sem_sigma_b / math.sqrt(n),
                                        cov_l=cov):
                self._wl_last[key] = t

    # ------------------------------------------------------------------ blessés imaginaires
    def _wounded_near(self, xy, radius: float) -> bool:
        """Un blessé libre connu est-il encore à moins de `radius` de xy ?"""
        xy = np.asarray(xy, float)
        return any(o.state == ObjState.SEEN and np.linalg.norm(np.array(o.pos) - xy) < radius
                   for o in self.world.objects_view(ObjKind.WOUNDED))

    def _forget_wounded_near(self, xy, radius: float, t: int, seen=None) -> None:
        """Retire les blessés libres connus à moins de `radius` de xy, sauf ceux que je vois en ce moment."""
        xy = np.asarray(xy, float)
        vis = [q for q, _, st in seen["wounded"] if st == ObjState.SEEN] if seen is not None else []
        for o in list(self.world.objects_view(ObjKind.WOUNDED)):
            if o.state != ObjState.SEEN or np.linalg.norm(np.array(o.pos) - xy) >= radius:
                continue
            if any(np.linalg.norm(q - np.array(o.pos)) < 40.0 for q in vis):
                continue
            self.world.mark_gone(o, t)

    def _clear_around_grasp(self, t, gp, seen) -> None:
        """Juste après une saisie : les autres blessés « connus » autour du blessé saisi et que je ne vois pas sont des
        doublons de celui-ci (blessé mobile suivi en plusieurs pistes, positions d'autres drones décalées)."""
        self._forget_wounded_near(gp, self.p.grasp_clear_radius, t, seen)

    def _check_vanished(self, t, pose, f, seen) -> None:
        """Vérification négative : un blessé connu, proche et en vue directe, qui n'est plus là. Tous les rayons lidar
        qui couvrent son disque (incertitudes comprises) vont plus loin que lui, et le capteur sémantique ne voit aucun
        blessé près de sa position : s'il y était, son corps arrêterait au moins un rayon (un drone ou un mur devant
        l'arrête aussi : pas de conclusion). Après quelques constats consécutifs, la piste est retirée (blessé mobile
        parti, blessé imaginaire, déjà pris par un autre)."""
        if f.lidar is None or f.angles is None:
            self._vanish = {}
            return
        p = self.p
        r = np.asarray(f.lidar, float)
        rel = np.asarray(f.angles, float) + pose.theta
        vis = [q for q, _, _ in seen["wounded"]]
        keep = {}
        for o in self.world.objects_view(ObjKind.WOUNDED):
            if o.state != ObjState.SEEN:
                continue
            op = np.array(o.pos)
            to = op - pose.pos
            d = float(np.linalg.norm(to))
            rad = p.wounded_radius + 2.0 * (pose.sigma + o.sigma)
            if d > p.vanish_check_dist or d < rad + 15.0:
                continue
            if any(np.linalg.norm(q - op) < 40.0 for q in vis):
                continue
            dev = (rel - math.atan2(to[1], to[0]) + np.pi) % (2 * np.pi) - np.pi
            rays = np.abs(dev) < math.asin(rad / d) + 0.02
            if rays.sum() < 2 or not (np.isfinite(r[rays]) & (r[rays] > d + rad)).all():
                continue
            k = o.sources[0]
            n = self._vanish.get(k, 0) + 1
            if n >= p.vanish_checks:
                self.world.mark_gone(o, t)
            else:
                keep[k] = n
        self._vanish = keep

    # ------------------------------------------------------------------ événements de replanification
    # ------------------------------------------------------------------ tâches à un seul élu (tasks.py)
    def _my_task(self) -> tuple:
        return tasks_mod.task_of(self.mission, self.world, self.p.zone_size)

    def _real_cut(self, t) -> set:
        """Points d'articulation de mon réseau radio RÉEL : liens entendus (heard) dans des états de moins de `lease`
        pas (le réseau deviné de teamplan.component est faux dans 2 plans sur 3)."""
        net = build_network(self.world, t, fresh=self.p.lease, link_range=0.0)
        comp = next((c for c in net.components() if self.me in c), {self.me})
        return articulation_points(net, comp)

    def _tasks_assign(self, t, pose, recompute: bool) -> None:
        """alloc_mode "tasks" (CBBA, une tâche par drone). Liste de MES tâches (blessés libres, zones à explorer) triée
        par MON coût de chemin, calculée à la replanification (un Dijkstra) ; je prends la première que la règle unique
        de tasks.py me donne. Tâche perdue (étape de consensus, _resolve_conflicts) : la suivante de la liste, sans
        rien recalculer. Ma tâche actuelle a `claim_margin` d'avance sur les autres de MA liste (pas de clignotement).
        Rien à prendre : je reste en place si je relie deux parties du réseau radio (relais émergent), sinon base."""
        p, w = self.p, self.world
        if recompute or self._task_list is None:
            extra = self._agent_cost(t, pose)
            grid = PlanGrid(w, p, pose.pos, extra_cost=extra)
            grid.solve()
            net = build_network(w, t, fresh=p.lease, link_range=0.0)      # graphe radio réellement entendu
            lst = tasks_mod.build(w, grid, p, self.planner._banned, t,
                                  tasks_mod.claims(w.others(), self.me, t, p.lease), net, self.me)
            cut = self.me in self._real_cut(t)
            links = max(len(self.gossip.heard), 1)
            # coût d'opportunité (même unité que l'enchère : px de chemin) : aller chercher un blessé, c'est aussi
            # revenir de la base à mon travail (zone à explorer). Un drone libre n'a rien à perdre : il passe devant un
            # explorateur loin de la base, qui continue d'explorer (et ne reprend pas un blessé qu'il vient de déposer)
            opp, bg = 0.0, None
            if p.opp_cost:
                T = self._my_work(t, lst)
                bg = self._base_dist() if T is not None else None
                if bg is not None:
                    d = bg.cost_to(np.asarray(T, float)) * w.map.res
                    opp = d if math.isfinite(d) else 0.0
            # information non transmise : plus j'ai de cases connues depuis mon dernier contact radio, plus une tâche
            # qui me ramène à portée (près d'un drone connu récemment ou de la base ; un blessé : je le porte à la base)
            # vaut la peine ; si je meurs seul, cette carte est perdue (préférence seulement, pas l'enchère)
            info, anchors = 0.0, []
            if p.info_cost and self.unshared > 0:
                info = p.info_w * min(self.unshared, p.info_cap)
                rp = self.planner.rescue_point()
                anchors = ([np.asarray(rp, float)] if rp is not None else []) + \
                    [np.asarray(a.pos, float) for a in w.others() if t - a.t <= p.info_fresh]
            out = []
            for pref, c, tid, m in lst:
                if info > 0.0 and m.target is not None and (tid and tid[0] == "w" or any(
                        np.linalg.norm(q - np.asarray(m.target, float)) < p.info_range for q in anchors)):
                    pref -= info
                if tid and tid[0] == "w":
                    pref, c = pref + opp, c + opp
                    if bg is not None:
                        # MON choix (pas l'enchère) : le blessé m'engage jusqu'au bout (aller, porter jusqu'à la base,
                        # revenir à ma zone), la zone seulement à y aller : même comparaison que la dépose (_leg_drop),
                        # sinon je reprenais aussitôt le blessé que je venais de déposer
                        dc = bg.cost_to(np.asarray(m.target, float)) * w.map.res
                        if math.isfinite(dc):
                            pref += dc * p.v_cruise / p.v_carry
                if cut and math.dist(m.target, pose.pos) > p.comp_link:
                    pref += p.cut_penalty / links                # partir couperait le réseau (préférence, pas enchère)
                out.append((pref - (p.claim_margin if tid == self._task else 0.0), c, tid, m))
            out.sort(key=lambda x: (x[0], x[2]))
            self._task_list, self._task_grid, self._task_cut = out, grid, cut
        book = tasks_mod.claims(w.others(), self.me, t, p.lease)
        grid = self._task_grid
        # engagement (CBBA) : je garde ma tâche tant qu'elle existe et qu'on ne me surenchérit pas, au lieu de passer à
        # une autre qui paraît un peu meilleure (blessé abandonné pour une zone, changements de tâche incessants)
        # (une zone à explorer n'engage pas : l'exploration se reprend à tout moment, un blessé apparu passe devant si
        # sa préférence est meilleure ; seuls blessé / dépose / suivi engagent)
        committed = bool(self._task) and self._task[0] != "z"
        order = sorted(self._task_list, key=lambda x: (x[2] != self._task,)) if committed else self._task_list
        for _, c, tid, m in order:
            if not tasks_mod.mine(tid, c, self.me, book.get(tid), tid == self._task, p.claim_margin):
                continue
            r = self._route_for(grid, m, t, pose, False)
            if r is None:
                continue
            if tid == self._task:
                m = replace(m, started=self.mission.started)
            self._task, self._task_bid = tid, (c, None)
            self._set_route(t, m, r, "tasks")
            return
        self._task, self._task_bid = (), None
        # place de parking : MA place de départ (dans la zone de retour, une par drone) plutôt que le centre de la zone,
        # où tous les drones sans tâche s'agglutinaient
        home = self._home_xy if self._home_xy is not None else self.planner.home()
        goal = pose.pos if (self._task_cut or home is None) else home
        goal = self._park_spot(t, np.asarray(goal, float), grid)   # pas sur le chemin d'un porteur qui arrive
        r = grid.route_to(goal, t, self._speed(False))
        self._set_route(t, Mission(MissionKind.RELAY, (float(goal[0]), float(goal[1])), t), r, "tasks-idle")

    # ------------------------------------------------------------------ stationnement : laisser passer les porteurs
    def _carrier_routes(self, t) -> list:
        """Routes annoncées (radio) des porteurs : position + points de passage à venir."""
        out = []
        for a in self.world.others():
            if t - a.t > 10 or a.mission.kind not in (MissionKind.CARRY, MissionKind.DROP):
                continue
            P = [np.array(a.pos, float)] + [np.array((q.x, q.y)) for q in a.route if q.eta >= t]
            if len(P) >= 2:
                out.append(np.array(P))
        return out

    @staticmethod
    def _route_gap(xy, routes) -> float:
        return min((_closest_on_polyline(R, np.asarray(xy, float))[1] for R in routes), default=float("inf"))

    def _park_spot(self, t, goal, grid, radii=(40.0, 60.0, 80.0, 110.0, 140.0, 180.0)) -> np.ndarray:
        """Place de stationnement (zone de retour, collée au centre de secours sur toutes les cartes) : si la route
        annoncée d'un porteur passe à moins de park_clear, je me gare à côté (plus proche point libre, hors des routes des
        porteurs et pas sur un autre drone) ; je reprends ma place quand plus aucun porteur n'y passe (replan suivant)."""
        p = self.p
        routes = self._carrier_routes(t) if p.park_make_way else []
        if not routes or self._route_gap(goal, routes) >= p.park_clear:
            return goal
        others = [np.array(a.pos, float) for a in self.world.others() if t - a.t <= 10]
        best, bc = goal, float("inf")
        for rad in radii:
            for k in range(16):
                a = 2.0 * math.pi * k / 16
                q = goal + rad * np.array((math.cos(a), math.sin(a)))
                if self._route_gap(q, routes) < p.park_clear + 10.0 or any(np.linalg.norm(q - o) < 35.0 for o in others):
                    continue
                c = grid.cost_to(q)
                if math.isfinite(c) and c < bc:
                    best, bc = q, c
            if math.isfinite(bc):
                break
        return best

    def _park_blocking(self, t, pose) -> bool:
        """Garé (sans tâche) et un porteur va passer sur moi ou sur ma place : il faut se pousser."""
        if not self.p.park_make_way or self.mission.kind not in (MissionKind.RELAY, MissionKind.RETURN) or self._task:
            return False
        routes = self._carrier_routes(t)
        if not routes:
            return False
        tgt = self.mission.target if self.mission.target is not None else pose.pos   # place visée (en route : je pars)
        return self._route_gap(tgt, routes) < self.p.park_clear

    def _agent_cost(self, t, pose):
        """Surcoût de planification autour des autres drones (route_avoid_radius > 0 : seulement les proches et récents)."""
        w, p = self.world, self.p
        if p.route_avoid_radius > 0.0:
            return extra_cost_from_agents(w, t, w.map, (w.map.W, w.map.H), self.me, center=pose.pos,
                                          max_dist=p.route_avoid_radius, max_age=p.lease)
        return extra_cost_from_agents(w, t, w.map, (w.map.W, w.map.H), self.me)

    def _set_route(self, t, mission, route, src) -> None:
        self.mission, self.route, self.mission_src = mission, route, src
        self.follower.set_route(route)
        self._arrived_t = None
        self._stuck = 0
        self._last_follow = t
        self._last_explore = t
        self.timing["n_plan"] += 1

    def _bid(self, pose) -> float:
        """Enchère annoncée sur ma tâche (tasks.py) : coût restant de mon chemin (px), qui monte quand je n'avance plus
        (> 10 pas sans progrès : un drone bloqué cède). Mode "tasks" : même grandeur que le coût comparé au choix (coût
        de chemin pondéré) diminué du chemin fait. inf sans tâche exclusive."""
        tid = self._task if self.p.alloc_mode == "tasks" else self._my_task()
        if not tid or self.route is None or len(self.route.pts) < 2:
            return float("inf")
        P = self.route.pts
        proj, seg, _ = self.follower._project(pose.pos)
        rest = float(np.linalg.norm(P[min(seg + 1, len(P) - 1)] - proj))
        if seg + 1 < len(P) - 1:
            rest += float(np.linalg.norm(np.diff(P[seg + 1:], axis=0), axis=1).sum())
        if self._prog is None or rest < self._prog[1] - 5.0 or self._prog[2] is not self.mission:
            self._prog = (self._t_now, rest, self.mission)
        stall = max(self._t_now - self._prog[0] - 10, 0) * self.p.stall_bid_rate
        if self.p.alloc_mode != "tasks" or self._task_bid is None:
            return rest + stall
        c0, len0 = self._task_bid
        if len0 is None:
            self._task_bid = (c0, rest)
            len0 = rest
        return max(c0 - (len0 - rest), 0.0) + stall

    def _replan_reason(self, t, pose, f, seen) -> Optional[str]:
        p = self.p
        if self._probe is not None and self._probe[0] == "tell":
            return None                                  # je porte l'entrée d'une zone sans radio à un autre drone
        if self._plan_reason in ("carry-change", "stuck", "conflict", "suspect"):
            r, self._plan_reason = self._plan_reason, ""
            return r
        if p.alloc_mode == "tasks" and t % 5 == 0 and self._park_blocking(t, pose):
            return "make-way"                            # garé sur le chemin d'un porteur annoncé
        if not self._homing and t % 10 == 0 and self._time_to_go_home(t, pose):
            self._homing = True
            return "homing"
        if self.route is None and t - self._last_plan >= 10:
            return "no-route"
        if self.mission.kind == MissionKind.FOLLOW and self.mission.peer >= 0 and t % 3 == 0:
            lead = self.world.agents.get(self.mission.peer)
            if lead is not None and t - lead.t < 10 and lead.mission.kind != MissionKind.EXPLORE:
                return "leader-changed"                  # le meneur prend un blessé : je reprends la voie
        if t - self._last_plan >= p.replan_period:
            return "period"
        if t % 5 == 0:                                   # un blessé apparaît / disparaît : l'équipe se réorganise
            n = sum(1 for o in self.world.objects_view(ObjKind.WOUNDED) if o.state == ObjState.SEEN)
            if n != self._n_free_wounded:
                self._n_free_wounded = n
                return "wounded-change"
        if self.route is not None and t % 6 == 0:
            if self._route_blocked(pose):
                return "blocked"
            goal = np.array(self.route.goal) if self.route.goal else None
            if goal is not None and self.mission.kind in (MissionKind.EXPLORE, MissionKind.RETURN) \
                    and np.linalg.norm(goal - pose.pos) < 22.0:
                if self.mission.kind == MissionKind.EXPLORE:
                    self._last_explore = -10 ** 9          # meneur arrivé : il recible le bord ouvert suivant
                    if p.alloc_mode == "tasks":
                        # zone atteinte : si elle reste une frontière (cases inconnues inobservables), ne pas y revenir
                        self.planner.ban(goal, t + 300)
                    return None
                return "arrived"
        return None

    def _time_to_go_home(self, t, pose) -> bool:
        """Fin de partie : seuls les drones DANS la zone de retour comptent pour le score de retour (20 %). On rentre
        quand le temps restant approche la durée du trajet (route depuis la base sur la grille d'équipe, à vitesse
        réduite) plus une marge."""
        p = self.p
        if self.t_limit is None or self._home_xy is None or t < self.t_limit - p.home_window:
            return False
        G = self.team.grid
        r = G.route_to(pose.pos, t, p.v_cruise) if G is not None else None
        L = r.length if r is not None else 1.5 * float(np.linalg.norm(pose.pos - self._home_xy))
        return t + L / (p.home_speed_frac * p.v_cruise) + p.home_margin >= self.t_limit

    def _route_blocked(self, pose) -> bool:
        """Les 150 prochains px de la route traversent-ils un obstacle connu ?"""
        P, m = self.route.pts, self.world.map
        proj, seg, _ = self.follower._project(pose.pos)
        pts, left, cur = [], 150.0, proj
        for i in range(seg, len(P) - 1):
            nxt = P[i + 1]
            d = float(np.linalg.norm(nxt - cur))
            n = max(int(d / 6.0), 1)
            for k in range(1, n + 1):
                pts.append(cur + (nxt - cur) * (k / n))
            left -= d
            cur = nxt
            if left <= 0:
                break
        if not pts:
            return False
        ix, iy = m.world_to_cell(np.array(pts))
        km = getattr(self.world, "kill_mask", None)    # zone mortelle (probable) : on contourne
        if km is not None and km[ix, iy].any():
            return True
        return bool((m.view()[ix, iy] >= OCC_THR).any())

    # ------------------------------------------------------------------ plan
    def _speed(self, carrying: bool) -> float:
        return self.p.v_carry if carrying else self.p.v_cruise

    def _replan(self, t, pose, f) -> None:
        tic = time.perf_counter()
        self._last_plan = t
        p, w = self.p, self.world
        if self.mission.kind == MissionKind.RECEIVE and not f.carrying:
            self._refresh_follow(t, pose, f)                   # passage de relais en cours : on ne réaffecte pas
            return
        extra = self._agent_cost(t, pose)
        route, chosen = None, None
        if self._homing and not f.carrying and self._home_xy is not None:     # fin de partie : retour au départ
            for k in (None, p.inflate_cells_tight):
                grid = PlanGrid(w, p, pose.pos, inflate=k, extra_cost=extra)
                grid.solve()
                # fin de partie : rester DANS la zone de retour (points), donc petit écart seulement pour un porteur
                spot = self._park_spot(t, np.asarray(self._home_xy, float), grid, (40.0, 60.0, 80.0))
                route = grid.route_to(spot, t, self._speed(False))
                if route is not None:
                    self.mission = Mission(MissionKind.RETURN, (float(spot[0]), float(spot[1])), t)
                    self.mission_src = "homing"
                    self.route = route
                    self.follower.set_route(route)
                    self._arrived_t = None
                    self._stuck = 0
                    self.timing["n_plan"] += 1
                    return
        # porteur : le blessé dépasse du drone, on planifie avec plus de marge aux murs (repli si injoignable)
        inflates = (p.inflate_cells_carry, None, p.inflate_cells_tight) if f.carrying else (None, p.inflate_cells_tight)
        # dépose en cours : on la termine (aller prendre le blessé, puis le porter devant la porte), sauf si le blessé à
        # prendre n'existe plus (blessé imaginaire, parti, pris par un autre) ou y a été abandonné : retour à l'équipe
        if self.mission.kind == MissionKind.DROP and not f.carrying and self.mission.target is not None \
                and (not self._wounded_near(self.mission.target, 50.0)
                     or self.planner._banned(np.array(self.mission.target), t)):
            self.mission = Mission(MissionKind.IDLE)
        if self.mission.kind == MissionKind.DROP and self.mission.dest is not None:
            goal = self.mission.dest if f.carrying else self.mission.target
            for k in inflates:
                grid = PlanGrid(w, p, pose.pos, inflate=k, extra_cost=extra)
                grid.solve()
                route = grid.route_to(goal, t, self._speed(f.carrying))
                if route is not None:
                    break
            if route is not None:
                self.route = route
                self.follower.set_route(route)
                self._arrived_t = None
                self._stuck = 0
                self.mission_src = "drop"
                self.timing["n_plan"] += 1
                return
            if not f.carrying:
                self.planner.ban(self.mission.target, t + 400)     # injoignable : on renonce, l'équipe s'en chargera
        if p.alloc_mode == "tasks" and not f.carrying:         # tâches à un seul élu, sans plan global (tasks.py)
            self._tasks_assign(t, pose, recompute=True)
            return
        team_mission = None
        taken = []
        if not f.carrying:                                     # allocation d'équipe (grille commune, calculée à part)
            plan = self.team.plan(t, pose, self.mission)
            team_mission = plan.missions.get(self.me) if plan is not None else None
            taken = plan.taken_by_others(self.me) if plan is not None else []
            if team_mission is not None and team_mission.kind == MissionKind.FOLLOW \
                    and self._no_follow.get(team_mission.peer, -1) > t:
                team_mission = None             # un autre suiveur est plus près de ce meneur : je laisse
            if team_mission is not None and team_mission.target is not None \
                    and team_mission.kind in (MissionKind.EXPLORE, MissionKind.GOTO_WOUNDED, MissionKind.DROP) \
                    and self.planner._banned(np.array(team_mission.target), t):
                team_mission = None             # j'y ai déjà échoué : je laisse cette tâche (choix individuel)
            if team_mission is not None and team_mission.kind == MissionKind.EXPLORE \
                    and self.mission.kind == MissionKind.EXPLORE and self.mission.target is not None \
                    and team_mission.target is not None and not self.planner._banned(np.array(self.mission.target), t) \
                    and math.dist(team_mission.target, self.mission.target) < p.frontier_spacing:
                # même voie : on garde le bord ouvert affiné par _refresh_explore (le plan d'équipe vise la cellule de
                # la frontière la plus proche de la base ; les deux alternaient à chaque replanification)
                team_mission = replace(team_mission, target=self.mission.target)
        for k in inflates:
            grid = PlanGrid(w, p, pose.pos, inflate=k, extra_cost=extra)
            grid.solve()
            cands = [team_mission] if team_mission is not None and k is None else []
            cands += self.planner.candidates(t, pose, grid, f.carrying, self.mission, taken)   # repli individuel
            for cand in cands:
                if cand.target is None:
                    if cand.kind == MissionKind.IDLE:
                        chosen, route = cand, None
                        break
                    continue
                r = self._route_for(grid, cand, t, pose, f.carrying)
                if r is not None:
                    chosen, route = cand, r
                    break
                if cand.kind == MissionKind.EXPLORE:
                    self.planner.ban(cand.target, t + 300)
            if chosen is not None:
                break
        self.mission = chosen or Mission(MissionKind.IDLE)
        if self.mission.kind == MissionKind.EXPLORE and self.mission.target is not None:
            self._lane = self.mission.target
        if self.mission.kind == MissionKind.EXPLORE and self._dropped is not None \
                and t - self._dropped[1] < p.drop_self_ban:
            self.mission = replace(self.mission, dest=self._dropped[0])   # dépose encore annoncée (cf. step)
        # origine de la mission (debug / mesures) : plan d'équipe, repli individuel faute de route, ou pas de ligne
        self.mission_src = ("carry" if f.carrying else "team" if chosen is not None and chosen is team_mission
                            else "fallback" if team_mission is not None else "no-team")
        if f.carrying and self._handoff is not None and self.mission.kind == MissionKind.CARRY:
            self.mission = replace(self.mission, peer=self._handoff["peer"])   # demande de relais toujours annoncée
        self.route = route
        self.follower.set_route(route)
        self._arrived_t = None
        self._stuck = 0
        self._last_follow = t
        self._last_explore = t
        self.timing["n_plan"] += 1

    def _route_for(self, grid, cand, t, pose, carrying) -> Optional[Route]:
        if cand.kind not in (MissionKind.FOLLOW, MissionKind.RECEIVE):
            return grid.route_to(cand.target, t, self._speed(carrying))
        peer = self.world.agents.get(cand.peer)
        if peer is None or t - peer.t > 30:
            return None                                       # meneur / porteur perdu : candidat suivant
        r = grid.route_to(peer.pos, t, self._speed(carrying))
        back = self.p.follow_dist if cand.kind == MissionKind.FOLLOW else 25.0
        return None if r is None else _truncate(r, back, pose.pos)

    # ------------------------------------------------------------------ passage de relais du blessé
    def _handoff_logic(self, t, pose, f) -> None:
        """Porteur : demande à un relais plus proche du centre de prendre le blessé, puis le lâche quand ce
        relais l'a saisi. Receveur : répond à la demande. Tout passe par les missions annoncées (gossip)."""
        p, w = self.p, self.world
        if not p.handoff_enabled:
            return
        if f.carrying:
            h = self._handoff
            if h is None:
                if t % 10 or t - self._carry_since < 20 or self.mission.kind != MissionKind.CARRY:
                    return
                R = self.planner.rescue_point()
                if R is None:
                    return
                d_me = float(np.linalg.norm(R - pose.pos))
                best, bd = None, p.handoff_range
                for a in w.others():
                    if t - a.t > 5 or a.health <= 5 or self._handoff_ban.get(a.origin, -1) > t \
                            or a.mission.kind not in (MissionKind.RELAY, MissionKind.IDLE):
                        continue
                    d = float(np.linalg.norm(np.array(a.pos) - pose.pos))
                    if d < bd and float(np.linalg.norm(R - np.array(a.pos))) < d_me - p.handoff_gain:
                        best, bd = a.origin, d
                if best is not None:
                    self._handoff = {"peer": best, "since": t, "ack": False}
                    self.mission = replace(self.mission, peer=best)
                return
            a = w.agents.get(h["peer"])
            fresh = a is not None and t - a.t <= 10
            if fresh and a.mission.kind == MissionKind.RECEIVE and a.mission.peer == self.me:
                h["ack"] = True
            if fresh and h["ack"] and a.mission.kind == MissionKind.CARRY \
                    and np.linalg.norm(np.array(a.pos) - pose.pos) < 80.0:
                self._grasp = 0                                # il tient le blessé : on lâche
                self._handoff_release = True
                self._handoff = None
                return
            if not fresh or t - h["since"] > p.handoff_timeout or (not h["ack"] and t - h["since"] > 60):
                self._handoff_ban[h["peer"]] = t + 400
                self._handoff = None
                if self.mission.kind == MissionKind.CARRY:
                    self.mission = replace(self.mission, peer=-1)
            return
        self._handoff = None
        if self.mission.kind != MissionKind.RECEIVE:
            if self.mission.kind not in (MissionKind.RELAY, MissionKind.IDLE):
                return
            req = [a for a in w.others() if t - a.t <= 5 and a.mission.kind == MissionKind.CARRY
                   and a.mission.peer == self.me]
            if req:
                a = min(req, key=lambda x: x.origin)
                self.mission = Mission(MissionKind.RECEIVE, a.pos, t, a.origin)
                self._recv_since = t
                self._last_follow = -10 ** 9                   # route vers le porteur au prochain pas
            return
        g = w.agents.get(self.mission.peer)
        if g is None or t - g.t > 10 or g.mission.kind != MissionKind.CARRY or g.mission.peer != self.me \
                or t - self._recv_since > p.handoff_timeout:
            self.mission = Mission(MissionKind.IDLE)          # demande retirée / échouée : retour à l'équipe
            self._plan_reason = "stuck"

    def _end_carry(self, t, how) -> None:
        cp = self._carry_pred
        if cp is not None and "L" in cp:
            cp.update(t1=t, how=how, dur=t - cp["t_plan"])
            self.carry_log.append(cp)
        self._carry_pred = None

    # ------------------------------------------------------------------ coût d'opportunité, transport par tronçons
    def _base_dist(self):
        """PlanGrid résolue depuis le centre de secours (distances base -> partout), recalculée tous les 100 pas."""
        rp = self.planner.rescue_point()
        if rp is None:
            return None
        if self._base_grid is None or self._t_now - self._base_grid[0] >= 100:
            g = PlanGrid(self.world, self.p, np.asarray(rp, float))
            g.solve()
            self._base_grid = (self._t_now, g)
        return self._base_grid[1]

    def _my_work(self, t, lst=None):
        """Mon travail en cours ou à venir : la zone à explorer que je tiens, sinon la première de ma liste que la règle
        de tasks.py me donnerait. None : rien (drone libre)."""
        if self._task and self._task[0] == "z" and self.mission.kind == MissionKind.EXPLORE and self.mission.target is not None:
            return self.mission.target
        book = tasks_mod.claims(self.world.others(), self.me, t, self.p.lease)
        for _, c, tid, m in (lst if lst is not None else (self._task_list or ())):
            if tid and tid[0] == "z" and tasks_mod.mine(tid, c, self.me, book.get(tid), False, self.p.claim_margin):
                return m.target
        return None

    def _leg_drop(self, t, pose, f) -> None:
        """Porteur (mode tasks) : déposer le blessé à un point clé de ma route plutôt que de le porter jusqu'à la base,
        quand le TEMPS DE L'ESSAIM y gagne. Céder un blessé ne raccourcit jamais le trajet total (inégalité
        triangulaire) : le gain vient d'un drone qui sinon attendrait. Donc :
          - point clé = entrée d'un passage (keypoints) sur ma route, de MON côté (je ne le traverse pas), à l'écart de
            l'axe pour ne pas boucher le passage ;
          - un drone de mon réseau attend sans tâche (relais / base), au-delà de ceux déjà promis à une autre dépose ;
          - gain = MON temps libéré, qui ne vaut que si j'ai du travail T (zone à explorer que je gagnerais) :
            porter de K à la base + aller de la base à T - aller de K à T ; moins l'attente du blessé posé en K jusqu'à
            l'arrivée du drone libre le plus proche (chemins réels) ; je dépose si gain > leg_margin. Sans travail (drone
            libre qui vient de le prendre), rien à gagner : il le porte jusqu'au bout (pas de ping-pong).
        Le blessé déposé redevient une tâche ordinaire : qui le reprend se décide par l'enchère, coût d'opportunité
        compris (_tasks_assign) : moi, j'ai mieux à faire près d'ici ; un drone libre n'a rien à perdre."""
        p, w = self.p, self.world
        if self.mission.kind != MissionKind.CARRY or self.route is None or len(self.route.pts) < 2 \
                or self._handoff is not None or not getattr(w, "chokes", None):
            return
        others = [a for a in w.others() if t - a.t <= 5]
        idle = [a for a in others if a.mission.kind in (MissionKind.RELAY, MissionKind.IDLE) and not a.task]
        promised = sum(1 for a in others if a.mission.kind == MissionKind.DROP and a.mission.target is not None
                       and a.mission.dest is not None and math.dist(a.mission.target, a.mission.dest) < 1.0)
        if len(idle) <= promised:
            return
        P = self.route.pts
        seglen = np.linalg.norm(np.diff(P, axis=0), axis=1)
        cum = np.concatenate(([0.0], np.cumsum(seglen)))
        proj, seg, _ = self.follower._project(pose.pos)
        s_me = cum[seg] + float(np.linalg.norm(proj - P[seg]))
        rest = cum[-1] - s_me
        if rest < p.leg_min_rest:
            return

        def along(xy):                                     # abscisse sur ma route, distance à la route
            q, dq = _closest_on_polyline(P, np.asarray(xy, float))
            k = int(np.argmin([np.linalg.norm(q - P[i]) + np.linalg.norm(P[i + 1] - q) - seglen[i]
                               for i in range(len(seglen))]))
            return cum[k] + float(np.linalg.norm(q - P[k])), dq
        best = None
        for c in w.chokes:
            if len(c.entrances) < 2:
                continue
            (s1, d1), (s2, d2) = along(c.entrances[0]), along(c.entrances[1])
            if max(d1, d2) > 40.0:
                continue                                   # ma route ne traverse pas ce passage
            e, s_e = (c.entrances[0], s1) if s1 < s2 else (c.entrances[1], s2)
            if s_e < s_me + 30.0 or cum[-1] - s_e < p.leg_min_rest:
                continue                                   # derrière moi, ou trop près de la base
            if best is None or s_e < best[1]:
                u = np.asarray(e, float) - np.asarray(c.pos, float)
                u /= max(float(np.linalg.norm(u)), 1e-6)
                best = (np.asarray(e, float) + u * 30.0, s_e)   # un peu dans la pièce : le passage reste libre
        if best is None:
            return
        K, s_k = best
        # mon travail suivant, sur une liste FRAÎCHE (celle de _tasks_assign date d'avant la prise : ses zones sont
        # souvent prises depuis ; avec elle je déposais, puis la liste recalculée ne m'offrait plus rien et je reprenais
        # le blessé aussitôt). Même évaluation que l'allocation qui suivra la dépose.
        g_me = PlanGrid(w, p, pose.pos)
        g_me.solve()
        fresh = tasks_mod.build(w, g_me, p, self.planner._banned, t,
                                tasks_mod.claims(w.others(), self.me, t, p.lease), None, self.me)
        T = self._my_work(t, fresh)
        if T is None:
            return                                         # rien d'autre à faire : je finis le portage
        grid = PlanGrid(w, p, K)
        grid.solve()
        d_help = min((grid.cost_to(np.array(a.pos)) * w.map.res for a in idle), default=float("inf"))
        if not math.isfinite(d_help):
            return
        bg = self._base_dist()
        d_kt = grid.cost_to(np.asarray(T, float)) * w.map.res
        d_bt = bg.cost_to(np.asarray(T, float)) * w.map.res if bg is not None else float("inf")
        if not (math.isfinite(d_kt) and math.isfinite(d_bt)):
            return
        saved = (cum[-1] - s_k) / p.v_carry + (d_bt - d_kt) / p.v_cruise   # K -> base porté, base -> T au lieu de K -> T
        wait = max(0.0, d_help / p.v_cruise - (s_k - s_me) / p.v_carry)
        if saved - wait < p.leg_margin:
            return
        xy = (float(K[0]), float(K[1]))
        self.mission = Mission(MissionKind.DROP, xy, t, -1, xy)
        self.mission_src = "leg"
        self.n_legs += 1
        self._plan_reason = "stuck"                        # route vers le point de dépose au pas suivant

    # ------------------------------------------------------------------ priorités de passage
    @staticmethod
    def _prio(kind) -> int:
        return {MissionKind.CARRY: 5, MissionKind.DROP: 4, MissionKind.RECEIVE: 4, MissionKind.GOTO_WOUNDED: 3,
                MissionKind.EXPLORE: 2, MissionKind.FOLLOW: 2, MissionKind.RETURN: 1,
                MissionKind.RELAY: 1}.get(kind, 0)

    def _narrow_mask(self, t) -> np.ndarray:
        """Cases étroites (keypoints : deux drones ne s'y croisent pas), recalculées tous les 20 pas ; les goulots et
        leurs entrées sont rangés dans world.chokes (debug, et plus tard points de dépose / postes)."""
        if self._narrow is None or t - self._narrow[0] >= 20:
            nar, chokes, self._kp_topo = keypoints.chokepoints(
                self.world.map, narrow_px=self.p.narrow_px, wide_px=self.p.wide_px, r_room=self.p.topo_room_core,
                prev=getattr(self, "_kp_topo", None))
            self._narrow = (t, nar)
            self.world.chokes = chokes
        return self._narrow[1]

    def _narrow_yield(self, t, pose, f) -> Optional[np.ndarray]:
        """Règle de passage (keypoints) : les ~100 px devant moi entrent dans un passage, et un drone plus prioritaire
        (même ordre que _yield_dir) va y passer EN SENS INVERSE (route annoncée, 60 pas) :
          - passage « un » (deux drones ne s'y croisent pas) : toujours ;
          - passage « deux » : seulement si l'un de nous porte un blessé (le blessé traîné prend la place du croisement).
        Alors j'attends à l'entrée si je n'y suis pas encore, je recule le long de ma route si j'y suis (pas d'esquive
        contre le mur). Même sens : plusieurs drones se suivent (file d'attente de _yield_dir)."""
        self._narrow_wait = False
        mine_dir = self._my_dir(pose)
        if mine_dir is None or self.route is None:
            return None
        m = self.world.map
        zc = self._narrow_mask(t)
        ahead = np.array([pose.pos + mine_dir * s for s in (0.0, 25.0, 50.0, 75.0, 100.0)])
        ix, iy = m.world_to_cell(ahead)
        cls = zc[ix, iy]
        hit = (cls == keypoints.ONE) | (cls == keypoints.TWO)
        if not hit.any():
            return None
        one = bool((cls == keypoints.ONE).any())
        pts_n = ahead[hit]
        carry_kinds = (MissionKind.CARRY, MissionKind.DROP)
        mine = 5 if f.carrying else self._prio(self.mission.kind)
        for a in self.world.others():
            if t - a.t > 3:
                continue
            pa = self._prio(a.mission.kind)
            if pa < mine or (pa == mine and a.origin > self.me):
                continue
            if not one and not (f.carrying or a.mission.kind in carry_kinds):
                continue                                   # « deux » : deux drones sans blessé se croisent
            route = [np.array(a.pos)] + [np.array((w.x, w.y)) for w in a.route if t <= w.eta <= t + 60]
            if len(route) < 2:
                continue
            their = route[1] - route[0]
            nt = float(np.linalg.norm(their))
            if nt < 1e-6 or float(mine_dir @ (their / nt)) > -0.3:
                continue                                   # même sens : la file d'attente (_yield_dir) suffit
            q, dq = _closest_on_polyline(np.array(route), pts_n.mean(axis=0))
            if dq > 30.0:
                continue
            if hit[0]:
                self.n_narrow["recule"] += 1
                return -mine_dir                           # dedans : je recule vers l'entrée
            self.n_narrow["attend"] += 1
            self._narrow_wait = True
            return np.zeros(2)                             # devant : j'attends à l'entrée
        return None

    def _nocom_watch(self, t, pose, f) -> None:
        """Zone sans radio : MA radio me dit si je suis dedans (comm_ok). Passage OK -> coupée : point d'entrée = ma
        dernière position avec radio, orienté dans mon sens de marche. Si aucune entrée connue n'est proche (zone
        nouvelle) : demi-tour jusqu'à retrouver la radio (_probe, cf. _control), pour que l'entrée soit diffusée avant
        que j'y entre ; ressortir vivant prouve aussi que ce n'est pas une zone mortelle. Passage coupée -> OK : point
        de sortie (orienté vers l'intérieur). Les points sont publiés (gates) ; tasks.build pénalise les zones devant."""
        p = self.p
        self._phist.append((float(pose.x), float(pose.y)))
        if f.comm_ok:
            self._ok_hist.append((float(pose.x), float(pose.y)))
        if f.comm_ok != self._comm_prev and len(self._phist) == self._phist.maxlen and self._ok_hist:
            u = np.subtract(self._phist[-1], self._phist[0])     # sens de marche (10 derniers pas)
            n = float(np.linalg.norm(u))
            if n > 5.0:
                u = u / n if not f.comm_ok else -u / n          # vers l'intérieur de la zone
                x1, y1 = self._ok_hist[-1]                      # dernière position avec radio
                known = any(math.hypot(gx - x1, gy - y1) < 150.0 for gx, gy, _, _ in self.world.nocom_gates())
                if not any(math.hypot(gx - x1, gy - y1) < 60.0 for gx, gy, _, _ in self._gates):
                    self._gates.append((round(x1, 1), round(y1, 1), round(float(u[0]), 2), round(float(u[1]), 2)))
                if not f.comm_ok and not known and p.nocom_probe and not f.carrying:
                    self._probe = ["out", np.array((x1, y1)), u, t]
        if t % 5 == 0:
            self._watch_silences(t, pose, f)
        pr = self._probe
        if pr is not None and pr[0] == "out" and f.comm_ok and t > pr[3]:
            # radio retrouvée : l'entrée ne sert que si quelqu'un l'entend. Personne à portée -> je vais vers le
            # dernier point connu du drone le plus proche jusqu'à en entendre un (gossip : il reçoit mes gates)
            pr[0], pr[3] = "tell", t
            if not self.gossip.heard:
                ag = min(self.world.others(), key=lambda a: math.dist(a.pos, pose.pos), default=None)
                if ag is not None:
                    grid = PlanGrid(self.world, p, pose.pos)
                    grid.solve()
                    r = grid.route_to(np.array(ag.pos), t, self._speed(False))
                    if r is not None:
                        self._set_route(t, Mission(MissionKind.RELAY, (float(ag.pos[0]), float(ag.pos[1])), t), r, "tell")
        if pr is not None and (pr[0] == "out" and t - pr[3] > p.nocom_probe_max
                               or pr[0] == "tell" and (self.gossip.heard or t - pr[3] > 3 * p.nocom_probe_max)):
            self._probe = None                         # entrée transmise (ou abandon) : je reprends ma tâche
            self._plan_reason = "stuck"
        self._comm_prev = f.comm_ok

    def _watch_silences(self, t, pose, f) -> None:
        """Coupure vue de l'extérieur : un voisin que j'entendais, proche (< 200 px) et en marche, se tait d'un coup
        (moi avec la radio) -> suspect : entrée probable d'une zone (sans radio OU mortelle) à sa dernière position,
        dans son sens de marche. Pénalisée comme une entrée sans radio (world.suspect_gates, tasks.build) : on attend
        de voir. Il reparle -> zone sans radio (ses propres points d'entrée / sortie prennent le relais), suspect levé.
        Son épave reste vue immobile sur sa lancée -> zone mortelle (_detect_kills), suspect levé."""
        p = self.p
        fresh = set()
        sg = set(getattr(self.world, "suspect_gates", ()))
        real_gates = [g for g in self.world.nocom_gates() if g not in sg]   # près d'une entrée sans radio connue :
                                                                            # se taire est attendu, pas suspect
        for a in self.world.others():
            age = t - a.t
            if age < p.lease:
                fresh.add(a.origin)
                self._suspects.pop(a.origin, None)
                continue
            v = np.asarray(a.vel, float)
            sp = float(np.linalg.norm(v))
            near_gate = any(math.hypot(g[0] - a.pos[0], g[1] - a.pos[1]) < 150.0 for g in real_gates)
            if (f.comm_ok and a.origin in self._fresh and a.origin not in self._kills and sp > 0.3 and not near_gate
                    and math.dist(a.pos, pose.pos) < 200.0):          # portée radio 250 : il n'en sort pas en 10 pas
                self._suspects[a.origin] = (round(float(a.pos[0]), 1), round(float(a.pos[1]), 1),
                                            round(float(v[0] / sp), 2), round(float(v[1] / sp), 2), t)
        self._fresh = fresh
        dead = set(self._kills) | {z[0] for a in self.world.others() for z in a.kills}
        merged = {}                                    # les miens + ceux diffusés, non résolus
        self._all_sus = list(self._suspects.items()) + [(z[0], z[1:]) for a in self.world.others() for z in a.suspects]
        for o, s in self._all_sus:
            ag = self.world.agents.get(o)
            if o in dead or t - s[4] > 600 or (ag is not None and t - ag.t < p.lease) or o == self.me:
                if o in self._suspects:
                    self._suspects.pop(o)
                continue
            merged[o] = s[:4]
        self.world.suspects = merged
        verify = {o: merged[o] for o in merged         # à vérifier : silence plus long qu'un demi-tour
                  if t - min(s[4] for oo, s in self._all_sus if oo == o) >= p.verify_delay}
        if p.alloc_mode == "tasks" and set(verify) != set(getattr(self.world, "verify", {})):
            self._plan_reason = "suspect"              # tâche de vérification apparue / résolue : je réévalue
        self.world.verify = verify
        self.world.suspect_gates = sorted(merged.values())

    @staticmethod
    def _still(e) -> bool:
        """Piste immobile : moyenne des 10 dernières positions = moyenne des 10 premières, à 10 px près. Le bruit de la
        piste (direction sémantique arrondie à ~10° : +-12 px à 150 px) est centré ; un porteur lent qui louvoie
        (1-1,5 px/pas) dérive, lui, de ~50 px en 40 pas."""
        return len(e[3]) == 10 and float(np.linalg.norm(np.mean(e[4], axis=0) - e[2])) < 10.0

    def _detect_kills(self, t, pose, f) -> None:
        """Zone mortelle : une ÉPAVE. Le drone tué se tait, glisse sur sa lancée (jusqu'à ~100 px) puis reste sur place,
        VISIBLE au sémantique. Règle (moi avec la radio, sinon je ne sais pas qui parle) : une piste du tracker que
        personne n'annonce (pas un drone qui parle, arrêté là) et qui reste IMMOBILE (< 20 px de sa première position)
        kill_confirm pas (trous de détection tolérés 10 pas) = une épave, même sans suspect préalable (un explorateur
        seul meurt sans témoin : le suivant voit son épave). Rattachée au drone tu dont la dernière marche y mène
        (segment de 120 px). Les suspects (_watch_silences) envoient UN vérificateur la voir (tâche "v").
        Zone bloquée : disque couvrant son dernier point annoncé et l'épave. Diffusée (état publié : kills)."""
        p = self.p
        self._unclaimed = []
        if f.comm_ok:
            claimed = [a.pos for a in self.world.others() if t - a.t < p.lease]   # drones vus mais qui parlent
            vis = [tr for tr in self.tracker.visible(t) if all(math.dist(tr.pos, q) > 50.0 for q in claimed)]
            # il faut qu'il MANQUE quelqu'un : un drone muet qui a pu aller là depuis son dernier état (sinon ce sont
            # des détections multiples d'un drone qui parle, ex. à la base)
            silent = [a for a in self.world.others() if t - a.t >= p.lease and a.origin not in self._kills]
            vis = [tr for tr in vis if any(math.dist(a.pos, tr.pos) < 4.0 * (t - a.t) + 30.0 for a in silent)]
            done = list(self._kills.values()) + [z[1:] for a in self.world.others() for z in a.kills]
            vis = [tr for tr in vis if all(math.dist(tr.pos, z[:2]) > z[2] for z in done)]   # épave déjà connue
            self._wreck = [e for e in self._wreck if all(math.dist(e[2], z[:2]) > z[2] for z in done)]
            # zone sans radio connue (devant une entrée, ou juste derrière) : un drone vivant s'y tait aussi -> pas
            # d'épave cherchée là (une zone mortelle DANS une zone sans radio connue n'est pas détectée)
            sg = set(getattr(self.world, "suspect_gates", ()))
            gates = [g for g in self.world.nocom_gates() if g not in sg]
            vis = [tr for tr in vis if not any(
                -80.0 < (tr.pos[0] - g[0]) * g[2] + (tr.pos[1] - g[1]) * g[3] < p.nocom_range
                and abs((tr.pos[0] - g[0]) * g[3] - (tr.pos[1] - g[1]) * g[2]) < p.nocom_range for g in gates)]
            for tr in vis:
                e = next((e for e in self._wreck if math.dist(tr.pos, e[2]) < 30.0), None)
                if e is None:   # [début, dernière vue, position (moyenne des 10 premières), 10 premières, 10 dernières]
                    self._wreck.append([t, t, tr.pos.copy(), [tr.pos.copy()], deque([tr.pos.copy()], maxlen=10)])
                else:
                    e[1] = t
                    if len(e[3]) < 10:
                        e[3].append(tr.pos.copy())
                        e[2] = np.mean(e[3], axis=0)
                    e[4].append(tr.pos.copy())
            # oubli : 10 pas sans la voir, sauf épave possible déjà observée 10 pas (gardée 300 pas : sa prudence aussi)
            self._wreck = [e for e in self._wreck
                           if t - e[1] <= 10 or (e[1] - e[0] >= 20 and self._still(e) and t - e[1] <= 300)]
            # drones vus, que personne n'annonce, alors qu'il manque quelqu'un : peut-être une épave -> on s'en approche
            # lentement (_control), avant même de savoir s'il est immobile (à 4 px/pas, on arrivait avant la preuve)
            self._unclaimed = [e[2] for e in self._wreck if t - e[1] <= 5]
            # je la vois et elle n'est pas confirmée : je m'arrête pour la regarder (sinon le détour me la faisait perdre
            # de vue avant la confirmation, et la zone n'était jamais diffusée)
            if any(e[1] >= t - 5 and t - e[0] >= 20 and self._still(e) for e in self._wreck):
                self._watch_until = t + 6
            for e in [e for e in self._wreck if e[1] == t and e[1] - e[0] >= p.kill_confirm and self._still(e)]:
                best, bd = None, 30.0
                for a in silent:                                # qui ? distance au segment [pos, pos + 120 u]
                    p0, v = np.asarray(a.pos, float), np.asarray(a.vel, float)
                    sp = float(np.linalg.norm(v))
                    u = v / sp if sp > 0.3 else np.zeros(2)
                    s_ = float(np.clip((e[2] - p0) @ u, 0.0, 120.0))
                    dd = float(np.linalg.norm(e[2] - (p0 + s_ * u)))
                    if dd < bd:
                        best, bd = a, dd
                if best is None:                                # sa marche n'y mène pas (seul, hors réseau avant de
                    reach = [a for a in silent                  # mourir) : un drone tu qui a pu y aller depuis
                             if math.dist(a.pos, e[2]) < 4.0 * (t - a.t) + 30.0]
                    best = min(reach, key=lambda a: math.dist(a.pos, e[2]), default=None)
                c, r = e[2], p.kill_radius                      # zone : goutte d'eau depuis l'épave (kill_mask)
                key = best.origin if best is not None else -1 - (int(e[2][0] // 50) % 1000) * 1000 - int(e[2][1] // 50) % 1000
                self._kills[key] = (round(float(c[0]), 1), round(float(c[1]), 1), round(r, 1))
                self._wreck.remove(e)
        known = dict(self._kills)
        for a in self.world.others():                          # zones annoncées par les autres
            for z in a.kills:
                known.setdefault(z[0], tuple(z[1:]))
        # suspect non résolu : interdit provisoirement devant son dernier point (au plus UN mort par zone mortelle ; le
        # poste d'observation de la vérification, verify_back en retrait, reste dehors). Il reparle : levé.
        prov = [(round(x + 50.0 * ux, 1), round(y + 50.0 * uy, 1), 55.0)
                for o, (x, y, ux, uy) in getattr(self.world, "suspects", {}).items() if o not in known]
        # épave possible vue depuis 10 pas (pas encore confirmée) : prudence immédiate, je n'y vais pas (le témoin qui
        # s'approche mourait avant la confirmation)
        prov += [(round(float(e[2][0]), 1), round(float(e[2][1]), 1), p.kill_radius) for e in self._wreck
                 if e[1] - e[0] >= 20 and self._still(e)]
        conf = list(known.values())                    # épaves possibles diffusées par les autres : même prudence
        prov += [(x, y, p.kill_radius) for a in self.world.others() for x, y, tl in a.wrecks
                 if t - tl < 300 and all(math.hypot(x - c[0], y - c[1]) > 60.0 for c in conf)]
        discs = sorted(set(known.values()) | set(prov))
        if discs != getattr(self.world, "blocked_discs", None) or (discs and t % 25 == 0):
            # endroits sûrs : là où un drone était VIVANT (positions annoncées, traces, la mienne) ; la zone s'y arrête
            safe = [pose.pos] + [(x, y) for _, x, y in self._trail]
            for a in self.world.others():
                if a.origin not in known:
                    safe.append(a.pos)
                safe += [(x, y) for _, x, y in a.trail]
            # confirmée : tracée précisément (goutte d'eau, murs, endroits sûrs) ; provisoire : grand cercle prudent
            conf_m = kill_mask(self.world.map, sorted(set(known.values())), safe)
            prov_m = disc_mask(self.world.map, sorted(set(prov) - set(known.values())))
            self.world.kill_mask_conf = conf_m
            self.world.kill_mask = prov_m if conf_m is None else (conf_m if prov_m is None else conf_m | prov_m)
        self.world.blocked_discs = discs

    def _anonymous_yield(self, t, pose):
        """Drone suivi par les capteurs (tracker) SANS état annoncé à moins de 60 px : la radio manque (lui ou moi).
        Règle symétrique sans identité : s'il est devant moi et se rapproche, chacun serre à droite. Avec la radio,
        tous les voisins annoncent leur état : rien ne change par rapport à l'évitement par messages."""
        mine_dir = self._my_dir(pose)
        if mine_dir is None:
            return None
        me, vme = pose.pos, np.asarray(pose.vel, float)
        fresh = [np.array(a.pos) for a in self.world.others() if t - a.t <= 3]
        best, bd = None, (self.p.anon_yield_radius or self.p.yield_radius)
        for tr in self.tracker.visible(t):
            if any(float(np.linalg.norm(tr.pos - q)) < 60.0 for q in fresh):
                continue                                       # connu par message : règle de priorité
            rel = tr.pos - me
            d = float(np.linalg.norm(rel))
            if d >= bd or d < 1e-6:
                continue
            closing = -float((rel / d) @ (tr.vel - vme))       # > 0 : la distance diminue
            if float(rel @ mine_dir) < 0.5 * d or closing < self.p.anon_closing:
                continue
            best, bd = ("right", mine_dir), d
        return best

    def _my_dir(self, pose) -> Optional[np.ndarray]:
        if self.route is None or len(self.route.pts) < 2:
            return None
        proj, seg, _ = self.follower._project(pose.pos)
        c = self.follower._carrot(proj, seg, self.p.lookahead) - pose.pos
        n = float(np.linalg.norm(c))
        return c / n if n > 1e-6 else None

    def _yield_dir(self, t, pose, f) -> Optional[np.ndarray]:
        """Direction d'évitement si un drone plus prioritaire arrive sur moi (sa route annoncée passe près de moi).
        Priorité : porteur > receveur > va-chercher > explorateur/suiveur > relais/réserve, puis plus petit identifiant."""
        p = self.p
        mine = 5 if f.carrying else self._prio(self.mission.kind)
        me = pose.pos
        best, bd = None, p.yield_radius
        for a in self.world.others():
            if t - a.t > 3:
                continue
            ap = np.array(a.pos)
            d = float(np.linalg.norm(ap - me))
            if d >= bd:
                continue
            pa = self._prio(a.mission.kind)
            if pa < mine or (pa == mine and a.origin > self.me):
                continue
            if self.mission.kind in (MissionKind.FOLLOW, MissionKind.RECEIVE) and a.origin == self.mission.peer:
                continue                                       # on ne fuit pas celui qu'on rejoint
            if a.mission.kind == MissionKind.RECEIVE and a.mission.peer == self.me:
                continue                                       # ni celui qui vient prendre notre blessé
            pts = [ap] + [np.array((w.x, w.y)) for w in a.route if w.eta >= t]
            if len(pts) < 2:
                continue                                       # il ne va nulle part
            q, dq = _closest_on_polyline(np.array(pts), me)
            if dq >= p.yield_path_dist:
                continue
            their = pts[1] - pts[0]
            their = their / max(float(np.linalg.norm(their)), 1e-6)
            mine_dir = self._my_dir(pose)
            if mine_dir is not None and float(mine_dir @ their) > 0.3:
                # même sens : pas d'esquive. S'il est devant moi, j'attends derrière (file d'attente).
                if float((ap - me) @ mine_dir) > 0 and d < 60.0:
                    best, bd = ("wait", None), d
                continue
            best, bd = (q, ap), d
        if best is None:
            best = self._anonymous_yield(t, pose)              # drones VUS sans message (zone sans communication)
        if best is None:
            return None
        q, ap = best
        if isinstance(q, str):
            if q == "right":                                   # serrer à droite (repère monde, y vers le haut)
                u = ap
                v = np.array((u[1], -u[0])) + 0.3 * u
                return v / max(float(np.linalg.norm(v)), 1e-6)
            return np.zeros(2)                                 # attendre : vitesse nulle
        perp, away = me - q, me - ap
        v = away / max(np.linalg.norm(away), 1e-6) * 0.6
        if np.linalg.norm(perp) > 3.0:
            v = v + perp / np.linalg.norm(perp)
        n = float(np.linalg.norm(v))
        return v / n if n > 1e-6 else None

    def _resolve_conflicts(self, t, pose) -> None:
        """Étape de consensus : ma tâche exclusive (blessé, dépose, meneur suivi ; zone en mode "tasks") est tenue mieux
        par un autre selon LA règle de tasks.py (coût de chemin jusqu'à cette tâche, puis identifiant ; bail `lease`).
        Mode "tasks" : je prends la suivante de ma liste, sans recalcul. Mode plan : je laisse la tâche et replanifie
        (bannissement court pour que le plan ne me la redonne pas aussitôt)."""
        m = self.mission
        tid = self._task if self.p.alloc_mode == "tasks" else self._my_task()
        if not tid or (self.p.alloc_mode != "tasks" and m.kind == MissionKind.EXPLORE):
            return                                   # mode plan : les voies restent gérées par _refresh_explore
        holder = tasks_mod.claims(self.world.others(), self.me, t, self.p.lease).get(tid)
        if tasks_mod.mine(tid, self._bid(pose), self.me, holder, True, self.p.claim_margin):
            return
        if self.p.alloc_mode == "tasks":
            # battu : on attend le contrôle suivant (3 pas) que les annonces des autres arrivent, puis on prend la
            # suivante LIBRE de la liste (sinon cascade : la suivante est prise par un autre pas encore vu)
            if self._lost_t is None:
                self._lost_t = t
                return
            self._lost_t = None
            self._tasks_assign(t, pose, recompute=False)
            return
        if m.kind == MissionKind.FOLLOW:
            self._no_follow[m.peer] = t + 60
        else:
            self.planner.ban(np.array(m.target), t + 60)
        self._grasp = 0
        self.mission = Mission(MissionKind.IDLE)
        self._plan_reason = "conflict"

    def _refresh_explore(self, t, pose, f) -> None:
        """Meneur : vise en continu le bord ouvert le plus proche de lui plutôt qu'un point fixe. Au fil de
        l'avancée, la frontière recule et la cible avec elle : on suit l'ouvert. En profondeur : bonus pour finir la
        pièce où l'on est et pour rester sur sa voie ; les bords visés par un autre meneur sont évités."""
        self._last_explore = t
        p, w = self.p, self.world
        if self._take_nearby_wounded(t, pose):
            return
        grid = PlanGrid(w, p, pose.pos, extra_cost=self._agent_cost(t, pose))
        grid.solve()
        fr = grid.frontiers(p.frontier_min_cells)
        if not fr:
            self._plan_reason = "stuck"                       # plus rien d'ouvert d'ici : nouvelle allocation
            return
        topo = self.team._topo
        my_reg = topo.region_at(pose.pos, search=3) if topo is not None else -1
        others = [np.array(a.mission.target) for a in w.others() if t - a.t < 60
                  and a.mission.kind == MissionKind.EXPLORE and a.mission.target is not None]
        lane = np.array(self.mission.target) if self.mission.target is not None else None
        best, bc = None, float("inf")
        cur, cc = None, float("inf")                          # meilleure frontière de ma voie actuelle
        cur_claim = best_claim = False
        n_lane = 0                                            # frontières encore dans ma voie (diagnostic)
        for fx in fr:
            cxy = grid.m.cell_to_world(np.array([fx.cell[0]]), np.array([fx.cell[1]]))[0]
            if self.planner._banned(cxy, t):
                continue
            c = fx.cost - p.frontier_size_gain * fx.size
            if topo is not None and my_reg >= 0 and topo.region_of_cell(fx.cell) == my_reg:
                c -= p.lane_region_bonus
            if lane is not None and np.linalg.norm(cxy - lane) < p.lane_sticky_radius:
                c -= p.lane_sticky_bonus
            claimed = any(np.linalg.norm(cxy - q) < p.frontier_spacing for q in others)
            if claimed:
                c += p.claim_penalty
            if lane is not None and np.linalg.norm(cxy - lane) < p.lane_sticky_radius:
                n_lane += 1
                if c < cc:
                    cur, cc, cur_claim = cxy, c, claimed
            if c < bc:
                best, bc, best_claim = cxy, c, claimed
        if best is None:
            return
        # La carte est fusionnée par gossip avec quelques pas de retard. Sans hystérésis ici, deux frontières presque
        # équivalentes font repartir le meneur alternativement dans les deux directions. On garde la frontière ACTUELLE
        # de sa voie (pas l'ancien point visé : arrivé dessus, il s'y arrêterait) ; marge relative valable aussi pour des
        # coûts négatifs (bonus de voie et de taille).
        if cur is not None and bc > cc - (1.0 - p.switch_gain) * abs(cc):
            best = cur
        # diagnostic : pourquoi la cible change (lu par perf/trace_replans.py ; aucun effet sur le comportement)
        self._dbg_explore = dict(n_fr=len(fr), n_lane=n_lane, cur_claim=cur_claim, best_claim=best_claim,
                                 kept=best is cur and cur is not None)
        # on quitte une pièce finie qui contient encore un blessé : on le dépose d'abord devant la porte
        drop = self.team.drop_task(t, pose.pos, leaving_to=best)
        if drop is not None and not self.planner._banned(np.array(drop.target), t):
            self.mission = drop
            self._take_full = False
            self._plan_reason = "stuck"                       # route vers le blessé au pas suivant (cf. _replan)
            return
        r = grid.route_to(best, t, self._speed(f.carrying))
        if r is None:
            return
        self.mission = replace(self.mission, target=(float(best[0]), float(best[1])))
        self._lane = self.mission.target
        self.route = r
        self.follower.set_route(r)

    def _mark_near(self, xy) -> None:
        """world.near : cellules passées à moins de check_near d'un drone (moi, ou un drone de mon réseau d'après sa
        position annoncée). Un amas suspect ainsi couvert est réglé (cf. PlanGrid.frontiers)."""
        m = self.world.map
        if self.world.near is None:
            self.world.near = np.zeros((m.W, m.H), bool)
            k = int(self.p.check_near // m.res)
            g = np.arange(-k, k + 1)
            gx, gy = np.meshgrid(g, g, indexing="ij")
            self._disc = (gx * gx + gy * gy) * m.res ** 2 <= self.p.check_near ** 2
        k = self._disc.shape[0] // 2
        ix, iy = m.world_to_cell(np.asarray(xy, float))
        cx, cy = int(ix[0]), int(iy[0])
        x0, x1, y0, y1 = max(cx - k, 0), min(cx + k + 1, m.W), max(cy - k, 0), min(cy + k + 1, m.H)
        self.world.near[x0:x1, y0:y1] |= self._disc[x0 - cx + k:x1 - cx + k, y0 - cy + k:y1 - cy + k]

    def _take_nearby_wounded(self, t, pose) -> bool:
        """Meneur à moins de explore_take_dist d'un blessé libre : il le prend lui-même et le ramène au centre. Sinon
        il explorait l'ombre lidar du blessé en s'y collant, et gênait le drone envoyé le chercher. Mission DROP (tâche
        en cours, hors allocation d'équipe, cf. teamplan._BUSY) convertie en sauvetage complet à la saisie ; son
        suiveur, voyant que son meneur n'explore plus, replanifie et reprend la voie."""
        p, me = self.p, pose.pos
        best, bd = None, p.explore_take_dist
        for o in self.world.objects_view(ObjKind.WOUNDED):
            if o.state != ObjState.SEEN:
                continue
            op = np.array(o.pos)
            d = float(np.linalg.norm(op - me))
            if d >= bd or self.planner._banned(op, t):
                continue
            if any(t - a.t < 30 and a.mission.target is not None
                   and a.mission.kind in (MissionKind.GOTO_WOUNDED, MissionKind.DROP, MissionKind.CARRY)
                   and np.linalg.norm(np.array(a.mission.target) - op) < 40.0
                   and (a.mission.kind != MissionKind.GOTO_WOUNDED or np.linalg.norm(np.array(a.pos) - op) < d)
                   for a in self.world.others()):
                continue                                      # quelqu'un s'en charge déjà (ou est plus près)
            best, bd = op, d
        if best is None:
            return False
        xy = (float(best[0]), float(best[1]))
        self.mission = Mission(MissionKind.DROP, xy, t, -1, xy)
        self.mission_src = "take"
        self._take_full = True
        self._plan_reason = "stuck"                           # route vers le blessé au pas suivant (cf. _replan)
        return True

    def _refresh_follow(self, t, pose, f) -> None:
        """Suiveur : la route vers le meneur est recalculée souvent, sans refaire l'allocation d'équipe."""
        self._last_follow = t
        w = self.world
        grid = PlanGrid(w, self.p, pose.pos, extra_cost=self._agent_cost(t, pose))
        grid.solve()
        r = self._route_for(grid, self.mission, t, pose, f.carrying)
        if r is None:
            self._plan_reason = "stuck"                       # meneur perdu ou injoignable : nouvelle allocation
            return
        self.route = r
        self.follower.set_route(r)

    # ------------------------------------------------------------------ contrôle
    def _control(self, t, pose, f, seen) -> Command:
        p = self.p
        self.ctl_mode = "route"                     # manœuvre en cours (boîte noire, journal des chocs)
        v_est = pose.vel
        override_dir, override_speed = None, 0.0
        hold = False
        repulse = True
        spin = False
        lidar = f.lidar

        if self._pending_drop is not None:
            key, deadline, t_drop = self._pending_drop
            if any(st == ObjState.SEEN and d < 70.0 for _, d, st in seen["wounded"]) and t > t_drop + 2:
                self.world.set_state(key, ObjState.SEEN, t)           # toujours là : non sauvé
                self._pending_drop = None
            elif t >= deadline:                                       # disparu : sauvé (déjà marqué au lâcher)
                self._pending_drop = None

        if self.mission.kind in (MissionKind.GOTO_WOUNDED, MissionKind.DROP) and not f.carrying and self.mission.target is not None:
            tgt = np.array(self.mission.target)
            vis = [(pos, d) for pos, d, st in seen["wounded"] if st == ObjState.SEEN and np.linalg.norm(pos - tgt) < 60.0]
            if vis:
                self._sighting_t = t
                pos, d = min(vis, key=lambda x: x[1])
                if d < 90.0:                                       # approche finale à vue, jusqu'au contact
                    override_dir, override_speed, lidar = self._approach(pose, pos, d, f)
                    self._wounded_bearing = math.atan2(override_dir[1], override_dir[0]) - pose.theta
                    if d < p.grasp_close_dist:
                        self._grasp, self._grasp_since = 1, t
            elif t % 5 == 0 and not self._wounded_near(tgt, 50.0):
                self._plan_reason = "stuck"                    # cible retirée (ou blessé mobile parti) : réaffectation
            else:
                close = np.linalg.norm(tgt - pose.pos) < 35.0
                if close or (self.route is not None and self.follower.remaining(pose.pos) < 25.0):
                    if self._arrived_t is None:
                        self._arrived_t = t
                    elif t - self._arrived_t > 25 and t - self._sighting_t > 25:
                        if close:                              # sur place et rien en vue : il n'est plus là
                            self._forget_wounded_near(tgt, 50.0, t, seen)
                        # sinon fin de route loin de la cible (injoignable) : on y renonce, sans l'effacer
                        self.planner.ban(tgt, t + (600 if close else 300))
                        self._arrived_t = None
                        self._plan_reason = "stuck"
            if self._grasp and not f.carrying and t - self._grasp_since > 40:
                self._grasp = 0                                    # saisie ratée : on réessaie

        if self.mission.kind == MissionKind.RECEIVE and not f.carrying:
            g = self.world.agents.get(self.mission.peer)
            if g is not None:                                  # blessé porté par le donneur, vu près de lui
                gp = np.array(g.pos)
                vis = [(pos, d) for pos, d, st in seen["wounded"] if st == ObjState.CARRIED
                       and np.linalg.norm(pos - gp) < 60.0]
                if vis:
                    pos, d = min(vis, key=lambda x: x[1])
                    if d < 90.0:
                        override_dir, override_speed, lidar = self._approach(pose, pos, d, f)
                        if d < p.grasp_close_dist:
                            self._grasp, self._grasp_since = 1, t
                elif np.linalg.norm(gp - pose.pos) < 80.0:
                    # blessé caché derrière le porteur (la vue sémantique s'arrête au premier drone) : on tourne
                    # autour du porteur à ~50 px jusqu'à le voir
                    rel = pose.pos - gp
                    a = math.atan2(rel[1], rel[0]) + math.radians(50.0)
                    goal = gp + 50.0 * np.array((math.cos(a), math.sin(a)))
                    to = goal - pose.pos
                    override_dir = to / max(float(np.linalg.norm(to)), 1e-6)
                    override_speed = 1.0
            if self._grasp and t - self._grasp_since > 40:
                self._grasp = 0

        if f.carrying and self._handoff is not None:           # le receveur arrive : on l'attend sur place
            g = self.world.agents.get(self._handoff["peer"])
            if g is not None and np.linalg.norm(np.array(g.pos) - pose.pos) < 90.0:
                hold = True

        if f.carrying and self.mission.kind == MissionKind.DROP and self.mission.dest is not None:
            # dépose devant la porte : on lâche au point prévu, la piste reste « à prendre » (cf. step)
            self._grasp = 1
            if np.linalg.norm(np.array(self.mission.dest) - pose.pos) < 25.0:
                self._grasp = 0
                self._drop_release = True
        elif f.carrying:
            # Le blessé est sauvé quand IL TOUCHE le centre de secours : on garde la pince fermée et on fonce
            # dessus à vue. Le lidar voit le centre comme un mur : sans ça, marge et répulsion nous arrêtent avant.
            self._grasp = 1
            near = [(pos, d) for pos, d in seen["rescue"] if d < p.rescue_approach_dist]
            if near:
                pos, d = min(near, key=lambda x: x[1])
                to = pos - pose.pos
                override_dir = to / max(float(np.linalg.norm(to)), 1e-6)
                override_speed = p.rescue_approach_speed
                repulse = False
                # Le blessé est tourné VERS le centre (cap réglé plus bas) : c'est lui qui touche en premier.
                # Secours : si on est collé depuis longtemps sans sauvetage, on tourne sur place (le pivot fait
                # orbiter le blessé, qui balaie le centre).
                if d < p.rescue_spin_dist:
                    self._rc_close_since = t if self._rc_close_since is None else self._rc_close_since
                    spin = t - self._rc_close_since > p.rescue_spin_after
                else:
                    self._rc_close_since = None

        # meneur d'un binôme : il attend son suiveur s'il le distance (la radio doit passer entre eux)
        if self.mission.kind == MissionKind.EXPLORE and not f.carrying:
            fol = [a for a in self.world.others() if a.mission.kind == MissionKind.FOLLOW
                   and a.mission.peer == self.me and t - a.t < 30]
            if fol and min(np.linalg.norm(np.array(a.pos) - pose.pos) for a in fol) > p.pair_max:
                hold = True

        # ---- blocage : on devrait avancer mais on n'a presque pas bougé depuis 60 pas -> manœuvre de dégagement
        if t % 10 == 0:
            self._hist.append((t, pose.pos.copy()))
        expect_move = (not hold and not spin and self.route is not None
                       and (override_dir is not None or self.follower.remaining(pose.pos) > 25.0))
        self._narrow_wait = False
        ydir = None
        if t >= self._recover_until and p.narrow_yield:
            ydir = self._narrow_yield(t, pose, f)  # règle de passage d'abord : dans un passage, pas d'esquive latérale
        if ydir is None and t >= self._recover_until:
            ydir = self._yield_dir(t, pose, f)
        if ydir is not None and not ydir.any():      # même sens, il est juste devant : on attend (pas trop longtemps)
            if self._wait_since is None:
                self._wait_since = t
            max_wait = p.narrow_max_wait if self._narrow_wait else p.queue_max_wait   # passage : il doit le traverser
            if t - self._wait_since > max_wait or t < self._no_wait_until:
                if t - self._wait_since > max_wait:
                    self._no_wait_until, self._wait_since = t + 60, None   # il est bloqué devant : on n'attend plus
                ydir = None
        else:
            self._wait_since = None
        if ydir is not None and not ydir.any():
            self.ctl_mode = "attente-passage" if self._narrow_wait else "file"
            hold = True
            override_dir, spin = None, False
            expect_move = False
            self._hist.clear()
            ydir = None
        if ydir is not None:                        # un drone plus prioritaire arrive : on lui laisse le passage
            self.ctl_mode = "esquive"
            override_dir, override_speed, repulse, lidar = ydir, p.yield_speed, True, f.lidar
            expect_move = False
            self._hist.clear()
        if t < self._recover_until:
            self.ctl_mode = "dégagement"
            override_dir, override_speed, repulse = self._recover_dir, 1.0, True
        elif self._recover_until >= 0:              # fin de manœuvre : on replanifie depuis la nouvelle position
            self._recover_until = -1
            self._plan_reason = "stuck"
        elif expect_move and len(self._hist) == self._hist.maxlen \
                and np.linalg.norm(self._hist[-1][1] - self._hist[0][1]) < 10.0:
            self._start_recovery(t, pose, f)
            if self.mission.target is not None and self.mission.kind == MissionKind.EXPLORE:
                self.planner.ban(self.mission.target, t + 400)
            override_dir, override_speed = self._recover_dir, 1.0

        if t < self._watch_until and not f.carrying:   # épave possible en vue : je m'arrête pour la confirmer
            hold, override_dir = True, None
            self._hist.clear()
        if self._probe is not None and self._probe[0] == "out":   # zone sans radio nouvelle : je ressors l'annoncer
            goal = self._probe[1] - 30.0 * self._probe[2]
            to = goal - pose.pos
            override_dir, override_speed, repulse = to / max(float(np.linalg.norm(to)), 1e-6), 1.0, True
            hold = False
            self._hist.clear()
        recovering = t < self._recover_until
        if f.carrying and recovering and self._recover_theta is not None:
            # en tournant, le pivot fait orbiter le blessé : il se décroche. Rotation BORNÉE (une rotation libre
            # pendant toute la manœuvre faisait un tour complet)
            self.theta_ref = self._recover_theta
        elif f.carrying and not spin:
            # cap du porteur : blessé DERRIÈRE nous dans le sens de la marche (il suit la trajectoire au lieu
            # d'accrocher les murs dans les virages), DEVANT nous à l'approche du centre de secours
            if override_dir is not None and not repulse:
                self.theta_ref = _wrap_angle(math.atan2(override_dir[1], override_dir[0]) - self._carry_bearing)
            else:
                u = override_dir if override_dir is not None else self._my_dir(pose)
                if override_dir is None and self.route is not None and self.follower.remaining(pose.pos) < 30.0:
                    u = None                        # fin de route : la direction de la carotte n'est que du bruit
                if u is not None:
                    want = _wrap_angle(math.atan2(-u[1], -u[0]) - self._carry_bearing)
                    if abs(_wrap_angle(want - self.theta_ref)) > math.radians(p.carry_heading_tol):
                        self.theta_ref = want

        # prudence réactive (sans le planificateur) : zone mortelle probable devant moi -> je ralentis ; tout près -> je
        # recule. Mon élan suffisait à m'y faire entrer avant que la nouvelle route ne s'applique
        speed = self._speed(f.carrying)
        u = pose.vel / float(np.linalg.norm(pose.vel)) if float(np.linalg.norm(pose.vel)) > 0.5 else self._my_dir(pose)
        if u is not None:                           # épave possible devant moi : vitesse selon la distance
            for q in self._unclaimed:
                rel = np.asarray(q) - pose.pos
                d = float(np.linalg.norm(rel))
                if d < 150.0 and float(rel @ u) > 0.5 * d:
                    speed = min(speed, self._speed(f.carrying) * max(0.15, min(1.0, (d - 70.0) / 80.0)))
        km = getattr(self.world, "kill_mask", None)
        if km is not None:
            u = pose.vel / float(np.linalg.norm(pose.vel)) if float(np.linalg.norm(pose.vel)) > 0.5 else self._my_dir(pose)
            if u is not None:
                ix, iy = self.world.map.world_to_cell(pose.pos + np.outer((20.0, 40.0, 60.0), u))
                ahead = km[np.clip(ix, 0, km.shape[0] - 1), np.clip(iy, 0, km.shape[1] - 1)]
                if ahead[0]:
                    override_dir, override_speed, repulse, hold = -u, 0.6, True, False
                elif any(ahead):
                    speed *= 0.4
        end_stop = self.mission.kind in (MissionKind.EXPLORE, MissionKind.CARRY, MissionKind.GOTO_WOUNDED, MissionKind.DROP,
                                         MissionKind.RETURN, MissionKind.IDLE, MissionKind.RELAY, MissionKind.FOLLOW)
        cmd = self.follower.command(pose, v_est, lidar, f.angles, self.theta_ref, speed,
                                    grasp=self._grasp, hold=hold or self.route is None,
                                    override_dir=override_dir, override_speed=override_speed, end_stop=end_stop,
                                    repulse=repulse,
                                    accel=p.accel_per_cmd_carry if f.carrying else p.accel_per_cmd)
        if spin:
            cmd = Command(cmd.forward, cmd.lateral, 1.0, cmd.grasper)
            self.theta_ref = pose.theta            # on garde le cap atteint une fois la manœuvre faite
        return cmd

    def _approach(self, pose, pos, d, f):
        """Approche finale d'un blessé : droit dessus, vitesse limitée par le freinage mais jamais nulle (le heurter
        ne coûte rien), rayons lidar vers lui ignorés (sinon la répulsion et le freinage nous en tiennent à l'écart)."""
        p = self.p
        to = pos - pose.pos
        dirv = to / max(float(np.linalg.norm(to)), 1e-6)
        a_b = 0.5 * p.brake_frac * p.accel_per_cmd
        speed = min(p.v_cruise, max(p.approach_min_speed, math.sqrt(2 * a_b * max(d - 15.0, 0.0))))
        lidar = f.lidar
        if lidar is not None:
            rel = np.asarray(f.angles) + pose.theta - math.atan2(dirv[1], dirv[0])
            rel = (rel + np.pi) % (2 * np.pi) - np.pi
            lidar = np.where(np.abs(rel) < math.radians(p.approach_mask_deg), np.inf, lidar)
        return dirv, speed, lidar

    def _start_recovery(self, t, pose, f) -> None:
        """Recul à l'opposé de l'obstacle le plus proche, dévié de ±40° (alterné à chaque tentative)."""
        self._n_recover += 1
        self._hist.clear()
        self._recover_until = t + self.p.recover_steps
        away = -np.array((math.cos(pose.theta), math.sin(pose.theta)))
        if f.lidar is not None:
            r = np.where(np.isfinite(f.lidar), f.lidar, np.inf)
            i = int(np.argmin(r))
            a = pose.theta + float(f.angles[i])
            away = -np.array((math.cos(a), math.sin(a)))
        dev = math.radians(40.0) * (1 if self._n_recover % 2 else -1)
        c, s_ = math.cos(dev), math.sin(dev)
        self._recover_dir = np.array((c * away[0] - s_ * away[1], s_ * away[0] + c * away[1]))
        turn = math.radians(self.p.recover_carry_turn) * (1 if self._n_recover % 2 else -1)
        self._recover_theta = _wrap_angle(pose.theta + turn) if f.carrying else None


def _truncate(r: Route, back: float, here) -> Route:
    """Raccourcit la route de `back` px depuis sa fin (le suiveur s'arrête derrière le meneur).
    Si elle est plus courte que ça, route réduite au point courant : on attend sur place."""
    P, E = r.pts, r.eta
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    left = back
    i = len(P) - 1
    while i > 0 and seg[i - 1] <= left:
        left -= seg[i - 1]
        i -= 1
    if i == 0:
        p0 = np.asarray(here, float)
        return Route(np.array([p0, p0]), np.array([r.t0, r.t0]), (float(p0[0]), float(p0[1])), r.t0)
    a, b = P[i - 1], P[i]
    end = b + (a - b) * (left / max(seg[i - 1], 1e-9))
    pts = np.vstack([P[:i], end[None, :]])
    eta = np.r_[E[:i], E[i]]
    return Route(pts, eta, (float(end[0]), float(end[1])), r.t0)


def _closest_on_polyline(P: np.ndarray, x: np.ndarray):
    """Point de la polyligne P (N, 2) le plus proche de x, et sa distance."""
    best, bd = P[0], float(np.linalg.norm(P[0] - x))
    for a, b in zip(P[:-1], P[1:]):
        ab = b - a
        L2 = float(ab @ ab)
        s = 0.0 if L2 < 1e-9 else float(np.clip((x - a) @ ab / L2, 0.0, 1.0))
        q = a + s * ab
        d = float(np.linalg.norm(x - q))
        if d < bd:
            best, bd = q, d
    return best, bd


def _wrap_angle(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi
