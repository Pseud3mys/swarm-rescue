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
from .estimator import PoseEKF
from .gridmap import FREE_THR, OCC_THR
from .landmarks import LandmarkTracker
from .missions import MissionPlanner
from . import traffic
from .pathing import PlanGrid, extra_cost_from_agents
from .perception import ScanIntegrator, dynamic_ray_mask, observe_semantic, semantic_coverage
from .scanmatch import ScanMatcher
from .schema import Command, Mission, MissionKind, ObjKind, ObjState, Packet, Route, SensorFrame
from .teamplan import TeamPlanner
from .world import WorldModel
from .monitoring import MissionMonitor
from .tracker import DroneTracker
from .brain_world import WorldMixin
from .brain_tasks import TasksMixin
from .brain_zones import ZonesMixin
from .brain_motion import MotionMixin
from .brain_plan import PlanModeMixin
from .brain_debug import DebugMixin
from .brain_avoid import AvoidMixin
from .brain_drop import DropMixin
from .brain_shift import ShiftMixin
from .geom import _truncate


class Brain(WorldMixin, TasksMixin, ZonesMixin, MotionMixin, AvoidMixin, DropMixin, ShiftMixin, PlanModeMixin, DebugMixin):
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
        self._sighting_t = -10 ** 9
        self._arrived_t: Optional[int] = None
        self._home_set = False
        self._rc_pts, self._slots, self._slots_t, self._slot = {}, [], None, None   # places de dépose
        self._rc_cand = {}
        self._slot_bad, self._slot_n = {}, 0       # place (indice) -> pas du dernier échec ; pas passés près de ma place
        self.tracker = DroneTracker(radius=self.p.robot_radius)   # drones voisins vus (sémantique + lidar), sans radio
        self._prog = None                        # (pas, chemin restant, mission) au dernier progrès (enchères)
        self._t_now = 0
        self._kills: dict = {}                   # origine du drone disparu -> (x, y, r) zone mortelle probable
        self._comm_prev = True                   # radio au pas précédent
        self._ok_hist = deque(maxlen=2)          # (x, y) : mes dernières positions AVEC radio
        self._phist = deque(maxlen=10)           # (x, y) : mes 10 dernières positions (sens de marche)
        self._nocom_in = None                    # passage par où je suis entré dans la zone sans radio où je suis
        self._gates: list = []                   # mes passages de zone sans radio (x, y, ux, uy), aussi dans world.gate_mem
        self._fresh: set = set()                 # voisins entendus (état récent) à mon dernier contrôle
        self._zone_log = deque(maxlen=500)       # décisions de zones (brain_zones._zlog), vidées par record_debug
        self._suspects: dict = {}                # origine -> (x, y, ux, uy, t) : s'est tu d'un coup en marchant
        self._probe = None                       # zone sans radio nouvelle : ["out" | "tell", point d'entrée, u, t0]
        self._watch_until = -1                   # j'observe une épave possible (_detect_kills) : arrêt jusqu'à ce pas
        self._unclaimed: list = []               # positions des drones vus non annoncés (épaves possibles)
        self._wreck: list = []                   # pistes immobiles non annoncées : [début, dernière vue, position]
        self._trail = deque(maxlen=30)           # ma trace récente (t, x, y), publiée (amas suspects réglés pour tous)
        self._near_t: dict = {}                  # origine -> pas du dernier état d'un autre drone marqué dans world.near
        self._task: tuple = ()                   # tâche exclusive tenue (tasks.py), publiée avec son enchère
        self._task_bid = None                    # (coût au choix, chemin restant au choix)
        self._narrow = None                      # (pas, masque des cellules « un drone ») : voie unique
        self._lost_t = None                      # pas où ma tâche a été vue perdue (reprise au contrôle suivant)
        self._task_list = self._task_grid = self._task_rgrid = None
        self._task_cut = False
        self._last_int = None                    # (x, y, cap, t) du dernier scan intégré à la carte
        self._carry_key = None
        self._pending_drop = None      # (clé de piste, échéance, instant de dépose)
        self._n_free_wounded = 0
        self._hist: deque = deque(maxlen=7)            # (t, position) tous les 10 pas : détection d'absence de progrès
        self._recover_until = -1
        self._recover_dir = None
        self._recover_theta = None      # porteur : cap visé pendant le dégagement (rotation bornée)
        self._n_recover = 0
        self._carry_since = 0
        self._base_grid = None          # (pas, PlanGrid depuis le centre de secours) : coût d'opportunité
        self._yv3_pending = None       # cession prévue mais pas encore commencée (place, temps pour l'atteindre)
        self._prio_hist = {}           # drone prioritaire -> ses positions (tous les 10 pas) : avance-t-il ?
        self._pass, self._cross_cap = [], None   # croisements en cours (serrer à droite), ralentissement de côté
        self._keep_cap = None          # vitesse maximale du pas : quelqu'un devant moi sur ma route (brain_avoid)
        self._carry_follow_until = -1   # sans radio, un autre porteur devant : je ralentis jusqu'à ce pas (brain_avoid)
        self._yv3 = None                # évitement v3 : cession en cours {key, path, t_plan, ap, sweep, va, clear} (brain_avoid)
        self._yield_v, self._yield_kind = 1.5, "esquive"   # vitesse et nom de la manœuvre de cession
        self._gp_carry = None           # paramètres de planification du porteur (brain_avoid._grid_params)
        self._home_grid_c = None        # (pas, PlanGrid depuis la zone de retour) : départ de fin de partie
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
        self._last_follow = -10 ** 9
        self._cleared: set = set()      # blessés dont les impacts lidar ont été effacés de ma couche
        self._drop_release = False      # le lâcher en cours est une dépose volontaire devant une porte
        self._take_full = False         # DROP pris par le meneur sur un blessé proche : après la saisie, sauvetage complet
        self._last_explore = -10 ** 9
        self._cover_mask = None         # rayons lidar masqués (corps mobiles) du pas : couverture sémantique
        self._disc = None               # disque de rayon check_near (cf. _mark_near)
        self._lane = None               # dernière cible d'exploration (voie reprise après une dépose devant une porte)
        self._shift = None              # blessé que je déplace hors de mon passage : {t0, target, task} (brain_shift)
        self._shift_ban: list = []      # (position, échéance) : pas de nouvel essai sur ce blessé
        self.n_shifts = 0
        self._dropped = None            # (position, instant) de ma dernière dépose devant une porte, annoncée (mission.dest)
        self.mission_src = "start"
        self._no_follow: dict = {}      # meneur -> pas jusqu'auquel je ne le suis plus (un autre suiveur est mieux placé)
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
        tm = self.tm = {}                            # minutage fin de ce pas (ms par section, boîte noire)
        _lt = [t0]

        def lap(name):
            now = T()
            tm[name] = tm.get(name, 0.0) + 1e3 * (now - _lt[0])
            _lt[0] = now
        self.gossip.ingest(extract_packets(f.inbox), t)
        lap("radio_in")

        # ---- estimation
        self.ekf.predict(f.odom, f.gps is not None, f.compass is not None,
                         (self.last_cmd.forward, self.last_cmd.lateral), self.last_cmd.rotation,
                         accel=p.accel_per_cmd_carry if f.carrying else p.accel_per_cmd, carrying=f.carrying,
                         contact=self._contact(f))
        self.ekf.update_gps(f.gps, f.compass)
        self.ekf.update_compass(f.compass)
        if not self.ekf.initialized:
            return Command()
        lap("ekf")
        # amers : recalage dès qu'un coin connu est revu sans GPS ; avec GPS, entretien + recalage sur les coins convergés
        if f.lidar is not None and t % (2 if f.gps is None else 4) == 0:
            self.landmarks.process(t, f.lidar, f.angles)
        lap("amers")
        pose = self.ekf.pose()
        self.tracker.update(t, pose, f.semantic, f.lidar, f.angles)
        self._drop_observe(pose, f)                  # places de dépose : le centre de secours tel que le voit le capteur
        if not f.carrying:
            self._slot, self._slot_n = None, 0
        lap("suivi_drones")
        if p.kill_detect:                            # à chaque pas : une épave doit être reconnue avant qu'on y arrive
            self._detect_kills(t, pose, f)
        self._nocom_watch(t, pose, f)
        lap("zones")
        if t % 20 == 0:
            self._narrow_mask(t)                     # goulots (keypoints) : passage, debug
        lap("passages")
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
            self._cover_mask = mask                  # rayons sur un corps mobile : la couverture s'arrête devant
            # recalage sur la carte AVANT d'y graver ce scan. Le modèle de mouvement de l'EKF tient le cap à ~0,1°/pas :
            # se recaler sur SA carte (dont l'orientation garde le biais de boussole de son passé) le dégradait (mesuré).
            # Seuls cas utiles : la carte des AUTRES drones (indépendante, tous les sm_pose_period pas : coût), et, sans
            # GPS, ma carte quand le cap est vraiment incertain (en portant : odomètre seul, ~1°/pas)
            gps_mode = f.gps is not None
            use_own = not gps_mode and math.sqrt(max(float(pose.cov[2, 2]), 0.0)) > math.radians(p.sm_own_min_sth)
            lap("perception")
            if p.sm_enabled and (use_own or t % p.sm_pose_period == 0):
                fix = self.matcher.match(t, pose, f.lidar, f.angles, mask, compass_ok=f.compass is not None,
                                         want_pose=t % p.sm_pose_period == 0, use_own=use_own)
                if fix is not None and (self.ekf.update_pose(fix[1], fix[2]) if fix[0] == "pose"
                                        else self.ekf.update_heading(fix[1], fix[2])):
                    pose = self.ekf.pose()
            lap("recalage_carte")
            if self._moved_since_scan(pose, t):
                if self.scan.integrate(pose, f.lidar, f.angles, mask) > 0:
                    self._last_int = (pose.x, pose.y, pose.theta, t)
            lap("carte_lidar")
        if t % 2 == 0:                                # amas suspects réglés par moi et mon réseau (cf. pathing)
            if pose.sigma < p.max_pose_sigma_for_mapping:   # ma couverture : ce que le sémantique a vu (lidar)
                if p.semantic_cover:
                    self._cover(semantic_coverage(w.map, pose, f.lidar, f.angles, self._cover_mask, p.check_near), t)
                else:                                     # disque plein (comportement d avant ca2e965)
                    self._mark_near(pose.pos, t)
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
                        self._mark_near((x, y), tt)
                self._mark_near(a.pos, a.t)
                self._near_t[a.origin] = a.t
        lap("couverture")
        seen = observe_semantic(w, pose, f.semantic, t, p)
        if t % 2 == 1:
            self._check_vanished(t, pose, f, seen)
        if t % 20 == 0:
            self._clear_phantoms()
        lap("semantique")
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
                sh, self._shift = self._shift, None
                if sh is not None:                 # écarté de mon passage : je reprends ma zone ; lui, un autre le ramènera
                    self._lane = sh["target"]
                    self.planner.ban(self._dropped[0], t + self.p.drop_self_ban)
                self.mission = Mission(MissionKind.EXPLORE, self._lane, t, -1, self._dropped[0])
                if self.p.alloc_mode == "tasks":   # tronçon déposé : nouvelle allocation (qui le reprend : enchère,
                    self._plan_reason = "stuck"    # coût d'opportunité compris, cf. _tasks_assign)
                    self._task, self._task_bid = sh["task"] if sh is not None else (), None   # ma part est faite : je ne tiens plus ce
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
        if self.p.leg_drop and f.carrying and self.p.alloc_mode == "tasks" and t % 25 == 0:
            self._leg_drop(t, pose, f)
        if t % 3 == 0 and not f.carrying:
            self._resolve_conflicts(t, pose)
        if t % 5 == self.me % 5:
            self._shift_check(t, pose, f)
        reason = self._replan_reason(t, pose, f, seen)   # (aussi dans la boîte noire)
        if reason:
            self.last_reason = reason
            self._replan(t, pose, f)
        elif self.mission.kind == MissionKind.FOLLOW and t - self._last_follow >= p.follow_replan:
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
        lap("decision")
        cmd = self._control(t, pose, f, seen)
        lap("controle")
        self.last_cmd = cmd
        t4 = T()

        # ---- publication
        w.publish_self(t, pose.pos, pose.vel, f.health, self.mission,
                       self.route.waypoints(pos=pose.pos, t=t) if self.route is not None else (), self.gossip.heard, pose.sigma,
                       self._bid(pose), self._task if self.p.alloc_mode == "tasks" else self._my_task(),
                       tuple(self._trail), tuple((o,) + v for o, v in self._kills.items()), tuple(sorted(w.gate_mem)),
                       tuple((o,) + v for o, v in self._suspects.items()),
                       tuple((round(float(e[2][0]), 1), round(float(e[2][1]), 1), e[1]) for e in self._wreck
                             if e[1] - e[0] >= 20 and self._still(e)),
                       tuple(sorted(w.link_mem)), tuple(sorted(w.kill_safe)))
        self._packet = self.gossip.build_packet(t)
        lap("radio_out")
        self.monitor.observe(self, t)
        for k, a, b in (("est", t0, t1), ("map", t1, t2), ("plan", t2, t3), ("ctl", t3, t4)):
            self.timing[k] += b - a
        if self.bb_on:                              # boîte noire : seulement si perf/record_debug.py --bb (coût 7 %)
            self._bb_row(t, pose, f, cmd, reason, (t1 - t0, t2 - t1, t3 - t2, t4 - t3))
        return cmd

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

    def _agent_cost(self, t, pose, carrying: bool = False, route: bool = True):
        """Surcoût de planification autour des autres drones (route_avoid_radius > 0 : seulement les proches et récents),
        plus, sans blessé, les voies des porteurs (carrier_lanes, brain_avoid).
        route=False : pour CHOISIR une tâche (coût de chemin = enchère). Le surcoût y reste toujours : il écarte un
        explorateur des zones déjà proches d'un autre ; sans lui, deux drones se disputent la même zone et basculent.
        route_agent_cost ne concerne que le tracé de la route."""
        w, p = self.world, self.p
        if route and not p.route_agent_cost:
            extra = None                       # route = guide stable (carte, sens de circulation) ; les autres drones :
                                               # évitement local (brain_avoid). Sinon les routes se poursuivaient.
        elif p.route_avoid_radius > 0.0:
            extra = extra_cost_from_agents(w, t, w.map, (w.map.W, w.map.H), self.me, center=pose.pos,
                                           max_dist=p.route_avoid_radius, max_age=p.lease)
        else:
            extra = extra_cost_from_agents(w, t, w.map, (w.map.W, w.map.H), self.me)
        if route:                              # blessés libres : les contourner (brain_shift), sauf celui que je vais prendre
            tgt = self.mission.target if self.mission.kind in (MissionKind.GOTO_WOUNDED, MissionKind.DROP) else None
            wc = self._wounded_cost(tgt)
            if wc is not None:
                extra = wc if extra is None else extra + wc
        if p.carrier_lanes and not carrying:
            lane = self._lane_cost(t)
            if lane is not None and lane.shape == (w.map.W, w.map.H):
                extra = lane if extra is None else extra + lane
        return extra

    def _set_route(self, t, mission, route, src) -> None:
        self.mission, self.route, self.mission_src = mission, route, src
        self.follower.set_route(route)
        self._arrived_t = None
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
        if t % 5 == 0 and self._park_blocking(t, pose):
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
        G = self.team.grid                               # mode plan : grille d'équipe (depuis la zone de retour)
        if G is None:                                    # mode tasks : elle n'est pas calculée, on fait la nôtre
            G = self._home_grid(t)
        r = G.route_to(pose.pos, t, p.v_cruise) if G is not None else None
        L = r.length if r is not None else 1.5 * float(np.linalg.norm(pose.pos - self._home_xy))
        return t + L / (p.home_speed_frac * p.v_cruise) + p.home_margin >= self.t_limit

    def _home_grid(self, t):
        """Distances depuis la ZONE DE RETOUR (comme la grille d'équipe du mode plan), recalculées tous les 100 pas.
        Pas depuis le centre de secours : son intérieur, inconnu, forme une poche fermée dont le calcul ne sort pas.
        Appelée seulement pendant la fenêtre de fin de partie : rien à payer le reste du temps."""
        if self._home_grid_c is None or t - self._home_grid_c[0] >= 100:
            home = self.planner.home()
            if home is None:
                home = self._home_xy
            g = PlanGrid(self.world, self.p, np.asarray(home, float), extra_cost=None, free_start=False)
            g.solve()
            self._home_grid_c = (t - 10 * (self.me % 10), g)   # décalé selon le drone : pas tous au même pas
        return self._home_grid_c[1]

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
        self._last_plan = t
        p, w = self.p, self.world
        extra = self._agent_cost(t, pose, f.carrying)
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
                    self.timing["n_plan"] += 1
                    return
        # porteur : le blessé dépasse du drone, on planifie avec plus de marge aux murs (repli si injoignable)
        # et seulement par des endroits CONNUS (known) ; l'inconnu n'est qu'un dernier repli, si la base est injoignable
        # par du connu (sinon il resterait sur place avec le blessé)
        inflates = [(k, True) for k in (p.inflate_cells_carry, p.inflate_cells_tight)] + \
            [(k, False) for k in (p.inflate_cells_carry, None, p.inflate_cells_tight)] if f.carrying \
            else [(None, False), (p.inflate_cells_tight, False)]
        # dépose en cours : on la termine (aller prendre le blessé, puis le porter devant la porte), sauf si le blessé à
        # prendre n'existe plus (blessé imaginaire, parti, pris par un autre) ou y a été abandonné : retour à l'équipe
        if self.mission.kind == MissionKind.DROP and not f.carrying and self.mission.target is not None \
                and (not self._wounded_near(self.mission.target, 50.0)
                     or self.planner._banned(np.array(self.mission.target), t)):
            self.mission = Mission(MissionKind.IDLE)
        if self.mission.kind == MissionKind.DROP and self.mission.dest is not None:
            goal = self.mission.dest if f.carrying else self.mission.target
            for k, known in inflates:
                grid = PlanGrid(w, self._grid_params(f.carrying), pose.pos, inflate=k, extra_cost=extra, known_only=known)
                grid.solve()
                route = grid.route_to(goal, t, self._speed(f.carrying))
                if route is not None:
                    break
            if route is not None:
                self.route = route
                self.follower.set_route(route)
                self._arrived_t = None
                self.mission_src = "drop"
                self.timing["n_plan"] += 1
                return
            if not f.carrying:
                self.planner.ban(self.mission.target, t + 400)     # injoignable : on renonce, l'équipe s'en chargera
            elif self._shift is not None:                          # déplacement : jamais de portage jusqu'à la base
                self.mission = replace(self.mission, dest=(float(pose.x), float(pose.y)))
                return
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
        if team_mission is not None and team_mission.kind == MissionKind.IDLE and self._home_xy is not None:
            # mode plan, rien à faire : même stationnement qu'en mode tasks (ma place de départ, écart devant les porteurs)
            grid = PlanGrid(w, p, pose.pos, extra_cost=extra)
            grid.solve()
            spot = self._park_spot(t, np.asarray(self._home_xy, float), grid)
            r = grid.route_to(spot, t, self._speed(False))
            self._set_route(t, Mission(MissionKind.IDLE, (float(spot[0]), float(spot[1])), t), r, "plan-idle")
            return
        for k, known in inflates:
            grid = PlanGrid(w, self._grid_params(f.carrying), pose.pos, inflate=k, extra_cost=extra, known_only=known)
            grid.solve()
            cands = [team_mission] if team_mission is not None and k is None else []
            cands += self.planner.candidates(t, pose, grid, f.carrying, self.mission, taken)   # repli individuel
            if f.carrying:                                 # ma place de dépose plutôt que le milieu du centre
                slot = self._drop_slot(t, pose, grid)
                if slot is not None:
                    cands.insert(0, Mission(MissionKind.CARRY, (float(slot[0]), float(slot[1])), t))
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
        self.route_known = known if f.carrying else None     # porteur : route par du connu ? (tests, debug)
        self.mission = chosen or Mission(MissionKind.IDLE)
        if self.mission.kind == MissionKind.EXPLORE and self.mission.target is not None:
            self._lane = self.mission.target
        if self.mission.kind == MissionKind.EXPLORE and self._dropped is not None \
                and t - self._dropped[1] < p.drop_self_ban:
            self.mission = replace(self.mission, dest=self._dropped[0])   # dépose encore annoncée (cf. step)
        # origine de la mission (debug / mesures) : plan d'équipe, repli individuel faute de route, ou pas de ligne
        self.mission_src = ("carry" if f.carrying else "team" if chosen is not None and chosen is team_mission
                            else "fallback" if team_mission is not None else "no-team")
        self.route = route
        self.follower.set_route(route)
        self._arrived_t = None
        self._last_follow = t
        self._last_explore = t
        self.timing["n_plan"] += 1

    def _route_for(self, grid, cand, t, pose, carrying) -> Optional[Route]:
        if cand.kind != MissionKind.FOLLOW:
            return grid.route_to(cand.target, t, self._speed(carrying))
        peer = self.world.agents.get(cand.peer)
        if peer is None or t - peer.t > 30:
            return None                                       # meneur / porteur perdu : candidat suivant
        r = grid.route_to(peer.pos, t, self._speed(carrying))
        back = self.p.follow_dist if cand.kind == MissionKind.FOLLOW else 25.0
        return None if r is None else _truncate(r, back, pose.pos)
