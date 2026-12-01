"""Mouvement : asservissement (_control), évitement des drones (priorités, esquive, passages étroits, anonymes), stationnement, dégagement.

Méthodes de Brain (brain.py), déplacées telles quelles : elles utilisent l'état du drone (self)."""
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
from .geom import _truncate, _closest_on_polyline, _wrap_angle


class MotionMixin:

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
        if p.yield_v3:                              # évitement v3 (brain_avoid) : un seul cède, vers une place libre
            if t >= self._recover_until:
                ydir = self._yield_v3(t, pose, f)
        else:
            if t >= self._recover_until and p.narrow_yield:
                ydir = self._narrow_yield(t, pose, f)  # règle de passage d'abord : dans un passage, pas d'esquive latérale
            if ydir is None and t >= self._recover_until:
                ydir = self._yield_dir(t, pose, f)
        if ydir is not None and not ydir.any() and not p.yield_v3:   # (ancien évitement) attente bornée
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
            self.ctl_mode = self._yield_kind if p.yield_v3 else ("attente-passage" if self._narrow_wait else "file")
            hold = True
            override_dir, spin = None, False
            expect_move = False
            self._hist.clear()
            ydir = None
        if ydir is not None:                        # un drone plus prioritaire arrive : on lui laisse le passage
            self.ctl_mode = "esquive"
            if p.yield_v3:
                self.ctl_mode = self._yield_kind
            override_dir, override_speed, repulse, lidar = ydir, (self._yield_v if p.yield_v3 else p.yield_speed), True, f.lidar
            expect_move = False
            self._hist.clear()
        self._keep_cap = None
        if p.yield_v3 and ydir is None and override_dir is None and t >= self._recover_until:
            self._keep_cap = self._keep_distance(t, pose, f)   # quelqu'un devant moi sur ma route : je règle ma vitesse
        if p.yield_v3 and self._cross_cap is not None and t >= self._recover_until:
            # croisement de côté avec un plus prioritaire : je ralentis pour passer après lui (sans quitter ma route)
            self._keep_cap = self._cross_cap if self._keep_cap is None else min(self._keep_cap, self._cross_cap)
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
        if p.yield_v3 and t < self._anon_pass_until:
            speed = min(speed, p.anon_pass_speed)       # on se croise sans radio, l'autre cède : je ralentis
        if p.yield_v3 and self._keep_cap is not None:
            if self._keep_cap < 0.5 * speed:
                self.ctl_mode = "file"
            speed = min(speed, self._keep_cap)          # quelqu'un devant moi sur ma route : je règle ma vitesse sur lui
        if p.yield_v3 and t < self._carry_follow_until:
            speed = min(speed, p.carry_follow_speed)    # sans radio, un autre porteur devant moi : je le suis
        if p.park_make_way and not f.carrying and self.mission.kind in (MissionKind.RELAY, MissionKind.RETURN) \
                and self.mission.target is not None and math.dist(self.mission.target, pose.pos) < 150.0:
            speed = min(speed, p.park_speed)          # se garer / s'écarter au pas : on était dans les voisins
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
        if km is not None and not f.carrying:
            ix, iy = self.world.map.world_to_cell(pose.pos)
            if km[int(ix[0]), int(iy[0])]:                 # dans une zone rouge (poussé par une esquive...) : j'en sors
                for _, x, y in reversed(self._trail):       # par où je suis venu vivant : le dernier point hors zone
                    jx, jy = self.world.map.world_to_cell(np.array((x, y)))
                    if not km[int(jx[0]), int(jy[0])]:
                        to = np.array((x, y)) - pose.pos
                        n = float(np.linalg.norm(to))
                        if n > 1e-6:
                            override_dir, override_speed, repulse, hold = to / n, 1.5, True, False
                            self.ctl_mode = "sortie-zone"
                            self._plan_reason = self._plan_reason or "stuck"   # nouvelle route une fois dehors
                        break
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

    # ------------------------------------------------------------------ priorités de passage
    def _prio(self, kind) -> int:
        """Priorité de passage. prio_explore_first : l'explorateur passe avant le drone qui va chercher un blessé (le
        blessé attend, la frontière ouverte non : l'exploration fait avancer toute l'équipe)."""
        explore, goto = (3, 2) if self.p.prio_explore_first else (2, 3)
        return {MissionKind.CARRY: 5, MissionKind.DROP: 4, MissionKind.GOTO_WOUNDED: goto,
                MissionKind.EXPLORE: explore, MissionKind.FOLLOW: explore, MissionKind.RETURN: 1,
                MissionKind.RELAY: 1}.get(kind, 0)

    def _narrow_mask(self, t) -> np.ndarray:
        """Cases étroites (keypoints : deux drones ne s'y croisent pas), recalculées tous les 20 pas ; les goulots et
        leurs entrées sont rangés dans world.chokes (debug, et plus tard points de dépose / postes)."""
        if self._narrow is None or t - self._narrow[0] >= 20:
            home = self._home_xy if self._home_xy is not None else self.planner.home()
            nar, chokes, self._kp_topo = keypoints.chokepoints(
                self.world.map, narrow_px=self.p.narrow_px, wide_px=self.p.wide_px, r_room=self.p.topo_room_core,
                prev=getattr(self, "_kp_topo", None), root_xy=home)
            self._narrow = (t, nar)
            self.world.chokes = chokes
            lane = (nar == keypoints.TWO) | (nar == keypoints.WIDE)  # sens de circulation (pathing, traffic_rule)
            topo = self._kp_topo
            if topo is not None and topo.labels.shape == lane.shape:
                cor = [r.rid for r in topo.regions.values() if r.is_axis]   # couloirs
                lane |= np.isin(topo.labels, cor)
            self.world.lane_mask = lane
            if topo is not None:                     # carte topologique unique, partagée par tous les consommateurs
                topo.annotate(nar, self.world.nocom_zones, getattr(self.world, "kill_mask", None),
                              getattr(self.world, "seen_t", None), t)
                self.world.topo = topo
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
            if self.mission.kind == MissionKind.FOLLOW and a.origin == self.mission.peer:
                continue                                       # on ne fuit pas celui qu'on rejoint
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

    # ------------------------------------------------------------------ stationnement : laisser passer les porteurs
    def _carrier_routes(self, t) -> list:
        """Routes annoncées (radio) des porteurs : position + points de passage à venir."""
        out = []
        for a in self.world.others():
            if t - a.t > 10 or a.mission.kind not in (MissionKind.CARRY, MissionKind.DROP):
                continue
            P = [np.array(a.pos, float)] + [np.array((q.x, q.y)) for q in a.route if t <= q.eta <= t + self.p.park_horizon]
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
        others += [np.array(a.mission.target, float) for a in self.world.others() if t - a.t <= 10   # places visées
                   and a.mission.kind in (MissionKind.RELAY, MissionKind.RETURN) and a.mission.target is not None]
        best, bc = goal, float("inf")
        for rad in radii:
            for k in range(16):
                a = 2.0 * math.pi * k / 16
                q = goal + rad * np.array((math.cos(a), math.sin(a)))
                if self._route_gap(q, routes) < p.park_clear + 10.0 or any(np.linalg.norm(q - o) < p.park_gap for o in others):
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
