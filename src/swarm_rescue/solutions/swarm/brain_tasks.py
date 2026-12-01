"""Allocation des tâches (mode tasks, tasks.py) : liste, consensus, et options en essai (coût d'opportunité, transport par tronçons).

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


class TasksMixin:

    def _tasks_assign(self, t, pose, recompute: bool) -> None:
        """alloc_mode "tasks" (CBBA, une tâche par drone). Liste de MES tâches (blessés libres, zones à explorer) triée
        par MON coût de chemin, calculée à la replanification (un Dijkstra) ; je prends la première que la règle unique
        de tasks.py me donne. Tâche perdue (étape de consensus, _resolve_conflicts) : la suivante de la liste, sans
        rien recalculer. Ma tâche actuelle a `claim_margin` d'avance sur les autres de MA liste (pas de clignotement).
        Rien à prendre : je reste en place si je relie deux parties du réseau radio (relais émergent), sinon base."""
        p, w = self.p, self.world
        if recompute or self._task_list is None:
            # deux grilles : le CHOIX de la tâche (enchère) compte les autres drones ; la ROUTE vers elle, non (guide
            # stable, cf. route_agent_cost ; les autres : évitement local). Une seule si les deux coûts sont égaux.
            extra = self._agent_cost(t, pose, route=False)
            grid = PlanGrid(w, p, pose.pos, extra_cost=extra)
            grid.solve()
            rextra = self._agent_cost(t, pose)
            if rextra is extra:
                rgrid = grid
            else:
                rgrid = PlanGrid(w, p, pose.pos, extra_cost=rextra)
                rgrid.solve()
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
            self._task_list, self._task_grid, self._task_rgrid, self._task_cut = out, grid, rgrid, cut
        book = tasks_mod.claims(w.others(), self.me, t, p.lease)
        grid = self._task_rgrid                       # routes : grille sans les autres drones (le choix est fait)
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
        if p.search_idle and self._search(t, pose, grid, book):
            return
        self._task, self._task_bid = (), None
        # place de parking : MA place de départ (dans la zone de retour, une par drone) plutôt que le centre de la zone,
        # où tous les drones sans tâche s'agglutinaient
        home = self._home_xy if self._home_xy is not None else self.planner.home()
        # poste de relais (je relie deux parties du réseau radio) seulement si quelqu'un travaille encore dehors : un drone
        # entendu en mission (exploration, va-chercher, porteur, dépose, suiveur). Sinon (tout est fini, personne en
        # route ni qui arrive) je rentre me garer : un relais resté dehors empêchait la fin de partie (M02 : 3 400 pas)
        busy = any(a.mission.kind in (MissionKind.EXPLORE, MissionKind.GOTO_WOUNDED, MissionKind.CARRY, MissionKind.DROP,
                                      MissionKind.FOLLOW) for a in self.world.others() if t - a.t <= p.lease)
        goal = pose.pos if ((self._task_cut and busy) or home is None) else home
        goal = self._park_spot(t, np.asarray(goal, float), grid)   # pas sur le chemin d'un porteur qui arrive
        r = grid.route_to(goal, t, self._speed(False))
        self._set_route(t, Mission(MissionKind.RELAY, (float(goal[0]), float(goal[1])), t), r, "tasks-idle")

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

    def _end_carry(self, t, how) -> None:
        cp = self._carry_pred
        if cp is not None and "L" in cp:
            cp.update(t1=t, how=how, dur=t - cp["t_plan"])
            self.carry_log.append(cp)
        self._carry_pred = None

    # ------------------------------------------------------------------ coût d'opportunité, transport par tronçons
    def _search(self, t, pose, grid, book) -> bool:
        """Rien à faire (ni zone à explorer, ni blessé) : revoir les endroits vus il y a longtemps. Des blessés bougent
        (chemins sur les cartes des finales) : une zone vue reprend de la valeur avec le temps. Blocs de search_cell px ;
        ancienneté = pas depuis la dernière observation (world.seen_t : moi, et les positions / traces annoncées des
        autres) de la plus ancienne case libre du bloc ; candidats : ancienneté > search_stale. Même enchère que le
        reste (tâche ("s", i, j), coût de chemin, un drone par bloc) ; préférence = coût - search_gain x ancienneté."""
        p, w = self.p, self.world
        st = w.seen_t
        if st is None:
            return False
        m = grid.m
        k = max(int(p.search_cell // m.res), 1)
        free = (m.view() <= FREE_THR)
        W, H = min(free.shape[0], st.shape[0]), min(free.shape[1], st.shape[1])
        best = None
        for bi in range(0, W, k):
            for bj in range(0, H, k):
                fb = free[bi:bi + k, bj:bj + k]
                if fb.sum() < 4:
                    continue
                sb = np.where(fb, st[bi:bi + k, bj:bj + k], np.inf)
                i, j = np.unravel_index(int(np.argmin(sb)), sb.shape)
                stale = t - float(sb[i, j])
                if stale < p.search_stale:
                    continue
                q = m.cell_to_world(np.array([bi + i]), np.array([bj + j]))[0]
                c = grid.cost_to(q)
                if not math.isfinite(c):
                    continue
                tid = ("s", bi // k, bj // k)
                c *= m.res
                pref = c - p.search_gain * min(stale, p.search_cap) - (p.claim_margin if tid == self._task else 0.0)
                if not tasks_mod.mine(tid, c, self.me, book.get(tid), tid == self._task, p.claim_margin):
                    continue
                if best is None or pref < best[0]:
                    best = (pref, c, tid, q)
        if best is None:
            return False
        _, c, tid, q = best
        r = grid.route_to(q, t, self._speed(False))
        if r is None:
            return False
        self._task, self._task_bid = tid, (c, None)
        self._set_route(t, Mission(MissionKind.EXPLORE, (float(q[0]), float(q[1])), t), r, "search")
        return True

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
                or not getattr(w, "chokes", None):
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
