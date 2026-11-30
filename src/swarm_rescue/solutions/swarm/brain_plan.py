"""Mode « plan » (alloc_mode = "plan", plan d'équipe teamplan.py) gardé comme RÉFÉRENCE, et passage de relais entre porteurs (handoff, désactivé : le donneur et le receveur se bloquaient). Le mode par défaut est "tasks".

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


class PlanModeMixin:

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
