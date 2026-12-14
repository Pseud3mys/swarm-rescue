"""La base de l'agent : pose et carte (slam.py), route et conduite (motion.py). Ce qui décide où aller se branche dessus.

À chaque pas :
    pose = nav.update(frame)                      # SLAM
    if nav.due(t):  nav.replan(frame.carrying)    # carte 3 px -> grille de route, coût vers partout
                    nav.set_goal(point)           # ou nav.frontiers() pour explorer
    fwd, lat = nav.command(frame)                 # contrôleur prédictif : route, vitesse et sécurité (control.py)
"""
from __future__ import annotations

import math
import os
import time

import numpy as np

from .config import Params
from . import curve
from .control import SAFE, drive
from .pilots import PILOTS, DriveIn, push_default, secure_default
from .avoid import (CARRY_OUT, EVIDENT, S_CLEAR, S_MAX_T, S_OUT, S_SIDE, S_V, lane_conflict, lane_end,
                    FACE_MEM, FACE_MOVED, FACE_WAIT, JAM_BACK, JAM_COOL, JAM_HOLD, JAM_N, JAM_R, JAM_WAIT, STUCK_D,
                    YIELD_T, YIELD_V, back_off, give_way, keep_gap, must_yield, room_behind)
from .route import CELL, RoutePlanner
from .tracks import DRONE
from .slam import Frame, Slam

PLAN_PERIOD = 5

# Les deux modes de conduite ; la couche du dessus choisit (nav.mode), la base ne décide pas.
MODES = {
    "libre": dict(v_cap=None, stop_before_unseen=False, drone_margin=0.0),   # zone connue, sûr d'y être seul
    "decouverte": dict(v_cap=None, stop_before_unseen=True, drone_margin=0.0),   # inconnu, sûr d'être seul
    "prudent": dict(v_cap=6.0, stop_before_unseen=True, drone_margin=12.0),  # inconnu, ou autres drones possibles
}


class Navigator:
    def __init__(self, size_area, params: Params | None = None, controller: str = "ancien"):
        """controller : « ancien » (suivi + filtre, motion.py), « courbe » (curve.py) ou « mpc » (prédictif,
        control.py : le plus rapide, mais 6 à 10 ms/pas contre 0,3)."""
        self.controller = controller
        self.p = params or Params()
        self.slam = Slam(size_area, self.p)
        g = self.slam.grid
        self.planner = RoutePlanner(g.origin, g.shape, self.p.lo_occ)
        self.planner.margin = SAFE - 14.0 if controller == "mpc" else 2.0
        # « pilotes » : la couche par défaut (évitement, poussée, sécurité) au-dessus d'un pilote de suivi choisi
        # selon la situation (pilots.py) : porteur si un blessé est tenu, sprint si self.fast, rapide sinon.
        self.pilots = {k: c() for k, c in PILOTS.items()}
        self.pilot_force = os.environ.get("SLAM_PILOT") or None   # pilote imposé sans blessé (bancs, vidéos)
        self.fast = False                 # « aller vite » : grands trajets en zone connue (sprint)
        self.pilot = None                 # nom du pilote du dernier pas
        self.pilot_rot = None             # rotation voulue par le pilote (porteur), sinon None
        self.load_off = 0.0               # rad : blessé tenu par rapport au cap (handling.Hand.off)
        self.mode = "libre"
        self.avoid = False                # céder le passage aux autres drones (avoid.py), contrôleur « ancien »
        self.gap = True                   # bouchons : ne pas coller, céder, défaire un tas (avoid.py B E F), « ancien »
        self._face = 0                    # pas bloqué de face (E)
        self._yield = None                # (fin, direction) : je recule pour céder le passage (E)
        self._stuck = 0                   # pas de suite où je veux avancer (E, F)
        self._trail = []                  # mes positions, quand je veux avancer (JAM_WAIT derniers pas)
        self._heads = []                  # (pas, position) des drones vus venir vers moi (E)
        self.jam_n = {"E": 0, "F": 0, "S": 0}     # déclenchements (mesure)
        self._lane = None                 # S en cours : dict(target, at, u, t0, seen) (couloir à un drone)
        self._jam = None                  # (fin du recul, fin de l'attente, direction) : je défais un tas (F)
        self._jam_cool = -10 ** 9         # pas avant lequel pas de nouveau recul (F)
        self.jam_f = os.environ.get("SLAM_JAM_F", "1") != "0"      # règle F (SLAM_JAM_F=0 : coupée)
        self.calm = False                 # départ (cerveau) : pas de E / F
        self.bodies: list = []            # blessés suivis [position, dernier pas] : la route les contourne
        self.traj = self._smoothed = None  # trajectoire courbe (contrôleur « courbe »)
        self.pose = None
        self.pos = None
        self.goal = None
        self.path = None
        self._last_plan = -10 ** 9
        self.time_ms: dict = {}

    def _lap(self, name, t0):
        now = time.perf_counter()
        self.time_ms[name] = self.time_ms.get(name, 0.0) + 1e3 * (now - t0)
        return now

    def update(self, f: Frame):
        t0 = time.perf_counter()
        self.pose = self.slam.step(f)
        if self.pose is not None:
            self.pos = np.array((self.pose.x, self.pose.y))
            self.bodies = [[k.at(f.t), k.t] for k in self.slam.tracker.wounded(f.t)
                           if not getattr(k, "held", False)]          # le blessé qu'on porte n'est pas un obstacle
        self._lap("slam", t0)
        return self.pose

    def due(self, t) -> bool:
        return self.path is None or t - self._last_plan >= PLAN_PERIOD

    def replan(self, t, carrying: bool) -> None:
        t0 = time.perf_counter()
        self._last_plan = t
        grid = self.slam.render_map()
        dirty = self.slam.take_dirty()
        t0 = self._lap("carte", t0)
        self.planner.set_bodies([b[0] for b in self.bodies          # sauf celui qu'on va chercher
                                 if self.goal is None or np.linalg.norm(b[0] - self.goal) > 45.0])
        self.planner.update(grid.L, dirty)
        self.planner.plan(self.pos, carrying)
        self._lap("route", t0)

    def clear_goal(self) -> None:
        self.goal = self.path = None

    def set_goal(self, target, radius: float = 60.0, sight: bool = False) -> bool:
        t0 = time.perf_counter()
        found = self.planner.nearest_reachable(target, radius, sight=sight)
        if found is not None:
            self.goal = np.asarray(target, float).copy()
            self.path = self.planner.path(found[1])
        self._lap("route", t0)
        return found is not None

    def cost_to(self, target, radius: float = 60.0, sight: bool = False):
        found = self.planner.nearest_reachable(target, radius, sight=sight)
        return None if found is None else float(found[0] * CELL)

    def frontiers(self):
        t0 = time.perf_counter()
        out = self.planner.frontiers()
        self._lap("route", t0)
        return out

    def frontier_pieces(self, shadows=(), near=None, doubts=()):
        """Frontières en morceaux, jugées sur l'inconnu derrière (frontiers.py)."""
        from .frontiers import pieces
        t0 = time.perf_counter()
        out = pieces(self.planner, shadows, near=near, doubts=doubts)
        self._lap("route", t0)
        return out

    def rotation(self) -> float:
        """Commande de rotation : avant du drone vers le sens de la marche , 0 à l'arrêt."""
        if self.pose is None:
            return 0.0
        if self.controller == "pilotes" and self.pilot_rot is not None:
            return self.pilot_rot
        pose, a = self.pose, self.slam.T_gl[2]
        vx = math.cos(a) * pose.vx - math.sin(a) * pose.vy
        vy = math.sin(a) * pose.vx + math.cos(a) * pose.vy
        if math.hypot(vx, vy) < 1.5:
            return 0.0
        err = (math.atan2(vy, vx) - pose.theta + math.pi) % (2 * math.pi) - math.pi
        return float(np.clip(1.5 * err, -0.6, 0.6)) if abs(err) > 0.1 else 0.0

    def command(self, f: Frame, want=None, ignore=None):
        """-> (avant, latéral). `want` : vitesse imposée (approche à vue) ; `ignore` : rayons du corps qu'on vise."""
        t0 = time.perf_counter()
        pose = self.pose
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        cg, sg = math.cos(self.slam.T_gl[2]), math.sin(self.slam.T_gl[2])
        vel = np.array((cg * pose.vx - sg * pose.vy, sg * pose.vx + cg * pose.vy))
        m = MODES[self.mode]
        if self.controller == "courbe":
            return self._command_curve(f, pose, vel, m, want, ignore, t0)
        if self.controller in ("pilotes", "ancien"):             # « ancien » : le pilote ancien partout, même porté
            return self._command_pilots(f, pose, vel, m, want, ignore, t0)
        hits, radius = np.zeros((0, 2)), np.zeros(0)
        if f.lidar is not None:
            r = np.asarray(f.lidar, float)
            use = np.isfinite(r) & (r < 295.0)
            if ignore is not None:
                use &= ~ignore
            a = f.angles + pose.theta
            hits = self.pos + r[use, None] * np.stack((np.cos(a[use]), np.sin(a[use])), 1)
            radius = np.full(len(r), SAFE)
            for k, d, ang, _ in (f.sem if f.sem is not None else ()):
                if k == 3.0 and d > 0:                          # un autre drone : il bouge, plus de marge
                    da = np.abs((f.angles - ang + math.pi) % (2 * math.pi) - math.pi)
                    radius[da < math.atan2(20.0, d)] = SAFE + m["drone_margin"]
            radius = radius[use]
        seen = None
        if want is None and m["stop_before_unseen"] and self.path is not None and len(self.path) > 1:
            seen = self.planner.seen_ahead(self.path)
        if want is None and self.path is None:
            want = np.zeros(2)
        u = drive(self.pos, vel, self.path, hits, f.carrying, m["v_cap"], seen, want, radius)
        self._lap("conduite", t0)
        return float(c * u[0] + s * u[1]), float(-s * u[0] + c * u[1])

    def _command_curve(self, f, pose, vel, m, want, ignore, t0):
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        R = np.array(((c, s), (-s, c)))                          # monde -> drone
        if want is None:
            want = np.zeros(2)
            if self.path is not None:
                if self._smoothed is not self.path:              # lissage refait quand la route change
                    self._smoothed = self.path
                    self.traj = curve.shape(self.path, self.planner.clear, self.planner.origin, CELL)
                vlim = curve.profile(self.traj, f.carrying, m["v_cap"])
                seen = self.planner.seen_ahead(self.traj) if m["stop_before_unseen"] and len(self.traj) > 1 else None
                want = curve.follow(self.traj, vlim, self.pos, vel, f.carrying, seen)
        u = R @ curve.command(want, vel, f.carrying)
        if f.lidar is not None:
            u = curve.safety(u, R @ vel, f.lidar, f.angles, ignore, f.carrying)
        self._lap("conduite", t0)
        return float(u[0]), float(u[1])

    def _command_pilots(self, f, pose, vel, m, want, ignore, t0):
        if self.controller == "ancien":
            name = "ancien"
        else:
            name = "porteur" if f.carrying else (self.pilot_force or ("sprint" if self.fast else "rapide"))
        if name != self.pilot:
            self.pilots[name].reset()
            self.pilot = name
        pilot = self.pilots[name]
        seen = None
        if want is None and m["stop_before_unseen"] and self.path is not None and len(self.path) > 1:
            seen = self.planner.seen_ahead(self.path)
        s = DriveIn(pos=self.pos, theta=pose.theta, vel=vel, path=self.path, lidar=f.lidar, angles=f.angles,
                    ignore=ignore, soft=self.slam.tracker.on_wounded, carrying=f.carrying, want=want,
                    v_cap=m["v_cap"], seen=seen, clear=self.planner.clear, origin=self.planner.origin, cell=CELL,
                    load_off=self.load_off, t=f.t)
        v, rot = pilot.want(s)                                   # suivi de trajectoire
        if self.avoid or self.gap:                               # couche par défaut : les autres drones
            others = [(q.at(f.t), q.vel) for q in self.slam.tracker.tracks
                      if q.kind == DRONE and not q.lost and f.t - q.t <= 3]
            resting = self.path is None and want is None and not f.carrying
            if others and resting and float(np.linalg.norm(v)) < 0.3:
                push = np.zeros(2)                               # au repos (garé / idle) : s'écarter doucement si un autre passe
                carried = self.slam.tracker.carried_now
                for q, vo in others:
                    q_arr = np.asarray(q, float)
                    d = self.pos - q_arr
                    dist = float(np.linalg.norm(d))
                    is_carrier = any(math.hypot(c[0] - q_arr[0], c[1] - q_arr[1]) < 45.0 for c in carried)
                    rad = 80.0 if is_carrier else 56.0
                    if 1e-3 < dist < rad:
                        u_away = d / dist
                        closing = max(0.0, float(np.asarray(vo, float) @ u_away))
                        if is_carrier:
                            if dist < 58.0 or closing > 0.3:
                                push += u_away * (1.0 - dist / rad) * 1.3 * (1.0 + 0.6 * closing)
                        elif dist < 35.0 or closing > 0.4:       # voisins garés à 45 px immobiles : ne pas se repousser
                            push += u_away * (1.0 - dist / rad) * (1.0 + 0.5 * closing)
                pn = float(np.linalg.norm(push))
                if pn > 1e-3:
                    v = push / pn * min(2.2, 1.8 * pn)
            if resting:
                self._lane = None                                # arrivé sur sa place : pas de recul couloir S
            elif others and self.gap:
                v = self._traffic(f, v, others, vel)
            if others and self.avoid:
                v = give_way(self.pos, vel, v, others, self.room)
        u0 = push_default(v, vel, f.carrying)                   # poussée et sécurité du défaut, pour tous
        u = secure_default(u0, vel, pose.theta, f.lidar, f.angles, ignore, f.carrying, self.slam.tracker.on_wounded)
        if os.environ.get("PILOT_DBG") and f.t % 10 == 0:
            print("PDBG", f.t, name, self.mode, "pos", np.round(self.pos).astype(int), "vel", np.round(vel, 2),
                  "want", None if want is None else np.round(want, 2), "path", None if self.path is None else
                  (len(self.path), np.round(self.path[-1]).astype(int)), "seen", seen, "v", np.round(v, 2),
                  "u0", np.round(u0, 2), "u", np.round(u, 2))
        self.pilot_rot = rot if name == "porteur" or want is None else None   # cap du pilote (sinon : marche)
        c, sn = math.cos(pose.theta), math.sin(pose.theta)
        self._lap("conduite", t0)
        fwd, lat = c * u[0] + sn * u[1], -sn * u[0] + c * u[1]          # borné : l'arrondi du passage monde -> drone
        return float(np.clip(fwd, -1.0, 1.0)), float(np.clip(lat, -1.0, 1.0))   # dépassait 1 (refusé par le simulateur)

    def room(self, p) -> float:
        """Place libre autour de p (distance au mur, px ; grille de route)."""
        ix, iy = self.planner.cell(p)
        c = self.planner.clear
        if 0 <= ix < c.shape[0] and 0 <= iy < c.shape[1]:
            return float(c[ix, iy])
        return 1e3

    def _lane_decide(self, f, u, q) -> None:
        """S : qui recule ? (avoid.py). Moi : cible = au-delà de la sortie derrière moi, puis de côté."""
        occ, cell = self.planner._mocc, self.planner.cell
        him = any(np.linalg.norm(c - q) < 40.0 for c in self.slam.tracker.carried_now)
        mine, exit_ = lane_end(occ, cell, self.pos, -u)
        his, _ = lane_end(occ, cell, q, u)
        if bool(f.carrying) != him:                     # un seul porte : l'autre recule, sauf porteur tout près de
            c, o = (mine, his) if f.carrying else (his, mine)   # sa sortie et l'autre loin de la sienne
            quick = math.isfinite(c) and c < CARRY_OUT and (not math.isfinite(o) or o - c > EVIDENT)
            go = bool(f.carrying) == quick
        elif math.isfinite(mine) and (not math.isfinite(his) or his - mine > EVIDENT):
            go = True
        elif math.isfinite(his) and (not math.isfinite(mine) or mine - his > EVIDENT):
            go = False
        else:
            go = math.isfinite(mine) and float((q[0] - self.pos[0]) + 0.37 * (q[1] - self.pos[1])) > 0.0
        if not go or exit_ is None:
            return
        out = exit_ - S_OUT * u
        n = np.array((-u[1], u[0]))
        side = max((n, -n), key=lambda s_: self.room(out + S_SIDE * s_))
        self._lane = dict(out=out, exit_=exit_, target=out + S_SIDE * side, at=exit_ + 10.0 * u,
                          u=u.copy(), t0=f.t, seen=f.t)
        self.jam_n["S"] += 1

    def _traffic(self, f, want, others, vel):
        """Bouchons (avoid.py) : B (keep_gap), E (face à face bloqué : l'un recule), F (tas : il se défait par les
        bords). Bloqué = je veux avancer et j'ai fait moins de STUCK_D px en JAM_WAIT pas."""
        sp = float(np.linalg.norm(want))
        u = want / sp if sp > 0.3 else None
        out, who, head = keep_gap(self.pos, want, others, self.room)
        if head:
            self._heads.append((f.t, who.copy()))
        self._heads = [(t, q) for t, q in self._heads if f.t - t <= FACE_MEM]
        face = who is not None and any(np.linalg.norm(q - who) < FACE_MOVED for _, q in self._heads)
        if self._lane is not None:                                      # S en cours : recul droit, puis écart, attente
            L = self._lane
            in_corr = float((self.pos - L["exit_"]) @ L["u"]) > -12.0 and np.linalg.norm(self.pos - L["out"]) > 15.0
            probe = self.pos if in_corr else L["at"]                    # encore dedans : voir devant moi, pas à 400 px
            if lane_conflict(self.planner._mocc, self.planner.cell, probe, L["u"], others) is not None:
                L["seen"] = f.t
            if f.t - L["seen"] > S_CLEAR or f.t - L["t0"] > S_MAX_T:
                self._lane = None
            else:
                goal = L["out"] if in_corr else L["target"]
                d = goal - self.pos
                n = float(np.linalg.norm(d))
                v_s = 2.5 if f.carrying else S_V
                return d / n * min(v_s, 0.25 * n) if n > 6.0 else np.zeros(2)
        if self._yield is not None:                                     # E en cours
            if f.t < self._yield[0] and who is not None:
                return self._yield[1] * YIELD_V
            self._yield = None
        if self._jam is not None:                                       # F en cours : recul, puis attente
            if f.t < self._jam[0]:
                return self._jam[2] * YIELD_V
            if f.t < self._jam[1]:
                return np.zeros(2)
            self._jam = None
        if u is None:
            self._stuck, self._trail = 0, []
            return out
        self._stuck += 1
        self._trail = (self._trail + [self.pos.copy()])[-JAM_WAIT:]
        stuck = self._stuck >= JAM_WAIT and np.linalg.norm(self._trail[-1] - self._trail[0]) < STUCK_D
        self._face = self._face + 1 if face and stuck else 0
        if self.calm:                                                   # départ : B seulement
            return out
        if self._lane is None and not self.calm:                        # S : couloir à un drone, l'autre en face
            q = lane_conflict(self.planner._mocc, self.planner.cell, self.pos, u, others)
            if q is not None:
                self._lane_decide(f, u, q)
        if face and self._face > FACE_WAIT:                             # E
            carried = self.slam.tracker.carried_now
            him = any(np.linalg.norm(c - who) < 40.0 for c in carried)
            if must_yield(self.pos, u, who, self.room, bool(f.carrying), him):
                self._yield, self._face = (f.t + YIELD_T, back_off(u)), 0
                self._stuck, self._trail = 0, []
                self.jam_n["E"] += 1
                return self._yield[1] * YIELD_V
        if self.jam_f and not face and stuck and f.t >= self._jam_cool:  # F
            near = sum(np.linalg.norm(np.asarray(q, float) - self.pos) < JAM_R           # proches ET arrêtés :
                       and np.linalg.norm(np.asarray(v, float)) < 0.3 for q, v in others)  # s'ils bougent, pas un tas
            if near >= JAM_N and room_behind(self.pos, u, others, self.room):
                t_back = f.t + int(JAM_BACK / YIELD_V)
                self._jam = (t_back, t_back + JAM_HOLD, -u)
                self._jam_cool = t_back + JAM_HOLD + JAM_COOL
                self._stuck, self._trail = 0, []
                self.jam_n["F"] += 1
                return -u * YIELD_V
        return out
