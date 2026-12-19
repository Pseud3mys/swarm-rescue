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

from .config import DRONE_R, V_MAX, Params
from . import curve
from .control import SAFE, drive
from .pilots import PILOTS, DriveIn, push_default, secure_default
from .avoid import TrafficController, follow_file, give_way, idle_push
from .route import CELL, RoutePlanner
from .slam import Frame, Slam

PLAN_PERIOD = 5

# Les deux modes de conduite ; la couche du dessus choisit (nav.mode), la base ne décide pas.
MODES = {
    "libre": dict(v_cap=None, stop_before_unseen=False, drone_margin=0.0),   # zone connue, sûr d'y être seul
    "decouverte": dict(v_cap=None, stop_before_unseen=True, drone_margin=0.0),   # inconnu, sûr d'être seul
    "prudent": dict(v_cap=6.0, stop_before_unseen=True, drone_margin=12.0),  # inconnu, ou autres drones possibles
}


GAP_MIN_R = 100.0                         # px : voisins comptés pour SLAM_GAP_MIN

# Approche d'un disque orange (épave possible, soupçon : zones.py) : on n'y arrive pas à pleine vitesse (demande
# d'Alexandre, 2026-12-19). Le plafond descend de V_MAX à ORANGE_V_MIN sur les ORANGE_SLOW_D derniers px avant le bord du
# disque, seulement s'il est devant moi (sens de marche). Freiner de 11 à 3 px/pas demande ~100 px (ACC 0,55) ; plus
# lent, un drone voit l'épave plus longtemps (MapKill04 : 6 à 10 pas à 8-9 px/pas) et ne plonge pas dans la zone.
ORANGE_SLOW = os.environ.get("SLAM_ORANGE_SLOW", "1") != "0"
ORANGE_SLOW_D = float(os.environ.get("SLAM_ORANGE_SLOW_D", "120"))   # px avant le bord du disque
ORANGE_V_MIN = float(os.environ.get("SLAM_ORANGE_V_MIN", "3.0"))     # px/pas au bord du disque


def orange_cap(pos, vel, discs, path=None):
    """Plafond de vitesse (px/pas) à l'approche des disques orange `discs` [(x, y, r)], ou None.
    Un disque compte s'il est devant : dans le sens de ma vitesse, ou de ma route quand je roule lentement."""
    if not discs:
        return None
    u = np.asarray(vel, float)
    if float(np.linalg.norm(u)) < 1.0 and path is not None and len(path) > 1:
        u = np.asarray(path[min(3, len(path) - 1)], float) - np.asarray(pos, float)
    n = float(np.linalg.norm(u))
    if n < 1e-6:
        return None
    u = u / n
    cap = None
    for x, y, r in discs:
        e = np.array((x - pos[0], y - pos[1]), float)
        de = float(np.linalg.norm(e))
        d = de - r                                       # au bord (négatif : dedans)
        if d > ORANGE_SLOW_D or (de > 1e-6 and float(e @ u) / de < 0.0 and d > 0.0):
            continue                                     # loin, ou derrière moi
        v = ORANGE_V_MIN + (V_MAX - ORANGE_V_MIN) * max(d, 0.0) / ORANGE_SLOW_D
        cap = v if cap is None else min(cap, v)
    return cap


class Navigator:
    def __init__(self, size_area, params: Params | None = None, controller: str = "ancien"):
        """controller : « ancien » (suivi + filtre, motion.py), « courbe » (curve.py) ou « mpc » (prédictif,
        control.py : le plus rapide, mais 6 à 10 ms/pas contre 0,3)."""
        self.controller = controller
        self.p = params or Params()
        self.slam = Slam(size_area, self.p)
        g = self.slam.grid
        self.planner = RoutePlanner(g.origin, g.shape, self.p.lo_occ)
        self.planner.margin = SAFE - DRONE_R if controller == "mpc" else 2.0
        # « pilotes » : la couche par défaut (évitement, poussée, sécurité) au-dessus d'un pilote de suivi choisi
        # selon la situation (pilots.py) : porteur si un blessé est tenu, sprint si self.fast, rapide sinon.
        self.pilots = {k: c() for k, c in PILOTS.items()}
        self.pilot_force = os.environ.get("SLAM_PILOT") or None   # pilote imposé sans blessé (bancs, vidéos)
        self.fast = False                 # « aller vite » : grands trajets en zone connue (sprint)
        self.pilot = None                 # nom du pilote du dernier pas
        self.pilot_rot = None             # rotation voulue par le pilote (porteur), sinon None
        self.tr_dbg = None                # trace des bouchons du dernier pas (voir _command_pilots), mesure seulement
        self.load_off = 0.0               # rad : blessé tenu par rapport au cap (handling.Hand.off)
        self.load = None                  # pilots.Load du blessé tenu (posé par Hand à la saisie), pour le porteur
        self.mode = "libre"
        self.orange_discs: list = []      # disques orange (x, y, r) de zones.py : plafond de vitesse à l'approche (orange_cap)
        # Trafic entre drones (avoid.py). Par défaut (2026-12-17) : Q « file » (ne pas coller un drone qui va dans mon
        # sens) + glisser à droite (give_way) qui voit aussi les blessés portés par les autres + poussée au repos.
        # Les anciennes règles B E F S C (TrafficController) sont gardées mais coupées : SLAM_GAP=1 les rallume (B
        # remplace alors Q), SLAM_GAP_MIN=N les limite aux cas à N voisins ou plus.
        self.avoid = os.environ.get("SLAM_AVOID", "1") != "0"   # glisser à droite (avoid.give_way) ; SLAM_AVOID=0 : coupé
        self.gap = os.environ.get("SLAM_GAP", "0") == "1"       # anciennes règles B E F S C ; SLAM_GAP=1 : rallumées
        self.follow = os.environ.get("SLAM_FILE", "1") != "0"   # Q « file » ; SLAM_FILE=0 : coupée
        self.gap_min = int(os.environ.get("SLAM_GAP_MIN", "0"))  # avec SLAM_GAP=1 : seulement avec au moins N autres
                                                                 # drones à moins de GAP_MIN_R px (0 : toujours)
        self.gw_carried = os.environ.get("SLAM_GW_CARRIED", "1") != "0"   # give_way voit les blessés portés
        self.traffic = TrafficController()   # bouchons B E F S et leur état (avoid.py)
        self.calm = False                 # départ (cerveau) : pas de E / F
        self.bodies: list = []            # blessés suivis [position, dernier pas] : la route les contourne
        self.traj = self._smoothed = None  # trajectoire courbe (contrôleur « courbe »)
        self.pose = None
        self.pos = None
        self.goal = None
        self.path = None
        self._last_plan = -10 ** 9
        self.time_ms: dict = {}

    # compatibilité : l'état des bouchons vit dans self.traffic (avoid.TrafficController)
    @property
    def jam_n(self) -> dict:
        return self.traffic.jam_n

    @property
    def in_lane(self) -> bool:
        """Recul de couloir S en cours."""
        return self.traffic.lane is not None

    @property
    def _lane(self):
        return self.traffic.lane

    def _lap(self, name, t0):
        now = time.perf_counter()
        self.time_ms[name] = self.time_ms.get(name, 0.0) + 1e3 * (now - t0)
        return now

    def update(self, f: Frame):
        t0 = time.perf_counter()
        self.pose = self.slam.step(f)
        if self.pose is not None:
            self.pos = np.array((self.pose.x, self.pose.y))
            self.bodies = [[k.at(f.t), k.t] for k in self.slam.cibles.wounded(f.t)]   # (celui que je porte n'est
                                                                                         # plus une piste : Hand)
        self._lap("slam", t0)
        return self.pose

    def due(self, t) -> bool:
        return self.path is None or t - self._last_plan >= PLAN_PERIOD

    def request_replan(self, t, delay: int = 0) -> None:
        """Route (et décision du cerveau) refaites dans `delay` pas ; 0 : au prochain appel de due()."""
        self._last_plan = min(self._last_plan, t - PLAN_PERIOD + delay) if delay else -10 ** 9

    def request_replan_at(self, t_at: int) -> None:
        """Refaites au plus tard au pas `t_at`."""
        self._last_plan = min(self._last_plan, t_at - PLAN_PERIOD)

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

    def frontier_pieces(self, shadows=(), near=None):
        """Frontières en morceaux, jugées sur l'inconnu derrière (frontiers.py)."""
        from .frontiers import pieces
        t0 = time.perf_counter()
        out = pieces(self.planner, shadows, near=near)
        self._lap("route", t0)
        return out

    def rotation(self) -> float:
        """Commande de rotation : avant du drone vers le sens de la marche , 0 à l'arrêt."""
        if self.pose is None:
            return 0.0
        if self.controller == "pilotes" and self.pilot_rot is not None:
            return self.pilot_rot
        pose = self.pose
        vx, vy = pose.vx, pose.vy                                # Pose : vitesse en repère monde (Slam.step)
        if math.hypot(vx, vy) < 1.5:
            return 0.0
        err = (math.atan2(vy, vx) - pose.theta + math.pi) % (2 * math.pi) - math.pi
        return float(np.clip(1.5 * err, -0.6, 0.6)) if abs(err) > 0.1 else 0.0

    def command(self, f: Frame, want=None, ignore=None, file: bool = True):
        """-> (avant, latéral), chacun dans [-1, 1] quel que soit le contrôleur (le simulateur refuse au-delà ; le passage
        monde -> drone d'un vecteur du disque unité peut dépasser 1 d'un arrondi). `want` : vitesse imposée (approche à
        vue) ; `ignore` : rayons du corps qu'on vise ; file=False : sans la règle Q (approche de place de parking : elle
        a sa propre répulsion, parking.magnet, et un garé n'est pas une tête de file)."""
        fwd, lat = self._command(f, want, ignore, file)
        return float(np.clip(fwd, -1.0, 1.0)), float(np.clip(lat, -1.0, 1.0))

    def _command(self, f: Frame, want=None, ignore=None, file: bool = True):
        t0 = time.perf_counter()
        pose = self.pose
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        vel = np.array((pose.vx, pose.vy))                       # Pose : vitesse en repère monde (Slam.step)
        m = MODES[self.mode]
        if ORANGE_SLOW and self.orange_discs:
            cap = orange_cap(self.pos, vel, self.orange_discs, self.path)
            if cap is not None:
                m = dict(m, v_cap=cap if m["v_cap"] is None else min(m["v_cap"], cap))
        if self.controller == "courbe":
            return self._command_curve(f, pose, vel, m, want, ignore, t0)
        if self.controller in ("pilotes", "ancien"):             # « ancien » : le pilote ancien partout, même porté
            return self._command_pilots(f, pose, vel, m, want, ignore, t0, file)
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
            seen = self.planner.seen_ahead(self.path, self.pos)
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
                seen = self.planner.seen_ahead(self.traj, self.pos) if m["stop_before_unseen"] and len(self.traj) > 1 else None
                want = curve.follow(self.traj, vlim, self.pos, vel, f.carrying, seen)
        u = R @ curve.command(want, vel, f.carrying)
        if f.lidar is not None:
            u = curve.safety(u, R @ vel, f.lidar, f.angles, ignore, f.carrying)
        self._lap("conduite", t0)
        return float(u[0]), float(u[1])

    def _command_pilots(self, f, pose, vel, m, want, ignore, t0, file: bool = True):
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
            seen = self.planner.seen_ahead(self.path, self.pos)
        s = DriveIn(pos=self.pos, theta=pose.theta, vel=vel, path=self.path, lidar=f.lidar, angles=f.angles,
                    ignore=ignore, soft=self.slam.tracker.on_wounded, carrying=f.carrying, want=want,
                    v_cap=m["v_cap"], seen=seen, clear=self.planner.clear, origin=self.planner.origin, cell=CELL,
                    load_off=self.load_off, load=self.load if f.carrying else None, t=f.t)
        v, rot = pilot.want(s)                                   # suivi de trajectoire
        v_pilot, rule = np.array(v, float), ""
        if self.avoid or self.gap or self.follow:                # couche par défaut : les autres drones
            seen_d = self.slam.cibles.drones(f.t)                # vues depuis VU pas au plus (cibles.py)
            others = [(q.at(f.t), q.vel) for q in seen_d]
            self.traffic.who = None
            resting = self.path is None and want is None and not f.carrying
            tc = self.traffic
            if resting:                                          # garé / idle : plus de recul ni d'attente en cours,
                tc.clear_active()                                # s'écarter doucement si un autre passe
                if others and float(np.linalg.norm(v)) < 0.3:
                    v = idle_push(self.pos, others, self.slam.tracker.carried_now, v)
                    rule = "P" if float(np.linalg.norm(v)) > 0.3 else ""
            elif self.gap and (others or tc.active) and (
                    tc.active or not self.gap_min or sum(float(np.linalg.norm(q - self.pos)) < GAP_MIN_R
                                                         for q, _ in others) >= self.gap_min):
                v = tc.step(self, f, v, others, has_goal=self.path is not None or want is not None)
                rule = tc.rule_now()
            elif self.follow and file and not self.gap and others:   # Q « file »
                v, tc.who = follow_file(self.pos, v, [(q.at(f.t), q.vel, q.heading, q.heading_t) for q in seen_d], f.t)
                rule = "Q" if tc.who is not None and float(np.linalg.norm(v)) < 0.8 * float(np.linalg.norm(v_pilot)) else ""
            if others and self.avoid and want is None and self.path is not None:   # route suivie seulement : pas
                obst = others                                   # pendant une manœuvre fine (saisie, dépose, place de parking)
                if self.gw_carried:                              # blessé porté par un autre : un obstacle qui bouge
                    obst = obst + self.slam.cibles.charges(self.pos, others, f.carrying)   # avec son porteur
                v0 = v
                v = give_way(self.pos, vel, v, obst, self.room)
                if not rule and float(np.linalg.norm(v - v0)) > 0.3:
                    rule = "G"
        u0 = push_default(v, vel, f.carrying)                   # poussée et sécurité du défaut, pour tous
        u = secure_default(u0, vel, pose.theta, f.lidar, f.angles, ignore, f.carrying, self.slam.tracker.on_wounded)
        # trace des bouchons (lue par perf/slam/bb.py, aucun effet sur la conduite) : vitesse voulue par le pilote,
        # après les règles de trafic, commande avant / après le filtre de sécurité, règle, bloqueur vu (B / E)
        self.tr_dbg = (float(np.linalg.norm(v_pilot)), float(np.linalg.norm(v)), float(np.linalg.norm(u0)),
                       float(np.linalg.norm(u)), rule, getattr(self.traffic, "who", None))
        if os.environ.get("PILOT_DBG") and f.t % 10 == 0:
            print("PDBG", f.t, name, self.mode, "pos", np.round(self.pos).astype(int), "vel", np.round(vel, 2),
                  "want", None if want is None else np.round(want, 2), "path", None if self.path is None else
                  (len(self.path), np.round(self.path[-1]).astype(int)), "seen", seen, "v", np.round(v, 2),
                  "u0", np.round(u0, 2), "u", np.round(u, 2))
        self.pilot_rot = rot if name == "porteur" or want is None else None   # cap du pilote (sinon : marche)
        c, sn = math.cos(pose.theta), math.sin(pose.theta)
        self._lap("conduite", t0)
        return c * u[0] + sn * u[1], -sn * u[0] + c * u[1]               # borné dans command()

    def room(self, p) -> float:
        """Place libre autour de p (distance au mur, px ; grille de route)."""
        ix, iy = self.planner.cell(p)
        c = self.planner.clear
        if 0 <= ix < c.shape[0] and 0 <= iy < c.shape[1]:
            return float(c[ix, iy])
        return 1e3
