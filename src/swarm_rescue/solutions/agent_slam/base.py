"""La base de l'agent : pose et carte (slam.py), route et conduite (motion.py). Ce qui décide où aller se branche dessus.

À chaque pas :
    pose = nav.update(frame)                      # SLAM
    if nav.due(t):  nav.replan(frame.carrying)    # carte 3 px -> grille de route, coût vers partout
                    nav.set_goal(point)           # ou nav.frontiers() pour explorer
    fwd, lat = nav.command(frame)                 # contrôleur prédictif : route, vitesse et sécurité (control.py)
"""
from __future__ import annotations

import math
import time

import numpy as np

from .config import Params
from . import curve
from .control import SAFE, drive
from .motion import ACC, ACC_CARRY, DRAG, follow, safety
from .avoid import give_way, keep_gap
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
        self.mode = "libre"
        self.avoid = False                # céder le passage aux autres drones (avoid.py), contrôleur « ancien »
        self.gap = True                   # bouchons : ne pas coller, ne pas pousser (avoid.keep_gap), contrôleur « ancien »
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

    def set_goal(self, target, radius: float = 60.0) -> bool:
        t0 = time.perf_counter()
        found = self.planner.nearest_reachable(target, radius)
        if found is not None:
            self.goal = np.asarray(target, float).copy()
            self.path = self.planner.path(found[1])
        self._lap("route", t0)
        return found is not None

    def cost_to(self, target, radius: float = 60.0):
        found = self.planner.nearest_reachable(target, radius)
        return None if found is None else found[0]

    def frontiers(self):
        t0 = time.perf_counter()
        out = self.planner.frontiers()
        self._lap("route", t0)
        return out

    def frontier_pieces(self, shadows=()):
        """Frontières en morceaux, jugées sur l'inconnu derrière (frontiers.py)."""
        from .frontiers import pieces
        t0 = time.perf_counter()
        out = pieces(self.planner, shadows)
        self._lap("route", t0)
        return out

    def rotation(self) -> float:
        """Commande de rotation : avant du drone vers le sens de la marche , 0 à l'arrêt."""
        if self.pose is None:
            return 0.0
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
        if self.controller == "ancien":
            return self._command_old(f, pose, vel, m, want, ignore, t0)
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

    def room(self, p) -> float:
        """Place libre autour de p (distance au mur, px ; grille de route)."""
        ix, iy = self.planner.cell(p)
        c = self.planner.clear
        if 0 <= ix < c.shape[0] and 0 <= iy < c.shape[1]:
            return float(c[ix, iy])
        return 1e3

    def _command_old(self, f, pose, vel, m, want, ignore, t0):
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        R = np.array(((c, s), (-s, c)))                          # monde -> drone
        if want is None:
            want = np.zeros(2)
            if self.path is not None:
                seen = self.planner.seen_ahead(self.path) if m["stop_before_unseen"] and len(self.path) > 1 else None
                want = follow(self.path, self.pos, f.carrying, m["v_cap"], seen)
        if self.avoid or self.gap:
            others = [(q.at(f.t), q.vel) for q in self.slam.tracker.tracks
                      if q.kind == DRONE and not q.lost and f.t - q.t <= 3]
            if others and self.gap:
                want = keep_gap(self.pos, want, others, self.room)
            if others and self.avoid:
                want = give_way(self.pos, vel, want, others, self.room)
        u = R @ ((want - DRAG * vel) / (ACC_CARRY if f.carrying else ACC))
        n = float(np.linalg.norm(u))
        if n > 1.0:
            u /= n
        if f.lidar is not None:
            u = safety(u, R @ vel, f.lidar, f.angles, ignore, f.carrying, self.slam.tracker.on_wounded)
        self._lap("conduite", t0)
        return float(u[0]), float(u[1])
