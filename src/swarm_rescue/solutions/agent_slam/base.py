"""La base de l'agent : pose et carte (slam.py), route et conduite (motion.py). Ce qui décide où aller se branche dessus.

À chaque pas :
    pose = nav.update(frame)                      # SLAM
    if nav.due(t):  nav.replan(frame.carrying)    # carte 3 px -> grille de route, coût vers partout
                    nav.set_goal(point)           # ou nav.frontiers() pour explorer
    fwd, lat = nav.command(frame)                 # suivi de la route, filtre de sécurité sur le lidar brut
"""
from __future__ import annotations

import math
import time

import numpy as np

from .config import Params
from .motion import ACC, ACC_CARRY, DRAG, follow, safety
from .route import RoutePlanner
from .slam import Frame, Slam

PLAN_PERIOD = 5

# Les deux modes de conduite ; la couche du dessus choisit (nav.mode), la base ne décide pas.
MODES = {
    "libre": dict(v_cap=None, stop_before_unseen=False),     # zone connue, sûr d'y être seul
    "prudent": dict(v_cap=6.0, stop_before_unseen=True),     # inconnu, ou autres drones possibles
}


class Navigator:
    def __init__(self, size_area, params: Params | None = None):
        self.p = params or Params()
        self.slam = Slam(size_area, self.p)
        g = self.slam.grid
        self.planner = RoutePlanner(g.origin, g.shape, self.p.lo_occ)
        self.mode = "libre"              # « prudent » bloque encore au banc (drive.py), pas par défaut
        self.n_filter = 0                 # pas où le filtre de sécurité a changé la commande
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

    def command(self, f: Frame, want=None, ignore=None):
        """-> (avant, latéral). `want` : vitesse imposée (approche à vue) ; `ignore` : rayons du corps qu'on vise."""
        t0 = time.perf_counter()
        pose = self.pose
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        R = np.array(((c, s), (-s, c)))                          # monde -> drone
        cg, sg = math.cos(self.slam.T_gl[2]), math.sin(self.slam.T_gl[2])
        vel = np.array((cg * pose.vx - sg * pose.vy, sg * pose.vx + cg * pose.vy))
        if want is None:
            m = MODES[self.mode]
            want = np.zeros(2)
            if self.path is not None:
                seen = self.planner.seen_ahead(self.path) if m["stop_before_unseen"] and len(self.path) > 1 else None
                want = follow(self.path, self.pos, f.carrying, m["v_cap"], seen)
        u = R @ ((want - DRAG * vel) / (ACC_CARRY if f.carrying else ACC))
        n = float(np.linalg.norm(u))
        if n > 1.0:
            u /= n
        if f.lidar is not None:
            safe = safety(u, R @ vel, f.lidar, f.angles, ignore, f.carrying)
            self.n_filter += bool(np.linalg.norm(safe - u) > 0.2)
            u = safe
        self._lap("conduite", t0)
        return float(u[0]), float(u[1])
