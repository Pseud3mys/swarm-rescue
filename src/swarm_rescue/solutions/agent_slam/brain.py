"""Mission minimale d'un drone seul, branchée sur la base (base.py) : explorer, prendre un blessé, le ramener au
centre de secours, rentrer. Pas de com, pas de blessés mobiles, pas de zones mortelles (README § 12, étapes 6b et
suivantes). Sert à faire voler la base ; ce n'est pas la mission finale.
"""
from __future__ import annotations

import math

import numpy as np

from .base import Navigator
from .config import Params
from .gridmap import mask_bodies
from .slam import Frame


class Brain:
    def __init__(self, size_area, t_limit=None, params: Params | None = None):
        self.nav = Navigator(size_area, params)
        self.p, self.slam = self.nav.p, self.nav.slam
        self.t_limit = t_limit
        self.home = None
        self.rescue = None            # centre de secours vu
        self.wounded: list = []       # [position, dernier pas vu]
        self.blacklist: list = []     # (point, jusqu'au pas)
        self.kind = "idle"
        self._progress = (0, None)    # (pas, position) : détection de blocage
        self._was_carrying = False

    @property
    def goal(self):
        return self.nav.goal

    @property
    def time_ms(self):
        return self.nav.time_ms

    # ------------------------------------------------------------------ un pas
    def step(self, f: Frame):
        """-> (avant, latéral, rotation, pince)"""
        pose = self.nav.update(f)
        if pose is None:
            return 0.0, 0.0, 0.0, 0
        pos = self.nav.pos
        if self.home is None:
            self.home = pos.copy()
        self._objects(f, pose, pos)
        if self._was_carrying and not f.carrying and self.rescue is not None:
            self.nav.clear_goal()
        self._was_carrying = f.carrying
        self._stuck(f.t, pos)
        if self.nav.due(f.t):
            self.nav.replan(f.t, f.carrying)
            self._decide(f, pos)
        fwd, lat = self.nav.command(f, want=self._approach(f, pos), ignore=self._ignored(f))
        grasp = 1 if f.carrying or (self.kind == "wounded" and self.goal is not None
                                    and np.linalg.norm(self.goal - pos) < 70.0) else 0
        rot = self._turn_load(f, pos, pose.theta) if f.carrying else self.nav.rotation()
        return fwd, lat, rot, grasp

    def _turn_load(self, f: Frame, pos, th) -> float:
        """Près du centre : tourner pour que le blessé porté (vu par le sémantique) soit du côté du centre."""
        if self.kind != "rescue" or not f.carrying or f.sem is None or self.goal is None \
                or np.linalg.norm(self.goal - pos) > 90.0:
            return 0.0
        held = [ang for k, d, ang, g in f.sem if k == 1.0 and g > 0.5]
        if not held:
            return 0.5
        to = math.atan2(self.goal[1] - pos[1], self.goal[0] - pos[0])
        err = (to - th - float(held[0]) + math.pi) % (2 * math.pi) - math.pi
        return float(np.clip(2.0 * err, -0.6, 0.6))

    # ------------------------------------------------------------------ objets vus
    def _objects(self, f: Frame, pose, pos) -> None:
        seen_rescue = []
        for k, d, ang, grasped in (f.sem if f.sem is not None else ()):
            if d <= 0 or k not in (1.0, 2.0) or grasped > 0.5:
                continue
            q = pos + d * np.array((math.cos(pose.theta + ang), math.sin(pose.theta + ang)))
            if k == 2.0:
                seen_rescue.append(q)
                continue
            if f.carrying and d < 40.0:
                continue
            for w in self.wounded:
                if np.linalg.norm(w[0] - q) < 40.0:
                    w[0], w[1] = 0.7 * w[0] + 0.3 * q, f.t
                    break
            else:
                self.wounded.append([q, f.t])
        if seen_rescue:
            q = np.mean(seen_rescue, 0)
            self.rescue = q if self.rescue is None else 0.9 * self.rescue + 0.1 * q
        if f.carrying and not self._was_carrying:                 # saisi : il sort de la liste
            if self.wounded:
                i = int(np.argmin([np.linalg.norm(w[0] - pos) for w in self.wounded]))
                if np.linalg.norm(self.wounded[i][0] - pos) < 80.0:
                    self.wounded.pop(i)
        # fantôme : on est tout près et on ne le voit plus
        self.wounded = [w for w in self.wounded if not (f.t - w[1] > 40 and np.linalg.norm(w[0] - pos) < 100.0)]

    def _ignored(self, f: Frame):
        """Rayons que le filtre de sécurité ne doit pas retenir : le corps qu'on vient toucher."""
        if self.kind == "wounded":
            return mask_bodies(f.lidar, f.angles, f.sem, self.p)
        if self.kind == "rescue" and f.sem is not None:
            m = np.zeros(len(f.angles), bool)
            for k, d, ang, _ in f.sem:
                if k == 2.0 and 0 < d < 80.0:
                    da = np.abs((f.angles - ang + math.pi) % (2 * math.pi) - math.pi)
                    m |= (da < math.radians(6.0)) & (np.asarray(f.lidar) > d - 20.0)
            return m
        return None

    def _approach(self, f: Frame, pos):
        """Tout près et en vue directe : on fonce dessus sans la route."""
        if self.goal is None:
            return None
        d = self.goal - pos
        n = float(np.linalg.norm(d))
        if self.kind == "wounded" and n < 50.0:
            return d / max(n, 1e-6) * min(2.0, 0.12 * n + 0.4)
        if self.kind == "rescue" and n < 70.0:
            return d / max(n, 1e-6) * 1.5
        return None

    # ------------------------------------------------------------------ mission
    def _stuck(self, t, pos) -> None:
        t0, p0 = self._progress
        if p0 is None or np.linalg.norm(pos - p0) > 15.0:
            self._progress = (t, pos.copy())
        elif t - t0 > 60:
            if self.goal is not None and self.kind != "rescue":
                self.blacklist.append((self.goal.copy(), t + 200))
            self.nav.clear_goal()
            self._progress = (t, pos.copy())

    def _banned(self, q, t) -> bool:
        return any(u > t and np.linalg.norm(q - b) < 40.0 for b, u in self.blacklist)

    def _set(self, kind, target, radius=60.0) -> bool:
        if not self.nav.set_goal(target, radius):
            return False
        self.kind = kind
        return True

    def _decide(self, f: Frame, pos) -> None:
        t = f.t
        if f.carrying:
            target = self.rescue if self.rescue is not None else self.home
            if self._set("rescue", target, 120.0):
                return
        late = self.t_limit is not None and t > 0.85 * self.t_limit
        if not late and not f.carrying:
            cands = []
            for w in self.wounded:
                if self._banned(w[0], t):
                    continue
                cost = self.nav.cost_to(w[0])
                if cost is not None:
                    cands.append((cost, w[0]))
            if cands and self._set("wounded", min(cands, key=lambda c: c[0])[1]):
                return
            fronts = [e for e in self.nav.frontiers() if not self._banned(e[1], t)]
            if fronts:
                best = fronts[0]
                # on garde la frontière visée tant qu'elle existe et reste presque aussi proche
                if self.kind == "explore" and self.goal is not None:
                    near = [e for e in fronts if np.linalg.norm(e[1] - self.goal) < 40.0]
                    if near and near[0][0] < 1.3 * best[0] + 10.0:
                        best = near[0]
                if self._set("explore", best[1]):
                    return
        if not self._set("home", self.home, 120.0):
            self.kind = "idle"
            self.nav.clear_goal()
