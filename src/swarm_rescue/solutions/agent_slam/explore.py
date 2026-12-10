"""Mission d'essai de la base : explorer toute la carte, puis revoir tous les murs au lidar, carte connue.

Passage 1 (mode « decouverte ») : aller à la frontière la moins chère jusqu'à ce qu'il n'y en ait plus.
Passage 2 (mode « libre ») : aller là d'où revoir les murs connus pas encore revus depuis le début du passage.
Les blessés sont ignorés (la base les contourne). Un drone seul.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

from .base import Navigator
from .slam import Frame


class Explorer:
    def __init__(self, size_area, controller: str = "ancien"):
        self.nav = Navigator(size_area, controller=controller)
        self.nav.mode = "decouverte"
        self.phase = 1                # 1 : découverte ; 2 : revue des murs ; 3 : fini
        self.phase2_at = self.done_at = None
        self.seen = np.zeros(self.nav.planner.occ.shape, np.uint8)     # cases vues pendant le passage 2
        self.blacklist: list = []
        self._empty = 0               # calculs de suite sans aucune cible
        self._progress = (0, None)

    @property
    def kind(self):
        return {1: "passage 1 : decouverte", 2: "passage 2 : revue des murs", 3: "fini"}[self.phase]

    def step(self, f: Frame):
        nav = self.nav
        if nav.update(f) is None:
            return 0.0, 0.0, 0.0, 0
        pos = nav.pos
        if self.phase == 2 and f.lidar is not None:
            self._mark(f)
        t0, p0 = self._progress
        if p0 is None or np.linalg.norm(pos - p0) > 25.0:
            self._progress = (f.t, pos.copy())
        stuck = f.t - self._progress[0] > 50
        if nav.goal is not None and (stuck or np.linalg.norm(pos - nav.goal) < 35.0):
            self.blacklist.append(nav.goal.copy())      # atteint ou inatteignable : on n'y revient pas
            nav.clear_goal()
            self._progress = (f.t, pos.copy())
        if self.phase < 3 and nav.due(f.t):
            nav.replan(f.t, False)
            self._decide(f.t)
        if self.phase == 3:
            nav.clear_goal()
        fwd, lat = nav.command(f)
        return fwd, lat, nav.rotation(), 0

    def _mark(self, f: Frame) -> None:
        pl, th = self.nav.planner, self.nav.pose.theta
        r = np.where(np.isfinite(f.lidar), f.lidar, 300.0)
        a = f.angles + th
        pts = self.nav.pos + r[:, None] * np.stack((np.cos(a), np.sin(a)), 1)
        q = ((pts - pl.origin) / 6.0 - 0.5).round().astype(np.int32)
        cv2.fillPoly(self.seen, [q[:, ::-1].reshape(-1, 1, 2)], 1)

    def _targets(self):
        if self.phase == 1:
            return self.nav.frontiers()
        seen = cv2.dilate(self.seen, np.ones((5, 5), np.uint8)) > 0
        return self.nav.planner.unseen_walls(seen)

    def _decide(self, t) -> None:
        nav = self.nav
        cands = [e for e in self._targets() if not any(np.linalg.norm(e[1] - b) < 45.0 for b in self.blacklist)]
        if not cands:
            self._empty += 1
            nav.clear_goal()
            if t < 30 or self._empty < 4:                # carte encore vide au départ, ou creux passager
                return
            self._empty = 0
            if self.phase == 1:
                self.phase, self.phase2_at = 2, t
                self.blacklist = []
                nav.mode = "libre"
            else:
                self.phase, self.done_at = 3, t
            return
        self._empty = 0
        best = cands[0]
        if nav.goal is not None:                        # on garde le but tant qu'il reste presque aussi proche
            near = [e for e in cands if np.linalg.norm(e[1] - nav.goal) < 60.0]
            if near and near[0][0] < 1.3 * best[0] + 10.0:
                best = near[0]
        nav.set_goal(best[1])
