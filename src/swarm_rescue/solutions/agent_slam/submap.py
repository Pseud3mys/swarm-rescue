"""Sous-cartes 3 px (README § 5.3).

Une sous-carte est une grille carrée centrée sur la pose du drone à sa création (son ancre), alignée sur le repère
monde de ce moment. Deux sous-cartes sont actives à la fois (principe de Cartographer) :
  - chaque scan inséré va dans les deux ;
  - on recale sur la plus ancienne (la plus remplie) ;
  - une nouvelle est ouverte quand le drone s'est éloigné de `submap_half / 6` de l'ancre de la plus récente, ou
    après `submap_scans` insertions ;
  - une sous-carte est finie (plus rien n'y est écrit) quand le drone s'est éloigné de `submap_half / 3` de son ancre
    ou après 2 x `submap_scans` insertions : ses scans restent alors entièrement dans sa grille (portée lidar 300 px).
Étape 2 : chaque sous-carte gardera son ancre « à la création » et son ancre corrigée par le graphe ; la carte globale
sera l'assemblage des sous-cartes déplacées.
"""
from __future__ import annotations

import math

import numpy as np

from .config import Params
from .gridmap import COV_SCALE, Grid
from .scanmatch import Field


class Submap:
    def __init__(self, sid: int, anchor, params: Params, t: int, sig=(0.0, 0.0)):
        self.id = sid
        self.sig = sig                                      # (px, rad) : incertitude de la pose à la création
        self.anchor = np.asarray(anchor, float)           # (x, y, th) à la création
        self.t0 = t
        h = params.submap_half
        n = int(math.ceil(2 * h / params.res))
        n += (-n) % COV_SCALE                               # multiple de COV_SCALE : couche couverture sans reste
        self.grid = Grid((anchor[0] - h, anchor[1] - h), (n, n), params, alloc_cov=True)
        self.field = Field(params)
        self.n_scans = 0
        self.finished = False
        self.finalized = False
        self.redundant = False
        self.keep_loop = False
        self.nodes: list = []                               # (t, x, y, th) des scans insérés (étape 2)

    def dist(self, x, y) -> float:
        return math.hypot(x - self.anchor[0], y - self.anchor[1])


class SubmapSet:
    def __init__(self, params: Params):
        self.p = params
        self.all: list[Submap] = []
        self.active: list[Submap] = []
        self.pending_fin: list[Submap] = []

    def reference(self):
        """Sous-carte sur laquelle recaler : la plus ancienne des actives qui a assez de scans."""
        for s in self.active:
            if s.n_scans >= 3:
                return s
        return None

    def insert(self, t, x, y, th, ranges, angles, mask, sig=(0.0, 0.0)) -> list[Submap]:
        p = self.p
        if not self.active or (self.active[-1].dist(x, y) > p.submap_half / 6
                               or self.active[-1].n_scans >= p.submap_scans):
            s = Submap(len(self.all), (x, y, th), p, t, sig)
            self.all.append(s)
            self.active.append(s)
        for s in self.active:
            s.grid.insert(x, y, th, ranges, angles, mask, t=t)
            s.n_scans += 1
            s.nodes.append((t, x, y, th))
        done: list[Submap] = []
        for s in list(self.active):
            if len(self.active) > 1 and (s.dist(x, y) > p.submap_half / 3 or s.n_scans >= 2 * p.submap_scans):
                s.finished = True
                s.grid.compact()
                s.field.clear()
                self.active.remove(s)
                self.pending_fin.append(s)
                done.append(s)
        return done
