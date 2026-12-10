"""Grille d'occupation en log-odds (3 px par case) et insertion d'un scan lidar.

Convention : tableau indexé [ix, iy] (ix selon x, iy selon y), coin de la case (0, 0) en `origin` (monde, px).

Insertion d'un scan (README § 5.7) :
  - libre : jusqu'au point libre de chaque rayon (impact moins `free_margin`, ou portée max moins `far_buffer` sans
    impact, ou avant un corps masqué). Jusqu'à `free_fan_px`, polygone plein (cv2.fillPoly) ; au-delà, un trait par
    rayon : le lidar a 181 rayons tous les 2°, un éventail plein effaçait les murs fins tombés entre deux rayons ;
  - occupé : la case de chaque impact ; un scan ne libère jamais les cases voisines de ses propres impacts.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

from .config import Params

SHIFT = 2                      # cv2.fillPoly : coordonnées en 1/4 de case


class Grid:
    def __init__(self, origin, shape, params: Params):
        self.p = params
        self.res = params.res
        self.origin = np.asarray(origin, float)
        self.L = np.zeros(shape, np.float32)
        self.hits = np.zeros(shape, np.float32)  # impacts par case (non saturé) : champ de recalage (scanmatch.Field)
        self.version = 0                         # incrémenté à chaque insertion (caches des champs de recalage)

    # ------------------------------------------------------------------ coordonnées
    @property
    def shape(self):
        return self.L.shape

    def to_cell_f(self, xy) -> np.ndarray:
        """Monde -> coordonnées de case continues (centre de la case (i, j) en (i + 0,5, j + 0,5))."""
        return (np.asarray(xy, float) - self.origin) / self.res

    def cell_center(self, ix, iy) -> np.ndarray:
        return self.origin + (np.stack((ix, iy), -1) + 0.5) * self.res

    # ------------------------------------------------------------------ insertion
    def insert(self, x: float, y: float, th: float, ranges, angles, mask=None, w: float = 1.0, lock=None) -> None:
        """Insère un scan pris à la pose (x, y, th). `mask` : rayons sur un corps mobile (ni impact, libre avant).
        `lock(ix, iy)` : cases de cette grille qui sont des murs établis de la carte assemblée ; seul un rayon sûr (impact
        proche, bien derrière) les libère : une porte ouverte s'efface, un mur vu de loin ou en biais non."""
        p = self.p
        r = np.asarray(ranges, float)
        a = np.asarray(angles, float) + th
        ok = np.isfinite(r)
        if mask is not None:
            body = np.asarray(mask, bool) & ok
        else:
            body = np.zeros_like(ok)
        hit = ok & ~body & (r < p.hit_max) & (r > p.hit_min)
        free_d = np.where(hit, r - p.free_margin,
                          np.where(body, r - p.body_mask_px, np.minimum(r, p.lidar_max_range) - p.far_buffer))
        free_d = np.where(ok, np.maximum(free_d, 0.0), 0.0)
        c, s = np.cos(a), np.sin(a)
        ends = self.to_cell_f(np.stack((x + free_d * c, y + free_d * s), 1))
        # case-patch englobant tout le libre
        lo = np.floor(np.minimum(ends.min(0), self.to_cell_f((x, y)))).astype(int) - 1
        hi = np.ceil(np.maximum(ends.max(0), self.to_cell_f((x, y)))).astype(int) + 2
        lo = np.maximum(lo, 0)
        hi = np.minimum(hi, np.array(self.L.shape))
        if np.any(hi <= lo):
            return
        patch = np.zeros((hi[0] - lo[0], hi[1] - lo[1]), np.uint8)
        # de près, éventail plein (rayons à moins d'une case l'un de l'autre) ; plus loin, seulement le long de chaque
        # rayon : entre deux rayons (7 px à 200 px, 10 à 300) un tiret fin n'est vu par aucun et ne doit pas s'effacer
        fan = np.minimum(free_d, p.free_fan_px)
        poly = self.to_cell_f(np.stack((x + fan * c, y + fan * s), 1))
        q = np.round((poly - lo - 0.5) * (1 << SHIFT)).astype(np.int32)   # centre de la case i = i + 0,5
        cv2.fillPoly(patch, [q[:, ::-1].reshape(-1, 1, 2)], 1, lineType=cv2.LINE_8, shift=SHIFT)  # (col=iy, row=ix)
        far = free_d > fan
        if far.any():
            segs = np.stack((poly[far], ends[far]), 1)                  # (n, 2 bouts, (ix, iy))
            segs = np.round((segs - lo - 0.5) * (1 << SHIFT)).astype(np.int32)[:, :, ::-1]
            cv2.polylines(patch, list(segs.reshape(-1, 2, 1, 2)), False, 1, lineType=cv2.LINE_8, shift=SHIFT)
        sub = self.L[lo[0]:hi[0], lo[1]:hi[1]]
        if hit.any():
            hc = np.floor(self.to_cell_f(np.stack((x + r[hit] * c[hit], y + r[hit] * s[hit]), 1))).astype(np.intp)
            # les rayons voisins rasent le mur : un scan n'efface pas à côté de ses propres impacts
            q_ = hc - lo
            q_ = q_[(q_ >= 0).all(1) & (q_[:, 0] < patch.shape[0]) & (q_[:, 1] < patch.shape[1])]
            near = np.zeros(patch.shape, np.uint8)
            near[q_[:, 0], q_[:, 1]] = 1
            patch[cv2.dilate(near, np.ones((3, 3), np.uint8)) > 0] = 0
        if lock is not None and patch.any():
            ii, jj = np.nonzero(patch)
            locked = lock(ii + lo[0], jj + lo[1])
            if locked.any():
                sure = np.zeros(patch.shape, np.uint8)
                ray = hit & (r < p.lock_sure_px)
                if ray.any():
                    s0 = np.repeat(self.to_cell_f((x, y))[None], int(ray.sum()), 0)
                    segs = np.stack((s0, ends[ray]), 1)
                    segs = np.round((segs - lo - 0.5) * (1 << SHIFT)).astype(np.int32)[:, :, ::-1]
                    cv2.polylines(sure, list(segs.reshape(-1, 2, 1, 2)), False, 1, lineType=cv2.LINE_8, shift=SHIFT)
                drop = locked & (sure[ii, jj] == 0)
                patch[ii[drop], jj[drop]] = 0
        sub[patch > 0] += p.lo_free * w
        if hit.any():
            Wd, Hd = self.L.shape
            inside = (hc[:, 0] >= 0) & (hc[:, 1] >= 0) & (hc[:, 0] < Wd) & (hc[:, 1] < Hd)
            k = hc[inside, 0] * Hd + hc[inside, 1]
            Lf, Hf = self.L.reshape(-1), self.hits.reshape(-1)
            Lf[k] += p.lo_hit * w           # index répétés : ajoutés une seule fois (un impact par case et par scan)
            Hf[k] += w
        np.clip(sub, p.lo_min, p.lo_max, out=sub)
        if hit.any():
            Lf[k] = np.minimum(np.maximum(Lf[k], p.lo_min), p.lo_max)
        self.version += 1


def mask_bodies(ranges, angles, sem, params: Params):
    """Rayons lidar qui tombent sur un blessé (non porté) ou un drone vu par le sémantique.

    `sem` : tableau (n, 4) = (type, distance, angle, porté) ; type 1 blessé, 3 drone (cf. perf/slam/record.py).
    Un rayon est masqué s'il est dans l'angle couvert par le corps et s'arrête à sa distance : ni bien plus loin, ni sur un
    obstacle devant lui (barreaux, coin de mur)."""
    r = np.asarray(ranges, float)
    a = np.asarray(angles, float)
    m = np.zeros(r.shape, bool)
    if sem is None:
        return m
    for k, d, ang, grasped in np.asarray(sem, float):
        if k not in (1.0, 3.0) or d <= 0 or grasped > 0.5:
            continue
        half = math.atan2(params.body_mask_px, max(d, 1.0))
        da = np.abs((a - ang + math.pi) % (2 * math.pi) - math.pi)
        m |= (da <= half + math.radians(2.0)) & (r < d + 2 * params.body_mask_px) & (r > d - 25.0)
    return m
