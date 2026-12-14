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


_DILATE3 = np.ones((3, 3), np.uint8)


class Grid:
    def __init__(self, origin, shape, params: Params, alloc_hits: bool = True, empty_L: bool = False):
        self.p = params
        self.res = params.res
        self.origin = np.asarray(origin, float)
        self.L = np.empty(shape, np.float32) if empty_L else np.zeros(shape, np.float32)
        self.hits = np.zeros(shape, np.float32) if alloc_hits else None  # impacts par case (non saturé) : scanmatch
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
    def insert(self, x: float, y: float, th: float, ranges, angles, mask=None, w: float = 1.0) -> None:
        """Insère un scan pris à la pose (x, y, th). `mask` : rayons sur un corps mobile (ni impact, libre avant)."""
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
        inv_r = 1.0 / self.res
        ox, oy = float(self.origin[0]), float(self.origin[1])
        px0, py0 = (x - ox) * inv_r, (y - oy) * inv_r
        ex = (x + free_d * c - ox) * inv_r
        ey = (y + free_d * s - oy) * inv_r
        Wd, Hd = self.L.shape
        lo0 = max(int(math.floor(min(float(ex.min()), px0))) - 1, 0)
        lo1 = max(int(math.floor(min(float(ey.min()), py0))) - 1, 0)
        hi0 = min(int(math.ceil(max(float(ex.max()), px0))) + 2, Wd)
        hi1 = min(int(math.ceil(max(float(ey.max()), py0))) + 2, Hd)
        if hi0 <= lo0 or hi1 <= lo1:
            return
        pw, ph = hi0 - lo0, hi1 - lo1
        patch = np.zeros((pw, ph), np.uint8)
        # de près, éventail plein (rayons à moins d'une case l'un de l'autre) ; plus loin, seulement le long de chaque
        # rayon : entre deux rayons (7 px à 200 px, 10 à 300) un tiret fin n'est vu par aucun et ne doit pas s'effacer
        fan = np.minimum(free_d, p.free_fan_px)
        scale = float(1 << SHIFT)
        fx = (x + fan * c - ox) * inv_r
        fy = (y + fan * s - oy) * inv_r
        q = np.empty((len(r), 1, 2), np.int32)
        q[:, 0, 0] = np.rint((fy - (lo1 + 0.5)) * scale)
        q[:, 0, 1] = np.rint((fx - (lo0 + 0.5)) * scale)
        cv2.fillPoly(patch, [q], 1, lineType=cv2.LINE_8, shift=SHIFT)  # (col=iy, row=ix)
        far = free_d > fan
        if far.any():
            nfar = int(far.sum())
            segs = np.empty((nfar, 2, 1, 2), np.int32)
            segs[:, 0, 0, 0] = q[far, 0, 0]
            segs[:, 0, 0, 1] = q[far, 0, 1]
            segs[:, 1, 0, 0] = np.rint((ey[far] - (lo1 + 0.5)) * scale)
            segs[:, 1, 0, 1] = np.rint((ex[far] - (lo0 + 0.5)) * scale)
            cv2.polylines(patch, list(segs), False, 1, lineType=cv2.LINE_8, shift=SHIFT)
        sub = self.L[lo0:hi0, lo1:hi1]
        has_hit = bool(hit.any())
        if has_hit:
            rh = r[hit]
            hx = np.floor((x + rh * c[hit] - ox) * inv_r).astype(np.intp)
            hy = np.floor((y + rh * s[hit] - oy) * inv_r).astype(np.intp)
            # les rayons voisins rasent le mur : un scan n'efface pas à côté de ses propres impacts
            qx = hx - lo0
            qy = hy - lo1
            in_p = (qx >= 0) & (qy >= 0) & (qx < pw) & (qy < ph)
            near = np.zeros((pw, ph), np.uint8)
            near[qx[in_p], qy[in_p]] = 1
            patch[cv2.dilate(near, _DILATE3) > 0] = 0
        sub[patch > 0] += p.lo_free * w
        if has_hit:
            inside = (hx >= 0) & (hy >= 0) & (hx < Wd) & (hy < Hd)
            k = hx[inside] * Hd + hy[inside]
            Lf, Hf = self.L.reshape(-1), self.hits.reshape(-1)
            Lf[k] += p.lo_hit * w           # index répétés : ajoutés une seule fois (un impact par case et par scan)
            Hf[k] += w
        np.clip(sub, p.lo_min, p.lo_max, out=sub)
        if has_hit:
            Lf[k] = np.minimum(np.maximum(Lf[k], p.lo_min), p.lo_max)
        self.version += 1


def mask_rescue(ranges, angles, sem):
    """Rayons lidar qui tombent sur le centre de secours : ils restent des murs dans la carte (comme l'agent swarm) ;
    leurs points (Slam.rescue_pts) servent aux postes (handling_wall.py).
    Un rayon sémantique couvre ~10° (35 rayons sur 360°) : on masque ±5,5° autour, à sa distance (±12 px)."""
    r = np.asarray(ranges, float)
    m = np.zeros(r.shape, bool)
    if sem is None or len(sem) == 0:
        return m
    a = np.asarray(angles, float)
    tol = math.radians(5.5)
    two_pi = 2.0 * math.pi
    for row in sem:
        if row[0] != 2.0 or row[1] <= 0:
            continue
        d, ang = float(row[1]), float(row[2])
        da = np.abs((a - ang + math.pi) % two_pi - math.pi)
        m |= (da <= tol) & (np.abs(r - d) < 12.0)
    return m


def mask_bodies(ranges, angles, sem, params: Params):
    """Rayons lidar qui tombent sur un blessé (non porté) ou un drone vu par le sémantique.

    `sem` : tableau (n, 4) = (type, distance, angle, porté) ; type 1 blessé, 3 drone (cf. perf/slam/record.py).
    Un rayon est masqué s'il est dans l'angle couvert par le corps et s'arrête à sa distance : ni bien plus loin, ni sur un
    obstacle devant lui (barreaux, coin de mur)."""
    r = np.asarray(ranges, float)
    m = np.zeros(r.shape, bool)
    if sem is None or len(sem) == 0:
        return m
    a = np.asarray(angles, float)
    bm = params.body_mask_px
    bm2 = 2.0 * bm
    pad = math.radians(2.0)
    two_pi = 2.0 * math.pi
    for row in sem:
        k, d = row[0], row[1]
        if (k != 1.0 and k != 3.0) or d <= 0:
            continue
        d, ang = float(d), float(row[2])
        half = math.atan2(bm, d if d > 1.0 else 1.0) + pad
        da = np.abs((a - ang + math.pi) % two_pi - math.pi)
        m |= (da <= half) & (r < d + bm2) & (r > d - 25.0)
    return m
