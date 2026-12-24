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
COV_SCALE = 2                  # couche couverture sous-échantillonnée x2 (6 px, alignée sur route/frontières)
COV_NONE = 0                   # jamais vu
COV_LIDAR = 1                  # vu au lidar seul (> COV_SEM_R)
COV_SEM = 2                    # vu à portée sémantique (<= COV_SEM_R, ~185 px)
COV_BODY = 3                   # traversé par le corps du drone (<= COV_BODY_R)
COV_SEM_R = 185.0              # px : portée sémantique / ExploredMap (~200 px, avec marge)
COV_BODY_R = 24.0              # px : rayon de passage physique du corps


_DILATE3 = np.ones((3, 3), np.uint8)


def _used_box(arr):
    """Boîte (ix0, ix1, iy0, iy1) des cases non nulles d'un tableau 2D, ou None."""
    nz = arr != 0
    rows = np.flatnonzero(nz.any(axis=1))
    if len(rows) == 0:
        return None
    cols = np.flatnonzero(nz.any(axis=0))
    return int(rows[0]), int(rows[-1]) + 1, int(cols[0]), int(cols[-1]) + 1


def _pack_L_crop(sub: np.ndarray):
    """Compacte un crop 2D de log-odds en (fmt, q_ro, scale) sans perte :
    int8 (échelle 0,1) si les valeurs sont dans [-12,7, +12,7] et multiples de 0,1 à 1e-4 près,
    sinon repli float32. Retourne toujours un tableau contigu writeable=False."""
    scaled = sub.astype(np.float32, copy=False) * np.float32(10.0)
    r = np.rint(scaled)
    if np.all(np.abs(scaled - r) <= 1e-3) and float(r.min()) >= -127.0 and float(r.max()) <= 127.0:
        q = np.ascontiguousarray(r, dtype=np.int8)
        q.setflags(write=False)
        return "i8_01", q, 0.1
    q = np.ascontiguousarray(sub, dtype=np.float32)
    q.setflags(write=False)
    return "f32", q, 1.0


def _pack_cov_t_crop(sub: np.ndarray):
    """Compacte un crop 2D de cov_t en (fmt, q_ro) : uint16 si dans [0, 65535], sinon repli int32."""
    if int(sub.min()) >= 0 and int(sub.max()) <= 65535:
        q = np.ascontiguousarray(sub, dtype=np.uint16)
        q.setflags(write=False)
        return "u16", q
    q = np.ascontiguousarray(sub, dtype=np.int32)
    q.setflags(write=False)
    return "i32", q


class Grid:
    def __init__(self, origin, shape, params: Params, alloc_hits: bool = True, empty_L: bool = False,
                 alloc_cov: bool = False):
        self.p = params
        self.res = params.res
        self.origin = np.asarray(origin, float)
        self._shape = tuple(int(v) for v in shape)
        self._L = np.empty(self._shape, np.float32) if empty_L else np.zeros(self._shape, np.float32)
        self._hits = np.zeros(self._shape, np.float32) if alloc_hits else None  # impacts par case (non saturé) : scanmatch
        if alloc_cov:
            cshape = (self._shape[0] // COV_SCALE, self._shape[1] // COV_SCALE)
            self._cshape = cshape
            self._cov_cls = np.zeros(cshape, np.uint8)   # 0=non vu, 1=lidar, 2=sémantique, 3=traversé
            self._cov_t = np.zeros(cshape, np.int32)     # dernier pas vu à portée sémantique / traversé (t+1, 0=jamais)
        else:
            self._cshape = None
            self._cov_cls = None
            self._cov_t = None
        self._compacted = False
        self._L_pack = None        # (fmt, box, q_ro, scale) ou None si tout nul
        self._hits_pack = None     # ("empty",) | ("coo_u16", idx_i32, val_u16) | ("coo_f32", idx_i32, val_f32) | None
        self._cov_cls_pack = None  # (cbox, q_u8_ro) ou None si tout nul
        self._cov_t_pack = None    # (fmt, tbox, q_ro) ou None si tout nul
        self.version = 0                         # incrémenté à chaque insertion (caches des champs de recalage)

    # ------------------------------------------------------------------ compaction & propriétés
    @property
    def is_compacted(self) -> bool:
        return self._compacted

    @property
    def has_cov(self) -> bool:
        return self._cshape is not None

    @property
    def has_hits(self) -> bool:
        return self._hits is not None or self._hits_pack is not None

    @property
    def L(self):
        if self._L is not None:
            return self._L
        out = np.zeros(self._shape, np.float32)
        if self._L_pack is not None:
            fmt, (x0, x1, y0, y1), q, scale = self._L_pack
            out[x0:x1, y0:y1] = q if (fmt == "f32" and scale == 1.0) else q.astype(np.float32) * np.float32(scale)
        return out

    @L.setter
    def L(self, val):
        self._uncompact_if_needed(skip="L")
        self._L = val
        if val is not None:
            self._shape = tuple(int(v) for v in val.shape)
        self._L_pack = None

    @property
    def hits(self):
        if not self._compacted:
            return self._hits
        if self._hits_pack is None:
            return None
        out = np.zeros(self._shape, np.float32)
        if self._hits_pack[0] != "empty":
            _, ii, vv = self._hits_pack
            out.reshape(-1)[ii] = vv
        return out

    @hits.setter
    def hits(self, val):
        self._uncompact_if_needed(skip="hits")
        self._hits = val
        self._hits_pack = None

    @property
    def cov_cls(self):
        if not self._compacted:
            return self._cov_cls
        if self._cshape is None:
            return None
        out = np.zeros(self._cshape, np.uint8)
        if self._cov_cls_pack is not None:
            (x0, x1, y0, y1), q = self._cov_cls_pack
            out[x0:x1, y0:y1] = q
        return out

    @cov_cls.setter
    def cov_cls(self, val):
        self._uncompact_if_needed(skip="cov_cls")
        self._cov_cls = val
        self._cshape = None if val is None else tuple(int(v) for v in val.shape)
        self._cov_cls_pack = None

    @property
    def cov_t(self):
        if not self._compacted:
            return self._cov_t
        if self._cshape is None:
            return None
        out = np.zeros(self._cshape, np.int32)
        if self._cov_t_pack is not None:
            _, (x0, x1, y0, y1), q = self._cov_t_pack
            out[x0:x1, y0:y1] = q
        return out

    @cov_t.setter
    def cov_t(self, val):
        self._uncompact_if_needed(skip="cov_t")
        self._cov_t = val
        self._cov_t_pack = None

    def _uncompact_if_needed(self, skip: str = "") -> None:
        if not self._compacted:
            return
        if skip != "L":
            self._L = self.L
            self._L_pack = None
        if skip != "hits":
            self._hits = self.hits
            self._hits_pack = None
        if skip != "cov_cls":
            self._cov_cls = self.cov_cls
            self._cov_cls_pack = None
        if skip != "cov_t":
            self._cov_t = self.cov_t
            self._cov_t_pack = None
        self._compacted = False

    def compact(self) -> None:
        """Compacte une grille finie sans zlib en tableaux serrés read-only (writeable=False)."""
        if self._compacted:
            return
        self._shape = tuple(int(v) for v in self._L.shape)
        box = _used_box(self._L)
        if box is None:
            self._L_pack = None
        else:
            fmt, q, scale = _pack_L_crop(self._L[box[0]:box[1], box[2]:box[3]])
            self._L_pack = (fmt, box, q, scale)
        self._L = None

        if self._hits is not None:
            idx = np.flatnonzero(self._hits)
            if idx.size == 0:
                self._hits_pack = ("empty",)
            else:
                vals = self._hits.reshape(-1)[idx]
                ii = idx.astype(np.int32)
                r = np.rint(vals)
                if np.all(vals >= 0.0) and np.all(vals <= 65535.0) and np.all(np.abs(vals - r) <= 1e-4):
                    vv = r.astype(np.uint16)
                    ii.setflags(write=False)
                    vv.setflags(write=False)
                    self._hits_pack = ("coo_u16", ii, vv)
                else:
                    vv = vals.astype(np.float32)
                    ii.setflags(write=False)
                    vv.setflags(write=False)
                    self._hits_pack = ("coo_f32", ii, vv)
            self._hits = None
        else:
            self._hits_pack = None

        if self._cov_cls is not None:
            self._cshape = tuple(int(v) for v in self._cov_cls.shape)
            cbox = _used_box(self._cov_cls)
            if cbox is None:
                self._cov_cls_pack = None
            else:
                q = np.ascontiguousarray(self._cov_cls[cbox[0]:cbox[1], cbox[2]:cbox[3]], dtype=np.uint8)
                q.setflags(write=False)
                self._cov_cls_pack = (cbox, q)
            self._cov_cls = None
        else:
            self._cshape = None
            self._cov_cls_pack = None

        if self._cov_t is not None:
            tbox = _used_box(self._cov_t)
            if tbox is None:
                self._cov_t_pack = None
            else:
                fmt, q = _pack_cov_t_crop(self._cov_t[tbox[0]:tbox[1], tbox[2]:tbox[3]])
                self._cov_t_pack = (fmt, tbox, q)
            self._cov_t = None
        else:
            self._cov_t_pack = None

        self._compacted = True

    def L_crop(self):
        """Retourne (box, q_ro, scale) pour les cases non nulles de L, ou None si vide.
        Zéro copie si la grille est déjà compactée."""
        if self._compacted:
            if self._L_pack is None:
                return None
            return self._L_pack[1], self._L_pack[2], self._L_pack[3]
        box = _used_box(self._L)
        if box is None:
            return None
        _, q, scale = _pack_L_crop(self._L[box[0]:box[1], box[2]:box[3]])
        return box, q, scale

    def cov_crop(self):
        """Retourne (cbox, q_u8_ro) pour les cases non nulles de cov_cls, ou None.
        Zéro copie si la grille est déjà compactée."""
        if self._compacted:
            return self._cov_cls_pack
        if self._cov_cls is None:
            return None
        cbox = _used_box(self._cov_cls)
        if cbox is None:
            return None
        q = np.ascontiguousarray(self._cov_cls[cbox[0]:cbox[1], cbox[2]:cbox[3]], dtype=np.uint8)
        q.setflags(write=False)
        return cbox, q

    def cov_t_crop(self):
        """Retourne (tbox, q_ro) pour les cases non nulles de cov_t, ou None.
        Zéro copie si la grille est déjà compactée."""
        if self._compacted:
            if self._cov_t_pack is None:
                return None
            return self._cov_t_pack[1], self._cov_t_pack[2]
        if self._cov_t is None:
            return None
        tbox = _used_box(self._cov_t)
        if tbox is None:
            return None
        _, q = _pack_cov_t_crop(self._cov_t[tbox[0]:tbox[1], tbox[2]:tbox[3]])
        return tbox, q

    def clear_data(self) -> None:
        """Libère toutes les données stockées d'une sous-carte finie écartée (redondante)."""
        self._L = None
        self._hits = None
        self._cov_cls = None
        self._cov_t = None
        self._L_pack = None
        self._hits_pack = ("empty",) if self._hits_pack is not None else None
        self._cov_cls_pack = None
        self._cov_t_pack = None
        self._compacted = True

    # ------------------------------------------------------------------ coordonnées
    @property
    def shape(self):
        return self._shape

    def to_cell_f(self, xy) -> np.ndarray:
        """Monde -> coordonnées de case continues (centre de la case (i, j) en (i + 0,5, j + 0,5))."""
        return (np.asarray(xy, float) - self.origin) / self.res

    def cell_center(self, ix, iy) -> np.ndarray:
        return self.origin + (np.stack((ix, iy), -1) + 0.5) * self.res

    # ------------------------------------------------------------------ insertion
    def insert(self, x: float, y: float, th: float, ranges, angles, mask=None, w: float = 1.0, t: int = 0) -> None:
        """Insère un scan pris à la pose (x, y, th). `mask` : rayons sur un corps mobile (ni impact, libre avant)."""
        if self._compacted:
            raise RuntimeError("Impossible d'insérer un scan dans une Grid compactée")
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
        Wd, Hd = self._L.shape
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
        sub = self._L[lo0:hi0, lo1:hi1]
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
            Lf = self._L.reshape(-1)
            Lf[k] += p.lo_hit * w           # index répétés : ajoutés une seule fois (un impact par case et par scan)
            if self._hits is not None:       # carte globale : pas de compteur d'impacts (alloc_hits=False)
                self._hits.reshape(-1)[k] += w
        np.clip(sub, p.lo_min, p.lo_max, out=sub)
        if has_hit:
            Lf[k] = np.minimum(np.maximum(Lf[k], p.lo_min), p.lo_max)
        if self._cov_cls is not None:
            self._insert_cov(patch, lo0, lo1, hi0, hi1, px0, py0, t)
        self.version += 1

    def _insert_cov(self, patch, lo0, lo1, hi0, hi1, px0, py0, t) -> None:
        """Couche couverture 6 px de ce scan, dérivée du libre 3 px qu'il vient de tracer (`patch`, cases [lo0:hi0,
        lo1:hi1]) : pooling 2 x 2 exact (OU) sur des bornes paires, puis classes par distance au drone, seulement sur
        les cases vues libres. Pas d'éventail ni de disque tracés à part : rien ne passe derrière un mur fin."""
        CW, CH = self._cov_cls.shape
        S = COV_SCALE
        clo0, clo1 = lo0 // S, lo1 // S
        chi0 = min((hi0 + S - 1) // S, CW)
        chi1 = min((hi1 + S - 1) // S, CH)
        if chi0 <= clo0 or chi1 <= clo1:
            return
        cpw, cph = chi0 - clo0, chi1 - clo1
        # patch recalé sur la grille paire : case fine (lo0 + i) -> case grossière (lo0 + i) // S
        fx0, fy0 = clo0 * S, clo1 * S
        P = np.zeros((cpw * S, cph * S), np.uint8)
        ax0, ay0 = lo0 - fx0, lo1 - fy0
        bx = min(hi0 - lo0, cpw * S - ax0)
        by = min(hi1 - lo1, cph * S - ay0)
        P[ax0:ax0 + bx, ay0:ay0 + by] = patch[:bx, :by]
        seen = P.reshape(cpw, S, cph, S).max(axis=(1, 3)) > 0
        if not seen.any():
            return
        c_patch = seen.astype(np.uint8)                              # COV_LIDAR
        # distance (px) du centre de chaque case grossière au drone
        cr = self.res * S
        dx = (np.arange(clo0, chi0, dtype=np.float32) + 0.5) * cr - px0 * self.res
        dy = (np.arange(clo1, chi1, dtype=np.float32) + 0.5) * cr - py0 * self.res
        d2 = dx[:, None] ** 2 + dy[None, :] ** 2
        c_patch[seen & (d2 <= COV_SEM_R * COV_SEM_R)] = COV_SEM
        c_patch[seen & (d2 <= COV_BODY_R * COV_BODY_R)] = COV_BODY
        cc_sub = self._cov_cls[clo0:chi0, clo1:chi1]
        np.maximum(cc_sub, c_patch, out=cc_sub)
        vis_sem = c_patch >= COV_SEM
        if vis_sem.any():
            ct_sub = self._cov_t[clo0:chi0, clo1:chi1]
            ct_sub[vis_sem] = np.maximum(ct_sub[vis_sem], int(t) + 1)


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
