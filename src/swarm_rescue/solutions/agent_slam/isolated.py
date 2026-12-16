"""Petits groupes de points lidar isolés : corps (blessé, drone) vu de loin, ou vrai petit obstacle ?

Le capteur sémantique porte à 200 px, le lidar à 300. Tant qu'on n'est pas fixé (même idée que les amas suspects de
swarm), le groupe est CACHÉ de la carte et du recalage, mais ses points restent dans les sous-cartes : rien n'est perdu.
Regardé à moins de CHECK sans que rien ne soit reconnu : c'est un mur (petit obstacle piège), il réapparaît.
Reconnu comme corps : il reste caché tant qu'on le reconnaît ; revu de près sans rien reconnaître, il devient mur.
Il n'y a pas de doute sur un groupe né à moins de BORN_WALL, et un mur déjà affiché n'est jamais effacé par un rond.

CHECK est la portée de la couche couverture (gridmap.COV_SEM_R) : ce que la couverture dit « vu au sémantique » (et
que les frontières ne visitent plus) ne peut pas rester en doute pour toujours. apply() lit donc aussi la couverture
autour de chaque doute : passé tout près (COV_BODY au pas même) ou vu SEEN fois à portée sémantique depuis sa
naissance sans qu'aucun corps n'y soit reconnu, c'est un mur.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

from .gridmap import COV_BODY, COV_SCALE, COV_SEM_R

JUMP = 10.0             # px : saut de distance entre deux rayons voisins = deux objets
SMALL = 36.0            # px : largeur maximale d'un corps
BEHIND = 15.0           # px : isolé si le fond est au moins aussi loin derrière, des deux côtés
RAD_MAX = 23.0          # px : rayon maximal du disque d'un groupe
CHECK = COV_SEM_R       # px : portée sémantique de la couverture (frontières) : un doute plus près se résout
BORN_WALL = 120.0       # px : à cette distance le sémantique (35 rayons, ~10°) ne rate pas un corps (écart < 22 px)
SEEN = 15               # pas où on le voit de près sans rien reconnaître : c'est un mur
RING = 6.0              # px : couverture lue jusqu'à rad + RING du centre (la case de l'impact n'est jamais libre)

DOUBT, BODY, WALL = 0, 1, 2


def segments(r, hit):
    """Groupes de rayons voisins sur un même objet : [(indices, isolé)]."""
    n = len(r)
    same = hit & hit[np.arange(n) - 1] & (np.abs(r - r[np.arange(n) - 1]) < JUMP)       # i continue i-1
    out = []
    for s in np.flatnonzero(hit & ~same):
        idx = [s]
        j = (s + 1) % n
        while same[j] and j != s:
            idx.append(j)
            j = (j + 1) % n
        iso = all(not hit[k] or r[k] > r[e] + BEHIND for k, e in (((s - 1) % n, idx[0]), (j, idx[-1])))
        out.append((np.array(idx), iso))
    return out


class IsolatedFilter:
    def __init__(self):
        self.c = np.zeros((0, 2))               # centre des impacts de chaque groupe
        self.rad = np.zeros(0)
        self.state = np.zeros(0, int)
        self.near = np.zeros(0, int)
        self.seen = np.zeros(0, int)            # dernier pas où le lidar a touché le groupe
        self.born_t = np.zeros(0, int)          # pas de simulation à sa naissance (couverture : vues d'après)
        self.sem_t = np.zeros(0, int)           # dernier cov_t compté autour de lui
        self.sem_n = np.zeros(0, int)           # vues à portée sémantique (couverture) depuis sa naissance
        self.sim_t = 0                          # dernier pas de simulation connu (apply)
        self.t = 0
        self.changed: list = []                 # disques (centre, rayon) à redessiner
        self.shown = None                       # cases noires du dernier dessin : un rond ne les efface pas
        self.cells: list = []                   # cases de la carte de chaque disque (None : à recalculer)

    def __call__(self, pose, lidar, angles, body, scan=None) -> np.ndarray:
        """pose : (x, y, cap) global prévu ; body : rayons sur un corps reconnu. -> rayons à ne pas recaler."""
        self.t += 1
        pos = np.array(pose[:2], float)
        px0, py0 = float(pos[0]), float(pos[1])
        if scan is not None:
            r, hit, P, segs = scan
        else:
            r = np.asarray(lidar, float)
            hit = np.isfinite(r) & (r < 292.0)
            r = np.where(hit, r, 1e4)
            a = angles + pose[2]
            P = np.column_stack((px0 + r * np.cos(a), py0 + r * np.sin(a)))
            segs = segments(r, hit)
        Px, Py = P[:, 0], P[:, 1]
        for idx, iso in segs:
            if not iso:
                continue
            i0, i1 = int(idx[0]), int(idx[-1])
            width = math.hypot(float(Px[i1] - Px[i0]), float(Py[i1] - Py[i0]))
            if width > SMALL:
                continue
            cx, cy = float(Px[idx].mean()), float(Py[idx].mean())
            c = np.array((cx, cy))
            rad = width * 0.5 + 5.0
            if len(self.c):                     # disques qui se chevauchent : le même objet vu sous un autre angle
                dc = np.hypot(self.c[:, 0] - cx, self.c[:, 1] - cy)
                i = int(np.argmin(dc - self.rad))
                if float(dc[i]) < max(float(self.rad[i]), rad):     # centres l'un dans l'autre
                    if self.state[i] != WALL:
                        self.changed.append((self.c[i].copy(), float(self.rad[i])))
                        self.c[i] = 0.4 * self.c[i] + 0.6 * c                  # la dernière vue compte le plus
                        self.rad[i] = min(max(float(self.rad[i]), rad), RAD_MAX)
                        self.cells[i] = None
                        self.changed.append((self.c[i].copy(), float(self.rad[i])))
                    continue
            self.changed.append((c, rad))
            self.c = np.vstack((self.c, c))
            self.rad = np.append(self.rad, rad)
            born = (BODY if float(body[idx].mean()) > 0.5
                    else WALL if math.hypot(cx - px0, cy - py0) < BORN_WALL else DOUBT)
            self.state = np.append(self.state, born)
            self.near = np.append(self.near, 0)
            self.seen = np.append(self.seen, self.t)
            self.born_t = np.append(self.born_t, self.sim_t + 1)    # cov_t vaut t + 1
            self.sem_t = np.append(self.sem_t, self.sim_t + 1)
            self.sem_n = np.append(self.sem_n, 0)
            self.cells.append(None)
        mask = np.zeros(len(r), bool)
        if not len(self.c):
            return mask
        d = np.hypot(self.c[:, 0] - px0, self.c[:, 1] - py0)
        near_c = np.flatnonzero(d < 305.0 + self.rad)
        if not len(near_c):
            return mask
        hit_i = np.flatnonzero(hit)
        if not len(hit_i):
            return mask
        Pxh, Pyh = Px[hit_i], Py[hit_i]
        cn = self.c[near_c]
        r_lim2 = (self.rad[near_c] + 3.0) ** 2
        dx = Pxh[None, :] - cn[:, 0:1]
        dy = Pyh[None, :] - cn[:, 1:2]
        on_h = (dx * dx + dy * dy) < r_lim2[:, None]
        any_h = on_h.any(1)
        if any_h.any():
            self.seen[near_c[any_h]] = self.t
            body_h = body[hit_i]
            for j in np.flatnonzero(any_h):
                i = int(near_c[j])
                if self.state[i] == WALL:
                    continue
                row = on_h[j]
                if float(body_h[row].mean()) > 0.5:
                    self.state[i] = BODY
                    self.near[i] = 0
                elif float(d[i]) < CHECK:
                    self.near[i] += 1
                    if self.near[i] >= SEEN:
                        self.state[i] = WALL
                        self.changed.append((self.c[i].copy(), float(self.rad[i])))
            keep_m = self.state[near_c] != WALL
            if keep_m.any():
                mask[hit_i] = on_h[keep_m].any(0)
        return mask

    def promote(self, cov_cls, cov_t, origin, res, t) -> None:
        """Doutes résolus par la couverture 6 px (gridmap, origine = celle de la carte) : COV_BODY vue à ce pas
        autour du doute (le drone y est, à < 55 px) ou SEEN vues à portée sémantique depuis sa naissance -> mur."""
        self.sim_t = int(t)
        if cov_cls is None or not len(self.c):
            return
        tick = int(t) + 1
        cres = res * COV_SCALE
        W, H = cov_cls.shape
        ox, oy = float(origin[0]), float(origin[1])
        for i in np.flatnonzero(self.state == DOUBT):
            cx, cy = float(self.c[i, 0]), float(self.c[i, 1])
            rr = float(self.rad[i]) + RING
            x0, x1 = max(int((cx - rr - ox) / cres), 0), min(int((cx + rr - ox) / cres) + 1, W)
            y0, y1 = max(int((cy - rr - oy) / cres), 0), min(int((cy + rr - oy) / cres) + 1, H)
            if x1 <= x0 or y1 <= y0:
                continue
            gx = ox + (np.arange(x0, x1) + 0.5) * cres - cx
            gy = oy + (np.arange(y0, y1) + 0.5) * cres - cy
            disc = (gx * gx)[:, None] + (gy * gy)[None, :] <= rr * rr
            cc = cov_cls[x0:x1, y0:y1][disc]
            ct = cov_t[x0:x1, y0:y1][disc]
            if not len(ct):
                continue
            tmax = int(ct.max())
            if tmax > self.sem_t[i] and tmax > self.born_t[i]:
                self.sem_t[i] = tmax
                self.sem_n[i] += 1
            if bool(((cc == COV_BODY) & (ct == tick)).any()) or self.sem_n[i] >= SEEN:
                self.state[i] = WALL
                self.changed.append((self.c[i].copy(), float(self.rad[i])))

    def apply(self, L, origin, res, lo_occ, cov_cls=None, cov_t=None, t=None) -> list:
        """Cache de la carte les groupes en doute ou reconnus comme corps ; oublie ceux qui n'ont plus aucune case mur
        (corps parti, vu à travers). Avec la couverture (cov_cls, cov_t, pas t) : promeut d'abord les doutes qu'elle
        résout (promote). -> boîtes de cases à redessiner."""
        if t is not None:
            self.promote(cov_cls, cov_t, origin, res, t)
        W, H = L.shape
        ox, oy = float(origin[0]), float(origin[1])
        inv_r = 1.0 / res

        def box(c, rad):
            lo0 = max(int((float(c[0]) - rad - ox) * inv_r), 0)
            lo1 = max(int((float(c[1]) - rad - oy) * inv_r), 0)
            hi0 = min(int((float(c[0]) + rad - ox) * inv_r) + 2, W)
            hi1 = min(int((float(c[1]) + rad - oy) * inv_r) + 2, H)
            return lo0, lo1, hi0, hi1

        def disc(c, rad):                      # indices à plat des cases du disque
            lo0, lo1, hi0, hi1 = box(c, rad)
            if hi0 <= lo0 or hi1 <= lo1:
                return np.zeros(0, np.intp)
            gx = np.arange(lo0, hi0, dtype=np.intp)
            gy = np.arange(lo1, hi1, dtype=np.intp)
            dx = ox + (gx + 0.5) * res - float(c[0])
            dy = oy + (gy + 0.5) * res - float(c[1])
            inside = (dx * dx)[:, None] + (dy * dy)[None, :] <= rad * rad
            ix, iy = np.nonzero(inside)
            return (gx[ix] * H + gy[iy])

        out = []
        for c, rad in self.changed:
            lo0, lo1, hi0, hi1 = box(c, rad)
            if hi0 > lo0 and hi1 > lo1:
                out.append((lo0, hi0, lo1, hi1))
        self.changed = []
        n = len(self.c)
        if not n:
            self.shown = L > lo_occ
            return out
        for i in range(n):
            if self.cells[i] is None:
                self.cells[i] = disc(self.c[i], float(self.rad[i]))
        idx = np.concatenate(self.cells)
        owner = np.repeat(np.arange(n), [len(c) for c in self.cells])
        flat = L.reshape(-1)
        occ = flat[idx] > 0
        full = np.bincount(owner[occ], minlength=n) > 0
        hide = occ & (self.state[owner] != WALL)
        if self.shown is not None and hide.any():     # à une case près : les poses corrigées décalent les murs
            h_idx = idx[hide]
            hx, hy = h_idx // H, h_idx % H
            sh = self.shown
            W1, H1 = W - 1, H - 1
            xm = np.maximum(hx - 1, 0)
            xp = np.minimum(hx + 1, W1)
            ym = np.maximum(hy - 1, 0)
            yp = np.minimum(hy + 1, H1)
            kb = (sh[hx, hy] | sh[xm, hy] | sh[xp, hy]
                  | sh[hx, ym] | sh[hx, yp]
                  | sh[xm, ym] | sh[xm, yp] | sh[xp, ym] | sh[xp, yp])
            flat[h_idx[~kb]] = 0.0
        else:
            flat[idx[hide]] = 0.0
        self.shown = L > lo_occ
        keep = full | (self.t - self.seen <= 10)
        if not keep.all():
            (self.c, self.rad, self.state, self.near, self.seen, self.born_t, self.sem_t,
             self.sem_n) = (a[keep] for a in (self.c, self.rad, self.state, self.near, self.seen, self.born_t,
                                               self.sem_t, self.sem_n))
            self.cells = [c for c, k in zip(self.cells, keep) if k]
        return out
