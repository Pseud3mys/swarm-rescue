"""Petits groupes de points lidar isolés : corps (blessé, drone) vu de loin, ou vrai petit obstacle ?

Le capteur sémantique porte à 200 px, le lidar à 300. Tant qu'on n'est pas fixé (même idée que les amas suspects de
swarm), le groupe est CACHÉ de la carte et du recalage, mais ses points restent dans les sous-cartes : rien n'est perdu.
Regardé à moins de CHECK sans que rien ne soit reconnu : c'est un mur (petit obstacle piège), il réapparaît.
Reconnu comme corps : il reste caché tant qu'on le reconnaît ; revu de près sans rien reconnaître, il devient mur.
Il n'y a pas de doute sur un groupe né à moins de CHECK, et un mur déjà affiché n'est jamais effacé par un rond.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

JUMP = 10.0             # px : saut de distance entre deux rayons voisins = deux objets
SMALL = 36.0            # px : largeur maximale d'un corps
BEHIND = 15.0           # px : isolé si le fond est au moins aussi loin derrière, des deux côtés
RAD_MAX = 23.0          # px : rayon maximal du disque d'un groupe
CHECK = 140.0           # px : à cette distance le sémantique (35 rayons) ne rate pas un corps
SEEN = 15               # pas où on le voit de près sans rien reconnaître : c'est un mur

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
        self.t = 0
        self.changed: list = []                 # disques (centre, rayon) à redessiner
        self.shown = None                       # cases noires du dernier dessin : un rond ne les efface pas
        self.cells: list = []                   # cases de la carte de chaque disque (None : à recalculer)

    def __call__(self, pose, lidar, angles, body) -> np.ndarray:
        """pose : (x, y, cap) global prévu ; body : rayons sur un corps reconnu. -> rayons à ne pas recaler."""
        self.t += 1
        r = np.asarray(lidar, float)
        hit = np.isfinite(r) & (r < 292.0)
        r = np.where(hit, r, 1e4)
        a = angles + pose[2]
        pos = np.array(pose[:2], float)
        P = pos + r[:, None] * np.stack((np.cos(a), np.sin(a)), 1)
        for idx, iso in segments(r, hit):
            width = math.dist(P[idx[0]], P[idx[-1]])
            if not iso or width > SMALL:
                continue
            c, rad = P[idx].mean(0), width / 2 + 5.0
            if len(self.c):                     # disques qui se chevauchent : le même objet vu sous un autre angle
                gap = np.linalg.norm(self.c - c, axis=1) - self.rad
                i = int(np.argmin(gap))
                if np.linalg.norm(self.c[i] - c) < max(self.rad[i], rad):     # centres l'un dans l'autre
                    if self.state[i] != WALL:
                        self.changed.append((self.c[i].copy(), self.rad[i]))
                        self.c[i] = 0.4 * self.c[i] + 0.6 * c                  # la dernière vue compte le plus
                        self.rad[i] = min(max(self.rad[i], rad), RAD_MAX)
                        self.cells[i] = None
                        self.changed.append((self.c[i].copy(), self.rad[i]))
                    continue
            self.changed.append((c, rad))
            self.c = np.vstack((self.c, c))
            self.rad = np.append(self.rad, rad)
            born = BODY if body[idx].mean() > 0.5 else WALL if math.dist(c, pos) < CHECK else DOUBT
            self.state = np.append(self.state, born)
            self.near = np.append(self.near, 0)
            self.seen = np.append(self.seen, self.t)
            self.cells.append(None)
        mask = np.zeros(len(r), bool)
        if not len(self.c):
            return mask
        on = hit[None, :] & (np.linalg.norm(P[None] - self.c[:, None], axis=2) < self.rad[:, None] + 3.0)
        d = np.linalg.norm(self.c - pos, axis=1)
        self.seen[on.any(1)] = self.t
        for i in np.flatnonzero(self.state != WALL):
            if not on[i].any():
                continue
            if body[on[i]].mean() > 0.5:
                self.state[i] = BODY
                self.near[i] = 0
            elif d[i] < CHECK:
                self.near[i] += 1
                if self.near[i] >= SEEN:
                    self.state[i] = WALL
                    self.changed.append((self.c[i].copy(), self.rad[i]))
        return on[self.state != WALL].any(0)

    def apply(self, L, origin, res, lo_occ) -> list:
        """Cache de la carte les groupes en doute ou reconnus comme corps ; oublie ceux qui n'ont plus aucune case mur
        (corps parti, vu à travers). -> boîtes de cases à redessiner."""
        def box(c, rad):
            lo = np.maximum(((c - rad - origin) / res).astype(int), 0)
            hi = np.minimum(((c + rad - origin) / res).astype(int) + 2, L.shape)
            return lo, hi

        def disc(c, rad):                      # indices à plat des cases du disque
            lo, hi = box(c, rad)
            if (hi <= lo).any():
                return np.zeros(0, int)
            gx, gy = np.meshgrid(np.arange(lo[0], hi[0]), np.arange(lo[1], hi[1]), indexing="ij")
            inside = ((origin[0] + (gx + 0.5) * res - c[0]) ** 2 + (origin[1] + (gy + 0.5) * res - c[1]) ** 2) <= rad ** 2
            return gx[inside] * L.shape[1] + gy[inside]

        out = []
        for c, rad in self.changed:
            lo, hi = box(c, rad)
            if (hi > lo).all():
                out.append((int(lo[0]), int(hi[0]), int(lo[1]), int(hi[1])))
        self.changed = []
        n = len(self.c)
        if not n:
            self.shown = L > lo_occ
            return out
        for i in range(n):
            if self.cells[i] is None:
                self.cells[i] = disc(self.c[i], self.rad[i])
        idx = np.concatenate(self.cells)
        owner = np.repeat(np.arange(n), [len(c) for c in self.cells])
        flat = L.reshape(-1)
        occ = flat[idx] > 0
        full = np.bincount(owner[occ], minlength=n) > 0
        hide = occ & (self.state[owner] != WALL)
        if self.shown is not None:                     # à une case près : les poses corrigées décalent les murs
            keep_black = cv2.dilate(self.shown.view(np.uint8), np.ones((3, 3), np.uint8)).reshape(-1) > 0
            hide &= ~keep_black[idx]
        flat[idx[hide]] = 0.0
        self.shown = L > lo_occ
        keep = full | (self.t - self.seen <= 10)
        if not keep.all():
            self.c, self.rad, self.state, self.near, self.seen = (a[keep] for a in
                                                                (self.c, self.rad, self.state, self.near, self.seen))
            self.cells = [c for c, k in zip(self.cells, keep) if k]
        return out
