"""Événements de la carte rendue (mixin de Slam, slam.py) : passages ouverts (portes), corps suivis effacés."""
from __future__ import annotations

import math

import cv2
import numpy as np

RESCUE_PAD = 8.0                       # px : marge autour de l'enveloppe des points du centre


class MapEvents:
    def _watch_openings(self, L, t: int) -> None:
        """Âge des murs : pas depuis lequel chaque case est au-dessus de `open_solid` (mur sûr) sans interruption vue,
        -1 sinon. Compté en pas, pas en dessins : la carte est dessinée plus ou moins souvent selon ce que fait le drone
        (route, sémantique, lecture et pose au mur), et l'âge ne doit pas en dépendre."""
        black = L > self.p.open_solid
        if self._age is None or self._age.shape != L.shape:
            self._age = np.full(L.shape, -1, np.int32)
        self._age[black & (self._age < 0)] = t
        self._age[~black] = -1

    def _see_walls(self, t, g, lidar, angles, mask) -> None:
        """Dernier pas où chaque case a été vue comme impact du lidar (`wall_seen`, -1 : jamais). Sert à savoir quels
        murs n'ont pas été revus depuis longtemps (où aller chercher une porte ouverte plus tard)."""
        p = self.p
        if lidar is None:
            return
        if self.wall_seen is None:
            self.wall_seen = np.full(self.grid.shape, -1, np.int32)
        r = np.asarray(lidar, float)
        ok = np.isfinite(r) & (r < p.hit_max)
        if mask is not None:
            ok &= ~mask
        a = angles[ok] + g[2]
        u = np.floor((g[0] + r[ok] * np.cos(a) - self.grid.origin[0]) / p.res).astype(int)
        v = np.floor((g[1] + r[ok] * np.sin(a) - self.grid.origin[1]) / p.res).astype(int)
        W, H = self.wall_seen.shape
        k = (u >= 0) & (v >= 0) & (u < W) & (v < H)
        self.wall_seen[u[k], v[k]] = t

    def _cross_walls(self, t, g, lidar, angles, mask) -> None:
        """Passage ouvert, vu au scan : un rayon qui va nettement plus loin qu'une case de mur établie (âge >= open_age)
        la traverse. Une case traversée par `open_hits` scans est ouverte ; un groupe de cases ouvertes d'au moins
        `open_min_px` donne un événement (pas, milieu monde, longueur px) dans `openings`, une fois. Les rayons sur un
        corps suivi ne comptent pas ; les derniers px avant l'impact non plus (bruit, mur rasé)."""
        p = self.p
        if self._age is None or lidar is None:
            return
        r = np.asarray(lidar, float)
        ok = np.isfinite(r) & (r > 30.0)
        if mask is not None:
            ok &= ~mask
        far = np.where(r < p.hit_max, r - 12.0, np.minimum(r, p.lidar_max_range) - p.far_buffer)
        s = np.arange(10.0, p.lidar_max_range, p.res / 2)
        a = angles[ok] + g[2]
        use = s[None, :] < far[ok, None]
        W, H = self._age.shape
        u = np.floor((g[0] + s[None, :] * np.cos(a)[:, None] - self.grid.origin[0]) / p.res).astype(int)
        v = np.floor((g[1] + s[None, :] * np.sin(a)[:, None] - self.grid.origin[1]) / p.res).astype(int)
        use &= (u >= 0) & (v >= 0) & (u < W) & (v < H)
        uc, vc = np.clip(u, 0, W - 1), np.clip(v, 0, H - 1)
        since = self._age[uc, vc]
        wall = use & (since >= 0) & (since <= t - p.open_age)
        if not wall.any():
            return
        # traversée franche : un passage court dans le mur (<= open_thick px le long du rayon), du libre sûr juste
        # avant et juste après ; un rayon qui rase un mur y reste longtemps et ne compte pas
        free = use & (self._sum[uc, vc] < -1.0) & ~wall
        pad = np.zeros((len(wall), 1), bool)
        w8 = np.concatenate((pad, wall, pad), 1).view(np.int8)
        d = np.diff(w8, axis=1)
        ri, start = np.nonzero(d == 1)
        _, end = np.nonzero(d == -1)                           # même ordre (ligne par ligne, runs alternés)
        L = int(round(p.open_thick / (p.res / 2)))
        good = (end - start <= L) & (start >= 2) & (end + 2 <= wall.shape[1])
        ri, start, end = ri[good], start[good], end[good]
        good = free[ri, start - 2] & free[ri, end + 1]
        ri, start, end = ri[good], start[good], end[good]
        if not len(ri):
            return
        keys = [uc[r_, s_:e_] * H + vc[r_, s_:e_] for r_, s_, e_ in zip(ri, start, end)]
        k = np.unique(np.concatenate(keys))                    # une fois par scan et par case
        if self._crossed is None:
            self._crossed = np.zeros(self._age.shape, np.uint8)
            self._reported = np.zeros(self._age.shape, bool)
        cf = self._crossed.reshape(-1)
        cf[k] = np.minimum(cf[k].astype(np.int32) + 1, 255)
        new = k[(cf[k] == p.open_hits) & ~self._reported.reshape(-1)[k]]
        if not len(new):
            return
        ix, iy = new // H, new % H
        R = int(p.open_min_px / p.res) + 4                     # groupe cherché autour des cases neuves
        x0, x1 = max(ix.min() - R, 0), min(ix.max() + R + 1, W)
        y0, y1 = max(iy.min() - R, 0), min(iy.max() + R + 1, H)
        opened = (self._crossed[x0:x1, y0:y1] >= p.open_hits) & ~self._reported[x0:x1, y0:y1]
        n, lab, st, cen = cv2.connectedComponentsWithStats(opened.view(np.uint8), connectivity=8)
        for c in range(1, n):
            size = math.hypot(st[c, cv2.CC_STAT_WIDTH], st[c, cv2.CC_STAT_HEIGHT]) * p.res
            if size >= p.open_min_px:
                sel = (lab == c) & opened
                self._reported[x0:x1, y0:y1][sel] = True
                mid = self.grid.origin + (np.array((x0, y0)) + cen[c][::-1] + 0.5) * p.res   # cv2 : (iy, ix)
                near = [i for i, e in enumerate(self.openings)
                        if t - e[0] < 300 and np.linalg.norm(e[1] - mid) < 2 * p.open_min_px]
                if near:                                       # autre morceau du même passage : on l'agrandit
                    t0_, m0, s0 = self.openings[near[0]]
                    self.openings[near[0]] = (t0_, (m0 + mid) / 2, s0 + size)
                else:
                    self.openings.append((t, mid, float(size)))

    def _hide_bodies(self, L) -> list:
        """Efface de la carte rendue (pas des sous-cartes) les cases noires sous un corps suivi : ses points ont pu être
        inscrits avant qu'il soit reconnu (vu de loin, collé à un mur). -> boîtes à redessiner (avant et maintenant)."""
        p, o, r = self.p, self.grid.origin, self.p.res
        W, H = L.shape
        boxes, now = [], []
        t = self.traj[-1][0] if self.traj else 0
        bodies = [(q.at(t), q.kind) for q in self.tracker.bodies()]
        # blessés connus des autres (mémoire partagée, world.py) : une sous-carte reçue garde les points que son drone a
        # inscrits sous un blessé avant de le reconnaître ; sans ça, des cases noires restaient sous les blessés
        bodies += [(np.asarray(c, float), 1) for c in getattr(self, "extra_bodies", ())]
        for c, kind in bodies:
            rad = p.drone_hide_px if kind == 3 else p.wounded_hide_px
            lo = np.maximum(np.floor((c - rad - o) / r).astype(int), 0)
            hi = np.minimum(np.ceil((c + rad - o) / r).astype(int) + 1, (W, H))
            if (hi <= lo).any():
                continue
            gx, gy = np.mgrid[lo[0]:hi[0], lo[1]:hi[1]]
            inside = ((o[0] + (gx + 0.5) * r - c[0]) ** 2 + (o[1] + (gy + 0.5) * r - c[1]) ** 2) <= rad ** 2
            sub = L[lo[0]:hi[0], lo[1]:hi[1]]
            sub[inside & (sub > 0)] = 0.0
            now.append((int(lo[0]), int(hi[0]), int(lo[1]), int(hi[1])))
        boxes = [b for b in getattr(self, "_body_boxes", []) + now]
        self._body_boxes = now
        return boxes

    def _hide_rescue(self, L) -> list:
        """Efface de la carte rendue les cases noires sur le centre de secours : enveloppe convexe des points de sa
        surface vus au lidar (rescue_pts, sans les points isolés), élargie de quelques px. Le centre est plein : aucun mur
        dessous. Les rayons non couverts par le sémantique et les sous-cartes reçues y laissaient des murs."""
        pts = getattr(self, "rescue_pts", None)
        if not pts:
            return []
        if getattr(self, "_resc_n", -1) != len(pts):
            P = np.array(list(pts), np.float32)
            d2 = ((P[:, None, :] - P[None, :, :]) ** 2).sum(-1)
            P = P[(d2 < 15.0 ** 2).sum(1) >= 4]                     # points isolés (blessé près du centre...) : écartés
            self._resc_n = len(pts)
            self._resc_poly = cv2.convexHull(P) if len(P) >= 3 else None
        if self._resc_poly is None:
            return []
        p, o, r = self.p, self.grid.origin, self.p.res
        W, H = L.shape
        q = np.round((self._resc_poly[:, 0, :] - o) / r).astype(np.int32)           # (ix, iy)
        mask = np.zeros((H, W), np.uint8)                                       # cv2 : (ligne = iy, colonne = ix)
        cv2.fillPoly(mask, [q], 1)
        k = int(round(RESCUE_PAD / r))
        mask = cv2.dilate(mask, np.ones((2 * k + 1, 2 * k + 1), np.uint8)).T.astype(bool)
        L[mask & (L > 0)] = 0.0
        ix, iy = np.nonzero(mask)
        if not len(ix):
            return []
        return [(int(ix.min()), int(ix.max()) + 1, int(iy.min()), int(iy.max()) + 1)]
