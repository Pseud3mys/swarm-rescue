"""Événements de la carte rendue (mixin de Slam, slam.py) : passages ouverts (portes), corps suivis effacés."""
from __future__ import annotations

import math

import cv2
import numpy as np


class MapEvents:
    def _watch_openings(self, L, t: int, dirty=None) -> None:
        """Âge des murs : pas depuis lequel chaque case est au-dessus de `open_solid` (mur sûr) sans interruption vue,
        -1 sinon. Compté en pas, pas en dessins : la carte est dessinée plus ou moins souvent selon ce que fait le drone
        (route, sémantique, lecture et pose au mur), et l'âge ne doit pas en dépendre."""
        thr = self.p.open_solid
        if self._age is None or self._age.shape != L.shape:
            self._age = np.full(L.shape, -1, np.int32)
            self._age[L > thr] = t
            return
        if dirty is None:
            black = L > thr
            self._age[black & (self._age < 0)] = t
            self._age[~black] = -1
            return
        if not dirty:
            return
        x0, x1, y0, y1 = dirty[0]
        for bx0, bx1, by0, by1 in dirty[1:]:
            if bx0 < x0:
                x0 = bx0
            if bx1 > x1:
                x1 = bx1
            if by0 < y0:
                y0 = by0
            if by1 > y1:
                y1 = by1
        sub = L[x0:x1, y0:y1]
        asub = self._age[x0:x1, y0:y1]
        black = sub > thr
        asub[black & (asub < 0)] = t
        asub[~black] = -1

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
        inv_r = 1.0 / p.res
        u = np.floor((g[0] + r[ok] * np.cos(a) - self.grid.origin[0]) * inv_r).astype(np.intp)
        v = np.floor((g[1] + r[ok] * np.sin(a) - self.grid.origin[1]) * inv_r).astype(np.intp)
        W, H = self.wall_seen.shape
        k = (u >= 0) & (v >= 0) & (u < W) & (v < H)
        self.wall_seen[u[k], v[k]] = t

    def _cross_walls(self, t, g, lidar, angles, mask) -> None:
        """Passage ouvert, vu au scan : un rayon qui va nettement plus loin qu'une case de mur établie (âge >= open_age)
        la traverse. Une case traversée par `open_hits` scans est ouverte ; un groupe de cases ouvertes d'au moins
        `open_min_px` donne un événement (pas, milieu monde, longueur px) dans `openings`, une fois. Les rayons sur un
        corps suivi ne comptent pas ; les derniers px avant l'impact non plus (bruit, mur rasé)."""
        p = self.p
        if self._age is None or lidar is None or t < p.open_age:
            return
        r = np.asarray(lidar, float)
        ok = np.isfinite(r) & (r > 30.0)
        if mask is not None:
            ok &= ~mask
        if not ok.any():
            return
        rk = r[ok]
        far = np.where(rk < p.hit_max, rk - 12.0, np.minimum(rk, p.lidar_max_range) - p.far_buffer)
        max_far = float(far.max())
        if max_far <= 10.0:
            return
        W, H = self._age.shape
        inv_r = 1.0 / p.res
        gx0 = (float(g[0]) - float(self.grid.origin[0])) * inv_r
        gy0 = (float(g[1]) - float(self.grid.origin[1])) * inv_r
        rad_c = int(math.ceil(max_far * inv_r)) + 1
        bx0, bx1 = max(int(gx0) - rad_c, 0), min(int(gx0) + rad_c + 1, W)
        by0, by1 = max(int(gy0) - rad_c, 0), min(int(gy0) + rad_c + 1, H)
        if bx1 <= bx0 or by1 <= by0:
            return
        t_cut = t - p.open_age
        age_sub = self._age[bx0:bx1, by0:by1]
        if not ((age_sub >= 0) & (age_sub <= t_cut)).any():
            return
        step_s = p.res * 0.5
        s_all = getattr(self, "_cw_s", None)
        if s_all is None:
            s_all = self._cw_s = np.arange(10.0, p.lidar_max_range, step_s, dtype=np.float32)
        ns = int(math.ceil((max_far - 10.0) / step_s))
        s = s_all[:ns] if ns < len(s_all) else s_all
        a = angles[ok] + float(g[2])
        dx = (np.cos(a) * inv_r).astype(np.float32)
        dy = (np.sin(a) * inv_r).astype(np.float32)
        use = s[None, :] < far.astype(np.float32)[:, None]
        u = np.floor(np.float32(gx0) + dx[:, None] * s[None, :]).astype(np.int32)
        v = np.floor(np.float32(gy0) + dy[:, None] * s[None, :]).astype(np.int32)
        use &= (u >= 0) & (v >= 0) & (u < W) & (v < H)
        uc = np.clip(u, 0, W - 1)
        vc = np.clip(v, 0, H - 1)
        since = self._age[uc, vc]
        wall = use & (since >= 0) & (since <= t_cut)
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
        x0, x1 = max(int(ix.min()) - R, 0), min(int(ix.max()) + R + 1, W)
        y0, y1 = max(int(iy.min()) - R, 0), min(int(iy.max()) + R + 1, H)
        opened = (self._crossed[x0:x1, y0:y1] >= p.open_hits) & ~self._reported[x0:x1, y0:y1]
        n, lab, st, cen = cv2.connectedComponentsWithStats(opened.view(np.uint8), connectivity=8)
        for c in range(1, n):
            size = math.hypot(st[c, cv2.CC_STAT_WIDTH], st[c, cv2.CC_STAT_HEIGHT]) * p.res
            if size >= p.open_min_px:
                sel = (lab == c) & opened
                self._reported[x0:x1, y0:y1][sel] = True
                mid = self.grid.origin + (np.array((x0, y0)) + cen[c][::-1] + 0.5) * p.res   # cv2 : (iy, ix)
                near = [i for i, e in enumerate(self.openings)
                        if t - e[0] < 300 and math.hypot(e[1][0] - mid[0], e[1][1] - mid[1]) < 2 * p.open_min_px]
                if near:                                       # autre morceau du même passage : on l'agrandit
                    t0_, m0, s0 = self.openings[near[0]]
                    self.openings[near[0]] = (t0_, (m0 + mid) / 2, s0 + size)
                else:
                    self.openings.append((t, mid, float(size)))

    def _hide_crumbs(self, L, cx, cy) -> list:
        """Autour de la place d'un corps, jusqu'à wounded_crumb_px : les restes de lui (petits groupes noirs qui ne
        vont pas plus loin) sont effacés aussi. Un vrai mur, lui, continue au-delà : il est gardé, sans trou."""
        r, R = self.p.res, self.p.wounded_crumb_px
        ox, oy = float(self.grid.origin[0]), float(self.grid.origin[1])
        n = int(math.ceil(R / r)) + 1                          # une case de marge : ce qui y touche continue plus loin
        ci, cj = int(math.floor((cx - ox) / r)), int(math.floor((cy - oy) / r))
        i0, i1 = max(ci - n, 0), min(ci + n + 1, L.shape[0])
        j0, j1 = max(cj - n, 0), min(cj + n + 1, L.shape[1])
        if i1 <= i0 or j1 <= j0:
            return []
        sub = L[i0:i1, j0:j1]
        black = sub > self.p.lo_occ
        if not black.any():
            return []
        dx = ox + (np.arange(i0, i1) + 0.5) * r - cx
        dy = oy + (np.arange(j0, j1) + 0.5) * r - cy
        out = (dx * dx)[:, None] + (dy * dy)[None, :] > R * R
        k, lab = cv2.connectedComponents(black.astype(np.uint8), connectivity=8)
        keep = np.zeros(k, bool)
        keep[lab[out]] = True
        keep[0] = True                                          # le fond
        kill = ~keep[lab]
        if not kill.any():
            return []
        sub[kill] = 0.0
        return [(i0, i1, j0, j1)]

    def _hide_bodies(self, L) -> list:
        """Efface de la carte rendue (pas des sous-cartes) les cases noires sous un corps vu à ce pas : ses points ont pu
        être inscrits avant qu'il soit reconnu (vu de loin, collé à un mur). Un corps pas vu à ce pas n'efface jamais un
        mur : à sa dernière place vue, seulement les petits groupes isolés (_hide_crumbs). -> boîtes à redessiner (avant
        et maintenant)."""
        p, r = self.p, self.p.res
        inv_r = 1.0 / r
        ox, oy = float(self.grid.origin[0]), float(self.grid.origin[1])
        W, H = L.shape
        now = []
        t = self.traj[-1][0] if self.traj else 0
        for q in self.tracker.seen(t):
            cx, cy = float(q.pos[0]), float(q.pos[1])
            rad = p.drone_hide_px if q.kind == 3 else p.wounded_hide_px
            lo0 = max(int(math.floor((cx - rad - ox) * inv_r)), 0)
            lo1 = max(int(math.floor((cy - rad - oy) * inv_r)), 0)
            hi0 = min(int(math.ceil((cx + rad - ox) * inv_r)) + 1, W)
            hi1 = min(int(math.ceil((cy + rad - oy) * inv_r)) + 1, H)
            if hi0 <= lo0 or hi1 <= lo1:
                continue
            dx = ox + (np.arange(lo0, hi0, dtype=np.float64) + 0.5) * r - cx
            dy = oy + (np.arange(lo1, hi1, dtype=np.float64) + 0.5) * r - cy
            inside = (dx * dx)[:, None] + (dy * dy)[None, :] <= rad * rad
            sub = L[lo0:hi0, lo1:hi1]
            sub[inside & (sub > 0)] = 0.0
            now.append((lo0, hi0, lo1, hi1))
            if q.kind != 3:
                now += self._hide_crumbs(L, cx, cy)
        # pas vus à ce pas, et blessés connus des autres (mémoire partagée, world.py) : une sous-carte reçue garde les
        # points que son drone a inscrits sous un blessé avant de le reconnaître
        for c in (*self.tracker.unseen_places(t), *getattr(self, "extra_bodies", ())):
            now += self._hide_crumbs(L, float(c[0]), float(c[1]))
        boxes = getattr(self, "_body_boxes", []) + now
        self._body_boxes = now
        return boxes
