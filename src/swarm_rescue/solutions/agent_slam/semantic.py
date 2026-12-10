"""Carte sémantique : régions (pièces, couloirs), passages (portes, entrées de couloir, bords de zone). README § 6.

Méthode (segmentation par squelette, Bormann et al. 2016) sur la carte 3 px :
  1. espace libre = tout ce qui n'est pas mur (l'inconnu compte comme libre : une porte vers une pièce pas encore vue
     reste une porte) ; distance au mur D en chaque case ;
  2. squelette de l'espace où le drone passe (D >= sem_pass_min) ;
  3. points critiques : sur le squelette, minimum local de D, avec D qui remonte nettement des deux côtés (porte,
     étranglement) ou d'un seul côté, l'autre restant étroit sur une longueur (entrée de couloir) ;
  4. ligne de coupe : du point critique aux deux murs les plus proches, de part et d'autre ;
  5. régions = composantes de l'espace libre coupé ; petites régions recollées ; pièce ou couloir selon la forme ;
  6. bords de zone sans radio / sans GPS (vus par le drone quand le signal se coupe ou revient) : la porte la plus
     proche si elle est sur le trajet, sinon une ligne de coupe virtuelle (README § 6.4).

Identifiants stables : une région garde l'identifiant de l'ancienne région qu'elle recouvre le plus ; un passage celui
de l'ancien passage le plus proche.

Convention des grilles : [ix, iy] comme gridmap.py ; cv2 dessine en (colonne, ligne) = (iy, ix).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import cv2
import numpy as np
from scipy import ndimage
from skimage.morphology import skeletonize

from .config import Params

ZONE_KINDS = ("radio", "gps")


@dataclass
class Passage:
    id: int
    pos: np.ndarray                    # monde (px) : point critique, ou milieu du bord de zone
    width: float                       # px
    cls: str                           # « un », « deux », « large »
    ends: tuple                        # deux points monde : la ligne de coupe
    kind: str = "porte"                # porte / couloir (entrée de couloir) / zone (coupe virtuelle)
    regions: tuple = (-1, -1)          # identifiants des régions de chaque côté (-1 : inconnu)
    tags: set = field(default_factory=set)   # entree_radio, entree_gps, vers_inconnu
    # kind « bout » : fin de pièce, un mur s'arrête face à un mur perpendiculaire (coupe = son prolongement)


@dataclass
class Region:
    id: int
    kind: str                          # piece / couloir
    area: float                        # px²
    center: np.ndarray                 # monde : point le plus dégagé
    width: float                       # px : largeur typique (2 x distance au mur médiane sur le squelette)
    open: bool                         # touche l'inconnu : à explorer
    tags: set = field(default_factory=set)   # sans_radio, sans_gps


class SemanticMap:
    def __init__(self, params: Params):
        self.p = params
        self.passages: List[Passage] = []
        self.regions: Dict[int, Region] = {}
        self.rid: Optional[np.ndarray] = None        # identifiant de région par case (-1 : mur / rien)
        self.origin = None
        self.D: Optional[np.ndarray] = None          # distance au mur (px)
        self._next_rid = 0
        self._next_pid = 0
        self._events: Dict[str, list] = {k: [] for k in ZONE_KINDS}   # (milieu, direction vers l'intérieur)
        self._inside: Dict[str, list] = {k: [] for k in ZONE_KINDS}   # (position, dans la zone ?) espacées
        self.res = params.res * params.sem_pool                       # px par case de `rid`
        self.tsec: Dict[str, float] = {}
        self.t_update = -10 ** 9

    # ------------------------------------------------------------------ zones (appelé à chaque pas par l'agent)
    def zone_cross(self, kind: str, a, b, entering: bool) -> None:
        """Le signal `kind` s'est coupé (entering) ou est revenu entre la pose a (pas précédent) et b."""
        a, b = np.asarray(a, float)[:2], np.asarray(b, float)[:2]
        d = b - a if entering else a - b                       # vers l'intérieur de la zone
        n = np.linalg.norm(d)
        if n < 1e-6:
            return
        self._events[kind].append(((a + b) / 2, d / n))

    def zone_inside(self, kind: str, pos, inside: bool) -> None:
        """Position du drone et état du signal (coupé = dans la zone), gardée tous les 20 px."""
        pts = self._inside[kind]
        q = np.asarray(pos, float)[:2]
        if not pts or np.hypot(*(pts[-1][0] - q)) > 20.0 or pts[-1][1] != inside:
            pts.append((q, inside))

    # ------------------------------------------------------------------ calcul
    def _lap(self, name, t0):
        t1 = time.perf_counter()
        self.tsec[name] = self.tsec.get(name, 0.0) + 1e3 * (t1 - t0)
        return t1

    def update(self, L: np.ndarray, origin, t: int = 0) -> None:
        p, r3, f = self.p, self.p.res, self.p.sem_pool
        t0 = time.perf_counter()
        self.t_update = t
        origin = np.asarray(origin, float)
        occ3 = (L > p.lo_occ).astype(np.uint8)
        occ3 = cv2.morphologyEx(occ3, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))   # trous d'une case dans les murs
        unk3 = np.abs(L) < 0.05
        # squelette et régions sur des cases de f x 3 px (mur si une sous-case est mur) ; largeurs mesurées en 3 px
        if f > 1:
            Wc, Hc = occ3.shape[0] // f, occ3.shape[1] // f
            occ = occ3[:Wc * f, :Hc * f].reshape(Wc, f, Hc, f).max(axis=(1, 3))
            unknown = unk3[:Wc * f, :Hc * f].reshape(Wc, f, Hc, f).all(axis=(1, 3))
        else:
            occ, unknown = occ3, unk3
        r = r3 * f
        free = occ == 0
        unknown = free & unknown
        D = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * r
        t0 = self._lap("distance", t0)
        # squelette limité aux abords du libre vu : dans un grand inconnu, l'amincissement coûterait cher pour rien
        k = 2 * int(p.sem_side_px / r) + 1
        near = cv2.dilate((free & ~unknown).astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
        sk = skeletonize((D >= p.sem_pass_min) & (near > 0))
        t0 = self._lap("squelette", t0)
        crit = self._critical(sk, D, occ3, f)
        t0 = self._lap("points critiques", t0)
        tips = self._wall_tips(occ3, unk3, crit)
        t0 = self._lap("bouts de mur", t0)

        # lignes de coupe : passages, puis bords de zone (porte la plus proche, sinon coupe virtuelle)
        cut = np.zeros_like(occ)
        cands = []
        def line(o1, o2):                                   # extrémités en cases 3 px -> coupe en cases f
            a, b = (np.asarray(o1, float) + 0.5) / f - 0.5, (np.asarray(o2, float) + 0.5) / f - 0.5
            u = (b - a) / max(np.linalg.norm(b - a), 1e-6)  # prolongée d'une case dans chaque mur : les murs fins
            a, b = a - u, b + u                             # du SLAM laisseraient un trou au bout
            cv2.line(cut, (int(round(a[1])), int(round(a[0]))), (int(round(b[1])), int(round(b[0]))), 1, 1)

        for (ix, iy, d, kind, o1, o2) in crit:
            line(o1, o2)
            cands.append(dict(cell=(ix, iy), D=d, kind=kind, o1=o1, o2=o2, tags=set()))
        for o1, o2 in tips:
            line(o1, o2)
            cands.append(dict(cell=None, D=None, kind="bout", o1=o1, o2=o2, tags=set()))
        for zk in ZONE_KINDS:
            for mid, din in self._zone_clusters(zk):
                c = (mid - origin) / r
                c3 = (mid - origin) / r3
                best, bd = None, p.sem_zone_door / r3
                for cd in cands:
                    dd = _seg_dist(c3, cd["o1"], cd["o2"])
                    if dd < bd:
                        best, bd = cd, dd
                if best is not None:
                    best["tags"].add(f"entree_{zk}")
                    continue
                ends = _virtual_cut(occ, c, din, 300.0 / r)
                if ends is None:
                    continue
                o1, o2 = ((np.asarray(e, float) + 0.5) * f - 0.5 for e in ends)
                line(o1, o2)
                cands.append(dict(cell=(int(c[0]), int(c[1])), D=None, kind="zone", o1=o1, o2=o2,
                                  tags={f"entree_{zk}"}, din=din))
        t0 = self._lap("coupes", t0)

        # régions
        # régions sur le libre déjà vu : par l'inconnu, une région déborderait derrière un mur pas encore vu.
        # « ouverte » = bordée d'inconnu
        seen_free = free & ~unknown
        unk_edge = cv2.dilate(unknown.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool) & seen_free
        n, lab = cv2.connectedComponents((seen_free & (cut == 0)).astype(np.uint8), connectivity=4)
        lab = lab.astype(np.int32)
        flat = lab.ravel()
        area = np.bincount(flat, minlength=n)
        known_free = np.bincount(flat, weights=(free & ~unknown).ravel(), minlength=n)
        unk = np.bincount(flat, weights=unk_edge.ravel(), minlength=n)
        real = known_free > 20                            # au moins un peu de libre vu
        real[0] = False
        parent = np.arange(n)

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        # côtés de chaque coupe
        for cd in cands:
            o1, o2 = np.asarray(cd["o1"], float), np.asarray(cd["o2"], float)
            u = o2 - o1
            nrm = np.array((-u[1], u[0])) / max(np.linalg.norm(u), 1e-6)
            c = ((o1 + o2) / 2 + 0.5) / f - 0.5                     # milieu de la coupe, en cases f
            cd["sides"] = (_side_label(lab, c, nrm), _side_label(lab, c, -nrm))
        # petites régions recollées à leur voisine par le passage le plus large
        min_cells = p.sem_min_area / (r * r)
        order = np.argsort(area)
        for a in order:
            if a == 0 or not real[a] or area[a] >= min_cells:
                continue
            best, bw = None, -1.0
            for cd in cands:
                s1, s2 = cd["sides"]
                if a in (s1, s2):
                    o = s2 if s1 == a else s1
                    if o > 0 and real[o] and find(o) != find(a):
                        w = _cut_len(cd)
                        if w > bw:
                            best, bw = o, w
            if best is not None:
                parent[find(a)] = find(best)
        roots = np.array([find(a) for a in range(n)])
        lab = roots[lab]
        area = np.bincount(lab.ravel(), minlength=n)
        known_free = np.bincount(lab.ravel(), weights=(free & ~unknown).ravel(), minlength=n)
        unk = np.bincount(lab.ravel(), weights=unk_edge.ravel(), minlength=n)
        real = (known_free > 20) & (area >= min_cells * 0.5)
        real[0] = False
        t0 = self._lap("régions", t0)

        # identifiants stables
        new_ids = self._inherit_regions(lab, real, origin)
        rid = np.where(real[lab], new_ids[lab], -1).astype(np.int32)

        # description des régions
        idx = np.nonzero(real)[0]
        regions: Dict[int, Region] = {}
        if len(idx):
            cen = ndimage.maximum_position(D, lab, idx)
            sl, sd = lab[sk], D[sk]
            so = np.argsort(sl, kind="stable")
            sl, sd = sl[so], sd[so]
            bounds = np.searchsorted(sl, idx), np.searchsorted(sl, idx, side="right")
            for k, a in enumerate(idx):
                ds = sd[bounds[0][k]:bounds[1][k]]
                if len(ds) >= 3:
                    w, cvv = 2 * float(np.median(ds)), float(np.std(ds) / max(np.mean(ds), 1e-6))
                else:
                    w, cvv = 2 * float(D[cen[k]]), 1.0
                ar = float(area[a]) * r * r
                corr = ar / max(w * w, 1.0) >= p.sem_corr_elong and cvv < p.sem_corr_cv
                regions[int(new_ids[a])] = Region(int(new_ids[a]), "couloir" if corr else "piece", ar,
                                                  origin + (np.asarray(cen[k], float) + 0.5) * r, w,
                                                  bool(unk[a] > 5))
        for zk in ZONE_KINDS:
            cnt: Dict[int, list] = {}
            for q, ins in self._inside[zk]:
                c = ((q - origin) / r).astype(int)
                if 0 <= c[0] < rid.shape[0] and 0 <= c[1] < rid.shape[1] and rid[c[0], c[1]] >= 0:
                    cnt.setdefault(int(rid[c[0], c[1]]), [0, 0])[int(ins)] += 1
            for k, (n_out, n_in) in cnt.items():
                if n_in >= 2 and n_in > n_out and k in regions:
                    regions[k].tags.add(f"sans_{zk}")

        # passages
        passages = []
        for cd in cands:
            s1, s2 = (int(roots[x]) for x in cd["sides"])          # côtés recollés : leur région d'accueil
            r1 = int(new_ids[s1]) if s1 > 0 and real[s1] else -1
            r2 = int(new_ids[s2]) if s2 > 0 and real[s2] else -1
            if r1 == r2 and cd["kind"] != "zone":
                continue                                  # coupe interne (petite région recollée)
            if r1 < 0 and r2 < 0:
                continue
            w = _cut_len(cd) * r3 - r3
            o1 = origin + (np.asarray(cd["o1"], float) + 0.5) * r3
            o2 = origin + (np.asarray(cd["o2"], float) + 0.5) * r3
            pos = (o1 + o2) / 2                                    # milieu de la coupe
            cls = "un" if w < p.sem_width_one else ("deux" if w < p.sem_width_two else "large")
            tags = set(cd["tags"])
            if (r1 >= 0 and regions[r1].open) or (r2 >= 0 and regions[r2].open) or min(r1, r2) < 0:
                tags.add("vers_inconnu")
            passages.append(Passage(-1, pos, w, cls, (o1, o2), cd["kind"], (r1, r2), tags))
        self._inherit_passages(passages)
        self.passages, self.regions, self.rid, self.origin, self.D = passages, regions, rid, origin, D
        self._lap("description", t0)

    # ------------------------------------------------------------------ points critiques
    def _critical(self, sk, D, occ3, f):
        p, r = self.p, self.p.res * f
        W, H = sk.shape
        nb = cv2.filter2D(sk.astype(np.uint8), -1, np.ones((3, 3), np.float32), borderType=cv2.BORDER_CONSTANT)
        nb = nb.astype(np.int32) - 1
        Dsk = np.where(sk, D, 1e9).astype(np.float32)
        k = 3
        mn = cv2.erode(Dsk, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1)))
        cand = sk & (nb == 2) & (D <= p.sem_door_max) & (D <= mn + 1e-3)
        # pas de remontée nette à moins de sem_side_px (milieu de couloir, grande pièce) : écarté d'un coup
        R = int(p.sem_side_px / r)
        Dz = np.where(sk, D, 0.0).astype(np.float32)
        mx = cv2.dilate(Dz, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * R + 1, 2 * R + 1)))
        rise_map = np.maximum(p.sem_rise, p.sem_rise_frac * D)
        cand &= mx >= D + rise_map
        # un candidat par tronçon (plateau d'un couloir) : le plus étroit, puis le plus près d'une remontée
        nc, cl = cv2.connectedComponents(cand.astype(np.uint8), connectivity=8)
        cx, cy = np.nonzero(cand)
        if len(cx):
            c = cl[cx, cy]
            o = np.lexsort((-mx[cx, cy], D[cx, cy], c))
            first = np.ones(len(o), bool)
            first[1:] = c[o][1:] != c[o][:-1]
            cx, cy = cx[o][first], cy[o][first]
        found = []
        for ix, iy in zip(cx.tolist(), cy.tolist()):
            d0 = float(D[ix, iy])
            level = d0 + max(p.sem_rise, p.sem_rise_frac * d0)
            x0, x1, y0, y1 = max(ix - R, 0), min(ix + R + 1, W), max(iy - R, 0), min(iy + R + 1, H)
            w = sk[x0:x1, y0:y1]
            if not w.any():
                continue
            qx, qy = np.nonzero(w)
            vx, vy = qx + x0 - ix, qy + y0 - iy
            near = (np.abs(vx) <= 1) & (np.abs(vy) <= 1) & ((vx != 0) | (vy != 0))
            if near.sum() != 2:
                continue
            tx, ty = vx[near][0] - vx[near][1], vy[near][0] - vy[near][1]     # sens local du squelette
            n = math.hypot(tx, ty)
            proj = (vx * tx + vy * ty) / n
            dist = np.hypot(vx, vy)
            inr = dist <= R
            dq = D[qx + x0, qy + y0]
            up, narrow, dup = [], [], []
            for sgn in (1, -1):
                side = inr & (sgn * proj > 0.5)
                hi = side & (dq >= level)
                up.append(bool(hi.any()))
                dup.append(float(dist[hi].min()) if hi.any() else 1e9)
                narrow.append(float((sgn * proj[side & (dq < level)]).max()) if (side & (dq < level)).any() else 0.0)
            if up[0] and up[1]:
                kind, key = "porte", (round(d0 / r), 0)
            elif up[0] != up[1]:
                if (narrow[1] if up[0] else narrow[0]) * r < p.sem_corr_len:
                    continue
                kind, key = "couloir", (round(d0 / r), min(dup))
            else:
                continue
            o = _contacts(occ3, (ix + 0.5) * f - 0.5, (iy + 0.5) * f - 0.5, d0 / self.p.res + f)
            if o is None:
                continue
            w3 = (math.hypot(o[0][0] - o[1][0], o[0][1] - o[1][1]) - 1) * self.p.res
            if w3 < 2 * p.sem_pass_min:                   # mesuré en 3 px : on n'y passe pas (tache de bruit)
                continue
            found.append((key, ix, iy, d0, kind, o[0], o[1]))
        found.sort(key=lambda f: (f[4] != "porte", f[0]))
        kept = []
        for key, ix, iy, d0, kind, o1, o2 in found:
            ok = True
            for (jx, jy, d1, *_rest) in kept:
                if math.hypot(ix - jx, iy - jy) * r < max(2 * max(d0, d1), 30.0):
                    ok = False
                    break
            if ok:
                kept.append((ix, iy, d0, kind, o1, o2))
        return kept

    # ------------------------------------------------------------------ bouts de mur
    def _wall_tips(self, occ3, unk3, crit):
        """Fin de pièce : un mur droit s'arrête et, dans son prolongement, un mur perpendiculaire le ferme (quelle que
        soit la distance, jusqu'à sem_tip_max). La coupe prolonge le mur jusqu'à l'autre. Renvoie [(o1, o2)] en cases
        3 px. Ignoré si le prolongement traverse surtout de l'inconnu (mur d'en face pas encore vu) ou si un point
        critique coupe déjà au même endroit."""
        p, r = self.p, self.p.res
        W, H = occ3.shape
        ws = skeletonize(occ3 > 0)
        nb = cv2.filter2D(ws.astype(np.uint8), -1, np.ones((3, 3), np.float32), borderType=cv2.BORDER_CONSTANT)
        tx, ty = np.nonzero(ws & (nb == 2))                   # extrémités du squelette des murs
        Rw = int(p.sem_tip_wall / r)
        maxc = p.sem_tip_max / r
        crit_mid = [((np.asarray(c[4], float) + np.asarray(c[5], float)) / 2) for c in crit]
        ks = np.arange(3.0, maxc, 0.7)
        out = []
        for x, y in zip(tx.tolist(), ty.tolist()):
            x0, x1, y0, y1 = max(x - Rw, 0), min(x + Rw + 1, W), max(y - Rw, 0), min(y + Rw + 1, H)
            qx, qy = np.nonzero(ws[x0:x1, y0:y1])
            vx, vy = qx + x0 - x, qy + y0 - y
            if len(vx) < 0.6 * Rw:
                continue
            m = np.array((vx.mean(), vy.mean()))
            if np.hypot(*m) < 0.3 * Rw:                       # pas un bout : du mur des deux côtés
                continue
            C = np.cov(np.stack((vx, vy)))
            ev, evec = np.linalg.eigh(C)
            if ev[0] > 0.08 * ev[1]:                          # mur pas droit
                continue
            d = evec[:, 1] * (-1 if np.dot(evec[:, 1], m) > 0 else 1)   # vers l'extérieur du mur
            best = None
            for da in np.radians((-8, -4, 0, 4, 8)):
                c, s_ = math.cos(da), math.sin(da)
                u = np.array((c * d[0] - s_ * d[1], s_ * d[0] + c * d[1]))
                qx_ = np.round(x + ks * u[0]).astype(int)
                qy_ = np.round(y + ks * u[1]).astype(int)
                inside = (qx_ >= 0) & (qx_ < W) & (qy_ >= 0) & (qy_ < H)
                if not inside.all():
                    stop = int(np.argmin(inside))
                    qx_, qy_ = qx_[:stop], qy_[:stop]
                if len(qx_) == 0:
                    continue
                o = occ3[qx_, qy_] > 0
                if not o.any():
                    continue
                j = int(np.argmax(o))
                if j == 0 or unk3[qx_[:j], qy_[:j]].sum() > 0.2 * j:
                    continue
                if best is None or ks[j] < best[0]:
                    best = (float(ks[j]), (int(qx_[j]), int(qy_[j])), u)
            if best is None:
                continue
            k, hit, u = best
            # le mur touché doit être à peu près perpendiculaire au mur prolongé
            hx0, hx1, hy0, hy1 = max(hit[0] - Rw, 0), min(hit[0] + Rw + 1, W), max(hit[1] - Rw, 0), min(hit[1] + Rw + 1, H)
            gx, gy = np.nonzero(occ3[hx0:hx1, hy0:hy1])
            if len(gx) < 5:
                continue
            ev2, evec2 = np.linalg.eigh(np.cov(np.stack((gx, gy)).astype(float)))
            if abs(float(np.dot(evec2[:, 1], u))) > 0.5:
                continue
            o1, o2 = (x, y), hit
            mid = (np.array(o1, float) + np.array(o2, float)) / 2
            near = max(10.0, 0.3 * k)
            if any(np.hypot(*(cm - mid)) < near for cm in crit_mid) or \
                    any(np.hypot(*((np.array(a, float) + np.array(b, float)) / 2 - mid)) < near for a, b in out):
                continue
            out.append((o1, o2))
        return out

    # ------------------------------------------------------------------ zones
    def _zone_clusters(self, kind):
        out = []
        for mid, din in self._events[kind]:
            for c in out:
                if np.hypot(*(c[0] / c[2] - mid)) < self.p.sem_zone_merge:
                    c[0] += mid
                    c[1] += din
                    c[2] += 1
                    break
            else:
                out.append([mid.copy(), din.copy(), 1])
        return [(c[0] / c[2], c[1] / max(np.linalg.norm(c[1]), 1e-6)) for c in out]

    # ------------------------------------------------------------------ identifiants
    def _inherit_regions(self, lab, real, origin):
        n = len(real)
        ids = np.full(n, -1, np.int64)
        if self.rid is not None and self.rid.shape == lab.shape and np.allclose(self.origin, origin):
            m = real[lab] & (self.rid >= 0)
            a = lab[m].astype(np.int64)
            b = self.rid[m].astype(np.int64)
            if len(a):
                keys, cnt = np.unique(a * (int(b.max()) + 1) + b, return_counts=True)
                na, ob = keys // (int(b.max()) + 1), keys % (int(b.max()) + 1)
                taken = set()
                for j in np.argsort(-cnt):
                    if ids[na[j]] < 0 and ob[j] not in taken:
                        ids[na[j]] = ob[j]
                        taken.add(int(ob[j]))
        for a in np.nonzero(real & (ids < 0))[0]:
            ids[a] = self._next_rid
            self._next_rid += 1
        return ids

    def _inherit_passages(self, passages):
        old = list(self.passages)
        taken = set()
        for ps in sorted(passages, key=lambda q: q.width):
            best, bd = None, 15.0
            for q in old:
                if q.id in taken or q.kind != ps.kind and "zone" in (q.kind, ps.kind):
                    continue
                d = float(np.hypot(*(q.pos - ps.pos)))
                if d < bd:
                    best, bd = q, d
            if best is not None:
                ps.id = best.id
                taken.add(best.id)
            else:
                ps.id = self._next_pid
                self._next_pid += 1


# ---------------------------------------------------------------------- outils (cases)
def _contacts(occ, cx, cy, dcell):
    """Les deux cases de mur les plus proches du point (cx, cy) (cases, réel), de part et d'autre."""
    R = int(math.ceil(dcell)) + 2
    W, H = occ.shape
    ix, iy = int(round(cx)), int(round(cy))
    x0, x1, y0, y1 = max(ix - R, 0), min(ix + R + 1, W), max(iy - R, 0), min(iy + R + 1, H)
    wx, wy = np.nonzero(occ[x0:x1, y0:y1])
    if len(wx) < 2:
        return None
    vx, vy = wx + x0 - cx, wy + y0 - cy
    d = np.hypot(vx, vy)
    i1 = int(np.argmin(d))
    cosang = (vx * vx[i1] + vy * vy[i1]) / np.maximum(d * d[i1], 1e-9)
    opp = (cosang < -0.5) & (d <= max(d[i1], 1.0) * 1.3 + 2.0)
    if not opp.any():
        return None
    # coupe la plus courte entre les deux bords (bout de mur -> mur d'en face : perpendiculaire à celui-ci)
    j = np.nonzero(opp)[0]
    i2 = int(j[np.argmin(np.hypot(vx[j] - vx[i1], vy[j] - vy[i1]))])
    same = np.nonzero(cosang > 0.5)[0]
    i1 = int(same[np.argmin(np.hypot(vx[same] - vx[i2], vy[same] - vy[i2]))])
    return (int(wx[i1] + x0), int(wy[i1] + y0)), (int(wx[i2] + x0), int(wy[i2] + y0))


def _virtual_cut(occ, c, din, max_cells):
    """Ligne perpendiculaire au sens d'entrée, du point c jusqu'aux murs de chaque côté."""
    W, H = occ.shape
    u = np.array((-din[1], din[0]))
    ends = []
    for s in (1, -1):
        q = None
        for k in range(1, int(max_cells)):
            x, y = int(round(c[0] + s * k * u[0])), int(round(c[1] + s * k * u[1]))
            if not (0 <= x < W and 0 <= y < H):
                break
            q = (x, y)
            if occ[x, y]:
                break
        if q is None:
            return None
        ends.append(q)
    return ends[0], ends[1]


def _side_label(lab, c, nrm):
    W, H = lab.shape
    for k in range(1, 6):
        x, y = int(round(c[0] + k * nrm[0])), int(round(c[1] + k * nrm[1]))
        if 0 <= x < W and 0 <= y < H and lab[x, y] > 0:
            return int(lab[x, y])
    return 0


def _cut_len(cd):
    return math.hypot(cd["o1"][0] - cd["o2"][0], cd["o1"][1] - cd["o2"][1])


def _seg_dist(c, a, b):
    a, b, c = np.asarray(a, float), np.asarray(b, float), np.asarray(c, float)
    ab = b - a
    t = float(np.clip(np.dot(c - a, ab) / max(np.dot(ab, ab), 1e-9), 0, 1))
    return float(np.linalg.norm(a + t * ab - c))
