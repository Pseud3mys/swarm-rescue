"""Route en deux passes (README § 7).

Passe 1 (HPA*) : grille 6 px découpée en blocs de 96 px. Entre deux blocs voisins, des points de passage ; dans chaque
bloc, les distances de ses points de passage à toutes ses cases sont gardées. Un Dijkstra sur le graphe des points de
passage donne le coût vers TOUTES les cibles. Seuls les blocs dont la carte a changé sont refaits.

Passe 2 : Dijkstra en 3 px dans une bande autour des FINE_LEN premiers px de la route de la passe 1. Au-delà, la route
de la passe 1 sert telle quelle : le coût de la passe 2 ne dépend pas de la taille de la carte.

Coûts en « cases de 6 px » (les deux passes comparent les mêmes grandeurs).
"""
from __future__ import annotations

import math

import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .config import DRONE_R, WOUNDED_R

BODY = DRONE_R          # px : corps du drone (table physique, config.py)

CELL = 6.0
B = 16                  # cases par côté de bloc (96 px)
M = 8                   # marge pour la distance au mur autour d'un bloc (48 px > soft)
RUN = 8                 # un point de passage par tranche de 8 cases d'ouverture
K = 8                   # numéros fixes par côté : 8 = le maximum possible sur 16 cases, aucune ouverture n'est perdue
UNKNOWN = 4.0           # l'inconnu coûte 4 fois le connu : un explorateur peut y tenter un raccourci
UNKNOWN_CARRY = 60.0    # portant un blessé : 1 px d'inconnu vaut 60 px connus de détour. 100 px d'inconnu (6 000 px) perdent
                        # donc contre tout chemin déjà vu, et l'inconnu reste permis s'il n'y a rien d'autre (sous _max_cost)
DONE_CHANGED = 6        # bloc entièrement vu : fini, il faut un vrai changement de mur
OCC_CHANGED = 3         # un bloc est refait si autant de cases ont changé entre libre et mur ...
KNOWN_CHANGED = 12      # ... ou si autant de cases sont devenues connues (une seule suffit tous les REFRESH_PLANS calculs)
REFRESH_PLANS = 20      # blocs changés refaits tous les 20 calculs (100 pas), ou si la route traverse un mur neuf
TIGHT = 1e5             # coût d'un passage où le corps ne tient pas (ou d'un blessé) : pris seulement pour s'en dégager
ZONE = 1e7              # coût d'une case de zone interdite : traversée seulement par un drone déjà pris dedans
WALL = 1e10             # coût d'un mur : jamais traversé, une route qui en contient un est refusée (_max_cost)
EXIT_WIN = 2            # blocs autour du drone (192 px au moins) où l'on cherche la sortie quand il n'est pas au large
EXIT_FREE = 40          # cases : une place libre plus petite, fermée par une zone, n'est pas une sortie (on y reste pris)
UNWALL_R = 5            # cases (30 px) : drone placé dans un mur (erreur de position) : départ pris à moins de ça
BODY_R = WOUNDED_R      # px : rayon d'un blessé, obstacle de route (pas dans la carte)
FINE_LEN = 250.0        # px de route refaits en 3 px
BAND = 30.0             # px : demi-largeur de la bande de la passe 2
# sens de circulation (règle simple, après la route) : ligne du milieu du passage, arrondie, décalée à droite de la marche
LANE_HW_MAX = 60.0      # px : passage = largeur en travers de la marche au plus 2 x ça (pas les pièces)
LANE_OFF = 16.0         # px : décalage à droite du milieu : un demi-drone + 2
LANE_WALL = 15.0        # px : au moins ça du centre au mur après décalage (demi-drone de côté + 2), sinon vers le milieu
LANE_STEP = 6.0         # px entre points de la route refaite
LANE_SMOOTH = 6         # passes d'arrondi (moyenne 1/4 1/2 1/4)
LANE_RAY = 90.0         # px : portée des rayons en travers
LANE_OUT = 60.0         # px : sortie / entrée d'un passage tout droit dans son axe (puis on rejoint la route)
LANE_EXT = 48.0         # px : voie gardée avant / après un passage et à travers ses trous courts (entrées, angles)


def cost_of(occ, known, clear, carrying: bool, margin: float = 2.0, wall=None, zone=None) -> np.ndarray:
    """`wall`, `zone` : cases de `occ` qui sont un vrai mur / une zone interdite (sinon tout `occ` coûte TIGHT)."""
    hard = BODY + (8.0 if carrying else margin)
    soft = hard + 24.0
    c = 1.0 + 2.0 * np.clip((soft - clear) / (soft - hard), 0.0, 1.0)
    c = np.where(clear < hard, 15.0, c)
    c = np.where(known, c, c + UNKNOWN_CARRY if carrying else UNKNOWN * c)
    c = np.where(occ | (clear < BODY), TIGHT, c)
    if zone is not None:
        c = np.where(zone, ZONE, c)
    if wall is not None:
        c = np.where(wall, WALL, c)
    return c.astype(np.float32, copy=False)


def _block_graph(n: int = B):
    """Structure CSR des 8 voisins d'un carré de n x n cases (un bloc) : seules les valeurs changent."""
    idx = np.arange(n * n).reshape(n, n)
    src, dst, length = [], [], []
    for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
        a = idx[:n - dx, max(-dy, 0):n - max(dy, 0)]
        b = idx[dx:, max(dy, 0):n - max(-dy, 0)]
        assert a.shape == b.shape
        for s, d in ((a, b), (b, a)):
            src.append(s.ravel())
            dst.append(d.ravel())
            length.append(np.full(s.size, math.hypot(dx, dy)))
    src, dst, length = np.concatenate(src), np.concatenate(dst), np.concatenate(length)
    order = np.argsort(src * n * n + dst)
    src, dst, length = src[order], dst[order], length[order]
    indptr = np.concatenate(([0], np.cumsum(np.bincount(src, minlength=n * n)))).astype(np.int32)
    G = csr_matrix((np.ones(len(src), dtype=np.float64), dst.astype(np.int32), indptr), shape=(n * n, n * n))
    return G, src, dst, 0.5 * length


_NEIGH = _block_graph()
_NEIGH_WIN = _block_graph((2 * EXIT_WIN + 1) * B)     # fenêtre de sortie


_DILATE_M = np.ones((2 * M - 1, 2 * M - 1), np.uint8)
_B2_IDX = np.arange(B * B)
_DT_PAD = 40            # cases 6 px (240 px) : marge pour distanceTransform locale autour des blocs stale


class RoutePlanner:
    lanes = True            # rouler à droite (_keep_right) ; False : route telle quelle

    def __init__(self, grid_origin, shape3, lo_occ: float):
        self.origin = np.asarray(grid_origin, float)
        self._ox, self._oy = float(self.origin[0]), float(self.origin[1])
        self.lo_occ = lo_occ
        self.margin = 2.0               # px au-delà du corps : celle du contrôleur utilisé
        self.n6 = (shape3[0] // 2, shape3[1] // 2)
        self._nx1, self._ny1 = self.n6[0] - 1, self.n6[1] - 1
        self.nb = ((self.n6[0] + B - 1) // B, (self.n6[1] + B - 1) // B)
        full = (self.nb[0] * B, self.nb[1] * B)
        self.occ = np.zeros(full, bool)
        self.known = np.zeros(full, bool)
        self.occ[self.n6[0]:] = self.occ[:, self.n6[1]:] = True       # hors carte
        self.clear = np.full(full, 1e3, np.float32)
        self._occ0, self._known0 = self.occ.copy(), self.known.copy()   # état au dernier calcul de chaque bloc
        self._mocc = self.occ.copy()                    # murs de la carte seuls ; occ = murs + corps à contourner
        self._body = np.zeros(full, bool)              # corps + zones interdites
        self._zone = np.zeros(full, bool)
        self._zone0 = np.zeros(full, bool)
        self._zone_discs: list = []
        self._zone_dirty = False
        self._zone_masked = False           # True : _zone vient de set_zone_mask (zones diffusées), pas de disques
        self._bodies: list = []
        self._max_cost = 0.5 * TIGHT
        self.in_zone = False                # le drone est pris dans une zone interdite (dernier plan)
        self._exit = None                   # case libre par où il en sort le plus court, sans mur ; None : aucune
        self._free_from = None              # dernière position hors d'un mur : de quel côté du mur je suis
        # par mode (à vide, portant) : blocs construits, blocs à refaire, graphe de la passe 1
        self._mode = tuple(dict(built=set(), todo=set(), cost={}, blocks={}, intra={}, inter={}, graph=None) for _ in range(2))
        self._pending: set = set()                      # blocs changés, pas encore refaits
        self._far: set = set()                          # blocs de cibles lointaines, gardés dans la zone active
        self.L = None
        self.carrying = False
        self.stats = {"blocs": 0, "plans": 0}

    # ------------------------------------------------------------------ coordonnées
    def cell(self, p):
        ix = int((float(p[0]) - self._ox) // CELL)
        iy = int((float(p[1]) - self._oy) // CELL)
        if ix < 0:
            ix = 0
        elif ix > self._nx1:
            ix = self._nx1
        if iy < 0:
            iy = 0
        elif iy > self._ny1:
            iy = self._ny1
        return ix, iy

    def center(self, ix, iy):
        if np.ndim(ix) == 0 and np.ndim(iy) == 0:
            return np.array((self._ox + (float(ix) + 0.5) * CELL, self._oy + (float(iy) + 0.5) * CELL))
        return self.origin + (np.stack((ix, iy), -1) + 0.5) * CELL

    # ------------------------------------------------------------------ carte
    def set_bodies(self, points) -> None:
        """Corps à contourner (blessés). Pas de refonte immédiate des blocs : une piste tremble à chaque calcul, et
        path() la force déjà quand un obstacle neuf arrive sur la route."""
        self._bodies = [np.asarray(p, float) for p in points]
        if not self._bodies:
            np.copyto(self._body, self._zone)
            return
        new = self._zone.copy()
        W, H = new.shape
        r = int(BODY_R / CELL) + 1
        r2 = BODY_R * BODY_R
        ox, oy = self._ox, self._oy
        for p in self._bodies:
            ix, iy = self.cell(p)
            x0, x1 = max(ix - r, 0), min(ix + r + 1, W)
            y0, y1 = max(iy - r, 0), min(iy + r + 1, H)
            dx = ox + (np.arange(x0, x1, dtype=np.float64) + 0.5) * CELL - float(p[0])
            dy = oy + (np.arange(y0, y1, dtype=np.float64) + 0.5) * CELL - float(p[1])
            new[x0:x1, y0:y1] |= (dx * dx)[:, None] + (dy * dy)[None, :] <= r2
        self._body = new

    def set_zones(self, discs) -> None:
        """Zones interdites [(x, y, rayon)] (zones mortelles : zones.py). Prises comme des murs au prochain update."""
        key = tuple(sorted(set((round(x), round(y), round(r)) for x, y, r in discs)))
        if key == getattr(self, "_zone_key", ()):
            return
        self._zone_key = key
        self._zone_discs = list(key)
        self._zone_dirty = True
        new = np.zeros(self.occ.shape, bool)
        W, H = new.shape
        ox, oy = self._ox, self._oy
        for x, y, r in key:
            ix, iy = self.cell((x, y))
            k = int(r / CELL) + 1
            x0, x1 = max(ix - k, 0), min(ix + k + 1, W)
            y0, y1 = max(iy - k, 0), min(iy + k + 1, H)
            dx = ox + (np.arange(x0, x1, dtype=np.float64) + 0.5) * CELL - float(x)
            dy = oy + (np.arange(y0, y1, dtype=np.float64) + 0.5) * CELL - float(y)
            new[x0:x1, y0:y1] |= (dx * dx)[:, None] + (dy * dy)[None, :] <= r * r
        self._body = (self._body & ~self._zone) | new
        self._zone = new
        self._zone_masked = False

    def set_zone_mask(self, mask, discs) -> None:
        """Zones interdites déjà tracées en cases 6 px (diffuse.ZoneField.kill, forme de self._zone) ; `discs` : les
        centres (x, y, r), pour le drapeau des rayons et le journal. Prises comme des murs au prochain update."""
        if mask is None or not mask.any():
            mask = np.zeros(self.occ.shape, bool)
        if self._zone.shape == mask.shape and np.array_equal(mask, self._zone):
            return
        self._zone_key = None
        self._zone_discs = [tuple(d) for d in discs] or [(0, 0, 0)]
        if not mask.any():
            self._zone_discs = []
        self._zone_dirty = True
        self._body = (self._body & ~self._zone) | mask
        self._zone = mask.copy()
        self._zone_masked = True

    def update(self, L, dirty=None) -> None:
        """L : carte 3 px (log-odds) ; dirty : boîtes de cases 3 px changées (None : toute la carte)."""
        self.L = L
        if dirty is None:
            x0, x1, y0, y1 = 0, self.n6[0], 0, self.n6[1]
            has_box = x1 > x0 and y1 > y0
        else:
            x0, y0 = self.n6[0], self.n6[1]
            x1, y1 = 0, 0
            n6x, n6y = self.n6
            for a, b, c, d_ in dirty:
                xa = a // 2 if a > 0 else 0
                xb = (b + 1) // 2
                if xb > n6x:
                    xb = n6x
                ya = c // 2 if c > 0 else 0
                yb = (d_ + 1) // 2
                if yb > n6y:
                    yb = n6y
                if xb > xa and yb > ya:
                    if xa < x0:
                        x0 = xa
                    if xb > x1:
                        x1 = xb
                    if ya < y0:
                        y0 = ya
                    if yb > y1:
                        y1 = yb
            has_box = x1 > x0 and y1 > y0
        if has_box:                     # les boîtes se recouvrent beaucoup : une seule passe sur leur enveloppe
            Q = L[2 * x0:2 * x1, 2 * y0:2 * y1]
            a, b, c, e = Q[0::2, 0::2], Q[1::2, 0::2], Q[0::2, 1::2], Q[1::2, 1::2]
            hi = np.maximum(np.maximum(a, b), np.maximum(c, e))
            lo = np.minimum(np.minimum(a, b), np.minimum(c, e))
            s = (slice(x0, x1), slice(y0, y1))
            # hystérésis : un mur ne disparaît que redevenu franchement libre (pas de clignotement)
            self._mocc[s] = (hi > self.lo_occ) | (self._mocc[s] & (hi > 0.0))
            self.known[s] = (hi > 0.3) | (lo < -0.3)

        np.logical_or(self._mocc, self._body, out=self.occ)

        per_block = self._per_block
        d_occ = self.occ != self._occ0
        done = per_block(self._known0) >= 0.97 * B * B
        new_wall = self._mocc & ~self._occ0
        # un reste de quelques cases crues inconnues fermerait un chemin connu à un porteur (UNKNOWN_CARRY)
        known_min = 1 if (self.stats["plans"] + 1) % REFRESH_PLANS == 0 else KNOWN_CHANGED
        moved = ((per_block(d_occ) >= np.where(done, DONE_CHANGED, OCC_CHANGED))
                 | (per_block(new_wall) >= 2)
                 | (per_block(self.known != self._known0) >= known_min))
        if self._zone_dirty:
            moved |= per_block(self._zone != self._zone0) >= 1
        if not moved.any():
            self._zone_dirty = False
            return
        self._remeasure(moved, d_occ)
        if self._zone_dirty:
            self._zone_dirty = False
            self._flush()

    def _per_block(self, a):
        """Cases vraies par bloc (moyenne exacte par cv2, bien plus rapide que numpy)."""
        m = cv2.resize(a.view(np.uint8).astype(np.float32), (self.nb[1], self.nb[0]), interpolation=cv2.INTER_AREA)
        return np.rint(m * (B * B)).astype(int)

    def _remeasure(self, moved, d_occ) -> None:
        """Blocs `moved` (et voisins touchés) : distances aux murs remesurées, coûts à refaire (_pending)."""
        L = self.L
        # la distance au mur d'un voisin dépend des cases changées à moins de M cases
        d_occ = d_occ & np.repeat(np.repeat(moved, B, 0), B, 1)
        near = cv2.dilate(d_occ.view(np.uint8), _DILATE_M) > 0
        stale = moved | (self._per_block(near) > 0)
        sbx, sby = np.nonzero(stale)
        # distance aux murs mesurée sur la carte 3 px, découpée autour des blocs stale (+ marge _DT_PAD = 240 px)
        n6x, n6y = self.n6
        gx0 = max(int(sbx.min()) * B - _DT_PAD, 0)
        gx1 = min((int(sbx.max()) + 1) * B + _DT_PAD, n6x)
        gy0 = max(int(sby.min()) * B - _DT_PAD, 0)
        gy1 = min((int(sby.max()) + 1) * B + _DT_PAD, n6y)
        m3 = L[2 * gx0:2 * gx1, 2 * gy0:2 * gy1] > self.lo_occ
        d3 = np.minimum(cv2.distanceTransform((~m3).view(np.uint8), cv2.DIST_L2, 5), 1e3) * (CELL * 0.5)
        dsub = np.maximum(np.maximum(d3[0::2, 0::2], d3[1::2, 0::2]),
                          np.maximum(d3[0::2, 1::2], d3[1::2, 1::2]))
        if self._body[gx0:gx1, gy0:gy1].any():
            db = np.minimum(cv2.distanceTransform((~self._body[gx0:gx1, gy0:gy1]).view(np.uint8),
                                                  cv2.DIST_L2, 5), 1e3) * CELL
            np.minimum(dsub, db, out=dsub)
        dsub[self.occ[gx0:gx1, gy0:gy1]] = 0.0
        for bx, by in zip(sbx.tolist(), sby.tolist()):
            sx0, sx1 = bx * B, (bx + 1) * B
            sy0, sy1 = by * B, (by + 1) * B
            cx1, cy1 = min(sx1, n6x), min(sy1, n6y)
            if cx1 < sx1 or cy1 < sy1:
                self.clear[sx0:sx1, sy0:sy1] = 0.0
            if cx1 > sx0 and cy1 > sy0:
                self.clear[sx0:cx1, sy0:cy1] = dsub[sx0 - gx0:cx1 - gx0, sy0 - gy0:cy1 - gy0]
            self._occ0[sx0:sx1, sy0:sy1] = self.occ[sx0:sx1, sy0:sy1]
            self._known0[sx0:sx1, sy0:sy1] = self.known[sx0:sx1, sy0:sy1]
            self._zone0[sx0:sx1, sy0:sy1] = self._zone[sx0:sx1, sy0:sy1]
            self._pending.add((bx, by))

    # ------------------------------------------------------------------ blocs (cache)
    def _cost_block(self, bx, by):
        s = (slice(bx * B, (bx + 1) * B), slice(by * B, (by + 1) * B))
        return self._cost(s, self._known0).ravel()       # _known0 : ce que update() compare pour savoir s'il faut refaire

    def _cost(self, s, known):
        return cost_of(self.occ[s], known[s], self.clear[s], self.carrying, self.margin, self._mocc[s], self._zone[s])

    def _border(self, m, axis, bx, by):
        """Points de passage entre (bx, by) et son voisin selon `axis` ; refait les liaisons du graphe entre les deux."""
        other = (bx + 1, by) if axis == 0 else (bx, by + 1)
        if axis == 0:
            x, y0 = (bx + 1) * B - 1, by * B
            ys = slice(y0, y0 + B)
            o1, o2 = self.occ[x, ys], self.occ[x + 1, ys]
            c1, c2 = self.clear[x, ys], self.clear[x + 1, ys]
        else:
            x0, y = bx * B, (by + 1) * B - 1
            xs = slice(x0, x0 + B)
            o1, o2 = self.occ[xs, y], self.occ[xs, y + 1]
            c1, c2 = self.clear[xs, y], self.clear[xs, y + 1]
        o1_l, o2_l = o1.tolist(), o2.tolist()
        c1_l, c2_l = c1.tolist(), c2.tolist()
        pos_l = []
        idx = 0
        while idx < B:
            if o1_l[idx] or o2_l[idx]:
                idx += 1
                continue
            a = idx
            while idx < B and not o1_l[idx] and not o2_l[idx]:
                idx += 1
            b = idx
            for k in range(a, b, RUN):
                end = k + RUN if k + RUN < b else b
                mid = 0.5 * (k + end - 1)
                best_i = k
                r0 = c1_l[k] if c1_l[k] < c2_l[k] else c2_l[k]
                best_v = r0 - 0.01 * abs(k - mid)
                for q in range(k + 1, end):
                    rq = c1_l[q] if c1_l[q] < c2_l[q] else c2_l[q]
                    vq = rq - 0.01 * abs(q - mid)
                    if vq > best_v:
                        best_v, best_i = vq, q
                pos_l.append(best_i)
        if len(pos_l) > K:
            pos_l = sorted(sorted(pos_l, key=lambda i: -(c1_l[i] if c1_l[i] < c2_l[i] else c2_l[i]))[:K])
        pos = np.array(pos_l, np.intp)
        here = (B - 1) * B + pos if axis == 0 else pos * B + B - 1
        there = pos if axis == 0 else pos * B
        # côtés d'un bloc : 0 = x+, 1 = y+, 2 = x-, 3 = y-
        ba = m["blocks"].setdefault((bx, by), {})
        bb = m["blocks"].setdefault(other, {})
        ch_a = axis not in ba or not np.array_equal(ba[axis], here)
        ch_b = (axis + 2) not in bb or not np.array_equal(bb[axis + 2], there)
        ba[axis] = here
        bb[axis + 2] = there
        np_ = len(pos_l)
        i = self._node(bx, by, axis) + np.arange(np_)
        j = self._node(*other, axis + 2) + np.arange(np_)
        w = 0.5 * (m["cost"][bx, by][here] + m["cost"][other][there])
        m["inter"][axis, bx, by] = (np.concatenate((i, j)), np.concatenate((j, i)), np.concatenate((w, w)))
        return ch_a, ch_b

    def _node(self, bx, by, side):
        return ((bx * self.nb[1] + by) * 4 + side) * K

    def _block(self, m, k):
        """Distances (et prédécesseurs) des points de passage du bloc à toutes ses cases."""
        sides = m["blocks"].get(k, {})
        if sides:
            cells_l, ids_l = [], []
            bx, by = k
            for side, c in sides.items():
                if len(c):
                    cells_l.append(c)
                    ids_l.append(self._node(bx, by, side) + np.arange(len(c)))
            cells = np.concatenate(cells_l) if cells_l else np.zeros(0, np.intp)
            ids = np.concatenate(ids_l) if ids_l else np.zeros(0, np.intp)
        else:
            cells = ids = np.zeros(0, np.intp)
        G, src, dst, half = _NEIGH
        cost = m["cost"][k]
        G.data = half * (cost[src] + cost[dst])
        p = len(cells)
        if p:
            dist, pred = dijkstra(G, indices=cells, return_predecessors=True)
            dist = dist.astype(np.float32, copy=False)
            pred = pred.astype(np.int16, copy=False)
        else:
            dist, pred = np.zeros((0, B * B), np.float32), np.zeros((0, B * B), np.int16)
        m["intra"][k] = dict(cells=cells, ids=ids, dist=dist, pred=pred,
                             rows=np.repeat(ids, p), cols=np.tile(ids, p), vals=dist[:, cells].ravel())
        self.stats["blocs"] += 1

    def _refresh(self, m, active):
        """Refait les blocs changés ou nouveaux de la zone active, puis le graphe de la passe 1."""
        need = {k for k in m["todo"] if k in m["built"]} | (active - m["built"])
        if not need and m["graph"] is not None:
            return
        m["built"] |= need
        m["todo"] -= need
        for k in need:
            m["cost"][k] = self._cost_block(*k)
        touched = set(need)
        borders = set()
        for bx, by in need:
            for axis, a, b in ((0, (bx, by), (bx + 1, by)), (1, (bx, by), (bx, by + 1)),
                               (0, (bx - 1, by), (bx, by)), (1, (bx, by - 1), (bx, by))):
                if a in m["built"] and b in m["built"]:
                    borders.add((axis, a, b))
        for axis, a, b in borders:
            ch_a, ch_b = self._border(m, axis, *a)
            if ch_a:
                touched.add(a)
            if ch_b:
                touched.add(b)
        for k in touched:
            self._block(m, k)
        parts = [(d["rows"], d["cols"], d["vals"]) for d in m["intra"].values()] + list(m["inter"].values())
        rows, cols, vals = (np.concatenate([p[i] for p in parts]) for i in range(3))
        off_diag = rows != cols
        n = self.nb[0] * self.nb[1] * 4 * K
        m["graph"] = csr_matrix((vals[off_diag].astype(np.float64, copy=False), (rows[off_diag], cols[off_diag])), shape=(n, n))

    def _flush(self) -> None:
        for m in self._mode:
            m["todo"] |= self._pending
        self._pending = set()

    # ------------------------------------------------------------------ passe 1
    def plan(self, start, carrying: bool) -> None:
        self.carrying = bool(carrying)
        self.stats["plans"] += 1
        if self.stats["plans"] % REFRESH_PLANS == 0:
            self._flush()
        self._start = self._unwall(np.asarray(start, float))
        sx, sy = self.cell(self._start)
        kx = np.flatnonzero(self.known.any(1))
        ky = np.flatnonzero(self.known.any(0))
        if len(kx) == 0:
            kx, ky = np.array((sx,)), np.array((sy,))
        x0, x1 = max(min(int(kx[0]), sx) // B - 1, 0), min(max(int(kx[-1]), sx) // B + 2, self.nb[0])
        y0, y1 = max(min(int(ky[0]), sy) // B - 1, 0), min(max(int(ky[-1]), sy) // B + 2, self.nb[1])
        for fx, fy in self._far:
            x0, x1, y0, y1 = min(x0, fx), max(x1, fx + 1), min(y0, fy), max(y1, fy + 1)
        m = self._mode[self.carrying]
        self._refresh(m, {(bx, by) for bx in range(x0, x1) for by in range(y0, y1)})
        self._m = m
        # le drone : un nœud de plus (une ligne ajoutée au graphe), relié aux points de passage de son bloc ; pris dans
        # une zone ou trop près d'un mur : relié à ceux de toute la fenêtre de sortie
        self._from_start(sx, sy)
        ids_l, d_l = [], []
        x0, y0, nw = (v // B for v in self._win)
        for k in ((x0 + i, y0 + j) for i in range(nw) for j in range(nw)):
            blk = m["intra"].get(k)
            if blk is not None:
                d = self._direct(k)
                ids_l.append(blk["ids"])
                d_l.append(d[blk["cells"]])
        ids, dist = np.concatenate(ids_l), np.concatenate(d_l)
        S = m["graph"]
        n = S.shape[0]
        full = csr_matrix((np.concatenate((S.data, dist)),
                           np.concatenate((S.indices, ids.astype(S.indices.dtype))),
                           np.concatenate((S.indptr, [S.indptr[-1] + len(ids)]))), shape=(n + 1, n + 1))
        self.n = n
        self.g, self.gpred = dijkstra(full, indices=n, return_predecessors=True)
        self._fields: dict = {}

    def _unwall(self, start):
        """Départ de la route. Position dans un mur (erreur de position) : la case hors mur la plus proche, du côté d'où
        je viens si je le sais ; sinon la route pourrait partir de l'autre côté du mur."""
        ix, iy = self.cell(start)
        if not self._mocc[ix, iy]:
            self._free_from = start.copy()
            return start
        k = UNWALL_R
        X, Y = np.mgrid[max(ix - k, 0):min(ix + k + 1, self.n6[0]), max(iy - k, 0):min(iy + k + 1, self.n6[1])]
        ok = ~self._mocc[X, Y]
        X, Y = X[ok], Y[ok]
        if len(X) == 0:
            return start
        C = self.center(X, Y)
        order = np.argsort(((C - start) ** 2).sum(1))
        came = self._free_from
        if came is not None and float(np.linalg.norm(came - start)) < 2 * k * CELL:
            cx, cy = self.cell(came)
            for i in order:
                if not self._mocc[cx, cy] and self._clear_sight(int(X[i]), int(Y[i]), cx, cy):
                    return C[i]
        return C[order[0]]

    def _from_start(self, sx, sy) -> None:
        """Distances du drone aux cases autour de lui (_win : coin et côté de la fenêtre, _sd, _sp), sortie (_exit) et
        coût au-delà duquel une cible est refusée (_max_cost). Au large : son bloc suffit et aucune case serrée, zone ou
        mur n'est permise. Sinon : une fenêtre plus large, et le seul écart permis est la sortie la moins chère."""
        self._sb = (sx // B, sy // B)
        w0 = ((self._sb[0] - EXIT_WIN) * B, (self._sb[1] - EXIT_WIN) * B)
        size = (2 * EXIT_WIN + 1) * B
        g = (slice(max(w0[0], 0), min(w0[0] + size, self.occ.shape[0])),
             slice(max(w0[1], 0), min(w0[1] + size, self.occ.shape[1])))
        zone = self._zone[g]
        open_ = not self.occ[sx, sy] and self.clear[sx, sy] >= BODY
        free = None
        self.in_zone = False
        if not open_ or zone.any():
            free = (~self.occ[g] & (self.clear[g] >= BODY)).view(np.uint8)
            if zone.any():
                r = int(BODY / CELL) + 1
                x0, y0 = max(sx - r, 0), max(sy - r, 0)
                near = np.argwhere(self._zone[x0:sx + r + 1, y0:sy + r + 1]) + (x0, y0)
                self.in_zone = bool((((near - (sx, sy)) ** 2).sum(1) * CELL ** 2 < BODY ** 2).any())
                free = self._real_exits(free, zone)
                if open_ and not free[sx - g[0].start, sy - g[1].start]:
                    self.in_zone, open_ = True, False          # au large, mais dans un trou fermé par la zone
        self._max_cost, self._exit = 0.5 * TIGHT, None
        if open_:
            self._win = (self._sb[0] * B, self._sb[1] * B, B)
            G, src, dst, half = _NEIGH
            cost = self._m["cost"][self._sb]
        else:
            self._win = (*w0, size)
            G, src, dst, half = _NEIGH_WIN
            cost = np.full((size, size), WALL, np.float32)
            cost[g[0].start - w0[0]:g[0].stop - w0[0], g[1].start - w0[1]:g[1].stop - w0[1]] = self._cost(g, self.known)
            cost = cost.ravel()
        G.data = half * (cost[src] + cost[dst])
        self._sd, self._sp = dijkstra(G, indices=(sx - self._win[0]) * self._win[2] + sy - self._win[1],
                                      return_predecessors=True)
        if open_:
            return
        ex, ey = np.nonzero(free)
        ex, ey = ex + g[0].start, ey + g[1].start
        d = self._sd[(ex - w0[0]) * size + ey - w0[1]]
        i = int(np.argmin(d)) if len(d) else -1
        # sortie : jamais par un mur, et par une zone seulement si on y est déjà
        if i >= 0 and d[i] < (0.5 * WALL if self.in_zone else 0.5 * ZONE):
            self._exit = (int(ex[i]), int(ey[i]))
            self._max_cost = float(d[i]) + 0.5 * TIGHT

    @staticmethod
    def _real_exits(free, zone):
        """Cases libres (0/1) sans les trous de moins de EXIT_FREE cases bordés par une zone."""
        n, lab, st, _ = cv2.connectedComponentsWithStats(free, connectivity=4)
        small = st[:, cv2.CC_STAT_AREA] < EXIT_FREE
        small[0] = False
        if small.any():                                      # une place coupée par le bord de la fenêtre n'est pas petite
            small[np.unique(np.concatenate((lab[0], lab[-1], lab[:, 0], lab[:, -1])))] = False
        if not small.any():
            return free
        r = int(BODY / CELL) + 1
        by_zone = np.unique(lab[cv2.dilate(zone.view(np.uint8), np.ones((2 * r + 1, 2 * r + 1), np.uint8)) > 0])
        hole = np.zeros(n, bool)
        hole[by_zone] = True
        return np.where((small & hole)[lab], 0, free).astype(np.uint8)

    def _direct(self, k):
        """Coût direct du drone à chaque case du bloc k (sans point de passage) ; None : hors de la fenêtre."""
        x0, y0, size = self._win
        x, y = k[0] * B - x0, k[1] * B - y0
        if not (0 <= x < size and 0 <= y < size):
            return None
        return self._sd.reshape(size, size)[x:x + B, y:y + B].ravel()

    def near_zone(self, p) -> bool:
        """Zone interdite dans la fenêtre de sortie autour de p (test rapide avant un calcul)."""
        ix, iy = self.cell(p)
        k = EXIT_WIN * B
        return bool(self._zone[max(ix - k, 0):ix + k + 1, max(iy - k, 0):iy + k + 1].any())

    def zone_rays(self, p, V, reach: float):
        """Distance (px) de p au bord de la zone interdite dans chaque direction V (unités, (n, 2)) ; inf au-delà de
        `reach`. None : aucune zone à portée, ou p est dedans (il doit pouvoir en sortir)."""
        ix, iy = self.cell(p)
        k = int(reach / CELL) + 1
        if not self._zone[max(ix - k, 0):ix + k + 1, max(iy - k, 0):iy + k + 1].any():
            return None
        s = np.arange(0.0, reach, CELL / 2)
        c = np.floor((np.asarray(p, float) + s[:, None, None] * V - self.origin) / CELL).astype(int)
        c = np.clip(c, 0, np.array(self._zone.shape) - 1)
        hit = self._zone[c[..., 0], c[..., 1]]
        return None if hit[0].any() else np.where(hit.any(0), s[np.argmax(hit, 0)], np.inf)

    def crosses_zone(self, path, reach: float) -> bool:
        """Les `reach` premiers px de `path` passent dans une zone interdite : c'est une route de sortie."""
        path = np.asarray(path, float)
        s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))))
        q = np.arange(0.0, min(float(s[-1]), reach) + 1e-6, CELL / 2)
        c = np.floor((np.stack((np.interp(q, s, path[:, 0]), np.interp(q, s, path[:, 1])), 1) - self.origin) / CELL)
        c = np.clip(c.astype(int), 0, np.array(self._zone.shape) - 1)
        return bool(self._zone[c[:, 0], c[:, 1]].any())

    def blocked(self, path, pos) -> bool:
        """La suite de `path` (après sa projection de `pos`) passe par un mur ou une zone interdite."""
        path = np.asarray(path, float)
        a, seg = path[:-1], np.diff(path, axis=0)
        if len(seg) == 0:
            return False
        tt = np.clip(((pos - a) * seg).sum(1) / np.maximum((seg ** 2).sum(1), 1e-9), 0.0, 1.0)
        k = int(np.argmin(((a + seg * tt[:, None] - pos) ** 2).sum(1)))
        P = np.vstack((a[k] + tt[k] * seg[k], path[k + 1:]))
        s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))))
        q = np.append(np.arange(0.0, s[-1], CELL / 2), s[-1])
        c = np.floor((np.stack((np.interp(q, s, P[:, 0]), np.interp(q, s, P[:, 1])), 1) - self.origin) / CELL).astype(int)
        c = np.clip(c, 0, np.array(self.occ.shape) - 1)
        return bool((self._mocc[c[:, 0], c[:, 1]] | self._zone[c[:, 0], c[:, 1]]).any())

    def exit_path(self):
        """Route pour sortir d'une zone interdite par le côté libre le plus proche ; None : pas pris, ou aucune sortie."""
        return self.path(self._exit) if self.in_zone and self._exit is not None else None

    def _field(self, k):
        """Coût du drone à chaque case du bloc k, et par quel point de passage (-1 : directement)."""
        f = self._fields.get(k)
        if f is None:
            blk = self._m["intra"].get(k)
            if blk is not None and len(blk["cells"]):
                tot = self.g[blk["ids"], None] + blk["dist"]
                via = np.argmin(tot, 0)
                d = tot[via, _B2_IDX]
            else:
                d, via = np.full(B * B, np.inf), np.full(B * B, -1)
            sd = self._direct(k)
            if sd is not None:
                direct = sd <= d
                d = np.where(direct, sd, d)
                via = np.where(direct, -1, via)
            f = self._fields[k] = (d, via)
        return f

    def _costs(self, ix, iy):
        out = np.full(len(ix), np.inf)
        nb1 = self.nb[1]
        bx, by = ix // B, iy // B
        code = bx * nb1 + by
        if len(code) == 0:
            return out
        order = np.argsort(code)
        sc = code[order]
        cuts = np.flatnonzero(sc[1:] != sc[:-1]) + 1
        starts = np.concatenate(([0], cuts))
        ends = np.concatenate((cuts, [len(sc)]))
        local = (ix % B) * B + (iy % B)
        for s, e in zip(starts.tolist(), ends.tolist()):
            c = int(sc[s])
            d, _ = self._field((c // nb1, c % nb1))
            sel = order[s:e]
            out[sel] = d[local[sel]]
        return out

    # ------------------------------------------------------------------ cibles
    def _clear_sight(self, x: int, y: int, tx: int, ty: int) -> bool:
        """Aucun mur vrai (_mocc) strictement entre la case (x, y) et la cible (tx, ty)."""
        n = max(abs(tx - x), abs(ty - y))
        if n <= 1:
            return True
        mocc = self._mocc
        for k in range(1, n):
            cx = int(round(x + (tx - x) * k / n))
            cy = int(round(y + (ty - y) * k / n))
            if mocc[cx, cy]:
                return False
        return True

    def nearest_reachable(self, target, radius: float = 60.0, sight: bool = False):
        """Case libre la plus proche de `target` (qui peut être dans un obstacle). -> (coût, case) ou None.
        Si `sight=True`, n'accepte que les cases qui voient `target` sans traverser de mur vrai (_mocc)."""
        tx, ty = self.cell(target)
        r = int(radius / CELL)
        X, Y = np.mgrid[max(tx - r, 0):min(tx + r + 1, self.n6[0]), max(ty - r, 0):min(ty + r + 1, self.n6[1])]
        free = ~self.occ[X, Y]
        if self.in_zone:                    # pris dans une zone : la cible est dehors, pas au bord où je suis
            free &= self.clear[X, Y] >= BODY
        X, Y = X[free], Y[free]
        if len(X) == 0:
            return None
        D = self._costs(X, Y)
        far = (tx // B, ty // B)
        if not np.isfinite(D).any() and far not in self._far:     # cible au-delà du connu : étendre la passe 1
            self._far.add(far)
            self.plan(self._start, self.carrying)
            D = self._costs(X, Y)
        D = np.where(D < self._max_cost, D, np.inf)              # ne jamais traverser un mur / zone interdite
        if not np.isfinite(D).any():
            return None
        score = D + 20.0 * np.hypot(X - tx, Y - ty)      # d'abord près de la cible, même dans l'inconnu
        if not sight:
            i = int(np.argmin(score))
            return (float(D[i]), (int(X[i]), int(Y[i]))) if np.isfinite(D[i]) else None
        ok = np.flatnonzero(np.isfinite(D))
        for i in ok[np.argsort(score[ok])]:
            if self._clear_sight(int(X[i]), int(Y[i]), tx, ty):
                return (float(D[i]), (int(X[i]), int(Y[i])))
        return None

    def frontiers(self, min_cells: int = 6):
        """Frontières (libre connu au bord de l'inconnu) : [(coût, point)] par coût croissant."""
        kx, ky = np.flatnonzero(self.known.any(1)), np.flatnonzero(self.known.any(0))
        if len(kx) == 0:
            return []
        x0, y0 = max(kx[0] - 1, 0), max(ky[0] - 1, 0)
        s = (slice(x0, kx[-1] + 2), slice(y0, ky[-1] + 2))
        free = self.known[s] & ~self.occ[s] & (self.clear[s] >= BODY)
        unk = cv2.dilate((~self.known[s]).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        return self._clusters(free & unk, x0, y0, min_cells)

    def unseen_walls(self, seen, min_cells: int = 4):
        """Murs connus pas encore revus (`seen` : cases 6 px vues pendant ce passage) : cases libres d'où y aller."""
        free = ~self.occ & self.known & (self.clear >= BODY + self.margin)
        todo = (self.occ & self.known & ~seen).astype(np.uint8)
        near = cv2.dilate(todo, np.ones((11, 11), np.uint8)) > 0
        return self._clusters(free & near, 0, 0, min_cells)

    def _clusters(self, mask, x0, y0, min_cells):
        n, lab = cv2.connectedComponents(mask.astype(np.uint8), connectivity=8)
        if n <= 1:
            return []
        ix, iy = np.nonzero(lab)
        k = lab[ix, iy]
        ix, iy = ix + x0, iy + y0
        d = self._costs(ix, iy)
        order = np.lexsort((d, k))                     # par frontière, la case la moins chère d'abord
        first = order[np.r_[True, k[order][1:] != k[order][:-1]]]
        size = np.bincount(k, minlength=n)
        keep = first[(size[k[first]] >= min_cells) & np.isfinite(d[first]) & (d[first] < self._max_cost)]
        keep = keep[np.argsort(d[keep])]
        return [(float(d[i]), self.center(ix[i], iy[i])) for i in keep]

    def seen_ahead(self, path, pos=None, reach: float = 200.0):
        """Px de route déjà vus devant avant la première case inconnue ; None : tout est vu sur `reach`.
        Mesuré depuis `pos` (projeté sur la route : la route part d'où était le drone au dernier calcul, jusqu'à
        PLAN_PERIOD pas plus tôt), sinon depuis le début de la route."""
        path = np.asarray(path, float)
        seg = np.diff(path, axis=0)
        s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(seg, axis=1))))
        s0 = 0.0
        if pos is not None and len(seg):
            L2 = np.maximum((seg ** 2).sum(1), 1e-9)
            tt = np.clip(((np.asarray(pos, float) - path[:-1]) * seg).sum(1) / L2, 0.0, 1.0)
            k = int(np.argmin(((path[:-1] + seg * tt[:, None] - pos) ** 2).sum(1)))
            s0 = float(s[k] + tt[k] * (s[k + 1] - s[k]))
        d = s0 + np.arange(0.0, min(reach, s[-1] - s0), CELL)
        if len(d) == 0:
            return None
        q = np.floor((np.stack((np.interp(d, s, path[:, 0]), np.interp(d, s, path[:, 1])), 1) - self.origin) / CELL)
        q = np.clip(q.astype(int), 0, np.array(self.known.shape) - 1)
        unseen = np.flatnonzero(~self.known[q[:, 0], q[:, 1]])
        return float(d[unseen[0]] - s0) if len(unseen) else None

    # ------------------------------------------------------------------ route
    def coarse_cells(self, goal):
        """Cases 6 px de la route de la passe 1, du drone à `goal`."""
        def local(blk_key, c):
            return blk_key[0] * B + c // B, blk_key[1] * B + c % B

        def walk(pred, key, c, out):            # remonte les prédécesseurs d'un bloc, de c vers sa source
            while c >= 0:
                out.append(local(key, c))
                c = int(pred[c])

        def walk_start(ix, iy, out):            # le début : de la case (ix, iy) au drone, dans la fenêtre de départ
            x0, y0, size = self._win
            c = (ix - x0) * size + iy - y0
            while c >= 0:
                out.append((x0 + c // size, y0 + c % size))
                c = int(self._sp[c])

        k = (goal[0] // B, goal[1] // B)
        c = (goal[0] % B) * B + goal[1] % B
        _, via = self._field(k)
        out: list = []                          # à l'envers
        if via[c] < 0:
            walk_start(*goal, out)
            return out[::-1]
        intra = self._m["intra"]

        def where(node):                        # nœud -> (bloc, rang dans le bloc)
            b = node // (4 * K)
            key = (b // self.nb[1], b % self.nb[1])
            return key, int(np.flatnonzero(intra[key]["ids"] == node)[0])

        walk(intra[k]["pred"][via[c]], k, c, out)
        node = int(intra[k]["ids"][via[c]])
        while True:
            prev = int(self.gpred[node])
            if prev < 0:
                break
            key, i = where(node)
            cell = int(intra[key]["cells"][i])
            if prev == self.n:
                walk_start(*local(key, cell), out)
                break
            pk, pi = where(prev)
            if pk == key:                       # traversée du bloc : de `cell` vers le point d'avant
                walk(intra[key]["pred"][pi], key, cell, out)
            else:
                out.append(local(key, cell))
            node = prev
        return out[::-1]

    def path(self, goal):
        """Route (points monde) du drone à la case `goal` : début en 3 px (passe 2), le reste en 6 px. None : un mur ou
        une zone neuve vient de fermer la seule route."""
        cells = np.array(self.coarse_cells(goal))
        for k in range(4):                  # mur / zone neuve sur la route
            hit = cells[1:][self.occ[cells[1:, 0], cells[1:, 1]]]
            if not len(hit):
                break
            d_occ = self.occ != self._occ0
            new = np.zeros(self.nb, bool)   # blocs au changement trop petit pour update() (OCC_CHANGED), mais sur la route
            if k == 3:                      # toujours fermée : tous les blocs changés
                new = self._per_block(d_occ) > 0
            else:
                h = hit[d_occ[hit[:, 0], hit[:, 1]]]
                new[h[:, 0] // B, h[:, 1] // B] = True
            if not (self._pending or new.any()):
                break
            if new.any():
                self._remeasure(new, d_occ)
            self._flush()
            self.stats["forces"] = self.stats.get("forces", 0) + 1
            self.plan(self._start, self.carrying)
            if not self._costs(np.array(goal[:1]), np.array(goal[1:]))[0] < self._max_cost:
                return None
            cells = np.array(self.coarse_cells(goal))
        pts = self.center(cells[:, 0], cells[:, 1])
        length = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))))
        cut = int(np.searchsorted(length, FINE_LEN, "right"))
        out = self._fine(pts[:cut])
        if cut < len(pts):                  # au-delà : toutes les cases de 6 px (en sauter coupait les coins de mur)
            out = np.concatenate((out, pts[cut:]))
        return self._keep_right(out)

    def _rays(self, Q, V):
        """Distance (px) de chaque point de Q au premier mur (ou zone interdite) dans la direction V, au plus LANE_RAY."""
        res = CELL / 2
        k = np.arange(0.0, LANE_RAY + res, res)
        X = Q[:, None, :] + V[:, None, :] * k[None, :, None]
        c = np.floor((X - self.origin) / res).astype(int)
        W, H = self.L.shape
        inside = (c[..., 0] >= 0) & (c[..., 1] >= 0) & (c[..., 0] < W) & (c[..., 1] < H)
        wall = ~inside
        wall[inside] = self.L[c[..., 0][inside], c[..., 1][inside]] > self.lo_occ
        if self._zone_discs:
            c6 = np.clip(c // 2, 0, np.array((self.n6[0] - 1, self.n6[1] - 1)))
            wall[inside] |= self._zone[c6[..., 0][inside], c6[..., 1][inside]]
        hit = wall.any(1)
        return np.where(hit, k[np.argmax(wall, 1)], LANE_RAY)

    def _safe_revert(self, cand, ref):
        """Empêche un décalage ou un lissage de rapprocher la route d'un mur / zone interdite ou de couper un angle."""
        c_ref = np.floor((ref - self.origin) / CELL).astype(int)
        c_ref[:, 0] = np.clip(c_ref[:, 0], 0, self.n6[0] - 1)
        c_ref[:, 1] = np.clip(c_ref[:, 1], 0, self.n6[1] - 1)
        min_cl = np.minimum(LANE_WALL, self.clear[c_ref[:, 0], c_ref[:, 1]])
        out = cand.copy()
        for frac in (0.5, 0.0):
            cc = np.floor((out - self.origin) / CELL).astype(int)
            cc[:, 0] = np.clip(cc[:, 0], 0, self.n6[0] - 1)
            cc[:, 1] = np.clip(cc[:, 1], 0, self.n6[1] - 1)
            bad = self.occ[cc[:, 0], cc[:, 1]] | (self.clear[cc[:, 0], cc[:, 1]] < min_cl - 0.5)
            if len(out) > 1:
                mid = 0.5 * (out[:-1] + out[1:])
                cm = np.floor((mid - self.origin) / CELL).astype(int)
                cm[:, 0] = np.clip(cm[:, 0], 0, self.n6[0] - 1)
                cm[:, 1] = np.clip(cm[:, 1], 0, self.n6[1] - 1)
                mbad = self.occ[cm[:, 0], cm[:, 1]] | (self.clear[cm[:, 0], cm[:, 1]] < np.minimum(min_cl[:-1], min_cl[1:]) - 1.0)
                bad[:-1] |= mbad
                bad[1:] |= mbad
            if not bad.any():
                break
            out[bad] = frac * out[bad] + (1.0 - frac) * ref[bad]
        return out

    def _straight_mouths(self, M, nar, taper):
        """A : sortir d'un passage (et y entrer) dans son axe, tout droit sur LANE_OUT px, au lieu de tourner dans
        l'embouchure : les deux files se croisent plus loin. Mélange avec la route (poids 1 à l'embouchure, 0 à LANE_OUT),
        pas si un mur est trop près de la ligne droite."""
        n = int(LANE_OUT / LANE_STEP)
        if not nar.any() or len(M) < 3:
            return M
        out = M.copy()
        e = np.flatnonzero(np.diff(nar.astype(int)))                     # changements passage <-> pièce
        for k in e:
            if nar[k]:                                                   # sortie en k (passage), pièce après
                a, sgn, rng = k, 1, range(k + 1, min(k + 1 + n, len(M) - 1))
            else:                                                        # entrée en k + 1, pièce avant
                a, sgn, rng = k + 1, -1, range(k, max(k - n, 0), -1)
            u = M[min(a + 2, len(M) - 1)] - M[max(a - 2, 0)]
            u /= max(float(np.linalg.norm(u)), 1e-6)
            for j in rng:
                d = abs(j - a) * LANE_STEP
                S = M[a] + sgn * d * u
                ix, iy = self.cell(S)
                if self.occ[ix, iy] or self.clear[ix, iy] < LANE_WALL + 4.0:
                    break
                w = (1.0 - d / LANE_OUT) * taper[j]
                cand = w * S + (1.0 - w) * M[j]
                cx, cy = self.cell(cand)
                if self.occ[cx, cy] or self.clear[cx, cy] < LANE_WALL + 2.0:
                    break
                out[j] = cand
        for _ in range(2):
            out[1:-1] = 0.5 * out[1:-1] + 0.25 * (out[:-2] + out[2:])
        return self._safe_revert(out, M)

    def _keep_right(self, P):
        """Rouler à droite : dans un passage (largeur en travers <= 2 LANE_HW_MAX), la route passe sur la ligne du milieu,
        arrondie, puis est décalée à droite de la marche de LANE_OFF ; si le mur est alors à moins de LANE_WALL, on revient
        vers le milieu d'autant. Couloir d'un drone de large : décalage nul, une seule route. La voie est gardée LANE_EXT px
        avant et après un passage (on se range avant d'entrer, on reste rangé en sortant : les deux files se croisent
        plus loin, pas dans l'embouchure) et à travers les angles et portes. Ailleurs dans les pièces : route inchangée."""
        if not self.lanes or len(P) < 2:
            return P
        s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))))
        if s[-1] < 3 * LANE_STEP:
            return P
        q = np.append(np.arange(0.0, s[-1], LANE_STEP), s[-1])
        Q = np.stack((np.interp(q, s, P[:, 0]), np.interp(q, s, P[:, 1])), 1)

        def frame(Q):
            U = np.empty_like(Q)                                         # sens de marche sur +-3 points (marches de 3 px)
            k = 3
            U[:] = np.roll(Q, -k, 0) - np.roll(Q, k, 0)
            U[:k] = Q[min(k, len(Q) - 1)] - Q[0]
            U[-k:] = Q[-1] - Q[max(len(Q) - 1 - k, 0)]
            U /= np.maximum(np.linalg.norm(U, axis=1, keepdims=True), 1e-6)
            R = np.stack((U[:, 1], -U[:, 0]), 1)                         # droite de la marche (y vers le haut)
            dr, dl = self._rays(Q, R), self._rays(Q, -R)
            return R, dr, dl, (dr + dl <= 2 * LANE_HW_MAX) & (dr < LANE_RAY) & (dl < LANE_RAY)

        def smooth(x, n=2):                                              # médiane sur 5 puis moyenne sur 5
            x = np.median(np.lib.stride_tricks.sliding_window_view(np.pad(x, 2, mode="edge"), 5), axis=1)
            for _ in range(n):
                x = np.convolve(np.pad(x, 2, mode="edge"), np.ones(5) / 5, "valid")
            return x

        idx = np.arange(len(Q))
        ext = LANE_EXT / LANE_STEP

        def extend(x, nar):                                              # A : valeur du passage le plus proche, gardée
            if not nar.any():                                            # LANE_EXT px avant / après lui, et à travers
                return np.zeros(len(x))                                  # les trous courts (angle, porte)
            k = idx[nar]
            gap = np.min(np.abs(idx[:, None] - k[None, :]), axis=1)
            return np.where(gap <= ext, np.interp(idx, k, x[nar]), 0.0)

        taper = np.clip((idx[-1] - idx) * LANE_STEP / LANE_EXT, 0.0, 1.0)  # bout : on arrive là où l'on va (pas au
        R, dr, dl, nar = frame(Q)                                          # départ : le drone y roule déjà à droite)
        mid = taper * smooth(extend(0.5 * (dr - dl), nar))
        mid = np.clip(mid, -np.maximum(dl - LANE_WALL, 0.0), np.maximum(dr - LANE_WALL, 0.0))
        M = Q + R * mid[:, None]                                         # sur la ligne du milieu
        for _ in range(LANE_SMOOTH):                                     # arrondi (bouts fixes)
            M[1:-1] = 0.5 * M[1:-1] + 0.25 * (M[:-2] + M[2:])
        M = self._safe_revert(M, Q)
        M = self._straight_mouths(M, nar, taper)
        R, dr, dl, nar = frame(M)
        off = taper * smooth(extend(np.clip(np.minimum(LANE_OFF, dr - LANE_WALL), 0.0, None), nar))
        out = M + R * np.minimum(off, np.maximum(dr - LANE_WALL, 0.0))[:, None]   # jamais plus près du mur que LANE_WALL
        out = self._safe_revert(out, Q)
        out[0], out[-1] = P[0], P[-1]
        return self._simplify_safe(out, Q)

    def _simplify_safe(self, out, ref, eps: float = 2.0):
        """Simplification (approxPolyDP, eps px) qui ne défait pas _safe_revert : une corde qui passe plus près d'un mur
        que la route vérifiée (ou dans un mur) est rendue à ses points d'origine."""
        idx = cv2.approxPolyDP(out.astype(np.float32).reshape(-1, 1, 2), eps, False)
        keep = [int(np.flatnonzero(np.all(np.abs(out - p) < 1e-3, axis=1))[0]) for p in idx[:, 0].astype(float)]
        keep = sorted(set(keep) | {0, len(out) - 1})
        clr = self.clear
        res = []
        for a, b in zip(keep[:-1], keep[1:]):
            res.append(a)
            if b - a < 2:
                continue
            n = max(int(np.linalg.norm(out[b] - out[a]) / 3.0), 1)
            pts = out[a] + (out[b] - out[a]) * (np.arange(1, n) / n)[:, None]
            if not len(pts):
                continue
            c = np.floor((pts - self.origin) / CELL).astype(int)
            c[:, 0] = np.clip(c[:, 0], 0, self.n6[0] - 1)
            c[:, 1] = np.clip(c[:, 1], 0, self.n6[1] - 1)
            cr = np.floor((ref[a:b + 1] - self.origin) / CELL).astype(int)
            cr[:, 0] = np.clip(cr[:, 0], 0, self.n6[0] - 1)
            cr[:, 1] = np.clip(cr[:, 1], 0, self.n6[1] - 1)
            need = min(LANE_WALL, float(clr[cr[:, 0], cr[:, 1]].min()))
            if self.occ[c[:, 0], c[:, 1]].any() or float(clr[c[:, 0], c[:, 1]].min()) < need - 0.5:
                res.extend(range(a + 1, b))                 # corde dangereuse : on garde la route vérifiée
        res.append(keep[-1])
        return out[res]

    def _fine(self, pts):
        """Passe 2 : Dijkstra 3 px dans la bande autour de `pts` (points monde de la passe 1)."""
        res = CELL / 2
        if len(pts) < 2:
            return pts
        pad = BAND + 24.0
        lo = np.maximum(((pts.min(0) - pad - self.origin) / res).astype(int), 0)
        hi = np.minimum(((pts.max(0) + pad - self.origin) / res).astype(int) + 1, np.array(self.L.shape))
        L = self.L[lo[0]:hi[0], lo[1]:hi[1]]
        org = self.origin + lo * res
        wall = L > self.lo_occ
        occ = wall.copy()
        zone = np.zeros(L.shape, bool)
        for p in self._bodies:
            u = (p - org) / res - 0.5
            if -6 < u[0] < L.shape[0] + 6 and -6 < u[1] < L.shape[1] + 6:
                disc = np.zeros(L.shape, np.uint8)
                cv2.circle(disc, (int(round(u[1])), int(round(u[0]))), int(BODY_R / res), 1, -1)
                occ |= disc > 0
        if self._zone_masked and self._zone_discs:      # zones diffusées : la case 6 px de chaque case 3 px
            ii = np.clip((lo[0] + np.arange(L.shape[0])) // 2, 0, self._zone.shape[0] - 1)
            jj = np.clip((lo[1] + np.arange(L.shape[1])) // 2, 0, self._zone.shape[1] - 1)
            zone = self._zone[np.ix_(ii, jj)]
        for zx, zy, zr in (() if self._zone_masked else self._zone_discs):
            u = (np.array((zx, zy), float) - org) / res - 0.5
            rr = int(math.ceil(zr / res))
            if -rr < u[0] < L.shape[0] + rr and -rr < u[1] < L.shape[1] + rr:
                disc = np.zeros(L.shape, np.uint8)
                cv2.circle(disc, (int(round(u[1])), int(round(u[0]))), rr, 1, -1)
                zone |= disc > 0
        occ |= zone
        clear = np.minimum(cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5), 1e3) * res
        mask = np.zeros(L.shape, np.uint8)
        q = ((pts - org) / res).astype(np.int32)[:, ::-1]                  # (colonne = iy, ligne = ix)
        cv2.polylines(mask, [q.reshape(-1, 1, 2)], False, 1, thickness=max(int(2 * BAND / res), 1))
        n = int(mask.sum())
        ids = np.full(L.shape, -1, np.int32)
        sel = mask > 0
        ids[sel] = np.arange(n)
        # connu : le même qu'à la passe 1 (6 px), sinon des trous d'une case de 3 px feraient zigzaguer un porteur
        kx, ky = ((lo[a] + np.arange(L.shape[a])) // 2 for a in (0, 1))
        cost = cost_of(occ, self.known[np.ix_(kx, ky)], clear, self.carrying, self.margin, wall, zone)
        Wd, Hd = L.shape
        rows, cols, vals = [], [], []
        for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
            sa = (slice(0, Wd - dx), slice(max(-dy, 0), Hd - max(dy, 0)))
            sb = (slice(dx, Wd), slice(max(dy, 0), Hd - max(-dy, 0)))
            a, b = ids[sa], ids[sb]
            ok = (a >= 0) & (b >= 0)
            ln = math.hypot(dx, dy)
            w = 0.25 * ln * (cost[sa][ok] + cost[sb][ok])      # 0,5 (case) x 0,5 (moyenne)
            rows += [a[ok], b[ok]]
            cols += [b[ok], a[ok]]
            vals += [w, w]
        G = csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n))
        cx, cy = np.nonzero(sel)

        def snap(p):                              # case de la bande la plus proche
            u = (p - org) / res - 0.5
            i = int(np.argmin((cx - u[0]) ** 2 + (cy - u[1]) ** 2 + 1e4 * wall[cx, cy]))
            return i

        s, t = snap(self._start), snap(pts[-1])
        _, pred = dijkstra(G, indices=s, return_predecessors=True)
        k, chain = t, []
        while k >= 0:
            chain.append(k)
            k = int(pred[k])
        if chain[-1] != s:
            return pts
        chain.reverse()
        cells = np.stack((cx[chain], cy[chain]), 1)
        out = org + (cells + 0.5) * res
        if self.lanes:                            # _keep_right rééchantillonne puis simplifie (_simplify_safe) : une
            return out                            # seule simplification, après la vérification des murs
        return cv2.approxPolyDP(out.astype(np.float32), 3.0, False)[:, 0].astype(float)   # jamais à plus de 3 px

