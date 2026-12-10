"""Route sur la grille, suivi et filtre de sécurité. Version grossière (README § 7 à 9 : la cible).

- RoutePlanner : grille 6 px tirée de la carte 3 px, Dijkstra depuis le drone (coût vers toutes les cibles en une fois).
- follow : vitesse voulue le long de la route (freine avant les virages et l'arrivée).
- safety : commande modifiée le moins possible pour pouvoir s'arrêter avant chaque impact lidar.
"""
from __future__ import annotations

import math

import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

CELL = 6.0
BODY = 14.0           # px : corps du drone
V_MAX, V_MAX_CARRY = 11.0, 3.6
ACC, ACC_CARRY = 0.55, 0.18
DRAG = 0.95


def _graph(w, h):
    """Structure CSR des 8 voisins d'une fenêtre w x h : seules les valeurs changent d'un calcul à l'autre."""
    idx = np.arange(w * h).reshape(w, h)
    src, dst, length = [], [], []
    for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
        a = idx[:w - dx, max(-dy, 0):h - max(dy, 0)]
        b = idx[dx:, max(dy, 0):h - max(-dy, 0)]
        for s, d in ((a, b), (b, a)):
            src.append(s.ravel())
            dst.append(d.ravel())
            length.append(np.full(s.size, math.hypot(dx, dy)))
    src, dst, length = np.concatenate(src), np.concatenate(dst), np.concatenate(length)
    order = np.argsort(src * (w * h) + dst)
    src, dst, length = src[order], dst[order], length[order]
    indptr = np.concatenate(([0], np.cumsum(np.bincount(src, minlength=w * h))))
    G = csr_matrix((np.ones(len(src)), dst.astype(np.int32), indptr.astype(np.int32)), shape=(w * h, w * h))
    return G, src, dst, 0.5 * length


class RoutePlanner:
    """Grille de route 6 px, limitée à la fenêtre qui contient le connu (le coût suit l'exploré, pas la carte)."""

    def __init__(self, grid_origin, shape3, lo_occ: float):
        self.base = np.asarray(grid_origin, float)
        self.origin = self.base
        self.lo_occ = lo_occ
        self.full = (shape3[0] // 2, shape3[1] // 2)
        self.shape = self.full
        self._graphs: dict = {}
        self.dist = self.pred = None

    # ------------------------------------------------------------------ coordonnées
    def cell(self, p):
        c = np.floor((np.asarray(p, float) - self.origin) / CELL).astype(int)
        return int(np.clip(c[0], 0, self.shape[0] - 1)), int(np.clip(c[1], 0, self.shape[1] - 1))

    def center(self, ix, iy):
        return self.origin + (np.stack((ix, iy), -1) + 0.5) * CELL

    # ------------------------------------------------------------------ carte et coûts
    def update(self, L) -> None:
        w, h = self.full
        B = L[:2 * w, :2 * h]
        nz = B != 0
        xs, ys = np.flatnonzero(nz.any(1)), np.flatnonzero(nz.any(0))
        if len(xs) == 0:
            xs = ys = np.array((0, 1))
        x0, y0 = max(int(xs[0]) // 2 - 8, 0), max(int(ys[0]) // 2 - 8, 0)
        # tailles par paliers de 16 cases : la structure du graphe se réutilise
        wx = min((int(xs[-1]) // 2 + 9 - x0 + 15) // 16 * 16, w - x0)
        wy = min((int(ys[-1]) // 2 + 9 - y0 + 15) // 16 * 16, h - y0)
        B = B[2 * x0:2 * (x0 + wx), 2 * y0:2 * (y0 + wy)].reshape(wx, 2, wy, 2)
        self.origin = self.base + CELL * np.array((x0, y0))
        self.shape = (wx, wy)
        hi, lo = B.max((1, 3)), B.min((1, 3))
        self.occ = hi > self.lo_occ
        self.known = (hi > 0.3) | (lo < -0.3)
        d = cv2.distanceTransform((~self.occ).astype(np.uint8), cv2.DIST_L2, 5)
        self.clear = np.minimum(d, 1e3) * CELL

    def plan(self, start, carrying: bool) -> None:
        hard = BODY + (8.0 if carrying else 2.0)
        soft = hard + 24.0
        cost = 1.0 + 2.0 * np.clip((soft - self.clear) / (soft - hard), 0.0, 1.0)
        cost = np.where(self.clear < hard, 15.0, cost)
        cost = np.where(self.known, cost, 1.5 * cost)
        cost = np.where(self.occ, 300.0, cost).ravel()
        if self.shape not in self._graphs:
            self._graphs[self.shape] = _graph(*self.shape)
        G, src, dst, half = self._graphs[self.shape]
        G.data = half * (cost[src] + cost[dst])
        s = self.cell(start)
        self.dist, self.pred = dijkstra(G, indices=s[0] * self.shape[1] + s[1], return_predecessors=True)

    def nearest_reachable(self, target, radius: float = 60.0):
        """Case libre la plus proche de `target` (qui peut être dans un obstacle). -> (coût, case) ou None."""
        tx, ty = self.cell(target)
        r = int(radius / CELL)
        x0, x1 = max(tx - r, 0), min(tx + r + 1, self.shape[0])
        y0, y1 = max(ty - r, 0), min(ty + r + 1, self.shape[1])
        D = self.dist.reshape(self.shape)[x0:x1, y0:y1]
        X, Y = np.mgrid[x0:x1, y0:y1]
        free = ~self.occ[x0:x1, y0:y1] & np.isfinite(D)
        if not free.any():
            return None
        score = np.where(free, D + 4.0 * np.hypot(X - tx, Y - ty), np.inf)
        i = np.unravel_index(int(np.argmin(score)), score.shape)
        return float(D[i]), (int(X[i]), int(Y[i]))

    def frontiers(self, min_cells: int = 6):
        """Frontières (libre connu au bord de l'inconnu) : [(coût, point)] par coût croissant."""
        free = self.known & ~self.occ & (self.clear >= BODY)
        unk = cv2.dilate((~self.known).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        front = (free & unk).astype(np.uint8)
        n, lab = cv2.connectedComponents(front, connectivity=8)
        if n <= 1:
            return []
        ix, iy = np.nonzero(lab)
        k = lab[ix, iy]
        d = self.dist.reshape(self.shape)[ix, iy]
        order = np.lexsort((d, k))                     # par frontière, la case la moins chère d'abord
        first = order[np.r_[True, k[order][1:] != k[order][:-1]]]
        size = np.bincount(k, minlength=n)
        keep = first[(size[k[first]] >= min_cells) & np.isfinite(d[first])]
        keep = keep[np.argsort(d[keep])]
        return [(float(d[i]), self.center(ix[i], iy[i])) for i in keep]

    def path(self, goal_cell):
        """Route (points monde) du drone à `goal_cell`, redressée tant que la ligne droite reste dégagée."""
        W = self.shape[1]
        k = goal_cell[0] * W + goal_cell[1]
        cells = []
        while k >= 0:
            cells.append(divmod(k, W))
            k = int(self.pred[k])
        cells.reverse()
        pts = self.center(np.array([c[0] for c in cells]), np.array([c[1] for c in cells]))
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = i + 1
            need = BODY + 8.0
            while j + 1 < len(pts):
                need = min(need, float(self.clear[cells[j + 1]]))
                if not self._straight(pts[i], pts[j + 1], need):
                    break
                j += 1
            out.append(pts[j])
            i = j
        return np.array(out)

    def _straight(self, a, b, need) -> bool:
        n = int(np.linalg.norm(b - a) / (CELL / 2)) + 2
        q = np.floor((a + (b - a) * np.linspace(0, 1, n)[:, None] - self.origin) / CELL).astype(int)
        return bool((self.clear[q[:, 0], q[:, 1]] >= need - 0.1).all())


def follow(path, pos, carrying: bool) -> np.ndarray:
    """Vitesse voulue (monde, px/pas)."""
    vmax = V_MAX_CARRY if carrying else V_MAX
    brake = 0.10 if carrying else 0.30
    if len(path) < 2:
        d = path[-1] - pos
        n = float(np.linalg.norm(d))
        return d / max(n, 1e-6) * min(vmax, 0.12 * n)
    # point visé : premier sommet pas encore atteint
    k = 1
    while k < len(path) - 1 and np.linalg.norm(path[k] - pos) < 12.0:
        k += 1
    d = path[k] - pos
    n = float(np.linalg.norm(d))
    u = d / max(n, 1e-6)
    # plafond : ralentir avant chaque virage à venir et à l'arrivée
    v, s, prev = vmax, n, u
    for i in range(k, len(path)):
        if i + 1 < len(path):
            seg = path[i + 1] - path[i]
            m = float(np.linalg.norm(seg))
            nxt = seg / max(m, 1e-6)
            vi = 1.5 + (vmax - 1.5) * max(0.0, float(prev @ nxt)) ** 3
        else:
            m, nxt, vi = 0.0, prev, 1.0
        v = min(v, math.sqrt(vi * vi + 2.0 * brake * s))
        s, prev = s + m, nxt
        if s > 250.0:
            break
    return u * v


def safety(cmd_body: np.ndarray, vel_body: np.ndarray, lidar, angles, ignore, carrying: bool) -> np.ndarray:
    """cmd, vitesse : repère du drone. Chaque rayon limite la vitesse vers lui à ce qu'on peut encore freiner."""
    acc = ACC_CARRY if carrying else ACC
    brake = 0.6 * acc
    r = np.asarray(lidar, float)
    use = np.isfinite(r) & (r < 150.0)
    if ignore is not None:
        use &= ~ignore
    u = cmd_body.copy()
    if not use.any():
        return u
    N = np.stack((np.cos(angles[use]), np.sin(angles[use])), 1)
    gap = r[use] - BODY - 4.0
    vlim = np.where(gap > 0, np.sqrt(2.0 * brake * np.maximum(gap, 0.0)), np.maximum(0.2 * gap, -1.0))
    b = (vlim - DRAG * (N @ vel_body)) / acc            # contrainte : N u <= b
    for _ in range(20):
        viol = N @ u - b
        i = int(np.argmax(viol))
        if viol[i] <= 1e-3:
            break
        u = u - viol[i] * N[i]
        m = float(np.linalg.norm(u))
        if m > 1.0:
            u = u / m
    return u
