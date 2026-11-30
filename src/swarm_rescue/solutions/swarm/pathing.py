"""Planification de trajectoire sur la carte fusionnée (grille).

Un seul calcul de Dijkstra (scipy) depuis le drone donne le coût de TOUS les buts possibles :
frontières d'exploration, blessés, centre de secours. Le choix de la cible (missions.py) lit ces coûts.

  - obstacles gonflés du rayon du drone (cv2.dilate), fermeture morphologique pour boucher les trous entre impacts ;
  - coût de proximité des murs (reste au milieu des couloirs) ;
  - planification optimiste : le terrain inconnu est traversable à coût élevé (on cherche à "aller là-bas à travers
    les murs inconnus", on replanifie quand la carte se précise) ;
  - zones de coût supplémentaire fournies par l'appelant (autres drones, zones dangereuses).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from .config import Params
from .gridmap import FREE_THR, OCC_THR
from .schema import ObjKind, ObjState, Route
from .world import WorldModel

_NB = ((1, 0, 1.0), (0, 1, 1.0), (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)))


def disc_mask(m, discs) -> Optional[np.ndarray]:
    """Disques simples (x, y, r) en cases : zones mortelles PROVISOIRES, prudentes (murs et passages ignorés)."""
    if not discs:
        return None
    view = m.view()
    out = np.zeros(view.shape, bool)
    for bx, by, br in discs:
        cx, cy = (int(v[0]) for v in m.world_to_cell((bx, by)))
        rr = int(br / m.res) + 1
        x0, y0 = max(cx - rr, 0), max(cy - rr, 0)
        gx, gy = np.ogrid[x0:min(cx + rr + 1, view.shape[0]), y0:min(cy + rr + 1, view.shape[1])]
        out[x0:cx + rr + 1, y0:cy + rr + 1] |= (gx - cx) ** 2 + (gy - cy) ** 2 <= rr * rr
    return out


def kill_mask(m, discs, safe=()) -> Optional[np.ndarray]:
    """Zones mortelles (probables) en cases, tracées comme une goutte d'eau : pour chaque (x, y, r) (épave), on se
    répand depuis (x, y) de case en case (4 voisins : pas de fuite en diagonale entre deux coins de mur), sans traverser
    un mur connu (épaissi d'une case), jusqu'à r au plus, et on s'arrête là où un drone VIVANT est passé (`safe` :
    positions et traces : ces endroits sont retirés localement, ~15 px, sans couper le reste). Elle remplit le couloir.
    None s'il n'y en a pas."""
    if not discs:
        return None
    view = m.view()
    wall = cv2.dilate((view >= OCC_THR).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    stop = wall
    out = np.zeros(view.shape, bool)
    k4 = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], np.uint8)
    for bx, by, br in discs:
        cx, cy = (int(v[0]) for v in m.world_to_cell((bx, by)))
        rr = int(br / m.res) + 1
        x0, x1 = max(cx - rr, 0), min(cx + rr + 1, view.shape[0])
        y0, y1 = max(cy - rr, 0), min(cy + rr + 1, view.shape[1])
        gx, gy = np.ogrid[x0:x1, y0:y1]
        ok = ((((gx - cx) ** 2 + (gy - cy) ** 2) <= rr * rr) & ~stop[x0:x1, y0:y1]).astype(np.uint8)
        reg = np.zeros(ok.shape, np.uint8)
        reg[cx - x0, cy - y0] = 1                       # l'épave elle-même (même si un mur épaissi la touche)
        for _ in range(2 * rr):
            nxt = (cv2.dilate(reg, k4) & ok) | reg
            if (nxt == reg).all():
                break
            reg = nxt
        out[x0:x1, y0:y1] |= reg > 0
    # endroits sûrs (drone passé vivant) : retirés LOCALEMENT (carré de ~15 px). Avant, ils bloquaient le remplissage :
    # un drone vivant près de l'épave coupait tous les accès et toute la zone disparaissait.
    # `safe` : segments (q0, q1) des trajets de drones VIVANTS (un point seul : q0 == q1). Tracés en couloirs continus
    # de ~30 px : le chemin par où un drone est arrivé vivant est retiré d'un seul tenant (la zone commence net).
    cut = np.zeros((view.shape[1], view.shape[0]), np.uint8)          # (lignes = y, colonnes = x) pour cv2
    th = 2 * int(15.0 / m.res) + 1
    for q0, q1 in safe:
        a0, b0 = (int(v[0]) for v in m.world_to_cell(q0))
        a1, b1 = (int(v[0]) for v in m.world_to_cell(q1))
        cv2.line(cut, (a0, b0), (a1, b1), 1, thickness=th)
    for bx, by, _ in discs:                             # jamais sur un point de départ (épave, après le dernier contact)
        cx, cy = (int(v[0]) for v in m.world_to_cell((bx, by)))
        cut[max(cy - 1, 0):cy + 2, max(cx - 1, 0):cx + 2] = 0
    out &= ~(cut.T > 0)
    return out


@dataclass
class Frontier:
    cell: tuple[int, int]
    cost: float
    size: int
    pos: np.ndarray
    cells: Optional[tuple] = None      # (ix, iy) de toutes les cellules de la frontière


class PlanGrid:
    def __init__(self, world: WorldModel, params: Params, start_xy, inflate: Optional[int] = None,
                 extra_cost: Optional[np.ndarray] = None, free_start: bool = True):
        """`free_start` : la cellule de départ (le drone) et son voisinage sont libres par définition. False (grille
        d'équipe, départ = base) : on part de la cellule traversable la plus proche, sans rien modifier — la grille ne
        dépend alors que de la carte, et tous les drones d'un réseau calculent la même."""
        self.world, self.p = world, params
        m = world.map
        self.m = m
        k = params.inflate_cells if inflate is None else inflate
        view = m.view()
        self.W, self.H = view.shape
        arena = np.zeros(view.shape, bool)
        arena[:m.w0, :m.h0] = True
        self.arena = arena
        occ = ((view >= OCC_THR) & arena).astype(np.uint8)
        self.free = (view <= FREE_THR) & arena
        closed = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        self.closed = closed
        if k > 0:
            ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
            blocked = cv2.dilate(closed, ker) > 0
        else:
            blocked = closed > 0
        blocked |= ~arena
        kill = getattr(world, "kill_mask", None)      # zones mortelles (probables) : brain._detect_kills, kill_mask()
        self.kill = kill if kill is not None and kill.shape == blocked.shape else None
        if kill is not None and kill.shape == blocked.shape:
            blocked |= kill
            if free_start:                            # j'y suis, vivant : ici n'est pas mortel, on doit pouvoir en sortir
                cx, cy = (int(v[0]) for v in m.world_to_cell(start_xy))
                if kill[cx, cy]:
                    rr = int(40.0 / m.res) + 1
                    x0, y0 = max(cx - rr, 0), max(cy - rr, 0)
                    gx, gy = np.ogrid[x0:cx + rr + 1, y0:cy + rr + 1]
                    sub = blocked[x0:cx + rr + 1, y0:cy + rr + 1]
                    near = ((gx - cx) ** 2 + (gy - cy) ** 2 <= rr * rr) & kill[x0:cx + rr + 1, y0:cy + rr + 1]
                    sub[near] = (closed[x0:cx + rr + 1, y0:cy + rr + 1] > 0)[near]
        self.start = tuple(int(v[0]) for v in m.world_to_cell(start_xy))
        sx, sy = self.start
        if free_start:      # la cellule du drone et son voisinage immédiat sont libres par définition
            blocked[max(sx - 2, 0):sx + 3, max(sy - 2, 0):sy + 3] = False
        elif blocked[sx, sy] or not self.free[sx, sy]:
            # cellule traversable ET connue libre la plus proche (une cellule inconnue peut être une poche fermée,
            # par exemple l'intérieur du centre de secours, dont le Dijkstra ne sortirait pas)
            ok = ~blocked & self.free
            fx, fy = np.nonzero(ok if ok.any() else ~blocked)
            if fx.size:
                k = int(np.argmin((fx - sx) ** 2 + (fy - sy) ** 2 + 1e-3 * (fx * self.H + fy) / (self.W * self.H)))
                self.start = (int(fx[k]), int(fy[k]))
        self.blocked = blocked
        unknown = arena & ~self.free & (closed == 0)
        self.unknown = unknown
        self.trav = ~blocked
        d = cv2.distanceTransform((1 - closed).astype(np.uint8), cv2.DIST_L2, 3)
        # sens de circulation (traffic_rule) : dans les voies (couloirs, passages deux / larges), la pente de la distance
        # aux murs pointe vers le milieu ; rouler avec le milieu à sa DROITE = être sur la moitié gauche -> surcoût
        self._lane, self._directed, self.p_traffic = None, False, params.traffic_cost
        lane = getattr(world, "lane_mask", None)
        if params.traffic_rule and lane is not None and lane.shape == d.shape:
            gx, gy = np.gradient(np.minimum(d, 50.0).astype(np.float32))
            gn = np.hypot(gx, gy)
            ok = lane & (gn > 0.3)                  # pente nette : on est d'un côté du couloir (pas au milieu)
            if ok.any():
                self._lane = (ok, np.where(ok, gx / np.maximum(gn, 1e-6), 0.0), np.where(ok, gy / np.maximum(gn, 1e-6), 0.0))
        rw = params.wall_cost_cells
        prox = np.clip((rw - d) / rw, 0.0, 1.0) ** 2 * params.wall_cost
        self.los_max_cost = 1.0 + params.wall_cost * ((rw - params.los_wall_cells) / rw) ** 2
        self._open_cost = 1.0 + params.wall_cost * (1.0 / rw) ** 2   # ~5 cellules d'un mur : déjà le milieu d'un couloir
        cost = 1.0 + prox
        cost = np.where(unknown, cost * params.unknown_cost, cost)
        if extra_cost is not None:
            cost = cost + extra_cost
        self.cost = cost.astype(np.float32)
        self._dist: Optional[np.ndarray] = None
        self._pred: Optional[np.ndarray] = None
        self._g = None

    # ------------------------------------------------------------------ graphe + Dijkstra
    def solve(self) -> None:
        W, H = self.W, self.H
        idx = np.arange(W * H).reshape(W, H)
        rows, cols, wts = [], [], []
        trav, cost = self.trav, self.cost
        for dx, dy, ln in _NB:
            xs0, xs1 = (0, W - dx) if dx >= 0 else (-dx, W)
            ys0, ys1 = (0, H - dy) if dy >= 0 else (-dy, H)
            sl_s = (slice(xs0, xs1), slice(ys0, ys1))
            sl_d = (slice(xs0 + dx, xs1 + dx), slice(ys0 + dy, ys1 + dy))
            ok = trav[sl_s] & trav[sl_d]
            if dx != 0 and dy != 0:          # pas de coupe-coin à travers un obstacle
                ok &= trav[xs0 + dx:xs1 + dx, ys0:ys1] & trav[xs0:xs1, ys0 + dy:ys1 + dy]
            w = ln * 0.5 * (cost[sl_s] + cost[sl_d])
            if self._lane is None:
                rows.append(idx[sl_s][ok]); cols.append(idx[sl_d][ok]); wts.append(w[ok])
                continue
            # arêtes orientées : aller (s -> d, direction u) et retour (d -> s, direction -u) ; droite de u = (uy, -ux)
            lm, gx, gy = self._lane
            ux, uy = dx / ln, dy / ln
            left_fw = np.clip(gx[sl_s] * uy - gy[sl_s] * ux, 0.0, 1.0) * lm[sl_s]   # milieu à droite : je suis à gauche
            left_bw = np.clip(-gx[sl_d] * uy + gy[sl_d] * ux, 0.0, 1.0) * lm[sl_d]
            pc = self.p_traffic
            rows += [idx[sl_s][ok], idx[sl_d][ok]]; cols += [idx[sl_d][ok], idx[sl_s][ok]]
            wts += [(w + ln * pc * left_fw)[ok], (w + ln * pc * left_bw)[ok]]
        r, c, w = np.concatenate(rows), np.concatenate(cols), np.concatenate(wts)
        g = coo_matrix((w, (r, c)), shape=(W * H, W * H)).tocsr()
        self._directed = self._lane is not None
        self._g = g
        src = self.start[0] * H + self.start[1]
        dist, pred = dijkstra(g, directed=self._directed, indices=src, return_predecessors=True)
        self._dist = dist.reshape(W, H)
        self._pred = pred

    # ------------------------------------------------------------------ Dijkstra depuis d'autres points
    def dists_from(self, cells) -> np.ndarray:
        """Distances (n, W, H) depuis plusieurs cellules sources, sur le même graphe (après solve())."""
        H = self.H
        idx = [c[0] * H + c[1] for c in cells]
        if not idx:
            return np.zeros((0, self.W, H))
        d = dijkstra(self._g, directed=self._directed, indices=idx)
        return np.asarray(d).reshape(len(idx), self.W, H)

    def tree_from(self, cell):
        """(distances (W, H), prédécesseurs) depuis une cellule : pour tracer des chemins depuis un point fixe."""
        src = cell[0] * self.H + cell[1]
        d, pred = dijkstra(self._g, directed=self._directed, indices=src, return_predecessors=True)
        return d.reshape(self.W, self.H), pred

    @staticmethod
    def lookup(dist: np.ndarray, cell, radius: int = 3) -> float:
        """Distance au point `cell` en tolérant une cellule bloquée (agent collé à un mur gonflé)."""
        W, H = dist.shape
        x0, x1 = max(cell[0] - radius, 0), min(cell[0] + radius + 1, W)
        y0, y1 = max(cell[1] - radius, 0), min(cell[1] + radius + 1, H)
        v = dist[x0:x1, y0:y1]
        return float(v.min()) if v.size else float("inf")

    # ------------------------------------------------------------------ requêtes
    def cell(self, xy) -> tuple[int, int]:
        ix, iy = self.m.world_to_cell(xy)
        return int(ix[0]), int(iy[0])

    def nearest_reachable(self, xy, radius: int = 6) -> Optional[tuple[int, int]]:
        cx, cy = self.cell(xy)
        x0, x1 = max(cx - radius, 0), min(cx + radius + 1, self.W)
        y0, y1 = max(cy - radius, 0), min(cy + radius + 1, self.H)
        win = self._dist[x0:x1, y0:y1]
        if not np.isfinite(win).any():
            return None
        gx, gy = np.meshgrid(np.arange(x0, x1), np.arange(y0, y1), indexing="ij")
        pen = np.where(np.isfinite(win), win + 12.0 * np.hypot(gx - cx, gy - cy), np.inf)
        i = np.unravel_index(np.argmin(pen), pen.shape)
        return int(gx[i]), int(gy[i])

    def cost_to(self, xy, radius: int = 6) -> float:
        c = self.nearest_reachable(xy, radius)
        return float("inf") if c is None else float(self._dist[c])

    def _trace(self, cell, pred=None, src_cell=None) -> Optional[list]:
        H = self.H
        pred = self._pred if pred is None else pred
        src_cell = self.start if src_cell is None else src_cell
        n = cell[0] * H + cell[1]
        src = src_cell[0] * H + src_cell[1]
        out = [n]
        for _ in range(self.W * self.H):
            if n == src:
                break
            n = pred[n]
            if n < 0:
                return None
            out.append(n)
        else:
            return None
        out.reverse()
        a = np.array(out)
        return list(zip((a // H).tolist(), (a % H).tolist()))

    def _los(self, a, b) -> bool:
        """Raccourci autorisé si la ligne reste traversable ET ne s'approche pas plus des murs que ses extrémités :
        la route garde l'axe des couloirs et des portes trouvé par Dijkstra (frôler un mur fausse le lidar et
        accroche le drone) ; en terrain dégagé (coût minimal) les raccourcis restent libres."""
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
        t = np.linspace(0.0, 1.0, n + 1)
        xs = np.rint(a[0] + (b[0] - a[0]) * t).astype(int)
        ys = np.rint(a[1] + (b[1] - a[1]) * t).astype(int)
        if not self.trav[xs, ys].all():
            return False
        c = self.cost[xs, ys]
        lim = min(max(float(c[0]), float(c[-1]), self._open_cost) + 0.05, self.los_max_cost)
        return not (c > lim).any()

    def path_cells(self, cell, pred, src_cell) -> Optional[list]:
        """Chemin (liste de cellules, non simplifié) de `src_cell` à `cell` d'après un arbre de tree_from()."""
        return self._trace(cell, pred, src_cell)

    def route_to(self, xy, t: int, speed: float, radius: int = 6) -> Optional[Route]:
        goal = self.nearest_reachable(xy, radius)
        if goal is None:
            return None
        cells = self._trace(goal)
        if not cells:
            return None
        if len(cells) == 1:
            cells = [cells[0], cells[0]]
        cells = self._simplify(cells)
        pts = self.m.cell_to_world(np.array([c[0] for c in cells]), np.array([c[1] for c in cells]))
        # le dernier point est le but réel s'il est proche de la cellule atteinte
        goal_xy = np.asarray(xy, float)
        if np.linalg.norm(pts[-1] - goal_xy) < 1.5 * radius * self.m.res:
            pts[-1] = goal_xy if self._los(self.cell(pts[-2]) if len(pts) > 1 else self.start, self.cell(goal_xy)) else pts[-1]
        seg = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
        eta = (t + seg / max(speed, 1e-3)).astype(int)
        return Route(pts, eta, (float(pts[-1][0]), float(pts[-1][1])), t)

    def _simplify(self, cells: list) -> list:
        """Raccourcis par ligne de vue sur la grille gonflée (supprime le zigzag du 8-connexe)."""
        # point le plus loin visible : pas exponentiels puis dichotomie (~10 tests au lieu de 60)
        out = [cells[0]]
        i = 0
        n = len(cells)
        while i < n - 1:
            lo, step = i + 1, 2                              # lo : toujours visible (voisin direct)
            hi = None
            while lo < min(n - 1, i + 60):
                j = min(i + step, n - 1, i + 60)
                if self._los(cells[i], cells[j]):
                    lo = j
                    step *= 2
                else:
                    hi = j
                    break
            if hi is not None:
                while hi - lo > 1:
                    mid = (lo + hi) // 2
                    if self._los(cells[i], cells[mid]):
                        lo = mid
                    else:
                        hi = mid
            out.append(cells[lo])
            i = lo
        return out

    # ------------------------------------------------------------------ frontières
    def frontiers(self, min_cells: int) -> list[Frontier]:
        free = self.free
        unk_core = self.unknown & ~(cv2.dilate(self.closed, np.ones((3, 3), np.uint8)) > 0)
        if self.p.unk_min_cells > 0:            # poche d'inconnu trop petite pour cacher quoi que ce soit : pas une zone
            n, lab, st, _ = cv2.connectedComponentsWithStats(self.unknown.astype(np.uint8), connectivity=8)
            small = np.zeros(n, bool)
            small[1:] = st[1:, cv2.CC_STAT_AREA] < self.p.unk_min_cells
            unk_core &= ~small[lab]
        near_unk = cv2.dilate(unk_core.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        reach = np.isfinite(self._dist)
        front = free & near_unk & self.trav & reach
        if self.kill is not None:
            front &= ~self.kill                            # jamais de cible dans une zone rouge (même si j'y suis)
        # Amas suspects : petit tas de cases « mur » isolé, de la taille d'un blessé. Vu au lidar seul (> 200 px), un
        # blessé y ressemble exactement, et rien d'inconnu ne le trahit. Tant qu'aucun drone n'est passé à portée
        # sémantique (world.near, cf. brain._mark_near), le traversable autour est une frontière : on s'approche, l'amas
        # est réglé à check_near px (blessé reconnu, ou obstacle) et la frontière disparaît, sans aller s'y coller.
        near = getattr(self.world, "near", None)
        blobs = []
        if near is not None:
            occ = ((self.m.view() >= OCC_THR) & self.arena).astype(np.uint8)
            n, lab, st, cen = cv2.connectedComponentsWithStats(occ, connectivity=8)
            for i in range(1, n):
                w, h, area = st[i, cv2.CC_STAT_WIDTH], st[i, cv2.CC_STAT_HEIGHT], st[i, cv2.CC_STAT_AREA]
                if 2 <= area <= self.p.blob_max_cells and max(w, h) <= self.p.blob_max_side:
                    bx, by = int(round(cen[i][1])), int(round(cen[i][0]))     # cv2 : (colonne, ligne) = (iy, ix)
                    if not near[bx, by]:
                        blobs.append((bx, by))
        # l'inconnu collé à un blessé connu est son ombre lidar (rayons masqués) : on sait ce qu'il y a, ce n'est pas un
        # bord à explorer (sinon le meneur vient se coller au blessé et gêne celui qui doit le prendre)
        r = self.p.frontier_wounded_clear
        for o in self.world.objects_view(ObjKind.WOUNDED):
            if o.state != ObjState.SEEN:
                continue
            ix, iy = self.m.world_to_cell(o.pos)
            cx, cy = int(ix[0]), int(iy[0])
            blobs = [b for b in blobs if ((b[0] - cx) ** 2 + (b[1] - cy) ** 2) * self.m.res ** 2 > r * r]
            k = int(math.ceil(r / self.m.res))
            x0, x1, y0, y1 = max(cx - k, 0), min(cx + k + 1, self.W), max(cy - k, 0), min(cy + k + 1, self.H)
            if x0 >= x1 or y0 >= y1:
                continue
            gx, gy = np.meshgrid(np.arange(x0, x1) - cx, np.arange(y0, y1) - cy, indexing="ij")
            front[x0:x1, y0:y1] &= (gx * gx + gy * gy) * self.m.res ** 2 > r * r
        if blobs:
            k = self.p.inflate_cells + 2
            seed = np.zeros_like(front)
            for bx, by in blobs:
                seed[bx, by] = True
            ring = cv2.dilate(seed.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 3,) * 2)) > 0
            front |= ring & free & self.trav & reach
        if not front.any():
            return []
        n, labels, stats, _ = cv2.connectedComponentsWithStats(front.astype(np.uint8), connectivity=8)
        ix, iy = np.nonzero(labels)
        lab = labels[ix, iy]
        order = np.argsort(lab, kind="stable")
        ix, iy, lab = ix[order], iy[order], lab[order]
        starts = np.r_[0, np.nonzero(np.diff(lab))[0] + 1]
        out = []
        for s, e in zip(starts, np.r_[starts[1:], len(lab)]):
            if e - s < min_cells:
                continue
            d = self._dist[ix[s:e], iy[s:e]]
            j = int(np.argmin(d))
            cell = (int(ix[s + j]), int(iy[s + j]))
            pos = self.m.cell_to_world(np.array([ix[s:e].mean()]), np.array([iy[s:e].mean()]))[0]
            out.append(Frontier(cell, float(d[j]), int(e - s), pos, (ix[s:e].copy(), iy[s:e].copy())))
        return out


def extra_cost_from_agents(world: WorldModel, t: int, m, shape, me: int, horizon: int = 400,
                           radius_px: float = 35.0, weight: float = 2.5, center=None, max_dist: float = 0.0,
                           max_age: int = 600) -> Optional[np.ndarray]:
    """Surcoût autour des positions actuelles et futures (trajectoires annoncées) des autres drones.
    `max_dist` > 0 : seulement les drones à moins de ça de `center` (moi) et d'information de moins de `max_age` pas
    (un drone lointain ou une position périmée ne doit pas faire dévier une route ; le local, c'est le contrôleur)."""
    others = world.others()
    if not others:
        return None
    img = np.zeros(shape, np.float32)
    rc = max(int(radius_px / m.res), 1)
    for a in others:
        if t - a.t > max_age:         # information trop ancienne
            continue
        if max_dist > 0.0 and center is not None and math.hypot(a.pos[0] - center[0], a.pos[1] - center[1]) > max_dist:
            continue
        pts = [(a.pos, 1.0)]
        for w in a.route:
            if w.eta - t < horizon:
                pts.append(((w.x, w.y), 0.6))
        for pos, k in pts:
            ix, iy = m.world_to_cell(np.array(pos))
            cv2.circle(img, (int(iy[0]), int(ix[0])), rc, float(weight * k), -1)   # cv2 : (col, ligne) = (iy, ix)
    return img
