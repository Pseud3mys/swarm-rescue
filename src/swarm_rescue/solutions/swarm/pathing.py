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
        d2 = (gx - cx) ** 2 + (gy - cy) ** 2
        # l'épave elle-même est un obstacle vu au lidar, peu à peu gravé comme mur : autour d'elle (20 px) on part
        # quand même (sinon le départ se retrouvait emmuré et toute la zone disparaissait, M02 nuit du 01/12)
        ok = ((d2 <= rr * rr) & (~stop[x0:x1, y0:y1] | (d2 <= (20.0 / m.res + 1) ** 2))).astype(np.uint8)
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
                 extra_cost: Optional[np.ndarray] = None, free_start: bool = True, known_only: bool = False):
        """`free_start` : la cellule de départ (le drone) et son voisinage sont libres par définition. False (grille
        d'équipe, départ = base) : on part de la cellule traversable la plus proche, sans rien modifier — la grille ne
        dépend alors que de la carte, et tous les drones d'un réseau calculent la même.
        `known_only` : l'inconnu est un obstacle (porteur : il ramène le blessé par des endroits connus)."""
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
        unknown = arena & ~self.free & (closed == 0)
        self.unknown = unknown
        if known_only:                                # (pas la cellule du drone ni son voisinage : il doit pouvoir partir)
            unk = unknown.copy()
            if free_start:
                unk[max(sx - 2, 0):sx + 3, max(sy - 2, 0):sy + 3] = False
            blocked |= unk
        self.blocked = blocked
        self.trav = ~blocked
        d = cv2.distanceTransform((1 - closed).astype(np.uint8), cv2.DIST_L2, 3)
        self.wall_d = d                                # cases jusqu'au mur le plus proche
        self._directed, self.p_traffic = False, params.traffic_cost
        self._lane = self._lanes(d, params)              # sens de circulation : chacun roule à droite
        rw = params.wall_cost_cells
        prox = np.clip((rw - d) / rw, 0.0, 1.0) ** 2 * params.wall_cost
        if self._lane is not None:
            # dans une voie, la ligne de voie remplace le coût de proximité des murs (qui ramenait tout le monde au milieu) ;
            # il ne reste qu'un coût tout près du mur (rayon du drone + lane_wall_gap)
            rw2 = (params.robot_radius + params.lane_wall_gap) / m.res
            prox = np.where(self._lane[0], np.clip((rw2 - d) / rw2, 0.0, 1.0) ** 2 * params.wall_cost, prox)
        world.lane_now = self._lane[0] if self._lane is not None else None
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

    def _lanes(self, d, params):
        """Voies de circulation, tirées de la géométrie seule (pas des classes de passage) : partout où le passage est
        assez étroit (demi-largeur locale <= lane_hw_max px : couloirs, portes), chacun roule sur une ligne de voie à
        DROITE du milieu, décalée de o = demi-largeur - rayon - lane_wall_gap (au plus lane_max) : environ 20 px dans un
        couloir de 88 px, 0 dans un passage à un seul drone (on y reste au milieu). Deux drones qui se croisent chacun
        sur sa voie ne se gênent pas. Dans les pièces (plus larges), rien ne change.
        Retour : (masque, gx, gy (vers le milieu), écart au milieu m (px), décalage de la voie o (px)) ou None."""
        res = self.m.res
        free = self.trav & self.free
        hw = np.where(free, d, 0.0).astype(np.float32)
        for _ in range(int(math.ceil(params.lane_hw_max / res))):   # demi-largeur locale : maximum de d voisin, sans
            hw = np.where(free, np.maximum(hw, cv2.dilate(hw, np.ones((3, 3), np.uint8))), 0.0)   # traverser les murs
        gx, gy = np.gradient(np.minimum(d, 50.0).astype(np.float32))
        gn = np.hypot(gx, gy)
        mask = free & (hw * res <= params.lane_hw_max) & (gn > 0.3)
        if not mask.any():
            return None
        # demi-largeur réelle : la carte épaissit les murs d'environ une demi-case de chaque côté (map_wall_bias)
        half = hw * res + params.map_wall_bias
        o = np.clip(half - params.robot_radius - params.lane_wall_gap, 0.0, params.lane_max)
        # passage à une seule voie : deux drones n'y tiennent pas côte à côte (2 x 2 rayons + 3 marges) -> PAS de voie du
        # tout (coût ordinaire de proximité des murs, qui garde au milieu). Une voie, même de décalage nul, faisait zigzaguer
        # la route d'une case à l'autre quand les bords sont irréguliers (perf/corridor_route.py)
        mask &= 2.0 * half >= 4.0 * params.robot_radius + 3.0 * params.lane_wall_gap
        if not mask.any():
            return None
        mpx = np.maximum(hw - d, 0.0) * res
        return (mask, np.where(mask, gx / np.maximum(gn, 1e-6), 0.0), np.where(mask, gy / np.maximum(gn, 1e-6), 0.0),
                mpx, o)

    def lane_dev(self, ix, iy, ux: float, uy: float) -> np.ndarray:
        """Écart à la ligne de voie (sans unité, 0 sur la voie, au plus 4) des cases (ix, iy) pour un sens de marche u.
        0 hors des voies."""
        lm, gx, gy, mpx, o = self._lane
        side = gx[ix, iy] * (-uy) + gy[ix, iy] * ux          # le milieu à ma gauche (+1) : je suis à droite
        s = mpx[ix, iy] * side
        oo = o[ix, iy]
        return np.where(lm[ix, iy], np.minimum(((s - oo) / np.maximum(oo, 4.0)) ** 2, 4.0), 0.0)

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
            # arêtes orientées : aller (s -> d, sens u) et retour (d -> s, sens -u) ; surcoût = écart à la ligne de voie
            ux, uy = dx / ln, dy / ln
            gs = np.meshgrid(np.arange(xs0, xs1), np.arange(ys0, ys1), indexing="ij")
            gd = np.meshgrid(np.arange(xs0 + dx, xs1 + dx), np.arange(ys0 + dy, ys1 + dy), indexing="ij")
            dev_fw = self.lane_dev(gs[0], gs[1], ux, uy)
            dev_bw = self.lane_dev(gd[0], gd[1], -ux, -uy)
            pc = self.p_traffic
            rows += [idx[sl_s][ok], idx[sl_d][ok]]; cols += [idx[sl_d][ok], idx[sl_s][ok]]
            wts += [(w + ln * pc * dev_fw)[ok], (w + ln * pc * dev_bw)[ok]]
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
        # même côté des murs que le but : la case de remplacement doit se rejoindre depuis le but sans traverser un mur
        # (avant : un blessé dans le couloir du haut de la carte 01 était visé depuis la case sous le mur, à 40 px, de
        # l'autre côté ; le drone y restait bloqué). But dans un mur : comme avant
        wall = self.closed[x0:x1, y0:y1] > 0
        if not wall[cx - x0, cy - y0]:
            _, lab = cv2.connectedComponents((~wall).astype(np.uint8), connectivity=4)
            same = lab == lab[cx - x0, cy - y0]
            if np.isfinite(np.where(same, pen, np.inf)).any():
                pen = np.where(same, pen, np.inf)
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
        """Simplification légère (Douglas-Peucker) : on ne garde que les cases qui écartent la route de plus de
        route_simplify_px px du chemin calculé. Enlève le zigzag de la grille et garde une route courte à diffuser, sans
        couper les virages ni quitter la voie (les raccourcis en ligne de vue le faisaient)."""
        pts = np.array(cells, float)
        if len(pts) <= 2:
            return list(cells)
        tol = self.p.route_simplify_px / self.m.res
        keep = np.zeros(len(pts), bool)
        keep[0] = keep[-1] = True
        stack = [(0, len(pts) - 1)]
        while stack:
            i, j = stack.pop()
            if j <= i + 1:
                continue
            a, b = pts[i], pts[j]
            ab = b - a
            L = float(np.hypot(ab[0], ab[1]))
            seg = pts[i + 1:j]
            if L < 1e-9:
                d = np.hypot(seg[:, 0] - a[0], seg[:, 1] - a[1])
            else:
                d = np.abs((seg[:, 0] - a[0]) * ab[1] - (seg[:, 1] - a[1]) * ab[0]) / L
            k = int(np.argmax(d))
            if d[k] > tol:
                mid = i + 1 + k
                keep[mid] = True
                stack += [(i, mid), (mid, j)]
        return [cells[k] for k in np.nonzero(keep)[0]]

    # ------------------------------------------------------------------ frontières
    def frontiers(self, min_cells: int) -> list[Frontier]:
        """Frontières : cases libres, traversables et atteignables qui touchent une région inconnue qui VAUT d'être
        explorée : elle contient au moins `min_cells` cases à plus de frontier_wall_px (16 px) de tout mur, un endroit où
        tient un drone ou un blessé que personne n'a vu. On juge la région derrière la frontière, pas la largeur de la
        frontière : une ouverture étroite (couloir de 40 px, 1 à 3 cases d'entrée) devant 400 cases inconnues compte ;
        une bande le long d'un mur (rayons rasants) ou un pixel isolé n'ouvre sur rien et ne compte pas.
        Avant (01/12) : bande le long des murs retirée et frontière d'au moins 3 cases : l'entrée d'un couloir étroit
        tombait à 1 case et disparaissait (couloir du haut de la carte 01 jamais exploré)."""
        free, unknown, closed, wall_d = self.free, self.unknown, self.closed, self.wall_d
        reach = np.isfinite(self._dist)
        if self.p.contested_k > 0.0:
            # murs disputés (gridmap.contested) : barrière ici seulement. Un mur troué par la somme des couches ouvrait
            # sur l'intérieur inconnu d'un bloc : drones garés repartis explorer en fin de partie (F02)
            cw = self.m.contested(self.p.contested_wall, self.p.contested_k, self.p.contested_sure, self.p.contested_n) & self.arena
            sx, sy = self.start
            cw[max(sx - 2, 0):sx + 3, max(sy - 2, 0):sy + 3] = False
            if cw.any():
                free, unknown = free & ~cw, unknown & ~cw
                closed = cv2.morphologyEx(((closed > 0) | cw).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
                wall_d = cv2.distanceTransform(1 - closed, cv2.DIST_L2, 3)
                _, lab = cv2.connectedComponents((self.trav & ~cw).astype(np.uint8), connectivity=4)
                reach = reach & (lab == lab[sx, sy])
        unk_core = unknown & ~(cv2.dilate(closed, np.ones((3, 3), np.uint8)) > 0)   # pas collé à un mur
        if self.p.unk_min_cells > 0:            # poche d'inconnu trop petite pour cacher quoi que ce soit : pas une zone
            n, lab, st, _ = cv2.connectedComponentsWithStats(unknown.astype(np.uint8), connectivity=8)
            small = np.zeros(n, bool)
            small[1:] = st[1:, cv2.CC_STAT_AREA] < self.p.unk_min_cells
            unk_core &= ~small[lab]
        # régions inconnues qui valent d'être explorées : assez de cases profondes (loin des murs)
        n, lab = cv2.connectedComponents(unknown.astype(np.uint8), connectivity=8)
        with np.errstate(over="ignore"):        # sans mur connu, distanceTransform renvoie ~FLT_MAX : produit infini, test juste
            deep = unknown & (wall_d * self.m.res > self.p.frontier_wall_px)
        worth = np.bincount(lab[deep], minlength=n) >= max(min_cells, 1)
        worth[0] = False
        unk_core &= worth[lab]
        near_unk = cv2.dilate(unk_core.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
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
            d = self._dist[ix[s:e], iy[s:e]]
            # cible : la case la plus proche du MILIEU de la frontière, dégagée (pas le bout le plus proche, collé au mur :
            # sur une longue frontière le bout gagnait toujours) ; le coût de l'enchère reste le chemin jusqu'à elle
            clear = np.minimum(self.wall_d[ix[s:e], iy[s:e]], self.p.frontier_center_cells)
            mid = np.hypot(ix[s:e] - ix[s:e].mean(), iy[s:e] - iy[s:e].mean())
            j = int(np.argmin(mid - self.p.frontier_center_gain * clear))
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
