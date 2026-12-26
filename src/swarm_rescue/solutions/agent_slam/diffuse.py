"""Zones diffusées en pixels (grille 6 px de la route) : zone mortelle et zone sans radio, en « goutte d'eau ».

Demande d'Alexandre (2026-12-17) : « que la vraie zone soit une tache qui se diffuse à partir de chaque centre de
rond, une goutte qui se coupe aux murs (comme dans swarm), et les endroits où des drones savent être passés enlevés de
la zone » ; « de même un espace en pixels pour les zones sans radio : même diffusion bloquée aux murs, partie de la
position d'un drone, partagée et fusionnée entre drones, en gardant les formes faites à l'entrée de zone ; les points
de passage (entrées) coupent aussi la diffusion ». Reprise de swarm/pathing.kill_mask (goutte d'eau, 4 voisins).

Rien de neuf ne passe par la radio : la forme se recalcule chez chaque drone à partir de ce qui est déjà partagé et
fusionné (même entrée -> même forme sur tous les drones) :
  - départs mortels : les ronds de zones.py (épaves rouges, épaves possibles et soupçons orange) et les épaves reçues
    (world.wrecks) ;
  - départs sans radio : les cellules ZCELL où un drone (moi ou un autre, canal « zcell ») a été sans radio, et le
    lobe derrière chaque entrée connue (zones.NoComModel, entrée vue de l'extérieur) ;
  - murs : la carte de la route (`RoutePlanner._mocc`, carte fusionnée) ;
  - passages sûrs : la couche couverture COV_BODY (moi + sous-cartes reçues) : un corps de drone y est passé.

Zone mortelle (`kill`) : depuis chaque centre (x, y, r), remplissage 4 voisins (pas de fuite en diagonale entre deux
coins de mur) dans le disque r, sans traverser un mur épaissi d'une case ; puis, LOCALEMENT, on retire les cases où un
corps de drone est passé (COV_BODY rétrécie de KILL_SAFE_ERODE cases : le centre du drone y était, pas seulement le
bord de son corps), sauf à moins de KILL_KEEP px d'un centre (le mort lui-même a laissé sa trace jusque-là).

Zone sans radio (`nocom`) : départ = les cellules ZCELL sans radio ; remplissage 4 voisins jusqu'à NOCOM_R px des
départs, arrêté par les murs, par la ligne de chaque entrée connue (en travers de la marche, au dernier point avec
radio, jusqu'aux murs) et par les cases où un drone est passé AVEC la radio (COV_BODY rétrécie hors cellules sans
radio). Plus, pour chaque entrée connue, le lobe de zones.py (NOCOM_DEPTH x 2 NOCOM_LAT) rempli depuis l'entrée avec
les mêmes arrêts : une entrée vue de l'extérieur donne déjà une forme.

Branché : `kill` remplace les disques dans la route (RoutePlanner.set_zone_mask) ; SLAM_ZDIFF=0 revient aux disques.
`nocom` : branché par défaut depuis le 2026-12-17 (body.py : `zones.field = zfield`, SLAM_NOCOM_PIX=0 revient aux lobes + cellules de zones.py) ; aussi affiché (perf/slam/slam_view.py).
"""
from __future__ import annotations

import math
import os

import cv2
import numpy as np

from .gridmap import COV_BODY
from .semantic_comm import ZCELL

CELL = 6.0
KILL_SAFE_ERODE = 2      # cases : COV_BODY (rayon 24 px) rétrécie -> le centre d'un drone vivant est passé à ~12 px
KILL_KEEP = 36.0         # px : autour d'un centre de rond, jamais rogné (trace du mort jusqu'à son dernier point)
KILL_SEED_FREE = 20.0    # px : autour du centre, on part même à travers un mur (l'épave est peu à peu gravée en mur)
NOCOM_R = 90.0           # px : diffusion autour des cellules sans radio ; ce qui borne la zone, ce sont les murs et
                         # les lignes d'entrée / sortie (passages topologiques « entree_radio », sinon ligne en travers du point)
LOBE_MAX = 240.0         # px : lobe d'une entrée connue (profondeur NOCOM_DEPTH, arrêté aux murs, lignes et radio_ok)
NOCOM_SAFE_ERODE = 3     # cases : COV_BODY rétrécie -> centre d'un drone passé AVEC la radio (hors cellules sans radio)
GATE_HALF = 110.0        # px : demi-ligne d'une entrée, arrêtée au premier mur
GATE_GROUP = 60.0        # px : points d'entrée / sortie plus proches (même sens) = la même ouverture
GATE_THR = 12.0          # px : seuil absolu : la ligne passe à moins de ça de chaque point de son ouverture
GATE_SHIFT = 6.0         # px : pas du décalage latéral essayé (-seuil .. +seuil) pour trouver le mur le plus proche
SEED_MARGIN = 6.0        # px : un départ de diffusion est à au moins ça du bon côté d'une ligne d'entrée voisine
GATE_PERP = 0.5          # poids de l'écart à la perpendiculaire (sens de marche) : score = longueur x (1 + poids x |cos|)
EVERY = 10               # pas entre deux recalculs (tout de suite si les ronds changent)

_K4 = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], np.uint8)
_K3 = np.ones((3, 3), np.uint8)


def enabled() -> bool:
    return os.environ.get("SLAM_ZDIFF", "1") != "0"


def nocom_enabled() -> bool:
    """Zones.nocom lit la forme en pixels (SLAM_NOCOM_PIX=0 : lobes + cellules d'avant)."""
    return os.environ.get("SLAM_NOCOM_PIX", "1") != "0"


def flood(seed: np.ndarray, allowed: np.ndarray, max_iter: int) -> np.ndarray:
    """Remplissage 4 voisins depuis `seed` dans `allowed` (uint8 0/1), au plus max_iter cases."""
    reg = (seed & allowed).astype(np.uint8)
    if not reg.any():
        return reg > 0
    allowed = allowed.astype(np.uint8)
    for _ in range(max_iter):
        nxt = cv2.dilate(reg, _K4) & allowed
        if np.array_equal(nxt, reg):
            break
        reg = nxt
    return reg > 0


class ZoneField:
    """Masques 6 px (forme de RoutePlanner._zone) : `kill` (mortelle) et `nocom` (sans radio)."""

    def __init__(self, origin, shape6, phase: int = 0):
        self.phase = int(phase) % EVERY   # recalculs étalés entre drones
        self.origin = np.asarray(origin, float)
        self.shape = tuple(shape6)
        self.kill = np.zeros(self.shape, bool)
        self.nocom = np.zeros(self.shape, bool)
        self.cuts: list = []              # lignes d'entrée / sortie (gate_cut) utilisées au dernier calcul (affichage)
        self.kill_starts: list = []       # (x, y, r) : centres des ronds utilisés
        self._key = None
        self._t = -10 ** 9
        self.ms = 0.0

    # ------------------------------------------------------------------ outils
    def cell(self, x, y):
        return int((float(x) - self.origin[0]) // CELL), int((float(y) - self.origin[1]) // CELL)

    def _walls(self, mocc) -> np.ndarray:
        w = mocc[:self.shape[0], :self.shape[1]]
        return cv2.dilate(w.view(np.uint8), _K3) > 0

    def _body(self, cov_cls, erode: int) -> np.ndarray:
        if cov_cls is None:
            return np.zeros(self.shape, bool)
        b = np.zeros(self.shape, np.uint8)
        W, H = min(cov_cls.shape[0], self.shape[0]), min(cov_cls.shape[1], self.shape[1])
        b[:W, :H] = cov_cls[:W, :H] == COV_BODY
        if erode > 0:
            b = cv2.erode(b, np.ones((2 * erode + 1, 2 * erode + 1), np.uint8))
        return b > 0

    # ------------------------------------------------------------------ calcul
    def update(self, t, discs, mocc, cov_cls, zcells=(), gates=(), lobe=None) -> bool:
        """discs : [(x, y, r)] ; mocc : murs 6 px (RoutePlanner._mocc) ; cov_cls : couverture 6 px (Slam.cov_cls) ;
        zcells : cellules ZCELL sans radio ; gates : entrées / sorties (x, y, ux, uy), regroupées par ouverture (gate_cut :
        ligne courte par leurs points, gardée dans self.cuts pour l'affichage) ; lobe : (profondeur, demi-largeur, recul).
        Recalcule si les ronds ont changé, sinon un pas sur EVERY (décalé de `phase`) ; renvoie True si recalculé."""
        key = tuple(sorted((round(x), round(y), round(r)) for x, y, r in discs))
        if key == self._key and (t % EVERY != self.phase or t == self._t):
            return False
        import time
        t0 = time.perf_counter()
        self._key, self._t = key, t
        walls = self._walls(mocc)
        self.kill_starts = list(key)
        self.kill = self._kill(key, walls, cov_cls)
        self.nocom = self._nocom(set(zcells), list(gates), walls, cov_cls, lobe)
        self.ms = 1e3 * (time.perf_counter() - t0)
        return True

    def _kill(self, discs, walls, cov_cls) -> np.ndarray:
        out = np.zeros(self.shape, bool)
        if not discs:
            return out
        W, H = self.shape
        keep = np.zeros(self.shape, bool)
        for x, y, r in discs:
            cx, cy = self.cell(x, y)
            rr = int(r / CELL) + 1
            x0, x1, y0, y1 = max(cx - rr, 0), min(cx + rr + 1, W), max(cy - rr, 0), min(cy + rr + 1, H)
            if x1 <= x0 or y1 <= y0 or not (0 <= cx < W and 0 <= cy < H):
                continue
            gx, gy = np.ogrid[x0:x1, y0:y1]
            d2 = (gx - cx) ** 2 + (gy - cy) ** 2
            near = d2 <= (KILL_SEED_FREE / CELL + 1) ** 2
            allowed = (d2 <= rr * rr) & (~walls[x0:x1, y0:y1] | near)
            seed = np.zeros(allowed.shape, bool)
            seed[cx - x0, cy - y0] = True
            out[x0:x1, y0:y1] |= flood(seed, allowed, 2 * rr)
            keep[x0:x1, y0:y1] |= d2 <= (KILL_KEEP / CELL) ** 2
        safe = self._body(cov_cls, KILL_SAFE_ERODE)
        out &= ~(safe & ~keep)
        return out

    def _gate_groups(self, gates) -> list:
        """Entrées / sorties de la même ouverture regroupées : [(points Nx2, sens unitaire vers l'intérieur)]."""
        groups: list = []
        for g in gates:
            p, u = np.array(g[:2], float), np.array(g[2:4], float)
            for G in groups:
                if np.hypot(*(G[0].mean(0) - p)) < GATE_GROUP and float(G[1] @ u) > 0.3:
                    G[0] = np.vstack([G[0], p])
                    G[1] = G[1] + u
                    break
            else:
                groups.append([p[None, :], u])
        return [(P, u / max(float(np.hypot(*u)), 1e-6)) for P, u in groups]

    def _rays(self, Q, V, walls) -> np.ndarray:
        """Pour chaque point de Q (N x 2) : distance au premier mur dans le sens V (N x 2), par demi-cases, au plus
        GATE_HALF ; au départ dans un mur : 0."""
        W, H = self.shape
        a = np.arange(0.0, GATE_HALF, CELL / 2)
        i = ((Q[:, :1] + (a + CELL / 2) * V[:, :1] - self.origin[0]) // CELL).astype(int)
        j = ((Q[:, 1:] + (a + CELL / 2) * V[:, 1:] - self.origin[1]) // CELL).astype(int)
        out = (i < 0) | (i >= W) | (j < 0) | (j >= H)
        stop = out | walls[np.where(out, 0, i), np.where(out, 0, j)]
        return np.where(stop.any(1), a[stop.argmax(1)], len(a) * (CELL / 2))

    def gate_cut(self, P, u, walls):
        """Ligne la plus COURTE d'un mur à l'autre qui passe à moins de GATE_THR de chaque point de P (seuil absolu),
        et à l'intérieur de ce seuil la plus perpendiculaire possible au sens de marche u. Candidats : toutes les
        directions (pas de 5 degrés) par le centre des points, et chaque droite par deux points. Renvoie (a, b) ou None."""
        c = P.mean(0)
        cands = [np.array((math.cos(th), math.sin(th))) for th in np.radians(np.arange(0, 180, 5.0))]
        for i in range(len(P)):
            for j in range(i + 1, len(P)):
                d = P[j] - P[i]
                n = float(np.hypot(*d))
                if n > 4.0:
                    cands.append(d / n)
        shifts = np.arange(-GATE_THR, GATE_THR + 1e-6, GATE_SHIFT)
        D = np.array(cands)
        nrm = np.stack((-D[:, 1], D[:, 0]), 1)
        off = (P - c) @ nrm.T                             # écart de chaque point à chaque droite par le centre
        # droites décalées de shifts : gardées si encore à moins du seuil de chaque point
        k, m = np.nonzero(np.abs(off[:, :, None] - shifts).max(0) <= GATE_THR)
        if not len(k):
            return None
        q, d = c + shifts[m, None] * nrm[k], D[k]
        a, b = self._rays(q, d, walls), self._rays(q, -d, walls)
        L = a + b
        score = np.where(L < 2 * CELL, np.inf, L * (1.0 + GATE_PERP * np.abs(d @ u)) + 0.5 * np.abs(shifts[m]))
        n = int(score.argmin())                           # à égalité : la première, dans l'ordre des candidats
        return None if not np.isfinite(score[n]) else (q[n] - b[n] * d[n], q[n] + a[n] * d[n])

    def _gate_lines(self, gates, walls) -> np.ndarray:
        """Ligne de chaque ouverture (gate_cut), 8-connexe : la diffusion 4 voisins ne la passe pas."""
        img = np.zeros((self.shape[1], self.shape[0]), np.uint8)       # (lignes = y, colonnes = x) pour cv2
        self.cuts = []
        self._lines = []                                  # (a, b, centre des points, sens vers l'intérieur)
        for P, u in self._gate_groups(gates):
            ab = self.gate_cut(P, u, walls)
            if ab is None:
                continue
            self.cuts.append((tuple(ab[0]), tuple(ab[1])))
            self._lines.append((np.asarray(ab[0], float), np.asarray(ab[1], float), P.mean(0), u))
            cv2.line(img, self.cell(*ab[0]), self.cell(*ab[1]), 1, thickness=1)
        return img.T > 0

    def inside_ok(self, pt) -> bool:
        """pt est du bon côté (intérieur, de SEED_MARGIN px au moins) de chaque ligne d'entrée voisine (à moins de
        2 x SEED_MARGIN + 30 px de son segment) : un départ de diffusion ne doit jamais tomber derrière la ligne."""
        return bool(self._inside_all(np.asarray(pt, float)[None, :2])[0])

    def _inside_all(self, P) -> np.ndarray:
        """inside_ok de chaque point de P (N x 2)."""
        ok = np.ones(len(P), bool)
        for a, b, c, u in self._lines:
            ab = b - a
            t = np.clip(((P[:, 0] - a[0]) * ab[0] + (P[:, 1] - a[1]) * ab[1]) / max(float(ab @ ab), 1e-9), 0.0, 1.0)
            near = np.hypot(P[:, 0] - (a[0] + t * ab[0]), P[:, 1] - (a[1] + t * ab[1])) < 2 * SEED_MARGIN + 30.0
            ok &= ~(near & ((P[:, 0] - c[0]) * u[0] + (P[:, 1] - c[1]) * u[1] < SEED_MARGIN))
        return ok

    def _nocom(self, zcells, gates, walls, cov_cls, lobe) -> np.ndarray:
        out = np.zeros(self.shape, bool)
        if not zcells and not gates:
            return out
        W, H = self.shape
        lines = self._gate_lines(gates, walls)
        # départs : UN pixel par cellule vécue (son centre), jamais la cellule entière (24 px : elle chevauche une ligne
        # et tout ce qui dépasse partait de l'autre côté) ; centre derrière une ligne d'entrée voisine : écarté
        seed = np.zeros(self.shape, bool)
        if zcells:
            ctr = (np.array(list(zcells), float) + 0.5) * ZCELL
            ij = ((ctr - self.origin[:2]) // CELL).astype(int)
            ok = (ij[:, 0] >= 0) & (ij[:, 0] < W) & (ij[:, 1] >= 0) & (ij[:, 1] < H) & self._inside_all(ctr)
            seed[ij[ok, 0], ij[ok, 1]] = True
        radio_ok = self._body(cov_cls, NOCOM_SAFE_ERODE) & ~cv2.dilate(seed.view(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        block = walls | radio_ok | lines
        if seed.any():
            near = cv2.distanceTransform((~seed).view(np.uint8), cv2.DIST_L2, 5) * CELL <= NOCOM_R
            n = int(NOCOM_R / CELL)
            out |= flood(seed, near & ~block, 2 * n)
        if lobe is not None and gates:
            depth, lat, back = lobe
            depth = min(depth, LOBE_MAX)
            n = int(depth / CELL) + 1
            for g in gates:
                px, py, ux, uy = (float(v) for v in g[:4])
                ci, cj = self.cell(px, py)
                rr = int((depth + lat) / CELL) + 2
                x0, x1, y0, y1 = max(ci - rr, 0), min(ci + rr + 1, W), max(cj - rr, 0), min(cj + rr + 1, H)
                if x1 <= x0 or y1 <= y0:
                    continue
                gx, gy = np.ogrid[x0:x1, y0:y1]
                dx = self.origin[0] + (gx + 0.5) * CELL - px
                dy = self.origin[1] + (gy + 0.5) * CELL - py
                along = dx * ux + dy * uy
                side = np.abs(-dx * uy + dy * ux)
                inlobe = (along > 0.0) & (along <= depth) & (side <= lat)
                s = np.zeros(inlobe.shape, bool)
                for a in (2 * CELL, 3 * CELL, 4 * CELL, 5 * CELL, 6 * CELL):       # départ du lobe : du bon côté des lignes
                    if self.inside_ok((px + a * ux, py + a * uy)):
                        break
                si, sj = self.cell(px + a * ux, py + a * uy)
                if x0 <= si < x1 and y0 <= sj < y1:
                    s[si - x0, sj - y0] = True
                # Le lobe est déjà borné par les murs, les lignes d'entrée et les passages avec radio (radio_ok) :
                # ne pas le rogner à near_seed (une seule cellule de rebond à l'entrée coupait tout le fond de la zone)
                allow = inlobe & ~block[x0:x1, y0:y1]
                out[x0:x1, y0:y1] |= flood(s, allow, 2 * n)
        return out

    # ------------------------------------------------------------------ lecture
    def in_kill(self, xy) -> bool:
        i, j = self.cell(*xy[:2])
        return 0 <= i < self.shape[0] and 0 <= j < self.shape[1] and bool(self.kill[i, j])

    def near_nocom(self, xy, margin: float = 0.0) -> bool:
        """Une case sans radio diffusée à `margin` px près de xy."""
        i, j = self.cell(*xy[:2])
        W, H = self.shape
        k = int(math.ceil(margin / CELL))
        i0, i1, j0, j1 = max(i - k, 0), min(i + k + 1, W), max(j - k, 0), min(j + k + 1, H)
        if i1 <= i0 or j1 <= j0:
            return False
        sub = self.nocom[i0:i1, j0:j1]
        if not sub.any():
            return False
        if k == 0:
            return True
        gx, gy = np.ogrid[i0:i1, j0:j1]
        return bool((sub & (((gx - i) ** 2 + (gy - j) ** 2) <= (margin / CELL + 0.75) ** 2)).any())

    def in_nocom(self, xy) -> bool:
        i, j = self.cell(*xy[:2])
        return 0 <= i < self.shape[0] and 0 <= j < self.shape[1] and bool(self.nocom[i, j])
