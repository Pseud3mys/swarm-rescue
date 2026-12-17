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
`nocom` : calculé et affiché (perf/slam/slam_view.py) ; zones.py garde pour l'instant ses tests lobes + cellules.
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
NOCOM_R = 60.0           # px : diffusion autour des cellules sans radio ; ce qui borne la zone, ce sont les murs et
                         # les lignes d'entrée / sortie (passages topologiques « entree_radio », sinon ligne en travers du point)
LOBE_MAX = 120.0         # px : lobe d'une entrée connue sans cellule vécue devant elle (forme provisoire)
NOCOM_SAFE_ERODE = 3     # cases : COV_BODY rétrécie -> centre d'un drone passé AVEC la radio (hors cellules sans radio)
GATE_HALF = 90.0         # px : demi-ligne d'une entrée, arrêtée au premier mur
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
        self.cuts: list = []              # lignes topologiques d'entrée / sortie utilisées (affichage)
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
    def update(self, t, discs, mocc, cov_cls, zcells=(), gates=(), lobe=None, cuts=()) -> bool:
        """discs : [(x, y, r)] ; mocc : murs 6 px (RoutePlanner._mocc) ; cov_cls : couverture 6 px (Slam.cov_cls) ;
        zcells : cellules ZCELL sans radio ; gates : entrées (x, y, ux, uy) ; lobe : (profondeur, demi-largeur, recul) ;
        cuts : lignes topologiques d'entrée / sortie [(p1, p2)] (passages de la carte sémantique tagués entree_radio).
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
        self.cuts = [(tuple(map(float, a[:2])), tuple(map(float, b[:2]))) for a, b in cuts]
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

    def _gate_lines(self, gates, walls) -> np.ndarray:
        """Ligne de chaque entrée : en travers de la marche, au dernier point avec radio, jusqu'au premier mur."""
        img = np.zeros((self.shape[1], self.shape[0]), np.uint8)       # (lignes = y, colonnes = x) pour cv2
        W, H = self.shape
        for g in gates:
            px, py, ux, uy = (float(v) for v in g[:4])
            ends = []
            for s in (1.0, -1.0):
                vx, vy = -uy * s, ux * s
                a = 0.0
                while a < GATE_HALF:
                    i, j = self.cell(px + (a + CELL) * vx, py + (a + CELL) * vy)
                    if not (0 <= i < W and 0 <= j < H) or walls[i, j]:
                        break
                    a += CELL
                ends.append(self.cell(px + a * vx, py + a * vy))
            cv2.line(img, ends[0], ends[1], 1, thickness=2)
        return img.T > 0

    def _cut_lines(self) -> np.ndarray:
        """Lignes topologiques d'entrée / sortie (carte sémantique), 8-connexes : la diffusion 4 voisins ne les passe pas."""
        img = np.zeros((self.shape[1], self.shape[0]), np.uint8)
        for a, b in self.cuts:
            i0, j0 = self.cell(*a)
            i1, j1 = self.cell(*b)
            cv2.line(img, (i0, j0), (i1, j1), 1, thickness=1)
        return img.T > 0

    def _nocom(self, zcells, gates, walls, cov_cls, lobe) -> np.ndarray:
        out = np.zeros(self.shape, bool)
        if not zcells and not gates:
            return out
        W, H = self.shape
        k = int(ZCELL / CELL)
        seed = np.zeros(self.shape, bool)
        for gx, gy in zcells:
            i, j = self.cell(gx * ZCELL, gy * ZCELL)
            if -k < i < W and -k < j < H:
                seed[max(i, 0):max(i + k, 0), max(j, 0):max(j + k, 0)] = True
        radio_ok = self._body(cov_cls, NOCOM_SAFE_ERODE) & ~seed
        block = walls | radio_ok | self._gate_lines(gates, walls) | self._cut_lines()
        near_seed = np.zeros(self.shape, bool)
        if seed.any():
            near = cv2.distanceTransform((~seed).view(np.uint8), cv2.DIST_L2, 5) * CELL <= NOCOM_R
            n = int(NOCOM_R / CELL)
            near_seed = near
            out |= flood(seed, near & ~block, 2 * n) | seed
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
                si, sj = self.cell(px + 2 * CELL * ux, py + 2 * CELL * uy)
                if x0 <= si < x1 and y0 <= sj < y1:
                    s[si - x0, sj - y0] = True
                # une zone déjà vécue (cellules) devant l'entrée fait foi : le lobe n'ajoute que ce qui l'avoisine
                allow = inlobe & ~block[x0:x1, y0:y1]
                if seed[x0:x1, y0:y1].any():
                    allow &= near_seed[x0:x1, y0:y1]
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
