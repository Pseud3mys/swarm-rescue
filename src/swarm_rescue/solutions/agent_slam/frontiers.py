"""Frontières en morceaux, jugées sur ce qu'elles ouvrent (PLAN_CERVEAU.md, étape 4). Un fait de l'agent : le cerveau
choisit parmi elles.

RoutePlanner.frontiers rendait une seule cible par frontière (composante connexe de cases libres au bord de
l'inconnu), jugée sur sa largeur (6 cases au moins). Défauts vus en partie (essaim de 5 sur MapMedium02) : une grande
bordure d'inconnu = une seule cible, donc trois drones sur cinq attendaient avec 70 % de la carte à voir ; une étroite
entrée de salle vue en biais était ignorée ; une ombre de quelques cases comptait.

Ici, sur la grille 6 px de la route :
  - case frontière : libre connue, où tient un drone, au bord d'une case inconnue ;
  - ombres : l'inconnu à moins de SHADOW_R d'un blessé connu ou du centre de secours compte comme vu (un corps cache
    toujours un peu de sol derrière lui, ce n'est pas à explorer) ;
  - une frontière est coupée en morceaux de PIECE px (case // PIECE) : plusieurs drones sur une longue bordure ;
  - valeur d'un morceau : cases d'inconnu PROFOND (à plus de DEEP px de tout mur connu, là où tient un drone ou un
    blessé) dans un carré de BEHIND px autour de lui ; un morceau compte s'il en a au moins MIN_BEHIND, quelle que
    soit sa largeur ;
  - point visé : la case la moins chère du morceau ; coût : trajet depuis moi (route.py, passe 1) ;
  - les zones interdites (zones mortelles) sont des murs pour la route : aucune case frontière n'y est libre.

    pieces(planner, shadows=[(x, y)]) -> [Frontier] par coût croissant
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .motion import BODY
from .route import CELL

PIECE = 60.0            # px : longueur d'un morceau de frontière
DEEP = 14.0             # px : inconnu à plus de ça des murs connus = où tient un corps (couloir fin 45 px)
BEHIND = 90.0           # px : demi-côté du carré où l'on compte l'inconnu profond derrière un morceau
MIN_BEHIND = 12         # cases 6 px d'inconnu profond pour qu'un morceau compte (~430 px²)
SHADOW_R = 30.0         # px : ombre d'un blessé connu / du centre de secours, comptée comme vue
MIN_CELLS = 1           # une entrée très étroite (1 case 6 px) compte si l'inconnu profond derrière >= MIN_BEHIND


@dataclass
class Frontier:
    cost: float             # trajet depuis moi (px)
    point: np.ndarray       # monde : case la moins chère du morceau
    cells: int              # cases frontière du morceau
    behind: int             # cases d'inconnu profond autour
    key: tuple              # (bx, by) : morceau (case // PIECE), stable d'un appel à l'autre


def piece_key(planner, p) -> tuple:
    """Clé du morceau de frontière qui contient le point p (mon repère) : la même que Frontier.key sur ma grille."""
    ix, iy = planner.cell(p)
    step = int(PIECE / CELL)
    return int(ix // step), int(iy // step)


def pieces(planner, shadows=()) -> list:
    known, occ, clear = planner.known, planner.occ, planner.clear
    kx, ky = np.flatnonzero(known.any(1)), np.flatnonzero(known.any(0))
    if len(kx) == 0:
        return []
    x0, y0 = max(kx[0] - 1, 0), max(ky[0] - 1, 0)
    x1, y1 = min(kx[-1] + 2, known.shape[0]), min(ky[-1] + 2, known.shape[1])
    pad = int(BEHIND / CELL) + 1                                   # l'inconnu derrière dépasse le connu
    X0, Y0 = max(x0 - pad, 0), max(y0 - pad, 0)
    X1, Y1 = min(x1 + pad, known.shape[0]), min(y1 + pad, known.shape[1])
    K = known[X0:X1, Y0:Y1].copy()
    for x, y in shadows:                                           # ombres : vues
        ix, iy = planner.cell((x, y))
        k = int(SHADOW_R / CELL) + 1
        ax, bx_ = max(ix - k - X0, 0), min(ix + k + 1 - X0, K.shape[0])
        ay, by_ = max(iy - k - Y0, 0), min(iy + k + 1 - Y0, K.shape[1])
        if ax < bx_ and ay < by_:
            K[ax:bx_, ay:by_] = True
    cl = clear[X0:X1, Y0:Y1]
    O = occ[X0:X1, Y0:Y1]
    passable = ~O & (cl >= BODY)                                   # distance 3 px : bouche les fentes < 28 px sans fermer les couloirs de 45 px
    unk = ~K & passable
    free = K & passable
    edge = free & (cv2.dilate(unk.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    ix, iy = np.nonzero(edge)
    if len(ix) == 0:
        return []
    deep = ~K & ~O & (cl >= DEEP)
    S = cv2.integral(deep.astype(np.uint8))                        # somme sur un carré en 4 lectures
    gx, gy = ix + X0, iy + Y0
    d = planner._costs(gx, gy)
    max_c = getattr(planner, "_max_cost", np.inf)
    ok = np.isfinite(d) & (d < max_c)
    if not ok.any():
        return []
    ix, iy, gx, gy, d = ix[ok], iy[ok], gx[ok], gy[ok], d[ok]
    step = int(PIECE / CELL)
    key = (gx // step) * 100000 + (gy // step)
    order = np.lexsort((d, key))                                    # par morceau, la case la moins chère d'abord
    first = np.r_[True, key[order][1:] != key[order][:-1]]
    starts = np.flatnonzero(first)
    ends = np.r_[starts[1:], len(order)]
    r = int(BEHIND / CELL)
    out = []
    for s, e in zip(starts, ends):
        if e - s < MIN_CELLS:
            continue
        i = order[s]
        sel = order[s:e]
        cx, cy = int(round(ix[sel].mean())), int(round(iy[sel].mean()))
        ax, bx_ = max(cx - r, 0), min(cx + r + 1, deep.shape[0])
        ay, by_ = max(cy - r, 0), min(cy + r + 1, deep.shape[1])
        n = int(S[bx_, by_] - S[ax, by_] - S[bx_, ay] + S[ax, ay])
        if n < MIN_BEHIND:
            continue
        out.append(Frontier(float(d[i] * CELL), planner.center(gx[i], gy[i]), int(e - s), n,
                            (int(gx[i] // step), int(gy[i] // step))))
    out.sort(key=lambda f: f.cost)
    return out
