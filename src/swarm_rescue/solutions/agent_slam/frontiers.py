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
MIN_BEHIND = 8          # cases 6 px d'inconnu profond pour qu'un morceau compte (~288 px², capte couloirs 45 px)
SHADOW_R = 30.0         # px : ombre d'un blessé connu / du centre de secours, comptée comme vue
DOUBT_R = 18.0          # px : disque à rouvrir autour d'un amas isolé douteux (> 140 px, isolated.py)
MIN_CELLS = 1           # une entrée très étroite (1 case 6 px) compte si l'inconnu profond derrière >= MIN_BEHIND


@dataclass
class Frontier:
    cost: float             # trajet depuis moi (px)
    point: np.ndarray       # monde : case la moins chère du morceau
    cells: int              # cases frontière du morceau
    behind: int             # cases d'inconnu profond autour
    key: tuple              # (bx, by) : morceau (case // PIECE), stable d'un appel à l'autre
    pocket: int = 0         # cases d'inconnu profond dans la poche connexe derrière ce morceau


def piece_key(planner, p) -> tuple:
    """Clé du morceau de frontière qui contient le point p (mon repère) : la même que Frontier.key sur ma grille."""
    ix, iy = planner.cell(p)
    step = int(PIECE / CELL)
    return int(ix // step), int(iy // step)


_DILATE3 = np.ones((3, 3), np.uint8)
_OX, _OY = (a.ravel() for a in np.mgrid[-2:3, -2:3])


def pieces(planner, shadows=(), near=None, doubts=()) -> list:
    known, occ, clear = planner.known, planner.occ, planner.clear
    kx, ky = np.flatnonzero(known.any(1)), np.flatnonzero(known.any(0))
    if len(kx) == 0:
        return []
    x0, y0 = max(int(kx[0]) - 1, 0), max(int(ky[0]) - 1, 0)
    x1, y1 = min(int(kx[-1]) + 2, known.shape[0]), min(int(ky[-1]) + 2, known.shape[1])
    pad = int(BEHIND / CELL) + 1                                   # l'inconnu derrière dépasse le connu
    X0, Y0 = max(x0 - pad, 0), max(y0 - pad, 0)
    X1, Y1 = min(x1 + pad, known.shape[0]), min(y1 + pad, known.shape[1])
    K = known[X0:X1, Y0:Y1].copy()
    if near is not None:                                           # couche couverture sémantique (6 px, slam.cov_cls >= COV_SEM)
        nx, ny = near.shape
        mx, my = min(X1, nx) - X0, min(Y1, ny) - Y0
        if mx > 0 and my > 0:
            K[:mx, :my] &= near[X0:X0 + mx, Y0:Y0 + my]
        if mx < K.shape[0]:
            K[max(mx, 0):, :] = False
        if my < K.shape[1]:
            K[:, max(my, 0):] = False
    cl = clear[X0:X1, Y0:Y1]
    O = occ[X0:X1, Y0:Y1]
    if doubts and near is None:                                    # amas isolés non résolus (utile seulement sans _near)
        kd = int(DOUBT_R / CELL) + 1
        for x, y in doubts:
            if any((x - sx) ** 2 + (y - sy) ** 2 < SHADOW_R * SHADOW_R for sx, sy in shadows):
                continue
            ix_, iy_ = planner.cell((x, y))
            ax, bx_ = max(ix_ - kd - X0, 0), min(ix_ + kd + 1 - X0, K.shape[0])
            ay, by_ = max(iy_ - kd - Y0, 0), min(iy_ + kd + 1 - Y0, K.shape[1])
            if ax < bx_ and ay < by_:
                K[ax:bx_, ay:by_] &= O[ax:bx_, ay:by_] | (cl[ax:bx_, ay:by_] < DEEP)
    passable = ~O & (cl >= BODY)                                   # distance 3 px : bouche les fentes < 28 px sans fermer les couloirs de 45 px
    free = K & passable                                            # seules les cases vraiment connues (& near) sont des stands frontière
    if shadows:
        K_unk = K.copy()
        k_sh = int(SHADOW_R / CELL) + 1
        H0_, W0_ = K_unk.shape
        for x, y in shadows:                                       # ombres : masque l'inconnu derrière sans fabriquer de faux « libre »
            ix_, iy_ = planner.cell((x, y))
            ax, bx_ = max(ix_ - k_sh - X0, 0), min(ix_ + k_sh + 1 - X0, H0_)
            ay, by_ = max(iy_ - k_sh - Y0, 0), min(iy_ + k_sh + 1 - Y0, W0_)
            if ax < bx_ and ay < by_:
                K_unk[ax:bx_, ay:by_] = True
    else:
        K_unk = K
    unk = ~K_unk & passable
    edge = free & (cv2.dilate(unk.view(np.uint8), _DILATE3) > 0)
    ix, iy = np.nonzero(edge)
    if len(ix) == 0:
        return []
    deep = ~K_unk & ~O & (cl >= DEEP)
    deep_u8 = deep.view(np.uint8)
    S = cv2.integral(deep_u8)                                      # somme sur un carré en 4 lectures
    n_comp, lab = cv2.connectedComponents(deep_u8, connectivity=4)
    comp_sz = np.bincount(lab.ravel(), minlength=n_comp)
    comp_sz[0] = 0
    comp_sz_l = comp_sz.tolist()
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
    ko = key[order]
    cuts = np.flatnonzero(ko[1:] != ko[:-1]) + 1
    starts = np.concatenate(([0], cuts))
    ends = np.concatenate((cuts, [len(order)]))
    ix_o = ix[order]
    iy_o = iy[order]
    gx_o = gx[order]
    gy_o = gy[order]
    d_o = d[order]
    H0, W0 = lab.shape
    sx_all = np.clip(ix_o[:, None] + _OX[None, :], 0, H0 - 1)
    sy_all = np.clip(iy_o[:, None] + _OY[None, :], 0, W0 - 1)
    labs_all = lab[sx_all, sy_all]                                  # (n_edge, 25) en un seul appel vectorisé
    sum_ix = np.add.reduceat(ix_o, starts)
    sum_iy = np.add.reduceat(iy_o, starts)
    r = int(BEHIND / CELL)
    ox0, oy0 = planner._ox, planner._oy
    out = []
    for idx_p, (s, e) in enumerate(zip(starts.tolist(), ends.tolist())):
        cnt = e - s
        if cnt < MIN_CELLS:
            continue
        plabs = labs_all[s:e]
        if int(plabs.max()) == 0:
            continue
        ids = set(plabs.ravel().tolist())
        ids.discard(0)
        pkt = sum(comp_sz_l[cid] for cid in ids)
        if pkt < MIN_BEHIND:                                        # vrai inconnu profond connexe côté libre (jamais à travers un mur)
            continue
        cx = int(round(float(sum_ix[idx_p]) / cnt))
        cy = int(round(float(sum_iy[idx_p]) / cnt))
        ax, bx_ = max(cx - r, 0), min(cx + r + 1, H0)
        ay, by_ = max(cy - r, 0), min(cy + r + 1, W0)
        n = min(int(S[bx_, by_] - S[ax, by_] - S[bx_, ay] + S[ax, ay]), pkt)
        if n < MIN_BEHIND:
            continue
        gxi, gyi = int(gx_o[s]), int(gy_o[s])
        out.append(Frontier(float(d_o[s]) * CELL,
                            np.array((ox0 + (gxi + 0.5) * CELL, oy0 + (gyi + 0.5) * CELL)),
                            cnt, n, (gxi // step, gyi // step), pkt))
    out.sort(key=lambda f: f.cost)
    return out
