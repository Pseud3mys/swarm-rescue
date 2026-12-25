"""Frontières en morceaux, jugées sur ce qu'elles ouvrent (PLAN_CERVEAU.md, étape 4). Un fait de l'agent : le cerveau
choisit parmi elles.

RoutePlanner.frontiers rendait une seule cible par frontière (composante connexe de cases libres au bord de
l'inconnu), jugée sur sa largeur (6 cases au moins). Défauts vus en partie (essaim de 5 sur MapMedium02) : une grande
bordure d'inconnu = une seule cible, donc trois drones sur cinq attendaient avec 70 % de la carte à voir ; une étroite
entrée de salle vue en biais était ignorée ; une ombre de quelques cases comptait.

Ici, sur la grille 6 px de la route :
  - case frontière : libre connue, où tient un drone, au bord d'une case inconnue ;
  - ombres : l'inconnu à moins de SHADOW_R (disque) d'un blessé connu compte comme vu (un corps cache toujours un peu
    de sol derrière lui, ce n'est pas à explorer) ; le disque s'arrête aux murs de la carte (composante 4-connexe hors
    murs qui contient le corps), sauf si le corps est lui-même sur un mur ;
  - ce qui n'est pas du sol n'est jamais à explorer, trou dans un mur dessiné ou pas :
      - le bord du terrain (size_area, donné par le simulateur) est un mur connu : un corps ne tient ni dehors ni tout
        contre (`_edge_dist`) ;
      - le centre de secours est un rectangle plein aux côtés parallèles aux axes (angle 0 sur toutes les cartes) :
        l'inconnu dans la boîte des points de sa surface vus par l'essaim compte comme vu (`_in_box`) ; deux faces
        voisines suffisent, même si les autres ne sont jamais vues ;
  - 4-connexité stricte partout (bord d'inconnu, poche derrière un morceau) : rien ne se relie en diagonale ou par
    sondage à travers un mur fin ;
  - une frontière est coupée en morceaux de PIECE px (case // PIECE) : plusieurs drones sur une longue bordure ;
  - valeur d'un morceau : cases d'inconnu PROFOND (à plus de DEEP px de tout mur connu, là où tient un drone ou un
    blessé) dans un carré de BEHIND px autour de lui ; un morceau compte s'il en a au moins MIN_BEHIND, quelle que
    soit sa largeur ;
  - point visé : la case la moins chère du morceau ; coût : trajet depuis moi (route.py, passe 1) ;
  - les zones interdites (zones mortelles) sont des murs pour la route : aucune case frontière n'y est libre.

    pieces(planner, shadows=[(x, y)], size=(W, H), centre=(x0, y0, x1, y1)) -> [Frontier] par coût croissant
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
SHADOW_R = 30.0         # px : ombre d'un blessé connu, comptée comme vue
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


_CROSS4 = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
_OX = np.array((0, 1, -1, 0, 0))                    # la case et ses 4 voisines cardinales
_OY = np.array((0, 0, 0, 1, -1))


def _shadow_disc(planner, xy, X0, Y0, shape) -> tuple:
    """Ombre d'un corps : (tranche, masque) des cases (fenêtre [X0:, Y0:]) à moins de SHADOW_R de xy, limitées à la
    composante 4-connexe hors murs (planner._mocc) qui contient le corps ; disque entier si le corps est sur un mur."""
    k = int(SHADOW_R / CELL) + 1
    ix_, iy_ = planner.cell(xy)
    ax, bx = max(ix_ - k - X0, 0), min(ix_ + k + 1 - X0, shape[0])
    ay, by = max(iy_ - k - Y0, 0), min(iy_ + k + 1 - Y0, shape[1])
    if ax >= bx or ay >= by:
        return None
    gx = planner._ox + (np.arange(ax + X0, bx + X0) + 0.5) * CELL - float(xy[0])
    gy = planner._oy + (np.arange(ay + Y0, by + Y0) + 0.5) * CELL - float(xy[1])
    disc = (gx * gx)[:, None] + (gy * gy)[None, :] <= SHADOW_R * SHADOW_R
    cx, cy = ix_ - X0 - ax, iy_ - Y0 - ay
    mocc = planner._mocc[ax + X0:bx + X0, ay + Y0:by + Y0]
    if 0 <= cx < bx - ax and 0 <= cy < by - ay and not mocc[cx, cy]:
        free = (disc & ~mocc).view(np.uint8)
        _, lab = cv2.connectedComponents(free, connectivity=4)
        disc = lab == lab[cx, cy]
    return (slice(ax, bx), slice(ay, by)), disc


def _axes(planner, X0, Y0, shape) -> tuple:
    """Centres (monde) des cases de la fenêtre [X0:, Y0:], selon x (colonne) et y (ligne)."""
    x = planner._ox + (np.arange(X0, X0 + shape[0]) + 0.5) * CELL
    y = planner._oy + (np.arange(Y0, Y0 + shape[1]) + 0.5) * CELL
    return x[:, None], y[None, :]


def _edge_dist(axes, size) -> np.ndarray:
    """Distance (px) de chaque case au bord du terrain `size` (W, H), centré sur l'origine du monde ; < 0 dehors."""
    return np.minimum(size[0] / 2.0 - np.abs(axes[0]), size[1] / 2.0 - np.abs(axes[1]))


def _in_box(axes, box) -> np.ndarray:
    """Cases dans la boîte (x0, y0, x1, y1)."""
    x, y = axes
    return (x >= box[0]) & (x <= box[2]) & (y >= box[1]) & (y <= box[3])


def pieces(planner, shadows=(), near=None, size=None, centre=None) -> list:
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
    axes = _axes(planner, X0, Y0, K.shape)
    if size is not None:
        cl = np.minimum(cl, _edge_dist(axes, size))
    O = occ[X0:X1, Y0:Y1]
    passable = ~O & (cl >= BODY)                                   # distance 3 px : bouche les fentes < 28 px sans fermer les couloirs de 45 px
    free = K & passable                                            # seules les cases vraiment connues (& near) sont des stands frontière
    K_unk = K.copy() if centre is None else K | _in_box(axes, centre)
    if shadows:
        for xy in shadows:                                         # ombres : masque l'inconnu derrière sans fabriquer de faux « libre »
            sd = _shadow_disc(planner, xy, X0, Y0, K_unk.shape)
            if sd is not None:
                K_unk[sd[0]] |= sd[1]
    unk = ~K_unk & passable
    edge = free & (cv2.dilate(unk.view(np.uint8), _CROSS4) > 0)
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
    labs_all = lab[sx_all, sy_all]                                  # (n_edge, 5) : la case et ses 4 voisines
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
