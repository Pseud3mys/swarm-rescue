"""Salles (V10, 2026-12-09) : relais par salles fermées et retour à la base par le coût global.

ARCHIVÉ le 2026-12-10 (décision de l'utilisateur : « la prévision c'est nul, V9mf c'est très bien »). V10 = 1,281 contre
1,216 pour V9mf (radio 250). Cause mesurée : la fin d'exploration prévue (transport.chemin_critique) est 400 pas trop tôt
en début de partie, 500 trop tard à la fin, et compte l'inconnu sur la VRAIE carte (taille que l'agent ne connaît pas) :
une constante réglée sur 4 cartes ne tiendrait pas sur une carte inconnue plus grande. Gardé pour mémoire ; le
découpage en salles (salles()) reste utilisable. Détail : ETAT.md, « V10 ».

Demande de l'utilisateur : « on sait si la salle est finie si elle est fermée, juste ; donc pas prendre de blessé
avant » ; « réutilise le truc topologique du vrai agent » ; « évoluer vers quelque chose de dynamique, avec une mesure
de coût global bien calibrée » au lieu d'attendre la phase finale.

Salles : découpage de l'agent (`swarm.topo.TopoMap` : pièces et couloirs séparés aux portes), calculé UNE fois sur la
VRAIE carte (hypothèse du modèle, comme l'arbre des chemins ar.bpred). Les cases praticables hors région (bords, miettes)
sont rattachées à la région voisine : toute case compte. Parent d'une salle = la salle où passe le plus court chemin
vers la base en sortant d'elle ; dépose = côté parent, près de la porte, la case la plus collée au mur (le signe
« branche finie » ; dans l'agent : un blessé posé contre le mur).

Salle finie (pour un groupe) = aucune case praticable pas vue, aucun rond à confirmer dedans. Exact, sans seuil.
Branche finie = la salle et toutes celles derrière elle.

Décision :
  1. tout fini : transport de V8 vers la base (comme avant) ;
  2. relais : un blessé dont la branche est finie part vers la dépose de la salle la plus haute dont la branche est
     finie (le croisement suivant pas fini), porté par un drone qui sort de cette branche (dans la branche, ou à moins
     de rprox px du blessé) ; message (rmsg) = les cases de la branche ;
  3. retour à la base, tout le temps : le transport de V8 (ordonnancement, chemin critique tb=1 : coût global « fin
     des connus » contre « fin des inconnus ») sur les blessés SORTABLES = déjà posés à un croisement, ou dont la salle
     est finie. Un explorateur dans une salle pas finie n'est pas pris (il la finit d'abord).
"""
from __future__ import annotations

import os
import sys

import cv2
import numpy as np

from .monde import dist
from .transport import transport


class _M:
    """Adaptateur de coordonnées pour TopoMap : monde = pixels de l'image du modèle (ar.px)."""
    res = 8

    def cell_to_world(self, xs, ys):
        return np.stack([np.asarray(xs, float) * 8 + 4, np.asarray(ys, float) * 8 + 4], 1)

    def world_to_cell(self, xy):
        xy = np.atleast_2d(np.asarray(xy, float))
        return (xy[:, 0] // 8).astype(int), (xy[:, 1] // 8).astype(int)


class _G:
    def __init__(self, closed):
        self.m = _M()
        self.closed = closed.astype(np.int32)
        self.free = ~closed
        self.unknown = np.zeros_like(closed)
        self.arena = np.ones_like(closed)


def salles(ar):
    """Découpage gardé sur ar (ar._salles) : dict(lab, parent, depth, drop, cells, ordre)."""
    S = getattr(ar, "_salles", None)
    if S is not None:
        return S
    try:
        from swarm_rescue.solutions.swarm.topo import TopoMap
    except ImportError:
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src"))
        from swarm_rescue.solutions.swarm.topo import TopoMap
    nx, ny = ar.nx, ar.ny
    op = ar.opaque[:ny * 8, :nx * 8]
    closed = op.reshape(ny, 8, nx, 8).any((1, 3)).T          # [ix, iy] : case mur si un pixel opaque
    tm = TopoMap(_G(closed))
    lab = tm.labels.copy()                                  # [ix, iy], -1 hors région
    reach = ar.reach.reshape(nx, ny)
    # rattacher les cases praticables hors région à la région voisine (croissance dans le praticable)
    k = np.ones((3, 3), np.uint8)
    for _ in range(64):
        miss = reach & (lab < 0)
        if not miss.any():
            break
        grown = cv2.dilate((lab + 1).astype(np.float32), k).astype(np.int32) - 1
        lab = np.where(miss & (grown >= 0), grown, lab)
    lab = lab.ravel()
    lab[~ar.reach] = -1
    ids = np.unique(lab[lab >= 0])
    bd, bp = ar.bdist, ar.bpred
    wall_d = cv2.distanceTransform((~closed).astype(np.uint8), cv2.DIST_L2, 3).ravel()   # cases jusqu'au mur
    parent, drop, cells = {}, {}, {}
    for r in ids:
        c_r = np.flatnonzero(lab == r)
        cells[int(r)] = c_r
        e = int(c_r[np.argmin(bd[c_r])])                    # entrée : la case de la salle la plus près de la base
        a = e
        while a >= 0 and lab[a] == r:
            a = int(bp[a])
        if a < 0:                                           # on atteint la base sans sortir : salle racine
            parent[int(r)] = -1
            continue
        p = int(lab[a])
        parent[int(r)] = p
        # dépose : côté parent, à moins de 64 px de la porte, la case la plus collée au mur (puis la plus près)
        cp = np.flatnonzero(lab == p)
        dd = np.hypot(*(ar.px[cp] - ar.px[a]).T)
        cand = cp[dd <= 64.0]
        if not len(cand):
            cand = np.array([a])
        drop[int(r)] = int(min(cand, key=lambda c: (wall_d[c], float(np.hypot(*(ar.px[c] - ar.px[a]))))))
    depth = {}
    for r in parent:
        d, a = 0, r
        while parent.get(a, -1) >= 0 and d < 1000:
            a, d = parent[a], d + 1
        depth[r] = d
    children = {r: [] for r in parent}
    for r, p in parent.items():
        if p >= 0:
            children.setdefault(p, []).append(r)
    ordre = sorted(parent, key=lambda r: -depth[r])        # les plus profondes d'abord
    S = dict(lab=lab, parent=parent, drop=drop, cells=cells, depth=depth, children=children, ordre=ordre,
             roots=[r for r, p in parent.items() if p < 0])
    ar._salles = S
    return S


def etat(P, g):
    """(salle finie, branche finie) pour la carte du groupe : dicts région -> bool, et les ronds à confirmer."""
    ar, i0 = P.ar, g[0]
    S = salles(ar)
    lab = S["lab"]
    unseen = ar.reach & ~P.seen[i0]
    n = np.bincount(lab[unseen & (lab >= 0)], minlength=max(S["parent"], default=0) + 1)
    R = [P.W[q] for q in range(P.nw) if P.stat[i0, q] == 1 and not P.gone[i0, q] and q not in P.taken]
    for c in R:
        if lab[c] >= 0:
            n[lab[c]] += 1
    fin = {r: n[r] == 0 for r in S["parent"]}
    br = {}
    for r in S["ordre"]:
        br[r] = fin[r] and all(br[c] for c in S["children"].get(r, []))
    return fin, br, R


def decider(P, g, pred=None):
    ar, p, t, st, pos = P.ar, P.p, P.t, P.st, P.pos
    i0 = g[0]
    S = salles(ar)
    lab, parent = S["lab"], S["parent"]
    fin, br, R = etat(P, g)
    if all(br[r] for r in S["roots"]):                      # 1. tout est fini : à la base
        for i in g:
            if st[i] == "PORTE":
                st[i] = "CARRY"
            P.dest.pop(i, None)
            P.msgcells.pop(i, None)
        P.stats["salles : décisions, tout fini"] += 1
        transport(P, g, pred)
        return
    P.stats["salles : décisions en exploration"] += 1
    away = [P.last[i0][j] for j in range(P.nd) if j not in g]
    claimed = {a[4] for a in away if a[2] in ("GOTO_WOUNDED", "CARRY", "PORTE") and t - a[0] < 1000}
    occupe = {P.q_of[i] for i in g if st[i] in ("GOTO_WOUNDED", "CARRY", "PORTE")}
    vers_base = {P.q_of[i] for i in g if st[i] == "GOTO_WOUNDED" and i not in P.dest}   # le transport peut les revoir
    sortable = set()
    jobs = []
    for q in range(P.nw):                                   # 2. relais
        if P.stat[i0, q] != 2 or P.gone[i0, q] or q in claimed:
            continue
        if q in occupe:
            if q in vers_base:
                sortable.add(q)
            continue
        c = int(P.wpos[i0, q])
        r = int(lab[c])
        if r < 0:
            continue
        if fin.get(r) or q in P.deposes:
            sortable.add(q)
        if not br.get(r):                                   # salle (ou ce qu'il y a derrière) pas finie : on n'y touche pas
            continue
        a = r
        while parent[a] >= 0 and br[parent[a]]:
            a = parent[a]
        if parent[a] < 0:                                   # branche finie jusqu'à la base : le transport s'en charge
            continue
        T = S["drop"][a]
        if c == T or dist(ar, c, T) < p.get("rmin", 100.0):
            continue
        jobs.append((q, c, T, a))
    # porteurs de relais : libres, ou explorateurs dont la salle est finie (un explorateur finit sa salle d'abord)
    cand = [i for i in g if st[i] in ("EXPLORE", "IDLE", "RELAY") and P.busy[i] <= t
            and (st[i] != "EXPLORE" or fin.get(int(lab[pos[i]]), True))]
    rprox = float(p.get("rprox", 400.0))
    while jobs and cand:
        best = None
        for k, (q, c, T, a) in enumerate(jobs):
            for i in cand:
                # celui qui QUITTE la branche : il y explorait (salle de sa dernière cible d'exploration), et il est
                # encore dedans ou près du blessé ; pas un drone qui ne fait que passer (mesuré : sinon les relais
                # prennent les explorateurs en route, F02 g0, 35 % du temps en relais et l'exploration arrêtée)
                se = P.salle_explo.get(i, -1)
                if se < 0 or not _sous(S, se, a):
                    continue
                ra = int(lab[pos[i]])
                dedans = ra >= 0 and _sous(S, ra, a)
                d = dist(ar, pos[i], c)
                if (dedans or d <= rprox) and (best is None or d < best[0]):
                    best = (d, k, i)
        if best is None:
            break
        _, k, i = best
        q, c, T, a = jobs.pop(k)
        cand.remove(i)
        sortable.discard(q)
        st[i], P.tgt[i], P.q_of[i] = "GOTO_WOUNDED", c, q
        P.dest[i] = T
        if p.get("rmsg"):
            P.msgcells[i] = np.concatenate([S["cells"][x] for x in S["cells"] if _sous(S, x, a)])
        P.stats["salles : relais vers un croisement"] += 1
    # 3. retour à la base par le coût global, sur les blessés sortables ; les explorateurs dans une salle pas finie et
    #    les relais en cours ne sont pas des porteurs
    garder = {i for i in g if st[i] == "PORTE" or (st[i] == "GOTO_WOUNDED" and i in P.dest)
              or (st[i] == "EXPLORE" and not fin.get(int(lab[pos[i]]), True))}
    transport(P, g, pred, ok=sortable, garder=garder)


def _sous(S, x, a):
    """x est-elle a ou derrière a (dans la branche de a) ?"""
    par = S["parent"]
    n = 0
    while x >= 0 and n < 1000:
        if x == a:
            return True
        x, n = par.get(x, -1), n + 1
    return False
