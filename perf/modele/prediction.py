"""Ce que font et voient les coéquipiers HORS CONTACT : leur règle rejouée depuis leur dernier état connu.

Tous les drones ont le même code : prédire un absent, c'est rejouer sa décision. À partir de ce que mon groupe sait de
lui (last : pas, case, mission, cible) et de ce qu'il savait de la carte au dernier contact (ks) :
  EXPLORE        il va à sa cible, puis enchaîne les frontières de SA carte (telle que je la crois), en profondeur
                 d'abord, sa carte grandissant de ce qu'il voit en chemin ;
  GOTO_WOUNDED   il va au blessé puis le porte à la base ;   CARRY : il rentre ;   autres : il va à sa cible et y reste.
Jusqu'à l'horizon ph (pas après le dernier contact). On en tire :
  vu[case]   le pas où un absent l'aura vue au plus tôt (inf : personne), pour laisser les frontières qu'il couvrira ;
  traj[j]    ses points de passage (case, pas), pour lui donner rendez-vous (navette) ;
  etapes[j]  ses cibles d'exploration (cible, début, fin), pour savoir s'il va vers un faux front.
Les prédictions sont gardées tant que le dernier état connu ne change pas (Bramblett et Bezzo : croyance sur les
coéquipiers ; ici une seule trajectoire, la plus probable, faute de particules).
"""
from __future__ import annotations

import numpy as np

from reference import HAND

from .exploration import frontieres
from .monde import dist, field

PAS = 8                                                     # un point de trajectoire tous les PAS cases (64 px)


def rejouer(P, i0, j, ta, pj, sj, tj):
    ar, p = P.ar, P.p
    end = ta + p["ph"]
    T, L = [], []

    def aller(a, b, speed, t0, champ=None):
        d, pr = champ if champ is not None else field(ar, b)
        if not np.isfinite(d[a]):
            return a, t0
        c, k = a, 0
        T.append((c, t0))
        while pr[c] >= 0 and k < 5000:
            c, k = int(pr[c]), k + 1
            if k % PAS == 0:
                tau = t0 + float(d[a] - d[c]) / speed
                T.append((c, tau))
                if tau > end:
                    return c, tau
        tau = t0 + float(d[a] - d[c]) / speed
        T.append((c, tau))
        return c, tau

    if sj == "EXPLORE":
        c, tt = aller(pj, tj, P.v0, ta)
        L.append((tj, ta, tt))
        m = P.ks[i0, j].copy() if P.know else P.seen[i0].copy()
        n0 = 0
        for _ in range(8):                                  # il enchaîne ses frontières
            for x, _t in T[n0:]:
                m[ar.see(x)] = True
            n0 = len(T)
            if tt >= end:
                break
            F = frontieres(ar, m)
            if not F:
                break

            def cout(f):
                d = dist(ar, c, f[0])
                return d + p["dfs"] * max(0.0, 0.5 * (float(ar.bdist[c]) - float(ar.bdist[f[0]]) + d)) - p["gs"] * min(f[1], 30)
            f = min(F, key=cout)[0]
            c2, tt2 = aller(c, f, P.v0, tt)
            L.append((f, tt, tt2))
            if c2 == c:
                break
            c, tt = c2, tt2
    elif sj == "GOTO_WOUNDED":
        c, tt = aller(pj, tj, P.v1, ta)
        aller(c, None, P.v2, tt + HAND, champ=(ar.bdist, ar.bpred))
    elif sj == "CARRY":
        aller(pj, None, P.v2, ta, champ=(ar.bdist, ar.bpred))
    else:
        aller(pj, tj, P.v1, ta)
    cells, times = [], []
    for x, tau in T:
        if tau <= end:
            v = ar.see(x)
            cells.append(v)
            times.append(np.full(len(v), tau, np.float32))
    if cells:
        cells, times = np.concatenate(cells), np.concatenate(times)
        o = np.argsort(times, kind="stable")
        u, k = np.unique(cells[o], return_index=True)
        seen = (u, times[o][k])
    else:
        seen = (np.zeros(0, int), np.zeros(0, np.float32))
    return T, L, seen


def predire(P, g):
    """(vu, traj, etapes) pour les absents du groupe g (voir le texte du module)."""
    ar, p, t, i0 = P.ar, P.p, P.t, g[0]
    vu = np.full(P.N, np.inf, np.float32)
    traj, etapes = {}, {}
    cache = P.__dict__.setdefault("pcache", {})
    for j in range(P.nd):
        if j in g or j in P.dead:
            continue
        ta, pj, sj, tj, _ = P.last[i0][j]
        if sj == "DEAD" or t - ta > p["ph"]:
            continue
        key = (j, ta, pj, sj, tj, id(ar), P.ks[i0, j].sum() if P.know else 0)
        if key not in cache:
            if len(cache) > 400:
                cache.clear()
            cache[key] = rejouer(P, i0, j, ta, pj, sj, tj)
        T, L, (u, tm) = cache[key]
        traj[j], etapes[j] = T, L
        vu[u] = np.minimum(vu[u], tm)
    return vu, traj, etapes
