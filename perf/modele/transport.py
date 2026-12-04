"""1. Transport : ordonnancement des blessés connus sur les drones du groupe (machines parallèles avec disponibilités).

Chaque drone est une machine libre à (instant, lieu) : porteur -> à la base après dépose ; va-chercher, libre, posté ->
maintenant, où il est ; explorateur -> maintenant, avec une pénalité (il faudra revenir de la base à sa zone). Les
blessés sont répartis longs d'abord (LPT), puis déplacements et échanges tant que
    dernier fin + wm x fin moyenne + pénalités
baisse. Seul ce qui commence maintenant est exécuté (horizon glissant) : on compare au drone qui sera VRAIMENT libre le
plus tôt, pas à un drone fictif à la base. Les navettes en route ne sont pas des machines.

Temps par blessé (tb=1) : la pénalité opp est remplacée par le chemin critique. Le dernier sauvetage est le plus tard de
    la fin des blessés connus (cet ordonnancement)  et  la fin des blessés pas encore trouvés
        Cu = maintenant + cases inconnues / (r x E) + retour depuis les zones lointaines
Prendre un explorateur pour un transport de durée D (mission + retour à sa zone) repousse Cu de D / E. Les coéquipiers
hors contact sont des machines « absentes » : libres à la base quand l'information leur parviendra (lv x distance du
groupe à la base / v0) ; un blessé qui leur revient est laissé (l'explorateur continue, l'information suivra).
L'objectif devient  max(fin des connus, Cu + somme des D / E) + wm x fin moyenne.
"""
from __future__ import annotations

import numpy as np

from reference import HAND

from .monde import dist


def chemin_critique(P, g):
    """(Cu, E) : fin prévue des blessés pas encore trouvés, et nombre d'explorateurs (groupe + absents connus)."""
    ar, p, t, i0 = P.ar, P.p, P.t, g[0]
    unk = ar.reach & ~P.seen[i0]
    U = int(unk.sum())
    E = sum(1 for i in g if P.st[i] == "EXPLORE") + sum(
        1 for j in range(P.nd) if j not in g and j not in P.dead and P.last[i0][j][2] == "EXPLORE" and t - P.last[i0][j][0] < 600)
    E = max(E, 1)
    if U < 30:
        return None, E
    r = (P.nn[g].sum() + p["r0"] * p["rw"]) / (P.ne[g].sum() + p["rw"])
    bd = ar.bdist[unk]
    bd = bd[np.isfinite(bd)]
    ret = (float(np.quantile(bd, p["lq"])) / P.v2 + HAND) if len(bd) else 0.0
    return t + U / (r * E) + ret, E


def ordonnancer(P, M, jobs, cu=None, E=1):
    """M : [(drone ou None = absent, libre à, lieu ou None = base, pénalité, blessé actuel, retour à sa zone ou None)] ;
    renvoie la file de chaque machine. cu : fin des inconnus (tb=1)."""
    ar, p, W, v1, v2, t = P.ar, P.p, P.W, P.v1, P.v2, P.t
    bd = {q: float(ar.bdist[W[q]]) for q in jobs}
    pj = {q: bd[q] / v1 + bd[q] / v2 + 2 * HAND for q in jobs}            # aller-retour depuis la base (pas)
    first = {(m, q): (bd[q] if loc is None else dist(ar, loc, W[q])) / v1 + bd[q] / v2 + 2 * HAND
             - (p["keep"] / v1 if q == cur else 0.0) for m, (_, _, loc, _, cur, _) in enumerate(M) for q in jobs}

    def seq(m, S):                                      # d'abord celui qui économise le plus de détour, puis les plus courts
        f = min(S, key=lambda q: first[m, q] - pj[q])
        return [f] + sorted((q for q in S if q != f), key=pj.get)

    def mach(m, S):                                     # (fin, somme des fins, pénalité)
        if not S:
            return (-np.inf, 0.0, 0.0)
        o = seq(m, S)
        c = M[m][1] + first[m, o[0]]
        s = c
        for q in o[1:]:
            c += pj[q]
            s += c
        if cu is not None:                              # explorateur pris : l'exploration est retardée de D / E
            back = M[m][5]
            return (c, s, (c - t + back) / E if back is not None else 0.0)
        return (c, s, M[m][3])

    nj = len(jobs)

    def obj(V):
        end = max(x[0] for x in V)
        if cu is not None:
            return max(end, cu + sum(x[2] for x in V)) + p["wm"] * sum(x[1] for x in V) / nj
        return end + p["wm"] * sum(x[1] for x in V) / nj + sum(x[2] for x in V)

    A = [[] for _ in M]
    V = [mach(m, []) for m in range(len(M))]
    for q in sorted(jobs, key=lambda q: -pj[q]):        # LPT
        best = None
        for m in range(len(M)):
            old = V[m]
            V[m] = mach(m, A[m] + [q])
            o = obj(V)
            if best is None or o < best[0]:
                best = (o, m, V[m])
            V[m] = old
        A[best[1]].append(q)
        V[best[1]] = best[2]
    cur = obj(V)
    for _ in range(4):                                  # déplacements et échanges
        better = False
        for a in range(len(M)):
            for q in list(A[a]):
                for b in range(len(M)):
                    if b == a or q not in A[a]:
                        continue
                    va, vb = V[a], V[b]
                    Sa = [x for x in A[a] if x != q]
                    V[a], V[b] = mach(a, Sa), mach(b, A[b] + [q])
                    o = obj(V)
                    if o < cur - 1e-6:
                        A[a], A[b], cur, better = Sa, A[b] + [q], o, True
                        continue
                    for r in list(A[b]):                # échange q <-> r
                        Sb = [x for x in A[b] if x != r] + [q]
                        V[a], V[b] = mach(a, Sa + [r]), mach(b, Sb)
                        o = obj(V)
                        if o < cur - 1e-6:
                            A[a], A[b], cur, better = Sa + [r], Sb, o, True
                            break
                    else:
                        V[a], V[b] = va, vb
        if not better:
            break
    return [seq(m, S) if S else [] for m, S in enumerate(A)]


def transport(P, g):
    ar, p, st, t = P.ar, P.p, P.st, P.t
    i0 = g[0]
    away = [P.last[i0][j] for j in range(P.nd) if j not in g]
    claimed = {a[4] for a in away if a[2] in ("GOTO_WOUNDED", "CARRY") and t - a[0] < 1000}
    claimed |= {P.q_of[i] for i in g if st[i] == "CARRY"}
    jobs = [q for q in range(P.nw) if P.stat[i0, q] == 2 and not P.gone[i0, q] and q not in claimed]
    if not jobs:
        for i in g:
            if st[i] == "GOTO_WOUNDED":
                st[i], P.q_of[i] = "IDLE", None
        return
    tb = bool(p.get("tb"))
    cu, E = chemin_critique(P, g) if tb else (None, 1)
    M = []
    for i in g:
        if st[i] == "NAVETTE":
            continue
        if st[i] == "CARRY":
            M.append((i, max(P.busy[i], t) + float(ar.bdist[P.pos[i]]) / P.v2 + HAND, None, 0.0, None, None))
        else:
            ex = st[i] == "EXPLORE"
            pen = p["opp"] * float(ar.bdist[P.tgt[i]]) / P.v0 if ex and not tb else 0.0
            back = float(ar.bdist[P.tgt[i]]) / P.v0 if ex else None
            M.append((i, max(P.busy[i], t), P.pos[i], pen, P.q_of[i] if st[i] == "GOTO_WOUNDED" else None, back))
    if not M:
        return
    if tb:                                              # les absents : porteurs quand l'information leur parviendra
        L = p["lv"] * min(float(ar.bdist[P.pos[i]]) for i in g) / P.v0
        n_abs = sum(1 for j in range(P.nd) if j not in g and j not in P.dead)
        M += [(None, t + L, None, 0.0, None, None)] * n_abs
    for (i, *_), S in zip(M, ordonnancer(P, M, jobs, cu, E)):
        if i is None or st[i] == "CARRY":
            continue
        if S:
            st[i], P.tgt[i], P.q_of[i] = "GOTO_WOUNDED", P.W[S[0]], S[0]
        elif st[i] == "GOTO_WOUNDED":
            st[i], P.q_of[i] = "IDLE", None
