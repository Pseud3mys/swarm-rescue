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
hors contact sont des machines « absentes », libres quand l'information leur parviendra : à la rencontre au plus tôt
d'un messager du groupe avec leur trajectoire prédite (le détour du messager compte comme une mission), sinon au contact
naturel (lnat pas). Un blessé confié à un absent est laissé ; son messager part (NAVETTE), les autres continuent.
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
    if p.get("salles") and U > 0:
        # V10 : un drone libre est un explorateur possible tant qu'il reste de l'inconnu (sinon chaque drone qui revient
        # de la base reprend un blessé sans coût et personne ne retourne explorer : F02 g0, 1657 cases laissées de 1500
        # à 2750 ; V8 a le même défaut, 880 cases de 2000 à 2500)
        E += sum(1 for i in g if P.st[i] in ("IDLE", "RELAY", "GOTO_WOUNDED") and i not in P.dest)
    E = max(E, 1)
    if U < 30 and not p.get("salles"):                  # V10 : l'exploration n'est finie que salles fermées
        return None, E
    r = (P.nn[g].sum() + p["r0"] * p["rw"]) / (P.ne[g].sum() + p["rw"])
    bd = ar.bdist[unk]
    bd = bd[np.isfinite(bd)]
    ret = (float(np.quantile(bd, p["lq"])) / P.v2 + HAND) if len(bd) else 0.0
    explo = U / (r * E)
    if p.get("salles"):
        # V10 (2026-12-09) : U / (r E) supposait l'inconnu à portée ; mesuré sur F02 g0, 1657 cases restantes donnaient
        # ~50 pas alors qu'elles étaient dans des poches lointaines (exploration arrêtée 1250 pas, dernier trouvé 3040).
        # Chaque salle pas finie demande au moins : trajet du drone le plus proche jusqu'à son inconnu + ses cases / r.
        from .salles import salles
        lab = salles(ar)["lab"]
        ids = lab[unk & (lab >= 0)]
        P._reps = []
        if len(ids):
            n = np.bincount(ids)
            for rr in np.flatnonzero(n):
                cs = np.flatnonzero(unk & (lab == rr))
                rep = int(cs[np.argmin(ar.bdist[cs])])  # l'inconnu de la salle le plus près de la base (son entrée)
                P._reps.append(rep)
                trajet = min(dist(ar, P.pos[i], rep) for i in g) / P.v0
                explo = max(explo, trajet + n[rr] / r)
    cu = t + explo + ret
    if p.get("logcu"):
        P.culog.append((t, cu, U, t + explo, len(g)))
    return cu, E


def ordonnancer(P, M, jobs, cu=None, E=1, interdit=(), nreal=None, W=None):
    """M : [(drone ou None = absent, libre à, lieu ou None = base, pénalité, blessé actuel, retour à sa zone ou None,
    messager ou None)] ;
    renvoie la file de chaque machine. cu : fin des inconnus (tb=1). W : position des blessés telle que le groupe la
    croit (défaut : la vraie)."""
    ar, p, v1, v2, t = P.ar, P.p, P.v1, P.v2, P.t
    W = P.W if W is None else W
    bd = {q: float(ar.bdist[W[q]]) for q in jobs}
    pj = {q: bd[q] / v1 + bd[q] / v2 + 2 * HAND for q in jobs}            # aller-retour depuis la base (pas)
    first = {(m, q): (bd[q] if loc is None else dist(ar, loc, W[q])) / v1 + bd[q] / v2 + 2 * HAND
             - (p["keep"] / v1 if q == cur else 0.0) for m, (_, _, loc, _, cur, *_) in enumerate(M) for q in jobs}
    nr = nreal if nreal is not None else len(M)
    interdit = set(interdit)

    lpt = p.get("lpt")

    def seq(m, S):
        """Ordre des courses d'un porteur. Défaut : d'abord celui qui économise le plus de détour, puis les plus courts.
        lpt : le blessé en cours s'il y en a un, puis les plus longs d'abord (seule la première course est exécutée :
        c'est elle qui compte)."""
        if lpt:
            cur = M[m][4]
            return ([cur] if cur in S else []) + sorted((q for q in S if q != cur), key=lambda q: -pj[q])
        f = min(S, key=lambda q: first[m, q] - pj[q])
        return [f] + sorted((q for q in S if q != f), key=pj.get)

    def mach(m, S):                                     # (fin, somme des fins, pénalité)
        if not S:
            return (-np.inf, 0.0, 0.0)
        if m >= nr and interdit.intersection(S):         # un blessé engagé ne repart pas chez un absent
            return (1e9, 1e9 * len(S), 0.0)
        o = seq(m, S)
        c = M[m][1] + first[m, o[0]]
        s = c
        for q in o[1:]:
            c += pj[q]
            s += c
        if cu is not None:                              # explorateur pris : l'exploration est retardée de D / E
            back, ms = M[m][5], M[m][6]
            if ms is not None:                          # absent : le détour du messager
                return (c, s, ms[4] / E)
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


def absents(P, g, pred):
    """Machines « absentes » (tb=1) : un coéquipier hors contact est un porteur libre quand l'information lui parviendra.
      abs=0 (V1)  quand un drone du groupe aurait rejoint la base : distance du groupe à la base / v0 ;
      abs=1 (V2)  au contact naturel prévu (un point de sa trajectoire prédite à portée de la position ou de la cible d'un
                  drone du groupe), ou plus tôt par un messager (rencontre au plus tôt avec sa trajectoire, détour compté
                  s'il explorait) ; sans trajectoire prédite : pas de machine.
    -> [(j, (None, libre à, lieu, 0, None, None, messager ou None))] ; messager = (m, j, case, pas prévu, détour)."""
    ar, t, p = P.ar, P.t, P.p
    out = []
    alive = [j for j in range(P.nd) if j not in g and j not in P.dead and not any(x[0] == j for x in P.nav.values())]
    if not p.get("abs"):
        L = min(float(ar.bdist[P.pos[i]]) for i in g) / P.v0
        return [(j, (None, t + L, None, 0.0, None, None, None)) for j in alive]
    traj = pred[1] if pred is not None else {}
    cands = [m for m in g if P.st[m] in ("EXPLORE", "IDLE", "RELAY")]
    pts = np.array([ar.px[c] for i in g for c in (P.pos[i], P.tgt[i])], float)
    for j in alive:
        T = [x for x in traj.get(j, []) if x[1] >= t]
        if not T:
            continue
        nat = next(((c, tau) for c, tau in T
                    if (np.hypot(*(pts - ar.px[c]).T) <= P.rng).any()), None)
        best = None
        for c, tau in (T if p.get("msg", 1) else ()):    # msg=0 : pas de messager, seulement le contact naturel
            for m in cands:
                arr = t + dist(ar, P.pos[m], c) / P.v1
                if arr <= tau + 20:
                    d = 2 * (arr - t) if P.st[m] == "EXPLORE" else 0.0
                    if best is None or arr + d < best[0]:
                        best = (arr + d, arr, m, c, tau, d)
        sj = P.last[g[0]][j][2]
        porte = sj in ("CARRY", "GOTO_WOUNDED")
        if nat is not None and (best is None or nat[1] <= best[0]):
            c, tau = nat
            out.append((j, (None, max(tau, T[-1][1]) if porte else tau, None if porte else c, 0.0, None, None, None)))
        elif best is not None:
            _, arr, m, c, tau, d = best
            out.append((j, (None, max(arr, T[-1][1]) if porte else arr, None if porte else c, 0.0, None, None,
                            (m, j, c, tau, d))))
    return out


def transport(P, g, pred=None, ok=None, garder=()):
    """ok : blessés que le transport peut prendre (défaut : tous) ; garder : drones qu'il ne touche pas (V10, salles.py)."""
    ar, p, st, t = P.ar, P.p, P.st, P.t
    i0 = g[0]
    away = [P.last[i0][j] for j in range(P.nd) if j not in g]
    claimed = {a[4] for a in away if a[2] in ("GOTO_WOUNDED", "CARRY", "PORTE") and t - a[0] < 1000}
    claimed |= {P.q_of[i] for i in g if st[i] in ("CARRY", "PORTE") or i in garder}
    Wg = P.wpos[i0]                                     # où le groupe croit les blessés
    jobs = [q for q in range(P.nw) if P.stat[i0, q] == 2 and not P.gone[i0, q] and q not in claimed
            and (ok is None or q in ok)]
    if not jobs:
        for i in g:
            if st[i] == "GOTO_WOUNDED" and i not in garder:
                st[i], P.q_of[i] = "IDLE", None
        return
    tb = bool(p.get("tb"))
    cu, E = chemin_critique(P, g) if tb else (None, 1)
    M = []
    for i in g:
        if st[i] == "NAVETTE" or i in garder:
            continue
        if st[i] == "CARRY":
            M.append((i, max(P.busy[i], t) + float(ar.bdist[P.pos[i]]) / P.v2 + HAND, None, 0.0, None, None, None))
        else:
            ex = st[i] == "EXPLORE"
            pen = p["opp"] * float(ar.bdist[P.tgt[i]]) / P.v0 if ex and not tb else 0.0
            back = float(ar.bdist[P.tgt[i]]) / P.v0 if ex else None
            if back is None and cu is not None and p.get("salles") and getattr(P, "_reps", None):
                # V10 : drone libre = explorateur possible ; le prendre retarde l'exploration (retour vers l'inconnu)
                back = min(float(ar.bdist[c]) for c in P._reps) / P.v0
            M.append((i, max(P.busy[i], t), P.pos[i], pen, P.q_of[i] if st[i] == "GOTO_WOUNDED" else None, back, None))
    if not M:
        return
    msg, nreal = {}, len(M)
    if tb:                                              # les absents : porteurs quand l'information leur parviendra
        for j, mach in absents(P, g, pred):
            msg[len(M)] = mach[6]
            M.append(mach)
    interdit = set()
    if p.get("eng"):                                    # engagement : seul le groupe responsable confie, et une fois
        interdit = {q for q in jobs if P.own_id[i0, q] >= 0 and P.own_id[i0, q] not in g}
    order = ordonnancer(P, M, jobs, cu, E, interdit=interdit, nreal=nreal, W=Wg)
    if p.get("eng"):
        for k in range(nreal, len(M)):
            for q in order[k]:
                if P.own_id[i0, q] < 0:
                    P.own_id[g, q], P.own_t[g, q] = i0, t
                    P.stats["blessé confié à un absent"] += 1
    used = {i for (i, *_), S in zip(M, order) if i is not None and S}
    sent = set()
    for k, S in enumerate(order):                       # un blessé confié à un absent : son messager part
        if S and msg.get(k) is not None:
            m, j, c, tau, _ = msg[k]
            if m not in used and m not in sent and st[m] != "CARRY":
                st[m], P.tgt[m], P.q_of[m] = "NAVETTE", c, None
                P.nav[m] = (j, c, tau)
                sent.add(m)
                P.stats["messager : départ"] += 1
    for (i, *_), S in zip(M, order):
        if i is None or st[i] in ("CARRY", "NAVETTE", "PORTE"):
            continue
        if S:
            if st[i] != "GOTO_WOUNDED":
                P.relayeur[i] = st[i] == "EXPLORE"         # relais : un explorateur confiera son blessé en chemin
            st[i], P.tgt[i], P.q_of[i] = "GOTO_WOUNDED", int(Wg[S[0]]), S[0]
            P.dest.pop(i, None)                         # à la base
        elif st[i] == "GOTO_WOUNDED":
            st[i], P.q_of[i] = "IDLE", None
