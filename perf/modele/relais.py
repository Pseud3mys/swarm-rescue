"""Relais topologique (rt=1, V9) : exploration d'abord, les blessés remontent de croisement en croisement.

Demande de l'utilisateur (2026-12-09) : « explorer d'abord ; quand on est au bout d'une branche (un blessé ou plus), on
ramène en relais tous les blessés au croisement le plus proche pas fini d'explorer, puis on continue d'explorer ; dès
qu'une zone fermée est finie, on ramène tous ses blessés à son entrée, et on répète, jusqu'à tout avoir fini ; alors on
les ramène à la base ». Et rester un peu groupés pour ne pas perdre la radio trop souvent (coh, exploration.py).

Topologie : l'arbre des plus courts chemins depuis la base (ar.bpred). La branche d'une case = les cases dont le
chemin depuis la base passe par elle. Une branche est « pas finie » si elle contient au moins umin cases praticables
que le groupe n'a pas vues (sa carte, seen[g[0]]). Le croisement d'un blessé = le premier ancêtre de sa case (en
remontant vers la base, elle comprise) dont la branche n'est pas finie : là où le chemin vers le blessé quitte celui
vers l'inconnu restant. Blessé dans une partie pas finie : il reste. Branche finie jusqu'à la base : il va à la base.
Hypothèses du modèle (pas de l'utilisateur) : l'arbre est calculé sur la VRAIE carte (le modèle planifie déjà ses
chemins sur la vraie carte) ; un relais ne part que si le croisement est à au moins rmin px ; au plus rmax drones en
relais à la fois dans un groupe ; chaque blessé est porté par un drone (un à la fois, comme ailleurs dans le modèle).

Phase finale : quand le groupe n'a plus de frontière (ou moins de 30 cases inconnues), le transport de V8 vers la base.
"""
from __future__ import annotations

import numpy as np

from .exploration import frontieres
from .monde import dist
from .transport import transport


def _niveaux(ar):
    """[(cases, parents)] par profondeur dans l'arbre de la base, de la plus profonde à 1 (gardé sur l'objet ar)."""
    niv = getattr(ar, "_niv_rt", None)
    if niv is None:
        bd, bp = ar.bdist, ar.bpred
        ok = np.flatnonzero(np.isfinite(bd))
        order = ok[np.argsort(bd[ok], kind="stable")]
        depth = np.full(len(bd), -1, np.int32)
        for c in order:                                     # le parent est toujours plus près de la base : déjà fait
            pa = bp[c]
            depth[c] = 0 if pa < 0 else depth[pa] + 1
        niv = []
        for d in range(int(depth.max()), 0, -1):
            idx = np.flatnonzero(depth == d)
            niv.append((idx, bp[idx].astype(np.int64)))
        ar._niv_rt = niv
    return niv


def inconnu_dessous(ar, seen):
    """Pour chaque case : nombre de cases praticables pas vues dans sa branche (elle comprise)."""
    return compte_dessous(ar, (ar.reach & ~seen).astype(np.float64))


def frontieres_dessous(ar, F, R=()):
    """fbr=1 : pour chaque case, nombre de frontières (centres) et de ronds à confirmer dans sa branche."""
    w = np.zeros(len(ar.bdist))
    for c in [f for f, _ in F] + list(R):
        w[c] += 1.0
    return compte_dessous(ar, w)


def compte_dessous(ar, w):
    """Pour chaque case : somme de w sur sa branche (elle comprise)."""
    cnt = np.array(w, np.float64)
    for idx, par in _niveaux(ar):
        w = cnt[idx]
        k = w > 0
        if k.any():
            np.add.at(cnt, par[k], w[k])
    return cnt


def branche(ar, racine):
    """Masque des cases de la branche de `racine` (elle comprise) dans l'arbre de la base."""
    desc = np.zeros(len(ar.bdist), bool)
    desc[racine] = True
    for idx, par in reversed(_niveaux(ar)):                # du moins profond au plus profond
        m = desc[par]
        if m.any():
            desc[idx[m]] = True
    return desc


def message(P, i, c0, T):
    """rmsg=1 : le blessé posé au croisement T porte « la branche d'où il vient est finie » : les cases de cette branche
    que le porteur connaît. Un drone qui le voit les ajoute à sa carte, sans radio (capter)."""
    ar = P.ar
    a = int(c0)
    while a >= 0 and int(ar.bpred[a]) != T:                 # enfant de T sur le chemin du blessé
        a = int(ar.bpred[a])
    if a < 0:
        return None
    return np.flatnonzero(branche(ar, a) & P.seen[i])


def divergence(ar, c, F, tol=16.0):
    """rdiv=1 (2026-12-10) : où la route du blessé vers la base (ar.bpred) quitte la route vers la frontière la plus
    proche de lui (celle où ira sans doute le drone qui sort de la branche). Le porter jusque-là ne coûte rien de plus
    au porteur. None : pas de frontière."""
    from .monde import field
    if not F:
        return None
    f = min((f for f, _ in F), key=lambda f: dist(ar, c, f))
    D = field(ar, f)[0]
    a, last = int(c), int(c)
    while a >= 0:
        if D[c] - D[a] < (ar.bdist[c] - ar.bdist[a]) - tol:   # a n'est plus sur ma route vers la frontière
            break
        last = a
        a = int(ar.bpred[a])
    return last


def croisement(ar, c, pasfini):
    """Premier ancêtre de c (c compris) dont la branche n'est pas finie ; None : branche finie jusqu'à la base."""
    a = int(c)
    while not pasfini[a]:
        pa = int(ar.bpred[a])
        if pa < 0:
            return None
        a = pa
    return a


def relais(P, g, pred=None):
    ar, p, t, st, pos = P.ar, P.p, P.t, P.st, P.pos
    i0 = g[0]
    seen = P.seen[i0]
    U = int((ar.reach & ~seen).sum())
    F = frontieres(ar, seen, int(p.get("fmin", 0)))
    finir = bool(p.get("finir"))
    # ronds vus au lidar, pas encore confirmés (même liste que exploration.taches)
    R = [P.W[q] for q in range(P.nw) if P.stat[i0, q] == 1 and not P.gone[i0, q] and q not in P.taken]
    if finir:
        # finir=1 (demande de l'utilisateur, 2026-12-09 : « ils doivent finir les pièces avant d'en sortir ») : fini =
        # plus aucune frontière ET plus aucun rond à confirmer. Le seuil U < 30 laissait un coin de 15 cases avec un
        # blessé dedans (F02 g0, blessé 13) ; sans les ronds, l'explorateur qui allait confirmer un blessé vu au lidar
        # était pris pour le transport à 169 px de lui (F02 g2 radio inf, blessé 5 : trouvé 3595 au lieu de 1420).
        # Garde-fou (hypothèse) : U < 30 et mêmes ronds depuis 300 pas = poche que personne ne peut voir.
        u0, t0 = P.ustable.get(i0, (None, t))
        if u0 != (U, len(R)):
            P.ustable[i0] = ((U, len(R)), t)
            t0 = t
        fin = (not F and not R) or (U < 30 and t - t0 > 300)
    else:
        fin = U < 30 or not F
    if fin:                                               # tout est exploré (pour ce groupe) : à la base
        for i in g:
            if st[i] == "PORTE":
                st[i] = "CARRY"
            P.dest.pop(i, None)
            P.msgcells.pop(i, None)
        P.stats["relais topo : décisions en phase finale"] += 1
        transport(P, g, pred)
        return
    P.stats["relais topo : décisions en exploration"] += 1
    if p.get("fbr"):
        # fbr=1 (2026-12-10, grande carte : le porteur sortait de la salle du haut en laissant une ombre de 10 cases
        # de frontière, et tout l'essaim y revenait plus tard) : une branche est pas finie tant qu'elle contient une
        # frontière ou un rond à confirmer, quelle que soit la taille de l'inconnu derrière (umin ne sert plus)
        pasfini = frontieres_dessous(ar, F, R) > 0
    else:
        cnt = inconnu_dessous(ar, seen)
        pasfini = cnt >= p.get("umin", 20)
    away = [P.last[i0][j] for j in range(P.nd) if j not in g]
    claimed = {a[4] for a in away if a[2] in ("GOTO_WOUNDED", "CARRY", "PORTE") and t - a[0] < 1000}
    occupe = {P.q_of[i] for i in g if st[i] in ("GOTO_WOUNDED", "CARRY", "PORTE")}
    jobs = []
    for q in range(P.nw):
        if P.stat[i0, q] != 2 or P.gone[i0, q] or q in claimed or q in occupe:
            continue
        c = int(P.wpos[i0, q])
        T = croisement(ar, c, pasfini)
        # sa branche est finie jusqu'à la base ; ou le croisement est à la porte de la base (2026-12-10, MapGrande01 :
        # tous les blessés posés à 40 px de la base, chaque drone qui en sortait faisait demi-tour pour les rentrer)
        if T is None or ar.bdist[T] < p.get("rmin", 100.0):
            jobs.append((q, c, None))
            continue
        T0 = T
        if p.get("rdiv"):                                   # plus loin vers la base si c'est sur la route du porteur
            d = divergence(ar, c, F)
            if d is not None and ar.bdist[d] < ar.bdist[T]:
                T = d
                P.stats["relais topo : dépose avancée (routes qui se séparent)"] += 1
        if T != c and dist(ar, c, T) >= p.get("rmin", 100.0):
            jobs.append((q, c, T if T == T0 else (T, T0)))
    en_cours = sum(1 for i in g if st[i] in ("GOTO_WOUNDED", "PORTE"))
    place = int(p.get("rmax", 99)) - en_cours
    cand = [i for i in g if st[i] in ("EXPLORE", "IDLE", "RELAY") and P.busy[i] <= t]
    fr = [f for f, _ in F] + R
    rf = float(p.get("rfin", 300.0))
    if finir and rf >= 0:                                   # un explorateur dans une pièce pas finie la finit d'abord
        cand = [i for i in cand if st[i] != "EXPLORE" or all(dist(ar, pos[i], f) > rf for f in fr)]
    # rfin < 0 (2026-12-10) : pas de seuil. Un explorateur ne prend un blessé que si aucune frontière n'est plus près
    # de lui que ce que le relais lui coûte (aller au blessé, le porter à la dépose ou à la base). Avec le seuil de
    # 300 px, les départs avec blessé se faisaient juste au-delà (302 à 350 px, grande carte).
    proche = {i: (min((dist(ar, pos[i], f) for f in fr), default=np.inf) if finir and rf < 0 and st[i] == "EXPLORE" else np.inf)
              for i in cand}

    def cout_relais(i, c, T):
        if isinstance(T, tuple):
            T = T[0]
        return dist(ar, pos[i], c) + (float(ar.bdist[c]) if T is None else dist(ar, c, T))
    rprox = float(p.get("rprox", 0.0))
    while jobs and cand and place > 0:                      # le plus proche d'abord (glouton)
        libres = [(dist(ar, pos[i], c), k, i) for k, (_, c, T) in enumerate(jobs) for i in cand
                  if proche[i] >= cout_relais(i, c, T)]
        if not libres:
            break
        d, k, i = min(libres)
        if rprox > 0 and d > rprox:                         # V9m : seul un drone sur place (qui quitte la zone) le bouge
            break
        q, c, T = jobs.pop(k)
        cand.remove(i)
        place -= 1
        st[i], P.tgt[i], P.q_of[i] = "GOTO_WOUNDED", c, q
        if T is None:
            P.dest.pop(i, None)
            P.stats["relais topo : vers la base"] += 1
        else:
            P.msgcells.pop(i, None)
            if isinstance(T, tuple):                      # rdiv : dépose avancée ; le message garde la branche finie
                T, T0 = T                                   # (celle sous le croisement d'origine), pas plus
                if p.get("rmsg"):
                    m = message(P, i, c, T0)
                    if m is not None:
                        P.msgcells[i] = m
            P.dest[i] = T
            P.stats["relais topo : vers un croisement"] += 1


def libres_a_la_base(P, g, rest):
    """rlib=1 (V9b) : les drones restés sans frontière (après l'exploration) ramènent à la base les blessés connus qui
    attendent (déjà au croisement, ou branche pas finie), le plus proche d'abord, au lieu d'attendre la fin de
    l'exploration. Renvoie les drones encore libres."""
    ar, t, st, pos, i0 = P.ar, P.t, P.st, P.pos, g[0]
    away = [P.last[i0][j] for j in range(P.nd) if j not in g]
    claimed = {a[4] for a in away if a[2] in ("GOTO_WOUNDED", "CARRY", "PORTE") and t - a[0] < 1000}
    occupe = {P.q_of[i] for i in g if st[i] in ("GOTO_WOUNDED", "CARRY", "PORTE")}
    jobs = [(q, int(P.wpos[i0, q])) for q in range(P.nw)
            if P.stat[i0, q] == 2 and not P.gone[i0, q] and q not in claimed and q not in occupe]
    rest = [i for i in rest if P.busy[i] <= t]
    out = list(rest)
    while jobs and out:
        d, k, i = min((dist(ar, pos[i], c), k, i) for k, (_, c) in enumerate(jobs) for i in out)
        q, c = jobs.pop(k)
        out.remove(i)
        st[i], P.tgt[i], P.q_of[i] = "GOTO_WOUNDED", c, q
        P.dest.pop(i, None)
        P.stats["relais topo : libre vers la base"] += 1
    return out
