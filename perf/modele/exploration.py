"""2. Exploration (frontières, affectation hongroise en profondeur) et 3. postes."""
from __future__ import annotations

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

from reference import LIDAR as R_LIDAR

from .monde import dist, field

K3 = np.ones((3, 3), np.uint8)


def frontieres(ar, s, fmin=0):
    """Frontières de la carte s : (case centrale, nombre de cases) par groupe de cases connues au bord de l'inconnu.
    Les groupes de 1 ou 2 cases ne comptent que s'il n'y a rien de plus grand, sauf (fmin > 0) s'ils ouvrent sur au moins
    fmin cases d'inconnu d'un seul tenant (calcul d'ombre de poches) : l'entrée d'une pièce vue en biais fait une frontière
    d'une case (F01 : pièce du haut et ses 2 blessés, 95 cases, ignorée de 900 à 2500). Comme l'agent réel depuis le 01/12."""
    a, u = (s & ar.reach).reshape(ar.nx, ar.ny), (ar.reach & ~s).reshape(ar.nx, ar.ny)
    if not u.any():
        return []
    f = (a & (cv2.dilate(u.astype(np.uint8), K3) > 0)).astype(np.uint8)
    n, lab = cv2.connectedComponents(f)
    if n <= 1:
        return []
    lab = lab.ravel()
    idx = np.flatnonzero(lab)                           # cases de frontière, dans l'ordre
    L = lab[idx]
    cnt = np.bincount(L, minlength=n)
    ij = ar.ij[idx].astype(np.float64)
    cen = np.stack([np.bincount(L, ij[:, 0], n), np.bincount(L, ij[:, 1], n)], 1) / np.maximum(cnt, 1)[:, None]
    d = ((ij - cen[L]) ** 2).sum(1)
    o = np.lexsort((d, L))                              # par groupe, la case la plus proche du centre (la 1re à égalité)
    _, k = np.unique(L[o], return_index=True)
    big, small = [], []
    for c, lb in zip(idx[o[k]], L[o[k]]):
        (big if cnt[lb] >= 3 else small).append((int(c), int(cnt[lb])))
    if fmin and big and small:                          # petite frontière qui ouvre sur un vrai morceau d'inconnu : gardée
        S = s.reshape(ar.nx, ar.ny)
        mur = ~ar.reach.reshape(ar.nx, ar.ny) & (cv2.dilate(S.astype(np.uint8), K3) > 0)
        m, labU = cv2.connectedComponents((~S & ~mur).astype(np.uint8), connectivity=4)
        cu = np.bincount(labU.ravel(), minlength=m)
        cu[0] = 0
        lab2 = lab.reshape(ar.nx, ar.ny)
        for c, nc in small:
            a_, b_ = ar.ij[c]
            g = lab2 == lab2[a_, b_]
            ids = np.unique(labU[cv2.dilate(g.astype(np.uint8), K3) > 0])
            if cu[ids[ids > 0]].sum() >= fmin:
                big.append((c, nc))
    return big or small


def taches(P, g, vu=None):
    """Tâches d'exploration du groupe : frontières (fusionnées à moins de sp px) et ronds à confirmer : [(case, bonus)].
    vu (pred=2) : les frontières sont prises au bord de ma carte + ce que les absents auront vu (prediction.py)."""
    ar, p, t, i0 = P.ar, P.p, P.t, g[0]
    away = [P.last[i0][j] for j in range(P.nd) if j not in g]
    carte = P.seen[i0] if vu is None else P.seen[i0] | (vu < np.inf)
    F = []
    for c, n in sorted(frontieres(ar, carte, int(p.get("fmin", 0))), key=lambda x: -x[1]):
        if p["lost"] and any(a[2] == "EXPLORE" and t - a[0] < p["hold"] and dist(ar, c, a[3]) < p["lost"] for a in away):
            continue                                        # un drone perdu de vue l'explore sans doute
        if all(dist(ar, c, k) >= p["sp"] for k, _ in F):
            F.append((c, -p["gs"] * min(n, 30)))
    F += [(P.W[q], -p["conf"]) for q in range(P.nw) if P.stat[i0, q] == 1 and not P.gone[i0, q] and q not in P.taken]
    return F


def poches(P, g, F):
    """Taille (cases) de l'inconnu d'un seul tenant derrière chaque tâche, par calcul d'ombre sur la carte du groupe :
    murs connus = cases non praticables au bord des cases vues (ce que voit le lidar) ; le reste non vu est l'inconnu,
    découpé en morceaux (4-connexité). Une petite poche fermée est un coin de pièce à finir avant de partir ; si elle
    s'ouvre sur autre chose, son morceau grandit et la règle s'éteint d'elle-même. Rond à confirmer : 0."""
    ar, s = P.ar, P.seen[g[0]]
    S = s.reshape(ar.nx, ar.ny)
    R = ar.reach.reshape(ar.nx, ar.ny)
    mur = ~R & (cv2.dilate(S.astype(np.uint8), K3) > 0)
    U = (~S & ~mur).astype(np.uint8)
    n, lab = cv2.connectedComponents(U, connectivity=4)
    cnt = np.bincount(lab.ravel(), minlength=n)
    cnt[0] = 0
    out = []
    for c, _ in F:
        if c in P.wcell:
            out.append(0)
            continue
        a, b = ar.ij[c]
        w = lab[max(a - 2, 0):a + 3, max(b - 2, 0):b + 3]
        out.append(int(cnt[np.unique(w[w > 0])].sum()))
    return out


def branches(P, g):
    """Prise de branche (essai) : (racine, dernière cible) des explorateurs hors contact récents."""
    ar, p, i0 = P.ar, P.p, g[0]
    out = []
    if p.get("own"):
        for j in range(P.nd):
            a = P.last[i0][j]
            if j not in g and a[2] == "EXPLORE" and P.t - a[0] < p["ohold"]:
                c = root = a[3]
                while ar.bpred[root] >= 0 and ar.bdist[c] - ar.bdist[root] < p["oback"]:
                    root = int(ar.bpred[root])
                out.append((root, c))
    return out


def deja_vu(P, g, F, vu):
    """Pour chaque tâche : pas où un coéquipier hors contact en aura vu la part pq des cases inconnues (inf : personne)."""
    ar, i0 = P.ar, g[0]
    unk = (P.ar.reach & ~P.seen[i0]).reshape(ar.nx, ar.ny)
    V = vu.reshape(ar.nx, ar.ny)
    out = []
    for c, _ in F:
        a, b = ar.ij[c]
        sl = (slice(max(a - 3, 0), a + 4), slice(max(b - 3, 0), b + 4))
        x = V[sl][unk[sl]]
        out.append(float(np.quantile(x, P.p["pq"])) if len(x) else np.inf)
    return out


def gains(P, g, F, vu):
    """info=1 : valeur d'une frontière en pas = cases inconnues praticables à portée de lidar (disque de 300 px autour) que
    personne d'autre n'aura vues avant mon arrivée, divisées par r (cases découvertes par pas d'exploration, mesuré
    pendant la partie). -> par tâche : (pas où chaque case sera vue par un absent, triés ; 1 / r), ou None (rond à
    confirmer : son bonus reste)."""
    ar, p, i0 = P.ar, P.p, g[0]
    h = int(R_LIDAR // 8)                               # rayon du lidar en cases (8 px)
    if not hasattr(ar, "_disc"):
        o = np.arange(-h, h + 1)
        ar._disc = (o[:, None] ** 2 + o[None, :] ** 2) <= h * h
    U = np.pad((ar.reach & ~P.seen[i0]).reshape(ar.nx, ar.ny), h)
    V = np.pad((vu if vu is not None else np.full(P.N, np.inf)).reshape(ar.nx, ar.ny), h, constant_values=np.inf)
    r = (P.nn[g].sum() + p["r0"] * p["rw"]) / (P.ne[g].sum() + p["rw"])
    out = []
    for c, x in F:
        if c in P.wcell and x == -p["conf"]:
            out.append(None)
            continue
        a, b = ar.ij[c]
        w = U[a:a + 2 * h + 1, b:b + 2 * h + 1] & ar._disc
        out.append((np.sort(V[a:a + 2 * h + 1, b:b + 2 * h + 1][w]), 1.0 / r))
    return out


def explorer(P, g, vu=None):
    """Affectation hongroise drones libres x tâches ; renvoie (drones sans tâche, tâches)."""
    ar, p, st, pos, tgt = P.ar, P.p, P.st, P.pos, P.tgt
    cand = [i for i in g if st[i] not in ("GOTO_WOUNDED", "CARRY", "NAVETTE", "PORTE")]
    if not cand:
        return [], []
    redirige = vu is not None and P.p.get("pred") == 2
    F = taches(P, g, vu if redirige else None)
    if p.get("cdon") and F:
        # cdon=1 (2026-12-10, grande carte : 3 à 7 drones partis l'un après l'autre de la base vers la même frontière,
        # chacun hors de portée du précédent) : une cible d'exploration déjà donnée à un drone absent (sa dernière
        # mission connue, P.last) n'est pas reprise. SIMPLIFICATION À NE PAS OUBLIER : rien ne dit que l'absent y est
        # encore, ni qu'il y arrivera avant moi (il a pu changer de cible, porter un blessé, être bien plus loin) ; la
        # frontière reste bloquée tant qu'on n'a pas de nouvelles. Moins optimal que juger qui y sera le premier
        # (own / pred, non activés ici).
        i0 = g[0]
        # La mission d'un absent ne vaut que ohold pas après la dernière nouvelle (comme `branches`) : sans cette
        # limite, un absent qui a changé de mission sans qu'on le sache bloquait sa frontière jusqu'à la fin (grande
        # carte : exploration arrêtée de 3000 à 4000 pas, dernier blessé trouvé à 4995 contre 3400).
        donnees = [P.last[i0][j][3] for j in range(P.nd) if j not in g and j not in P.dead and P.last[i0][j][2] == "EXPLORE"
                   and P.t - P.last[i0][j][0] < p.get("ohold", 600.0)]
        if donnees:
            D = np.array([ar.px[c] for c in donnees], float)
            garde = []
            for x in F:
                if np.hypot(*(D - ar.px[x[0]]).T).min() < 60.0:
                    P.stats["exploration : cible déjà donnée à un absent"] += 1
                else:
                    garde.append(x)
            F = garde
    claims = branches(P, g)

    def owner_d(c):
        """Distance de l'explorateur qui tient la branche de c à c (inf : branche libre)."""
        b = float(ar.bdist[c])
        return min((dist(ar, k, c) for r, k in claims
                    if b >= ar.bdist[r] and dist(ar, r, c) <= b - float(ar.bdist[r]) + 40.0), default=np.inf)
    od = [owner_d(c) for c, _ in F]
    dv = deja_vu(P, g, F, vu) if vu is not None and P.p.get("pred") == 1 else [np.inf] * len(F)
    gain = gains(P, g, F, vu) if p.get("info") else None
    pk = poches(P, g, F) if p.get("poche") else [0] * len(F)
    if p.get("poche"):
        P.stats["poches vues (décisions)"] += sum(1 for x in pk if 0 < x <= p["pmax"])
    if not F:
        for i in cand:
            if st[i] == "EXPLORE":
                st[i] = "IDLE"
        return cand, F

    def back(i, c, d):
        return max(0.0, 0.5 * (float(ar.bdist[pos[i]]) - float(ar.bdist[c]) + d))
    # rester groupés (coh, px par px) : une frontière à plus de 0,8 x la portée radio de tout AUTRE drone du groupe coûte
    # coh x l'excès (positions actuelles des coéquipiers : approximation, ils bougent aussi)
    coh = float(p.get("coh", 0.0))
    eloigne = None
    if coh > 0 and len(g) > 1 and P.rng < 1e5:
        G = np.array([ar.px[pos[j]] for j in g], float)
        FP = np.array([ar.px[c] for c, _ in F], float)
        D = np.hypot(G[:, None, 0] - FP[None, :, 0], G[:, None, 1] - FP[None, :, 1])     # coéquipier x frontière
        gi = {j: k for k, j in enumerate(g)}

        def eloigne(i, b):
            col = np.delete(D[:, b], gi[i])
            return coh * max(0.0, float(col.min()) - 0.8 * P.rng)
    # fbr=1 (2026-12-10, demande de l'utilisateur : « finir les bouts de frontière au fond d'une salle ou d'une zone
    # avant d'en sortir ») : la branche d'un drone = la plus petite branche de l'arbre de la base qui contient sa
    # position et au moins une frontière. Choisir une frontière hors de cette branche coûte le retour qu'il faudra
    # faire plus tard pour les frontières laissées : 2 x (profondeur de la plus loin - profondeur de la racine), en px.
    # Exploration en profondeur d'abord, branche par branche ; pas de seuil de taille.
    quitte = {}
    if p.get("fbr") == 2 and F:
        # fbr=2 : la branche du drone = sa salle (découpage topologique de l'agent, salles.py), pas l'arbre de la
        # base. fbr=1 enfermait chaque drone dans un rayon depuis la base en zone ouverte (grande carte : 32 % vu à
        # 1000 pas contre 53 %). Coût de sortie : 2 x (profondeur de la frontière la plus loin de la salle - profondeur
        # de l'entrée de la salle), en px.
        from .salles import salles
        lab = salles(ar)["lab"]
        mb = getattr(ar, "_mb_salle", None)
        if mb is None:
            ok = np.flatnonzero(lab >= 0)
            mb = np.full(int(lab.max()) + 1, np.inf)
            np.minimum.at(mb, lab[ok], ar.bdist[ok])
            ar._mb_salle = mb
        lf = [int(lab[c]) for c, _ in F]
        for i in cand:
            s = int(lab[pos[i]])
            if s < 0:
                continue
            dedans = {b for b in range(len(F)) if lf[b] == s}
            if dedans and len(dedans) < len(F):
                L = 2.0 * (max(float(ar.bdist[F[b][0]]) for b in dedans) - float(mb[s]))
                quitte[i] = (dedans, L)
        lab = None
    elif p.get("fbr"):
        from .relais import croisement, frontieres_dessous
        dessous = frontieres_dessous(ar, F) > 0
        anc = []
        for c, _ in F:
            s, a = set(), int(c)
            while a >= 0:
                s.add(a)
                a = int(ar.bpred[a])
            anc.append(s)
        for i in cand:
            r = croisement(ar, pos[i], dessous)
            if r is None:
                continue
            dedans = {b for b in range(len(F)) if r in anc[b]}
            if dedans and len(dedans) < len(F):
                L = 2.0 * (max(float(ar.bdist[F[b][0]]) for b in dedans) - float(ar.bdist[r]))
                quitte[i] = (dedans, L)
    fpb = float(p.get("fpb", 0.0))
    lab = None
    if fpb > 0 and p.get("salles"):
        from .salles import salles
        lab = salles(ar)["lab"]
    C = np.full((len(cand), len(F) + len(cand)), np.inf)
    for a, i in enumerate(cand):
        for b, (c, x) in enumerate(F):
            d = dist(ar, pos[i], c)
            if d > od[b] - p["omarg"]:                  # branche d'un autre, et je n'en suis pas nettement plus près
                continue
            if dv[b] <= P.t + d / P.v0:                 # un coéquipier hors contact l'aura vue avant mon arrivée
                P.stats["frontière laissée (prévue vue)"] += 1
                if len(P.laissees) < 3000:
                    ar_, (u, v) = ar, ar.ij[c]
                    unk = (ar_.reach & ~P.seen[g[0]]).reshape(ar_.nx, ar_.ny)
                    sl = (slice(max(u - 3, 0), u + 4), slice(max(v - 3, 0), v + 4))
                    idx = np.arange(ar_.nx * ar_.ny).reshape(ar_.nx, ar_.ny)[sl][unk[sl]]
                    P.laissees.append((idx, P.t + d / P.v0))
                continue
            garde = p["keep"] if st[i] == "EXPLORE" and dist(ar, tgt[i], c) < 60 else 0.0
            if gain is not None:                        # en pas : trajet - temps d'exploration épargné (+ bonus en pas)
                G = gain[b]
                v = x if G is None else -G[1] * (len(G[0]) - np.searchsorted(G[0], P.t + d / P.v0, "right"))
                C[a, b] = (d + p["dfs"] * back(i, c, d) - garde) / P.v0 + (v / P.v0 if G is None else v)
            else:
                C[a, b] = d + p["dfs"] * back(i, c, d) + x - garde - p.get("loin", 0.0) * float(ar.bdist[c])
                if 0 < pk[b] <= p.get("pmax", 0) and d <= p["prange"]:   # finir la pièce : petite poche à côté
                    C[a, b] -= p["pb"]
                if eloigne is not None:
                    C[a, b] += eloigne(i, b)
                if lab is not None and lab[c] >= 0 and lab[c] == lab[pos[i]]:   # V10 : finir sa salle avant d'en sortir
                    C[a, b] -= fpb
                if i in quitte and b not in quitte[i][0]:      # fbr : je sors de ma branche pas finie
                    C[a, b] += quitte[i][1]
        C[a, len(F) + a] = p["xc"]                      # ne pas explorer
    C[~np.isfinite(C)] = 1e12
    rows, cols = linear_sum_assignment(C)
    rest = []
    for a, b in zip(rows, cols):
        i = cand[a]
        if b < len(F):
            st[i], tgt[i], P.q_of[i] = "EXPLORE", F[b][0], None
        else:
            rest.append(i)
    return rest, F


def postes(P, g, free):
    """Places des drones libres : sur les chemins explorateurs -> base, le plus utile d'abord (raccourcit les futurs
    va-chercher et prolonge la radio)."""
    ar, p, t, k = P.ar, P.p, P.t, P.last[g[0]]
    Ex = [k[j][3] for j in range(P.nd) if k[j][2] == "EXPLORE" and t - k[j][0] < 600]
    cand = []
    for e in Ex:
        c, nxt = e, 80.0
        while ar.bpred[c] >= 0:
            c = int(ar.bpred[c])
            if ar.bdist[e] - ar.bdist[c] >= nxt:
                cand.append(c)
                nxt += 100.0
    cur, out, link = [float(ar.bdist[e]) for e in Ex], [], [P.starts[0]]
    while cand and len(out) < len(free):
        best = None
        for c in cand:
            G = sum(max(0.0, x - dist(ar, c, e)) for x, e in zip(cur, Ex))
            dl = min(np.hypot(*(ar.px[c] - ar.px[a])) for a in link)
            if p["link"] and 100 < dl <= 230:
                G += p["link"]
            if best is None or G > best[0]:
                best = (G, c)
        if best[0] < p["pmin"]:
            break
        c = best[1]
        out.append(c)
        link.append(c)
        cand.remove(c)
        cur = [min(x, dist(ar, c, e)) for x, e in zip(cur, Ex)]
    return out


def suiveurs(P, g, free):
    """V3 : un drone libre se place derrière un explorateur, en retrait de recul px sur son chemin vers la base (à portée
    radio de lui quand il atteint sa cible) ; d'abord derrière celui qui a le plus d'inconnu devant lui (cases inconnues
    de la branche au-delà de sa cible, dans l'arbre des plus courts chemins depuis la base), pas derrière celui qui
    finit une impasse. Quand l'explorateur trouve un blessé, le suiveur est le porteur le plus proche : l'exploration
    continue. -> [(drone, case)] ; un suiveur par explorateur, branches de moins de smin cases ignorées."""
    ar, p, t, i0 = P.ar, P.p, P.t, g[0]
    unk = ar.reach & ~P.seen[i0]
    ex = {}
    for j in range(P.nd):
        a = P.last[i0][j]
        if j in P.dead or a[2] != "EXPLORE" or (j not in g and t - a[0] > 600):
            continue
        c = P.tgt[j] if j in g else a[3]
        if c in ex.values():
            continue
        ex[j] = c
    rank = []
    for j, c in ex.items():
        d = field(ar, c)[0]
        n = int((unk & np.isfinite(d) & (ar.bdist[c] + d <= ar.bdist + 24.0)).sum())
        if n >= p["smin"]:
            rank.append((n, j, c))
    out, free = [], list(free)
    for n, j, c in sorted(rank, reverse=True):
        if not free:
            break
        x = c
        while ar.bpred[x] >= 0 and ar.bdist[c] - ar.bdist[x] < p["recul"]:
            x = int(ar.bpred[x])
        i = min(free, key=lambda i: dist(ar, P.pos[i], x))
        free.remove(i)
        out.append((i, x))
    return out
