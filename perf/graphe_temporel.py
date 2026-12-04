"""Graphe TEMPOREL des communications d'une partie, et son audit. Boîte noire : ne lit que le journal (positions toutes les
10 pas, blessés connus, état radio). Marche avec les journaux du vrai simulateur (perf/record_debug.py) et du modèle
(perf/modele_ref.py log).

    python perf/graphe_temporel.py LOG.json [--radio 250] [--top 12] [--postes 6] [--duree 300] [--out dossier]
    python perf/graphe_temporel.py A.json B.json ...      # comparaison côte à côte (tableau + image à colonnes)
    python perf/graphe_temporel.py --f02 [--ouvrir]       # modèle de référence (radio 250) contre le dernier vrai F02

Construction
  noeuds      les drones ; position (x, y) à chaque instant du journal ; absent une fois mort
  arêtes      deux drones à moins de --radio px, radio active pour les deux (zones sans radio du vrai simulateur) ;
              chaque contact est un intervalle [début, fin] avec les positions des deux drones au début et à la fin
  groupes     composantes connexes à chaque instant : un groupe met tout en commun (relais de proche en proche)
  information propagation au plus tôt sur le graphe temporel (qui sait quoi, quand) :
                blessés  « connu » à l'apparition dans la liste des blessés connus ; trouveur = drone le plus proche ;
                         porteur = drone le plus proche quand il disparaît de la liste (pris)
                états    toutes les --etat pas, l'état de chaque drone (sa position, sa carte) : âge de l'information

Audit (texte, et un .json avec tout le graphe ; un .png de la chronologie si matplotlib est là)
  réseau       contacts, groupes, drones isolés (part du temps, plus longue durée), par tranche de temps
  âge de l'info  âge moyen de ce qu'un drone sait d'un autre (par la radio seulement)
  blessés      latence trouveur -> porteur et trouveur -> tous ; les plus longues d'abord
  détours      les plus petits détours qui auraient le plus aidé : à un instant, deux groupes séparés de « écart » px ;
               un drone qui fait l'écart (aller-retour : 2 x écart / v) les relie ; gain = temps que l'information
               aurait gagné (blessés : vers leur porteur, puis vers tous ; états : vers tous). Classé par gain.
  postes       un relais immobile posé --duree pas à un endroit où un drone est passé : rejeu complet de la propagation
               avec ce noeud en plus ; meilleurs endroits et moments, gain mesuré comme pour les détours.
Limites : la radio est la seule voie (un drone qui voit lui-même un blessé n'est pas compté) ; les distances de
détour sont à vol d'oiseau (pas de murs dans le journal) ; un poste en zone sans radio n'est pas reconnu.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import sys

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from compare_runs import track  # noqa: E402

V = 3.0                                                     # vitesse pour le coût d'un détour (px/pas)
W_ALL, W_ETAT = 0.1, 0.01                                   # poids : blessé vers tous, états vers tous (porteur : 1)


# ---------------------------------------------------------------------------------------------- lecture
def lire(path, radio=None):
    d = json.load(open(path))
    s = d.get("summary", {})
    tr = d.get("trace", [])
    T = np.array(sorted({int(r[0]) for r in tr}))
    nd = 1 + max(int(r[1]) for r in tr)
    ix = {t: k for k, t in enumerate(T)}
    X = np.full((len(T), nd, 2), np.nan)
    kind = np.full((len(T), nd), "", object)
    for r in tr:
        k, i = ix[int(r[0])], int(r[1])
        X[k, i] = (r[2], r[3])
        kind[k, i] = r[5]
    comm = np.ones((len(T), nd), bool)                      # vrai simulateur : état radio aux changements (zones)
    ev = sorted((int(e[0]), int(e[1]), bool(e[4].get("comm", True))) for e in d.get("zone_events", [])
                if isinstance(e[4], dict))
    if ev:
        cur = {}
        k = 0
        for kt, t in enumerate(T):
            while k < len(ev) and ev[k][0] <= t:
                cur[ev[k][1]] = ev[k][2]
                k += 1
            for i, c in cur.items():
                if i < nd:
                    comm[kt, i] = c
    if radio is None:
        cr = s.get("comm_range")
        radio = 250.0 if cr is None or float(cr) < 0 else (1e9 if float(cr) == 0 else float(cr))
    W = [(int(t), [tuple(p) for p in L]) for t, L in d.get("wounded", [])]
    return dict(T=T, X=X, kind=kind, comm=comm, radio=radio, W=W, nd=nd, src=str(s.get("source", os.path.basename(path))))


# ---------------------------------------------------------------------------------------------- graphe
def adjacence(X, comm, radio):
    """A[k] : liens à l'instant k (n x n) ; vivant[k, i]."""
    alive = ~np.isnan(X[..., 0])
    D = np.hypot(X[:, :, None, 0] - X[:, None, :, 0], X[:, :, None, 1] - X[:, None, :, 1])
    ok = alive & comm
    A = (D <= radio) & ok[:, :, None] & ok[:, None, :]
    n = X.shape[1]
    A[:, np.arange(n), np.arange(n)] = False
    return A, alive, D


def groupes(A, alive):
    """Étiquette de groupe de chaque noeud à chaque instant (-1 : absent)."""
    lab = np.full(alive.shape, -1)
    for k in range(len(A)):
        _, l = connected_components(csr_matrix(A[k]), directed=False)
        lab[k] = np.where(alive[k], l, -1)
    return lab


def contacts(A, X, T, pas):
    out = []
    n = A.shape[1]
    for i in range(n):
        for j in range(i + 1, n):
            a = A[:, i, j]
            k = 0
            while k < len(a):
                if a[k]:
                    k0 = k
                    while k < len(a) and a[k]:
                        k += 1
                    k1 = k - 1
                    dd = np.hypot(*(X[k0:k1 + 1, i] - X[k0:k1 + 1, j]).T)
                    out.append(dict(i=i, j=j, t0=int(T[k0]), t1=int(T[k1] + pas), pi0=X[k0, i].tolist(),
                                    pj0=X[k0, j].tolist(), pi1=X[k1, i].tolist(), pj1=X[k1, j].tolist(),
                                    dmin=round(float(dd.min()))))
                else:
                    k += 1
    return out


def propager(lab, T, it_t, it_src):
    """learn[item, noeud] : premier instant où le noeud sait l'item (inf : jamais)."""
    nI, nN = len(it_t), lab.shape[1]
    learn = np.full((nI, nN), np.inf)
    know = np.zeros((nI, nN), bool)
    order = np.argsort(it_t, kind="stable")
    q = 0
    for k, t in enumerate(T):
        while q < nI and it_t[order[q]] <= t:
            it = order[q]
            know[it, it_src[it]] = True
            learn[it, it_src[it]] = it_t[it]
            q += 1
        L = lab[k]
        for l in np.unique(L[L >= 0]):
            cols = np.flatnonzero(L == l)
            if len(cols) < 2:
                continue
            sub = know[:, cols]
            anyk = sub.any(1)
            new = anyk[:, None] & ~sub
            if new.any():
                ls = learn[:, cols]
                ls[new] = t
                learn[:, cols] = ls
                know[:, cols] = sub | anyk[:, None]
    return learn


# ---------------------------------------------------------------------------------------------- items
def blesses(G):
    """[(connu, trouveur, pris ou None, porteur ou None, position)] à partir de la liste des blessés connus."""
    T, X = G["T"], G["X"]
    ix = {t: k for k, t in enumerate(T)}
    out = []
    W = []
    for t, L in G["W"]:                                     # vrai simulateur : un même blessé parfois en double
        M_ = []
        for p in L:
            if all(math.dist(p, q) >= 80 for q in M_):
                M_.append(p)
        W.append((t, M_))
    for t0, t1, p in track(W, tol=80.0):
        k0 = ix.get(t0, int(np.searchsorted(T, t0)))
        k0 = min(k0, len(T) - 1)
        d0 = np.hypot(*(X[k0] - np.array(p)).T)
        f = int(np.nanargmin(d0)) if np.isfinite(d0).any() else None
        c = None
        if t1 is not None:
            k1 = min(ix.get(t1, int(np.searchsorted(T, t1))), len(T) - 1)
            d1 = np.hypot(*(X[max(k1 - 1, 0)] - np.array(p)).T)
            c = int(np.nanargmin(d1)) if np.isfinite(d1).any() else None
        out.append(dict(t0=int(t0), finder=f, dfind=round(float(np.nanmin(d0))) if f is not None else None,
                        t1=None if t1 is None else int(t1), carrier=c, pos=[round(x) for x in p]))
    return out


def etats(G, every):
    it_t, it_src = [], []
    for k, t in enumerate(G["T"]):
        if t % every == 0:
            for i in range(G["nd"]):
                if not np.isnan(G["X"][k, i, 0]):
                    it_t.append(int(t))
                    it_src.append(i)
    return np.array(it_t, float), np.array(it_src, int)


def age_info(learn_s, it_t, it_src, T, alive):
    """Âge moyen (par instant) de ce qu'un drone vivant sait d'un autre, par la radio."""
    n = alive.shape[1]
    age = np.zeros(len(T))
    cnt = np.zeros(len(T))
    for i in range(n):
        m = it_src == i
        if not m.any():
            continue
        t0 = it_t[m]
        for j in range(n):
            if j == i:
                continue
            lj = learn_s[m, j]
            idx = np.searchsorted(lj, T, side="right") - 1
            ok = (idx >= 0) & alive[:, j] & alive[:, i]
            age[ok] += T[ok] - t0[idx[ok]]
            cnt[ok] += 1
    return np.where(cnt > 0, age / np.maximum(cnt, 1), np.nan)


def cout_latence(learn_b, B, learn_s, alive_idx):
    """Coût de l'information (pas) : blessés vers leur porteur (1) + vers tous (W_ALL) + états vers tous (W_ETAT)."""
    port = tous = 0.0
    for q, b in enumerate(B):
        tend = b["t1"] if b["t1"] is not None else None
        if b["carrier"] is not None and tend is not None:
            port += min(learn_b[q, b["carrier"]], tend) - b["t0"]
        lv = learn_b[q, alive_idx]
        tous += float(np.where(np.isfinite(lv), lv - b["t0"], 0).sum())
    lv = learn_s[:, alive_idx]
    et = float(np.where(np.isfinite(lv), lv, 0).sum())
    return port, tous, et


# ---------------------------------------------------------------------------------------------- audit
def audit(path, radio=None, top=12, npost=6, duree=300, every=100, out=None, quiet=False):
    G = lire(path, radio)
    T, X, nd = G["T"], G["X"], G["nd"]
    pas = int(np.median(np.diff(T))) if len(T) > 1 else 10
    A, alive, D = adjacence(X, G["comm"], G["radio"])
    lab = groupes(A, alive)
    C = contacts(A, X, T, pas)
    B = blesses(G)
    it_bt = np.array([b["t0"] for b in B], float)
    it_bs = np.array([b["finder"] if b["finder"] is not None else 0 for b in B], int)
    learn_b = propager(lab, T, it_bt, it_bs) if len(B) else np.zeros((0, nd))
    st_t, st_s = etats(G, every)
    learn_s = propager(lab, T, st_t, st_s)
    age = age_info(learn_s, st_t, st_s, T, alive)
    P = print if not quiet else (lambda *a, **k: None)
    rr = "infinie" if G["radio"] > 1e8 else f"{G['radio']:.0f} px"
    P(f"Partie : {G['src']} ; {nd} drones ; {len(T)} instants ({pas} pas) ; radio {rr}")

    # ---- réseau
    P("\n== Réseau")
    P(f"  contacts : {len(C)} ; durée moyenne {np.mean([c['t1'] - c['t0'] for c in C]) if C else 0:.0f} pas")
    sizes = np.array([[np.sum(lab[k] == lab[k, i]) if lab[k, i] >= 0 else 0 for i in range(nd)] for k in range(len(T))])
    iso = (sizes == 1)
    ngr = np.array([len(set(lab[k][lab[k] >= 0])) for k in range(len(T))])
    P(f"  groupes : {ngr.mean():.1f} en moyenne (max {ngr.max()}) ; groupe d'un drone : {sizes[alive].mean():.1f} drones ;"
      f" isolé {100 * iso[alive].mean():.0f} % du temps")
    P(f"  âge de ce qu'un drone sait d'un autre (radio seule) : {np.nanmean(age):.0f} pas en moyenne, max {np.nanmax(age):.0f}")
    for i in range(nd):
        runs, cur = [], 0
        for k in range(len(T)):
            cur = cur + pas if iso[k, i] else 0
            runs.append(cur)
        P(f"    drone {i} : isolé {100 * iso[alive[:, i], i].mean():3.0f} % ; plus longue solitude {max(runs):5.0f} pas")
    P("  par tranche de 500 pas : groupes / isolés % / âge de l'info")
    for a in range(0, int(T[-1]) + 1, 500):
        m = (T >= a) & (T < a + 500)
        if m.any():
            P(f"    {a:5d}-{a + 500:<5d} {ngr[m].mean():4.1f}  {100 * iso[m][alive[m]].mean():3.0f} %  {np.nanmean(age[m]):5.0f} pas")

    # ---- blessés
    P("\n== Blessés : de la découverte au porteur (par la radio)")
    rows = []
    for q, b in enumerate(B):
        lp = None
        if b["carrier"] is not None and b["t1"] is not None:
            lp = min(learn_b[q, b["carrier"]], b["t1"]) - b["t0"]
        al = [i for i in range(nd) if np.isfinite(learn_b[q, i]) or alive[-1, i]]
        lt = max((learn_b[q, i] for i in al), default=np.inf) - b["t0"]
        rows.append((q, b, lp, lt))
    for q, b, lp, lt in sorted(rows, key=lambda r: -(r[2] if r[2] is not None else -1)):
        P(f"  connu {b['t0']:5d} par {b['finder']} (à {b['dfind']} px) à {tuple(b['pos'])} ; pris "
          + (f"{b['t1']:5d} par {b['carrier']}" if b["t1"] is not None else "jamais ")
          + (f" ; porteur au courant après {lp:4.0f} pas" if lp is not None else "")
          + (f" ; tous après {lt:.0f}" if np.isfinite(lt) else " ; pas tous au courant"))
    lps = [r[2] for r in rows if r[2] is not None]
    if lps:
        P(f"  latence trouveur -> porteur : moyenne {np.mean(lps):.0f} pas, max {max(lps):.0f} ;"
          f" porteur = trouveur {sum(1 for _, b, _, _ in rows if b['carrier'] == b['finder'])}/{len(rows)}")

    # ---- détours
    P(f"\n== Petits détours qui auraient le plus aidé (aller-retour à {V:.0f} px/pas ; gain = pas gagnés par l'information)")
    opp = {}
    tfin = max((b["t1"] for b in B if b["t1"] is not None), default=int(T[-1]))   # après la dernière prise : sans objet
    for k, t in enumerate(T):
        if t > tfin:
            break
        L = lab[k]
        ls = [l for l in np.unique(L[L >= 0])]
        if len(ls) < 2:
            continue
        knows_b = learn_b <= t
        knows_s = learn_s <= t
        for a_ in range(len(ls)):
            for b_ in range(a_ + 1, len(ls)):
                ca, cb = np.flatnonzero(L == ls[a_]), np.flatnonzero(L == ls[b_])
                sub = D[k][np.ix_(ca, cb)]
                gap = float(sub.min()) - G["radio"]
                if gap <= 0 or gap > 600:
                    continue
                ia, ib = np.unravel_index(np.argmin(sub), sub.shape)
                tj = t + gap / V                            # le détoureur arrive au bord de la portée
                gp = ga = gs = 0.0
                items = []
                for src, dst in ((ca, cb), (cb, ca)):
                    for q, bq in enumerate(B):
                        if knows_b[q, src].any():
                            sv = np.maximum(0.0, learn_b[q, dst] - tj)
                            sv = np.where(np.isfinite(sv), sv, 0.0)
                            if bq["carrier"] in dst and bq["t1"] is not None and bq["t1"] > tj:
                                g_ = max(0.0, min(learn_b[q, bq["carrier"]], bq["t1"]) - tj)
                                gp += g_
                                if g_ > 0:
                                    items.append(q)
                            ga += float(sv.sum())
                    ks = knows_s[:, src].any(1)
                    sv = np.maximum(0.0, learn_s[ks][:, dst] - tj)
                    gs += float(np.where(np.isfinite(sv), sv, 0.0).sum())
                val = gp + W_ALL * ga + W_ETAT * gs
                if val <= 0:
                    continue
                key = (tuple(ca), tuple(cb))
                if key not in opp or val > opp[key]["gain"]:
                    opp[key] = dict(t=int(t), A=ca.tolist(), B=cb.tolist(), i=int(ca[ia]), j=int(cb[ib]),
                                    pi=X[k, ca[ia]].round().tolist(), pj=X[k, cb[ib]].round().tolist(), ecart=round(gap),
                                    cout=round(2 * gap / V), gain=round(val), porteur=round(gp), tous=round(ga),
                                    etats=round(gs), blesses=items)
    chosen = []
    for o in sorted(opp.values(), key=lambda o: -o["gain"] / max(o["cout"], 20)):
        if any(abs(o["t"] - c["t"]) < 150 and {o["i"], o["j"]} & {c["i"], c["j"]} for c in chosen):
            continue
        chosen.append(o)
        if len(chosen) >= top:
            break
    for o in chosen:
        P(f"  pas {o['t']:5d} : {o['i']} à {tuple(o['pi'])} <-> {o['j']} à {tuple(o['pj'])}, écart {o['ecart']:4d} px"
          f" (détour {o['cout']:3d} pas) ; gain {o['gain']:5d} (porteurs {o['porteur']}, blessés-tous {o['tous']},"
          f" états {o['etats']}) ; groupes {o['A']} / {o['B']}" + (f" ; blessés {o['blesses']}" if o["blesses"] else ""))
    if not chosen:
        P("  aucun")

    # ---- postes
    P(f"\n== Postes de relais ({duree} pas, immobiles, là où un drone est passé) : rejeu complet de la propagation")
    posts = postes(G, A, alive, lab, B, learn_b, learn_s, st_t, st_s, it_bt, it_bs, npost, duree, P)

    res = dict(source=G["src"], radio=G["radio"], drones=nd, pas=pas, T=T.tolist(), contacts=C,
               groupes=lab.tolist(), blesses=B, latences=[dict(q=q, porteur=lp, tous=None if not np.isfinite(lt) else lt)
                                                          for q, _, lp, lt in rows],
               age_info=[None if np.isnan(a) else round(float(a)) for a in age], detours=chosen, postes=posts,
               positions=np.where(np.isnan(X), None, X).tolist())
    res["_plot"] = dict(T=T, C=C, B=B, learn_b=learn_b, age=age, ngr=ngr, chosen=chosen, posts=posts,
                        iso=float(100 * iso[alive].mean()), groupe=float(sizes[alive].mean()), lps=lps,
                        trouveur=sum(1 for _, b, _, _ in rows if b["carrier"] == b["finder"]), nb=len(rows))
    if out:
        os.makedirs(out, exist_ok=True)
        base = os.path.join(out, "graphe_" + os.path.splitext(os.path.basename(path))[0])
        with open(base + ".json", "w") as h:
            json.dump({k: v for k, v in res.items() if k != "_plot"}, h, default=lambda o: None if isinstance(o, float) and not math.isfinite(o) else o)
        dessiner(base + ".png", [res])
        P(f"\nécrit {base}.json" + (" et .png" if os.path.exists(base + ".png") else ""))
    return res


def postes(G, A, alive, lab, B, learn_b, learn_s, st_t, st_s, it_bt, it_bs, npost, duree, P):
    T, X, nd, radio = G["T"], G["X"], G["nd"], G["radio"]
    if radio > 1e8 or not len(B):
        P("  sans objet (radio infinie ou pas de blessés)")
        return []
    pts = X[alive]
    cand = np.unique(np.round(pts / 40.0) * 40.0, axis=0)
    # tri rapide : à chaque instant, combien de groupes (et d'information en retard) un relais en c relierait
    sc = np.zeros(len(cand))
    for k, t in enumerate(T):
        L = lab[k]
        ls = np.unique(L[L >= 0])
        if len(ls) < 2:
            continue
        dc = np.hypot(cand[:, None, 0] - X[k, None, :, 0], cand[:, None, 1] - X[k, None, :, 1])
        reach = (dc <= radio) & alive[k][None] & G["comm"][k][None]
        gl = [np.flatnonzero(L == l) for l in ls]
        hit = np.stack([reach[:, g].any(1) for g in gl], 1)
        late = np.array([float((learn_b[:, g] > t).sum()) for g in gl])
        m = hit.sum(1) >= 2
        sc[m] += (hit[m] * late[None]).sum(1)
    order = np.argsort(-sc)[:25]
    alive_idx = np.arange(nd)
    base = cout_latence(learn_b, B, learn_s, alive_idx)
    base_v = base[0] + W_ALL * base[1] + W_ETAT * base[2]
    found = []
    step = max(int(duree // 2), 50)
    tfin = max((b["t1"] for b in B if b["t1"] is not None), default=int(T[-1]))
    for c in cand[order]:
        best = None
        for a in range(0, int(tfin) - duree // 2, step):
            act = (T >= a) & (T < a + duree)
            if not act.any():
                continue
            dc = np.hypot(X[:, :, 0] - c[0], X[:, :, 1] - c[1])
            link = (dc <= radio) & alive & G["comm"] & act[:, None]
            A2 = np.zeros((len(T), nd + 1, nd + 1), bool)
            A2[:, :nd, :nd] = A
            A2[:, :nd, nd] = link
            A2[:, nd, :nd] = link
            al2 = np.concatenate([alive, act[:, None]], 1)
            lab2 = groupes(A2, al2)
            lb = propager(lab2, T, it_bt, it_bs)[:, :nd]
            ls = propager(lab2, T, st_t, st_s)[:, :nd]
            v = cout_latence(lb, B, ls, alive_idx)
            g = base_v - (v[0] + W_ALL * v[1] + W_ETAT * v[2])
            if best is None or g > best[0]:
                k0 = int(np.argmax(act))
                dn = np.hypot(X[k0, :, 0] - c[0], X[k0, :, 1] - c[1])
                j = int(np.nanargmin(dn)) if np.isfinite(dn).any() else -1
                best = (g, a, base[0] - v[0], base[1] - v[1], base[2] - v[2], j, float(np.nanmin(dn)) if j >= 0 else np.nan)
        if best is not None and best[0] > 0:
            found.append(dict(pos=c.round().tolist(), debut=best[1], fin=best[1] + duree, gain=round(best[0]),
                              porteurs=round(best[2]), tous=round(best[3]), etats=round(best[4]), proche=best[5],
                              distance=None if np.isnan(best[6]) else round(best[6])))
    found.sort(key=lambda f: -f["gain"])
    out = []
    for f in found:
        if any(math.dist(f["pos"], o["pos"]) < 150 and abs(f["debut"] - o["debut"]) < duree for o in out):
            continue
        out.append(f)
        if len(out) >= npost:
            break
    for f in out:
        P(f"  {tuple(f['pos'])} de {f['debut']} à {f['fin']} : gain {f['gain']} (porteurs {f['porteurs']},"
          f" blessés-tous {f['tous']}, états {f['etats']}) ; drone le plus proche au début : {f['proche']} à {f['distance']} px")
    if not out:
        P("  aucun poste utile")
    return out


def dessiner(fn, parties):
    """Chronologie, une colonne par partie (même axe de temps) : contacts par paire, nombre de groupes, âge de l'info,
    blessés (gris : connu, libre ; rouge : son porteur n'est pas encore au courant)."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    n = len(parties)
    tmax = max(float(r["_plot"]["T"][-1]) for r in parties)
    npair = max(len({(c["i"], c["j"]) for c in r["_plot"]["C"]}) for r in parties)
    nb = max(len(r["_plot"]["B"]) for r in parties)
    fig, ax = plt.subplots(4, n, figsize=(9 * n, 7 + 0.15 * npair + 0.12 * nb), sharex=True, squeeze=False,
                           gridspec_kw=dict(height_ratios=[max(npair, 4) * 0.15, 1.4, 1.4, max(nb, 6) * 0.12]))
    for col, r in enumerate(parties):
        d = r["_plot"]
        T, C, B, lb = d["T"], d["C"], d["B"], d["learn_b"]
        pairs = sorted({(c["i"], c["j"]) for c in C})
        a = ax[:, col]
        for c in C:
            y = pairs.index((c["i"], c["j"]))
            a[0].plot([c["t0"], c["t1"]], [y, y], lw=3, color="tab:green", solid_capstyle="butt")
        for o in d["chosen"]:
            pr = (min(o["i"], o["j"]), max(o["i"], o["j"]))
            if pr in pairs:
                a[0].plot(o["t"], pairs.index(pr), "r*", ms=9)
        a[0].set_yticks(range(len(pairs)))
        a[0].set_yticklabels([f"{i}-{j}" for i, j in pairs], fontsize=5)
        lp = d["lps"]
        a[0].set_title(f"{r['source'][:70]}\nradio {'inf' if r['radio'] > 1e8 else int(r['radio'])} ; groupe moyen "
                       f"{d['groupe']:.1f} ; isolé {d['iso']:.0f} % ; âge info {np.nanmean(d['age']):.0f} pas ; "
                       f"trouveur -> porteur {np.mean(lp) if lp else 0:.0f} pas (max {max(lp) if lp else 0:.0f}) ; "
                       f"porté par le trouveur {d['trouveur']}/{d['nb']}\ncontacts radio (vert) ; étoile : détour conseillé",
                       fontsize=8)
        a[1].step(T, d["ngr"], where="post", color="tab:blue")
        for p in d["posts"]:
            a[1].axvspan(p["debut"], p["fin"], color="orange", alpha=0.2)
        a[1].set_ylabel("groupes (orange : poste conseillé)", fontsize=7)
        a[2].plot(T, d["age"], color="tab:purple")
        a[2].set_ylabel("âge de l'info (pas)", fontsize=7)
        for q, b in enumerate(sorted(B, key=lambda b: b["t0"])):
            k = B.index(b)
            a[3].plot([b["t0"], b["t1"] or T[-1]], [q, q], color="0.75", lw=3)
            if b["carrier"] is not None:
                l = min(lb[k, b["carrier"]], b["t1"] or np.inf)
                if np.isfinite(l) and l > b["t0"]:
                    a[3].plot([b["t0"], l], [q, q], color="tab:red", lw=3)
        a[3].set_ylabel("blessés", fontsize=7)
        a[3].set_xlabel("pas")
        a[3].set_xlim(0, tmax)
    fig.tight_layout()
    fig.savefig(fn, dpi=85)
    plt.close(fig)


RESUME = [("drones", lambda r: r["drones"]), ("contacts", lambda r: len(r["contacts"])),
          ("groupe radio moyen (drones)", lambda r: round(r["_plot"]["groupe"], 1)),
          ("drones isolés %", lambda r: round(r["_plot"]["iso"])),
          ("groupes en moyenne", lambda r: round(float(np.mean(r["_plot"]["ngr"])), 1)),
          ("âge de l'info (pas)", lambda r: round(float(np.nanmean(r["_plot"]["age"])))),
          ("blessés suivis", lambda r: r["_plot"]["nb"]),
          ("portés par leur trouveur", lambda r: r["_plot"]["trouveur"]),
          ("latence trouveur -> porteur, moyenne", lambda r: round(float(np.mean(r["_plot"]["lps"]))) if r["_plot"]["lps"] else 0),
          ("latence trouveur -> porteur, max", lambda r: round(float(max(r["_plot"]["lps"]))) if r["_plot"]["lps"] else 0),
          ("dernière prise de blessé", lambda r: max((b["t1"] for b in r["blesses"] if b["t1"] is not None), default=None)),
          ("gain du meilleur détour", lambda r: r["detours"][0]["gain"] if r["detours"] else 0),
          ("gain du meilleur poste", lambda r: r["postes"][0]["gain"] if r["postes"] else 0)]


def comparer(paths, out, **kw):
    """Audit de chaque partie (texte complet), puis tableau côte à côte et une image à colonnes."""
    rs = []
    for p in paths:
        print(f"\n{'=' * 100}\n{p}")
        rs.append(audit(p, out=None, **kw))
    print(f"\n{'=' * 100}\nCôte à côte")
    w = max(len(k) for k, _ in RESUME)
    print("  " + " " * w + "".join(f"  {os.path.basename(p)[:30]:>30s}" for p in paths))
    for k, f in RESUME:
        print(f"  {k:{w}s}" + "".join(f"  {str(f(r)):>30s}" for r in rs))
    os.makedirs(out, exist_ok=True)
    fn = os.path.join(out, "comparaison_" + "_vs_".join(os.path.splitext(os.path.basename(p))[0][:40] for p in paths) + ".png")
    dessiner(fn, rs)
    print(f"\nimage : {os.path.abspath(fn)}")
    return fn


def dernier_vrai(motif="F02"):
    """Le journal du vrai agent le plus récent dont le nom contient motif (hors modèle et archives)."""
    import glob
    L = [f for f in glob.glob("debug_export/**/log_*.json", recursive=True)
         if motif in os.path.basename(f) and "modele_optimal" not in f and "archives" not in f]
    return max(L, key=os.path.getmtime) if L else None


def modele_f02(seed=0, radio=250.0):
    """Journal d'une partie du modèle de référence sur F02 (radio 250), écrit au besoin."""
    out = f"debug_export/modele_optimal/logs/log_ref_MapFinal_2025_26_02_zones_r{int(radio)}_seed{seed}.json"
    import subprocess
    subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "modele_ref.py"), "log",
                    "MapFinal_2025_26_02+zones", "--range", str(radio), "--seed", str(seed), "--out", out], check=True)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="*", help="un journal (audit) ; deux ou plus : comparaison côte à côte")
    ap.add_argument("--f02", action="store_true", help="modèle de référence (radio 250) contre le dernier vrai agent sur F02")
    ap.add_argument("--ouvrir", action="store_true", help="ouvre l'image (visionneuse du système)")
    ap.add_argument("--radio", type=float, default=None, help="portée radio (px) ; défaut : celle du journal, sinon 250")
    ap.add_argument("--top", type=int, default=12)
    ap.add_argument("--postes", type=int, default=6)
    ap.add_argument("--duree", type=int, default=300, help="durée d'un poste (pas)")
    ap.add_argument("--etat", type=int, default=100, help="un état de chaque drone tous les ... pas")
    ap.add_argument("--out", default="debug_export/graphe_temporel")
    a = ap.parse_args()
    kw = dict(radio=a.radio, top=a.top, npost=a.postes, duree=a.duree, every=a.etat)
    paths = list(a.log)
    if a.f02:
        v = dernier_vrai("F02")
        if v is None:
            raise SystemExit("aucun journal F02 du vrai agent dans debug_export")
        paths = [modele_f02(), v] + paths
    if len(paths) == 1:
        audit(paths[0], out=a.out, **kw)
        fn = os.path.join(a.out, "graphe_" + os.path.splitext(os.path.basename(paths[0]))[0] + ".png")
    else:
        fn = comparer(paths, a.out, **kw)
    if a.ouvrir and os.path.exists(fn):
        os.startfile(os.path.abspath(fn)) if hasattr(os, "startfile") else None


if __name__ == "__main__":
    main()
