"""Modèle d'essaim SANS simulateur, avec la radio (250 px) et des rôles qui s'adaptent. Suite de perf/reference.py (même
Arena : vrais murs, vrais chemins, lidar 300 px, sémantique 130 px, trajectoires parfaites, pas de bouchons).

    python perf/modele_essaim.py compare [cartes...] [--range 250]     # règles de base x radio 250 / infinie
    python perf/modele_essaim.py cherche --n 60 [--test cartes...]     # cherche UN réglage commun, vérifié sur d'autres cartes
    python perf/modele_essaim.py video MapFinal_2025_26_02 --regle postes [--out x.mp4]     # vidéo, couleurs du debug
    python perf/modele_essaim.py transport MapFinal_2025_26_02     # vidéo du transport seul (tout connu au départ)
(« Carte+zones » : zone mortelle connue et contournée. Les zones sans radio et sans GPS n'existent pas dans ce modèle.
 --regle : un nom de RULES ou un .json)

Chaque drone n'a que SA carte, SES blessés connus, et la dernière position / mission connue des autres. Les drones reliés
(directement ou de proche en proche) mettent tout en commun et se répartissent le travail ensemble : c'est l'idéal de ce que
les enchères de l'agent cherchent à faire. Aucun nombre d'explorateurs n'est fixé : il vient des frontières ouvertes et du
coût de chaque tâche (en px de chemin).

Réglages (tous en px sauf indication) :
  bw      bonus d'un blessé sur une zone à explorer          far     part du trajet blessé-base ajoutée au bonus (lointains d'abord)
  xw      coût pour un explorateur de lâcher son travail     gs      bonus par case de frontière (30 au plus)
  sp      deux explorateurs à moins de sp : un seul           lost, hold  zone visée par un drone perdu de vue : surcoût, durée (pas)
  post    0 attente à la base, 1 postes près des explorateurs   link   bonus d'un poste qui prolonge la radio
  pmin    gain minimal pour quitter la base
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import pickle
import sys
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np
from scipy.sparse.csgraph import dijkstra

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import reference as R  # noqa: E402
from reference import DT, HAND, ND, RES, ROOT, SEM, SPEED, marks  # noqa: E402

CACHE = os.path.join(ROOT, "debug_export", "reference", "cache")
TRAIN = ["MapMedium02+zones", "MapFinal_2025_26_01", "MapFinal_2025_26_02+zones", "MapFinal_2025_26_03"]
BASE = dict(bw=640.0, far=0.0, xw=0.0, gs=4.0, sp=60.0, lost=0.0, hold=10.0, post=0, link=0.0, pmin=150.0)
RULES = {
    "actuel": BASE,                                                          # le plus proche de l'agent d'aujourd'hui
    "postes": dict(BASE, post=1, link=150.0),
    "postes + loin d'abord": dict(BASE, post=1, link=150.0, far=0.5),
    "postes + explorateur continue": dict(BASE, post=1, link=150.0, far=0.5, xw=600.0),
    "postes + continue vraiment": dict(BASE, bw=0.0, post=1, link=150.0, far=0.3, xw=800.0, sp=120.0),
    "postes + continue vraiment + perdus": dict(BASE, bw=0.0, post=1, link=150.0, far=0.3, xw=800.0, sp=120.0, lost=600.0, hold=600.0),
}
BOUNDS = dict(bw=(0, 1500), far=(0, 1.2), xw=(0, 1500), gs=(0, 15), sp=(40, 350), lost=(0, 1500), hold=(10, 1500), link=(0, 600), pmin=(0, 500))


def arena(name):
    """Arena + distances entre points d'un réseau de 32 px (gardées sur disque : le calcul prend quelques dizaines de s)."""
    f = os.path.join(CACHE, name.replace("+", "_") + ".pkl")
    if os.path.exists(f):
        with open(f, "rb") as h:
            ar = pickle.load(h)
    else:
        cls, zones = name.split("+")[0], name.endswith("+zones")
        ar = R.Arena(cls, zones)
        ar.name = name
        reach = np.flatnonzero(ar.reach)
        lat = reach[~(ar.ij[reach] % 4).any(1)]
        d, _, src = dijkstra(ar.g, directed=False, indices=lat, return_predecessors=True, min_only=True)
        num = np.full(ar.nx * ar.ny, -1)
        num[lat] = np.arange(len(lat))
        ar.latt = np.where(src >= 0, num[np.maximum(src, 0)], -1).astype(np.int32)      # case -> point du réseau
        ar.ldist = np.concatenate([dijkstra(ar.g, directed=False, indices=lat[k:k + 100])[:, lat].astype(np.float32)
                                   for k in range(0, len(lat), 100)])
        ar._f, ar._v = {}, {}
        os.makedirs(CACHE, exist_ok=True)
        with open(f, "wb") as h:
            pickle.dump(ar, h)
    ar._f = collections.OrderedDict()
    return ar


def dist(ar, a, b):
    """Distance de chemin approchée (réseau de 32 px)."""
    d = float(ar.ldist[ar.latt[a], ar.latt[b]])
    return d if d > 0 else float(np.hypot(*(ar.px[a] - ar.px[b])))


def field(ar, c):
    f = ar.field(c)
    ar._f.move_to_end(c)
    if len(ar._f) > 150:
        ar._f.popitem(last=False)
    return f


def run(ar, p, v=SPEED["mesuree"], rng=250.0, seed=0, rec=None):
    """Une partie. rec : liste remplie d'images (position, mission, cible, chemin...) pour la vidéo."""
    N, nw = ar.nx * ar.ny, len(ar.wounded)
    jit = 1.0 + 0.04 * np.random.default_rng(seed).standard_normal(ND)       # chaque drone un peu plus ou moins rapide
    W = [c for _, c, _ in ar.wounded]
    near = [np.isin(np.arange(N), ar.see(c, SEM)) for c in W]
    pos, st, tgt, q_of = list(ar.starts), ["IDLE"] * ND, list(ar.starts), [None] * ND
    acc, busy, trav = [0.0] * ND, [0] * ND, [0.0] * ND
    seen = np.zeros((ND, N), bool)                          # carte de chaque drone
    stat = np.zeros((ND, nw), int)                          # 0 inconnu, 1 rond vu au lidar, 2 confirmé
    gone = np.zeros((ND, nw), bool)                         # sait qu'il n'est plus là
    last = [[(0, ar.starts[j], "IDLE", ar.starts[j], None) for j in range(ND)] for _ in range(ND)]   # ce que i sait de j
    taken, found, saved = {}, {}, {}
    world, dup, fresh = np.zeros(N, bool), 0, 0
    share, ngr, tcov, gkey, t = collections.Counter(), [], None, None, 0
    reach, nr = ar.reach, int(ar.reach.sum())
    K3 = np.ones((3, 3), np.uint8)

    def groups():
        P = np.array([ar.px[c] for c in pos], float)
        A = (np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1]) <= rng)
        out, left = [], set(range(ND))
        while left:
            g, todo = [], [min(left)]
            left.discard(todo[0])
            while todo:
                i = todo.pop()
                g.append(i)
                n = [j for j in left if A[i, j]]
                left.difference_update(n)
                todo += n
            out.append(sorted(g))
        return out, A

    def frontiers(s):
        a, u = (s & reach).reshape(ar.nx, ar.ny), (reach & ~s).reshape(ar.nx, ar.ny)
        if not u.any():
            return []
        f = (a & (cv2.dilate(u.astype(np.uint8), K3) > 0)).astype(np.uint8)
        n, lab, sta, cen = cv2.connectedComponentsWithStats(f)
        big, small = [], []
        lab = lab.ravel()
        for k in range(1, n):
            c = np.flatnonzero(lab == k)
            m = int(c[np.argmin(((ar.ij[c] - ar.ij[c].mean(0)) ** 2).sum(1))])
            (big if len(c) >= 3 else small).append((m, len(c)))
        return big or small

    def posts(g, free):
        """Places des drones libres du groupe : le plus utile d'abord, sachant les précédents (docs/paquet_A.md § 3.2)."""
        if not p["post"]:
            return []
        k = last[g[0]]
        E = [k[j][3] for j in range(ND) if k[j][2] in ("EXPLORE", "VERIFY") and t - k[j][0] < 600]
        cand = []
        for e in E:                                         # points du chemin explorateur -> base, tous les 100 px
            c, nxt = e, 80.0
            while ar.bpred[c] >= 0:
                c = int(ar.bpred[c])
                if ar.bdist[e] - ar.bdist[c] >= nxt:
                    cand.append(c)
                    nxt += 100.0
        cur, out = [float(ar.bdist[e]) for e in E], []
        link = [ar.starts[0]]
        while cand and len(out) < len(free):
            best = None
            for c in cand:
                G = sum(max(0.0, x - dist(ar, c, e)) for x, e in zip(cur, E))
                if p["link"] and min(np.hypot(*(ar.px[c] - ar.px[a])) for a in link) <= 230 \
                        and min(np.hypot(*(ar.px[c] - ar.px[a])) for a in link) > 100:
                    G += p["link"]
                if best is None or G > best[0]:
                    best = (G, c)
            if best[0] < p["pmin"]:
                break
            c = best[1]
            out.append(c)
            link.append(c)
            cand.remove(c)
            cur = [min(x, dist(ar, c, e)) for x, e in zip(cur, E)]
        return out

    def decide(g):
        i0 = g[0]
        for i in g:                                         # deux en route vers le même blessé : le plus proche
            if st[i] == "GOTO_WOUNDED":
                o = [j for j in g if j != i and st[j] == "GOTO_WOUNDED" and q_of[j] == q_of[i]]
                if gone[i0, q_of[i]] or any((dist(ar, pos[j], tgt[j]), j) < (dist(ar, pos[i], tgt[i]), i) for j in o):
                    st[i], q_of[i] = "IDLE", None
        av = [i for i in g if st[i] not in ("GOTO_WOUNDED", "CARRY") and busy[i] <= t]
        if not av:
            return
        mine = {q_of[i] for i in g if st[i] in ("GOTO_WOUNDED", "CARRY")}
        away = [last[i0][j] for j in range(ND) if j not in g]
        mine |= {a[4] for a in away if a[2] in ("GOTO_WOUNDED", "CARRY") and t - a[0] < 1000}
        T = []                                              # (mission, cible, blessé, coût fixe)
        for q in range(nw):
            if gone[i0, q] or q in mine:
                continue
            if stat[i0, q] == 2:
                T.append(("GOTO_WOUNDED", W[q], q, -p["bw"] - p["far"] * float(ar.bdist[W[q]])))
            elif stat[i0, q] == 1:
                T.append(("VERIFY", W[q], q, -300.0))
        for c, n in frontiers(seen[i0]):
            x = -p["gs"] * min(n, 30)
            for a in away:
                if a[2] == "EXPLORE" and t - a[0] < p["hold"] and p["lost"]:
                    x += p["lost"] * max(0.0, 1 - dist(ar, c, a[3]) / 300.0) * (1 - (t - a[0]) / p["hold"])
            T.append(("EXPLORE", c, None, x))
        old = {i: (st[i], tgt[i]) for i in av}
        C = np.array([[dist(ar, pos[i], c) + x + (p["xw"] if k == "GOTO_WOUNDED" and old[i][0] == "EXPLORE" else 0.0)
                       - (60.0 if old[i][0] == k and dist(ar, old[i][1], c) < 60 else 0.0)
                       for k, c, _, x in T] for i in av]) if T else np.zeros((len(av), 0))
        free = list(range(len(av)))
        while free and T and np.isfinite(C).any():
            a, b = np.unravel_index(int(np.argmin(C)), C.shape)
            k, c, q, _ = T[b]
            i = av[a]
            st[i], tgt[i], q_of[i] = k, c, q
            free.remove(a)
            C[a, :], C[:, b] = np.inf, np.inf
            if k == "EXPLORE":
                for z, (k2, c2, _, _) in enumerate(T):
                    if k2 == "EXPLORE" and dist(ar, c, c2) < p["sp"]:
                        C[:, z] = np.inf
        rest = [av[a] for a in free]
        for i in g:
            for j in g:
                last[i][j] = (t, pos[j], st[j], tgt[j], q_of[j])
        for i in rest:
            st[i], q_of[i] = "IDLE", None
            for j in g:
                last[j][i] = (t, pos[i], "IDLE", pos[i], None)
        pl = posts(g, rest)
        while pl and rest:
            c, i = min(((c, i) for c in pl for i in rest), key=lambda x: dist(ar, pos[x[1]], x[0]))
            pl.remove(c)
            rest.remove(i)
            st[i], tgt[i] = "RELAY", c
        for i in rest:
            tgt[i] = ar.starts[i]

    while len(saved) < nw and t < ar.limit:
        event = t % 25 == 0
        for i in range(ND):
            vis = ar.see(pos[i])
            new = vis[~seen[i, vis]]
            if len(new):
                w = world[new]
                if st[i] == "EXPLORE":                      # exploration seulement : part de cases déjà vues par un autre
                    dup += int(w.sum())
                    fresh += int((~w).sum())
                seen[i, new] = True
                world[new] = True
            for q in range(nw):
                if near[q][pos[i]]:
                    if q in taken:
                        gone[i, q] = True
                    elif stat[i, q] < 2:
                        stat[i, q] = 2
                        found.setdefault(q, t)
                        event = True
                elif stat[i, q] == 0 and q not in taken and seen[i, W[q]] and W[q] in new:
                    stat[i, q] = 1
                    event = True
        if tcov is None and (world & reach).sum() >= 0.99 * nr:
            tcov = t
        gs, A = groups()
        ngr.append(len(gs))
        for g in gs:                                        # mise en commun
            for i in g:
                last[i][i] = (t, pos[i], st[i], tgt[i], q_of[i])
            if len(g) > 1:
                seen[g] = seen[g].any(0)
                stat[g] = stat[g].max(0)
                gone[g] = gone[g].any(0)
                for j in range(ND):
                    b = max((last[i][j] for i in g), key=lambda x: x[0])
                    for i in g:
                        last[i][j] = b
        if event or gs != gkey or any(st[i] in ("EXPLORE", "VERIFY") and pos[i] == tgt[i] for i in range(ND)) \
                or any(st[i] == "IDLE" and busy[i] == t for i in range(ND)):
            for g in gs:
                decide(g)
        gkey = gs
        if rec is not None:
            rec.append(dict(t=t, pos=list(pos), kind=list(st), tgt=list(tgt), A=A.copy(), world=np.packbits(world),
                            own=np.packbits(seen.sum(0) == 1), path=[path(ar, pos[i], st[i], tgt[i]) for i in range(ND)],
                            found=set(found), taken=set(taken), saved=len(saved)))
        for i in range(ND):
            share[st[i]] += 1
            if busy[i] > t:
                continue
            f = (ar.bdist, ar.bpred) if st[i] == "CARRY" else field(ar, tgt[i])
            sp = v[0] if st[i] in ("EXPLORE", "VERIFY") else v[2] if st[i] == "CARRY" else v[1]
            acc[i] = R.move(ar, pos, i, f, acc[i] + sp * jit[i] * DT, 0.0, trav)
            if st[i] == "GOTO_WOUNDED" and pos[i] == tgt[i]:
                q = q_of[i]
                if q in taken:                              # un autre l'a pris sans que je le sache
                    gone[i, q], st[i], q_of[i], busy[i] = True, "IDLE", None, t + DT
                else:
                    taken[q], gone[i, q], st[i], busy[i] = t, True, "CARRY", t + HAND
            elif st[i] == "CARRY" and ar.bpred[pos[i]] < 0:
                saved[q_of[i]] = t + HAND
                st[i], q_of[i], tgt[i], busy[i] = "IDLE", None, ar.starts[i], t + HAND
        t += DT
    n = sum(share.values())
    return dict(found=found, taken=taken, saved=saved, tcov=tcov, dup=dup / max(fresh + dup, 1), groups=float(np.mean(ngr)), end=t,
                wait=float(np.mean([taken[q] - found[q] for q in taken])) if taken else 0.0,
                share={k: round(100 * x / n) for k, x in share.items()}, dist=sum(trav))


def path(ar, c, kind, g, step=6):
    """Chemin restant (points en px) pour le dessin."""
    pr = ar.bpred if kind == "CARRY" else field(ar, g)[1]
    out, k = [ar.px[c]], 0
    while pr[c] >= 0 and k < 4000:
        c, k = int(pr[c]), k + 1
        if k % step == 0:
            out.append(ar.px[c])
    out.append(ar.px[c])
    return np.array(out)


def cost(ar, r, v=SPEED["mesuree"]):
    """Note d'une partie (plus bas = mieux) : moitié dernier sauvetage, moitié sauvetage moyen, rapportés au transport seul
    (modèle A, inatteignable : 1). Un blessé non sauvé compte 1,2 x la limite."""
    if not hasattr(ar, "_ref"):
        e = R.transport(ar, v, iters=5000)[1]
        ar._ref = (e[-1], float(np.mean(e)))
    s = list(r["saved"].values()) + [1.2 * ar.limit] * (len(ar.wounded) - len(r["saved"]))
    return 0.5 * max(s) / ar._ref[0] + 0.5 * float(np.mean(s)) / ar._ref[1]


_A = {}


def job(a):
    name, p, rng, seed = a
    if name not in _A:
        _A[name] = arena(name)
    r = run(_A[name], p, rng=rng, seed=seed)
    s = sorted(r["saved"].values())
    return dict(cost=cost(_A[name], r), last=s[-1] if s else None, mean=float(np.mean(s)) if s else None, n=len(s), nw=len(_A[name].wounded),
                marks=marks(s), tfound=max(r["found"].values()) if r["found"] else None, **{k: r[k] for k in ("dup", "groups", "wait", "tcov", "share")})


def many(ex, names, rules, rngs, seeds):
    J = [(n, p, g, s) for p in rules for g in rngs for n in names for s in seeds]
    out = list(ex.map(job, J))
    k = len(seeds)
    return {(J[i][0], rules.index(J[i][1]), J[i][2]): out[i:i + k] for i in range(0, len(J), k)}


def avg(L, k):
    x = [o[k] for o in L if o[k] is not None]
    return float(np.mean(x)) if x else float("nan")


def table(res, names, rn, rngs):
    for n in names:
        print(f"\n{n} ({len(next(v for k, v in res.items() if k[0] == n))} graines ; moyenne)")
        for g in rngs:
            for a, r in enumerate(rn):
                L = res[n, a, g]
                print(f"  radio {'inf' if g > 1e5 else int(g):>4}  {r:36s} note {avg(L, 'cost'):.2f} | dernier {avg(L, 'last'):5.0f}, moyen {avg(L, 'mean'):5.0f}"
                      f" | tout trouvé {avg(L, 'tfound'):5.0f} | connu->pris {avg(L, 'wait'):4.0f} | exploré en double {100 * avg(L, 'dup'):4.0f} %"
                      f" | groupes {avg(L, 'groups'):.1f}" + ("" if all(o["n"] == o["nw"] for o in L) else f"  SAUVÉS {[o['n'] for o in L]}/{L[0]['nw']}"))


def search(ex, n, seeds, seed=0):
    """Recherche aléatoire puis resserrée autour du meilleur, note moyenne sur TRAIN."""
    rng = np.random.default_rng(seed)
    best, pool = None, [dict(r) for r in RULES.values()]
    done, gen = 0, 0
    while done < n:
        if gen:
            pool = []
            for _ in range(12):
                q = dict(best[1], post=1)
                for k, (lo, hi) in BOUNDS.items():
                    if gen <= 1 or rng.random() < 0.15:
                        q[k] = float(rng.uniform(lo, hi))
                    elif rng.random() < 0.6:
                        q[k] = float(np.clip(q[k] + rng.normal() * 0.15 * (hi - lo), lo, hi))
                pool.append(q)
        res = many(ex, TRAIN, pool, [250.0], seeds)
        for a, q in enumerate(pool):
            c = float(np.mean([avg(res[m, a, 250.0], "cost") for m in TRAIN]))
            if best is None or c < best[0]:
                best = (c, q)
        done += len(pool)
        gen += 1
        print(f"  {done} réglages essayés, meilleure note {best[0]:.3f}", flush=True)
    return best


def play_transport(ar, v=SPEED["mesuree"], rec=None):
    """Modèle A joué dans le temps : tous les blessés et toute la carte connus au pas 0, chaque drone suit sa liste."""
    load = R.transport(ar, v)[3]
    W = [c for _, c, _ in ar.wounded]
    pos, st, acc, busy, trav = list(ar.starts), ["IDLE"] * ND, [0.0] * ND, [0] * ND, [0.0] * ND
    todo, cur, taken, saved, t = [list(L) for L in load], [None] * ND, {}, {}, 0
    full = np.packbits(np.ones(ar.nx * ar.ny, bool))
    none = np.packbits(np.zeros(ar.nx * ar.ny, bool))
    while len(saved) < len(W):
        for i in range(ND):
            if st[i] == "IDLE" and busy[i] <= t and todo[i]:
                cur[i], st[i] = todo[i].pop(0), "GOTO_WOUNDED"
        tgt = [W[cur[i]] if st[i] != "IDLE" else ar.starts[i] for i in range(ND)]
        if rec is not None:
            rec.append(dict(t=t, pos=list(pos), kind=list(st), tgt=tgt, A=np.zeros((ND, ND), bool), world=full, own=none,
                            path=[path(ar, pos[i], st[i], tgt[i]) for i in range(ND)], found=set(range(len(W))),
                            taken=set(taken), saved=len(saved)))
        for i in range(ND):
            if busy[i] > t:
                continue
            f = (ar.bdist, ar.bpred) if st[i] == "CARRY" else field(ar, tgt[i])
            acc[i] = R.move(ar, pos, i, f, acc[i] + (v[2] if st[i] == "CARRY" else v[1]) * DT, 0.0, trav)
            if st[i] == "GOTO_WOUNDED" and pos[i] == tgt[i]:
                taken[cur[i]], st[i], busy[i] = t, "CARRY", t + HAND
            elif st[i] == "CARRY" and ar.bpred[pos[i]] < 0:
                saved[cur[i]], st[i], busy[i] = t + HAND, "IDLE", t + HAND
        t += DT
    return dict(saved=saved, end=t, share={})


def video(ar, rec, r, out, title):
    """Vidéo : mêmes couleurs et lettres de mission que le debug (debug_view._ROLE via replay_bb)."""
    from replay_bb import ROLE, text
    from video import even, open_video
    H, W = ar.opaque.shape
    side, top = 330, 46
    bg = np.full((H, W, 3), 255, np.uint8)
    bg[ar.opaque] = (60, 60, 60)
    cells = np.zeros(ar.nx * ar.ny, bool)
    vw = None
    for f in rec:
        img = bg.copy()
        world = np.unpackbits(f["world"])[:cells.size].astype(bool).reshape(ar.nx, ar.ny).T
        own = np.unpackbits(f["own"])[:cells.size].astype(bool).reshape(ar.nx, ar.ny).T
        big = lambda m: cv2.resize(m.astype(np.uint8), (ar.nx * RES, ar.ny * RES), interpolation=cv2.INTER_NEAREST) > 0
        a = img[:ar.ny * RES, :ar.nx * RES]
        free = ~ar.opaque[:ar.ny * RES, :ar.nx * RES]
        a[free & ~big(world)] = (205, 205, 205)             # personne ne l'a vu
        a[free & big(own)] = (200, 235, 255)                # un seul drone le sait
        if ar.kill:
            x, y = ar.kill[0] + ar.off[0], ar.off[1] - ar.kill[1]
            text(img, "zone mortelle", (int(x) - 50, int(y)), (0, 0, 220))
        for q, (_, c, xy) in enumerate(ar.wounded):
            if q not in f["taken"]:
                o = (int(xy[0] + ar.off[0]), int(ar.off[1] - xy[1]))
                cv2.circle(img, o, 9, (0, 200, 255) if q in f["found"] else (170, 170, 170), -1)
                cv2.circle(img, o, 9, (0, 0, 0), 1)
        P = [tuple(int(x) for x in ar.px[c]) for c in f["pos"]]
        for i in range(ND):
            for j in range(i):
                if f["A"][i, j]:
                    cv2.line(img, P[i], P[j], (120, 200, 120), 1, cv2.LINE_AA)
        for i in range(ND):
            letter, col, _ = ROLE[f["kind"][i]]
            cv2.polylines(img, [f["path"][i].astype(np.int32)], False, col, 2, cv2.LINE_AA)
            cv2.drawMarker(img, tuple(int(x) for x in f["path"][i][-1]), col, cv2.MARKER_TILTED_CROSS, 12, 2)
        for i in range(ND):
            letter, col, _ = ROLE[f["kind"][i]]
            cv2.circle(img, P[i], 12, col, -1, cv2.LINE_AA)
            if f["kind"][i] == "CARRY":
                cv2.circle(img, P[i], 5, (0, 255, 255), -1)
            text(img, f"{i}{letter}", (P[i][0] + 12, P[i][1] - 8), col, 0.55)
        pan = np.full((H + top, W + side, 3), 245, np.uint8)
        pan[top:, :W] = img
        pan[:top, :] = (40, 40, 160)
        text(pan, f"MODELE (PAS UNE SIMULATION) : {title}", (10, 30), (40, 40, 160), 0.65)
        y = top + 26
        for s in (f"pas {f['t']}", f"sauves {f['saved']}/{len(ar.wounded)}, trouves {len(f['found'])}", f"explore {100 * (world.T.ravel() & ar.reach).sum() / ar.reach.sum():.0f} %"):
            text(pan, s, (W + 10, y), (0, 0, 0), 0.6)
            y += 26
        for i in range(ND):
            letter, col, lab = ROLE[f["kind"][i]]
            text(pan, f"{i} {letter} {lab}"[:34], (W + 10, y), col, 0.5)
            y += 22
        y += 10
        for s, c in (("gris : jamais vu", (120, 120, 120)), ("creme : vu par un seul drone", (60, 140, 190)), ("jaune : blesse trouve", (0, 150, 200)),
                     ("rond gris : pas encore trouve", (130, 130, 130)), ("vert : lien radio", (60, 150, 60)), ("trait : chemin, croix : cible", (0, 0, 0))):
            text(pan, s, (W + 10, y), c, 0.45)
            y += 20
        pan = even(pan)
        if vw is None:
            os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
            vw = open_video(os.path.splitext(out)[0], (pan.shape[1], pan.shape[0]), 20)
        vw.write(np.ascontiguousarray(pan))
    vw.release()
    print(f"{title} : sauvés {marks(r['saved'].values())}, dernier pas {r['end']}, répartition du temps {r['share']}\nécrit {out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["compare", "cherche", "video", "transport"])
    ap.add_argument("maps", nargs="*")
    ap.add_argument("--range", type=float, nargs="+", default=None)
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--n", type=int, default=60)
    ap.add_argument("--test", nargs="*", default=[])
    ap.add_argument("--regle", nargs="*", default=None)
    ap.add_argument("--speed", choices=list(SPEED), default="mesuree", help="vidéo seulement")
    ap.add_argument("--out")
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    os.chdir(ROOT)
    load = lambda r: (r, RULES[r]) if r in RULES else (os.path.splitext(os.path.basename(r))[0], json.load(open(r))["p"])
    if a.cmd in ("video", "transport"):
        ar, rec, v = arena(a.maps[0]), [], SPEED[a.speed]
        if a.cmd == "transport":
            r, title = play_transport(ar, v, rec), f"{a.maps[0]}, TRANSPORT SEUL (tout connu au depart)"
        else:
            n, p = load((a.regle or ["postes"])[0])
            g = (a.range or [250.0])[0]
            r, title = run(ar, p, v=v, rng=g, rec=rec), f"{a.maps[0]}, {n}, radio {g:.0f} px"
        video(ar, rec, r, a.out or f"debug_export/modele_optimal/{'transport' if a.cmd == 'transport' else 'modele'}_{a.maps[0].replace('+', '_')}.mp4", title)
        return
    maps = a.maps or TRAIN
    for m in dict.fromkeys(maps + a.test + (TRAIN if a.cmd == "cherche" else [])):
        arena(m)                                            # prépare le cache une seule fois
    seeds = list(range(a.seeds))
    with ProcessPoolExecutor(a.workers) as ex:
        if a.cmd == "compare":
            rl = [load(r) for r in (a.regle or RULES)]
            g = a.range or [250.0, 1e6]
            table(many(ex, maps, [p for _, p in rl], g, seeds), maps, [n for n, _ in rl], g)
            return
        c, p = search(ex, a.n, seeds)
        print("réglage commun :", {k: round(x, 2) for k, x in p.items()})
        with open("debug_export/reference/reglage_commun.json", "w") as h:
            json.dump(dict(cost=c, p=p, train=TRAIN), h, indent=1)
        rn, rp = list(RULES) + ["réglage commun"], list(RULES.values()) + [p]
        chk = [100 + s for s in seeds]                      # autres graines que celles de la recherche
        for ms in (TRAIN, a.test):
            if ms:
                print("\n==== " + ("cartes de la recherche, graines nouvelles" if ms is TRAIN else "cartes JAMAIS vues par la recherche"))
                table(many(ex, ms, rp, [250.0], chk), ms, rn, [250.0])


if __name__ == "__main__":
    main()
