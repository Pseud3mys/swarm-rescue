"""Modèle d'essaim SANS simulateur, avec la radio (250 px) et des rôles qui s'adaptent. Suite de perf/reference.py (même
Arena : vrais murs, vrais chemins, lidar 300 px, sémantique 130 px, trajectoires parfaites, pas de bouchons).

    python perf/modele_essaim.py compare [cartes...] [--range 250]     # règles de base x radio 250 / infinie
    python perf/modele_essaim.py cherche --n 60 [--test cartes...]     # cherche UN réglage commun, vérifié sur d'autres cartes
    python perf/modele_essaim.py video MapFinal_2025_26_02 [--regle "postes + profondeur"] [--out x.mp4]     # vidéo, couleurs du debug
    python perf/modele_essaim.py transport MapFinal_2025_26_02     # vidéo du transport seul (tout connu au départ)
    python perf/modele_essaim.py transport MapFinal_2025_26_02 --log x.json     # son journal (format record_debug), sans vidéo
(« Carte+zones » : zone mortelle inconnue au départ ; le premier drone qui y entre meurt, et dès lors tout l'essaim la connaît
 et la contourne (aucune vérification). Les zones sans radio et sans GPS n'existent pas dans ce modèle.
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
  dfs     exploration en profondeur : surcoût par px de retour vers la base (la carte vue comme l'arbre des plus courts
          chemins depuis la base ; un explorateur finit sa branche avant de remonter vers une autre)
  opp     coût d'opportunité (opp_cost de l'agent, 0 ou 1) : un blessé coûte en plus à un explorateur le trajet base -> sa
          zone à explorer (il devra y revenir) ; 0 pour un drone sans exploration en cours. 2 : pas de surcoût si
          l'autre solution (drone libre du groupe, ou drone parti de la base) coûte plus que mon détour
  ow      opp_cost corrigé (docs/paquet_A.md § 4.3) : l'explorateur ne laisse le blessé que si un drone libre ou posté
          de son groupe en est à moins de ow px ; 0 : pas de condition
Pas de mission VERIFY (vérifier un voisin tué) : une mort est connue de tous aussitôt. Un rond vu au lidar est confirmé par
un explorateur qui va le voir de près (mission EXPLORE).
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

from modele.monde import CACHE, Logger, arena, cost, dist, field, path, score  # noqa: E402,F401  (pièces communes)
from modele.dessin import video  # noqa: E402,F401
TRAIN = ["MapMedium02+zones", "MapFinal_2025_26_01", "MapFinal_2025_26_02+zones", "MapFinal_2025_26_03"]
BASE = dict(bw=640.0, far=0.0, xw=0.0, gs=4.0, sp=60.0, lost=0.0, hold=10.0, post=0, link=0.0, pmin=150.0, dfs=0.0, opp=0, ow=0.0)
RULES = {
    "actuel": BASE,                                                          # le plus proche de l'agent d'aujourd'hui
    "postes": dict(BASE, post=1, link=150.0),
    "postes + loin d'abord": dict(BASE, post=1, link=150.0, far=0.5),
    "postes + explorateur continue": dict(BASE, post=1, link=150.0, far=0.5, xw=600.0),
    "postes + continue vraiment": dict(BASE, bw=0.0, post=1, link=150.0, far=0.3, xw=800.0, sp=120.0),
    "postes + continue vraiment + perdus": dict(BASE, bw=0.0, post=1, link=150.0, far=0.3, xw=800.0, sp=120.0, lost=600.0, hold=600.0),
    "postes + profondeur": dict(BASE, post=1, link=150.0, dfs=1.0),
    "postes + profondeur forte": dict(BASE, post=1, link=150.0, dfs=3.0),
    "profondeur + opp_cost": dict(BASE, post=1, link=150.0, dfs=1.0, opp=1),
    "profondeur + opp_cost corrigé": dict(BASE, post=1, link=150.0, dfs=1.0, opp=1, ow=600.0),
    "profondeur + opp_cost comparé": dict(BASE, post=1, link=150.0, dfs=1.0, opp=2),
}
BOUNDS = dict(bw=(0, 1500), far=(0, 1.2), xw=(0, 1500), gs=(0, 15), sp=(40, 350), lost=(0, 1500), hold=(10, 1500), link=(0, 600), pmin=(0, 500), dfs=(0, 5), ow=(0, 1500))


def run(ar, p, v=SPEED["mesuree"], rng=250.0, seed=0, rec=None, log=None):
    """Une partie. rec : liste remplie d'images (position, mission, cible, chemin...) pour la vidéo."""
    Z = ar                                                  # la vraie carte (zone mortelle contournée)
    if getattr(ar, "open", None) is not None:
        ar = ar.open                                        # ce que l'essaim croit : pas de zone, jusqu'à la première mort
    N, nw = Z.nx * Z.ny, len(Z.wounded)
    jit = 1.0 + 0.04 * np.random.default_rng(seed).standard_normal(ND)       # chaque drone un peu plus ou moins rapide
    W = [c for _, c, _ in Z.wounded]
    near = [np.isin(np.arange(N), ar.see(c, SEM)) for c in W]
    pos, st, tgt, q_of = list(ar.starts), ["IDLE"] * ND, list(ar.starts), [None] * ND
    dead, lostw, tdead = set(), set(), []                   # morts, blessés perdus avec leur porteur
    acc, busy, trav = [0.0] * ND, [0] * ND, [0.0] * ND
    seen = np.zeros((ND, N), bool)                          # carte de chaque drone
    stat = np.zeros((ND, nw), int)                          # 0 inconnu, 1 rond vu au lidar, 2 confirmé
    gone = np.zeros((ND, nw), bool)                         # sait qu'il n'est plus là
    last = [[(0, ar.starts[j], "IDLE", ar.starts[j], None) for j in range(ND)] for _ in range(ND)]   # ce que i sait de j
    taken, found, saved = {}, {}, {}
    world, dup, fresh = np.zeros(N, bool), 0, 0
    share, ngr, tcov, gkey, t = collections.Counter(), [], None, None, 0
    nr = int(Z.reach.sum())
    hd = Z.reach & (Z.ij[:, 0] >= Z.nx // 2) & (Z.ij[:, 1] < Z.ny // 2)     # coin haut droit (image : y vers le bas)
    nhd, thd = int(hd.sum()), None
    K3 = np.ones((3, 3), np.uint8)

    def groups():
        P = np.array([ar.px[c] for c in pos], float)
        A = (np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1]) <= rng)
        A[list(dead)], A[:, list(dead)] = False, False
        out, left = [], set(range(ND)) - dead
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
        a, u = (s & ar.reach).reshape(ar.nx, ar.ny), (ar.reach & ~s).reshape(ar.nx, ar.ny)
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
        E = [k[j][3] for j in range(ND) if k[j][2] == "EXPLORE" and t - k[j][0] < 600]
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
                T.append(("EXPLORE", W[q], None, -300.0))      # aller confirmer un rond vu au lidar
        for c, n in frontiers(seen[i0]):
            x = -p["gs"] * min(n, 30)
            for a in away:
                if a[2] == "EXPLORE" and t - a[0] < p["hold"] and p["lost"]:
                    x += p["lost"] * max(0.0, 1 - dist(ar, c, a[3]) / 300.0) * (1 - (t - a[0]) / p["hold"])
            T.append(("EXPLORE", c, None, x))
        old = {i: (st[i], tgt[i]) for i in av}

        def opp(i, c):                                      # revenir de la base à ma zone à explorer
            if not p.get("opp") or old[i][0] != "EXPLORE":
                return 0.0
            if p.get("ow") and not any(old[j][0] != "EXPLORE" and dist(ar, pos[j], c) < p["ow"] for j in av):
                return 0.0                                  # personne de libre assez près : je le prends
            o = float(ar.bdist[old[i][1]])
            if p["opp"] == 2:                               # sinon, qui ? un drone libre du groupe, ou un parti de la base
                alt = min([float(ar.bdist[c])] + [dist(ar, pos[j], c) for j in av if old[j][0] != "EXPLORE"])
                if dist(ar, pos[i], c) + o <= alt:
                    return 0.0                              # moins cher que de faire venir quelqu'un : je le prends
            return o

        def back(i, c):                                     # px à remonter vers la base avant de redescendre vers c
            d = dist(ar, pos[i], c)
            return max(0.0, 0.5 * (float(ar.bdist[pos[i]]) - float(ar.bdist[c]) + d))
        C = np.array([[dist(ar, pos[i], c) + x + (p["xw"] if k == "GOTO_WOUNDED" and old[i][0] == "EXPLORE" else 0.0)
                       - (60.0 if old[i][0] == k and dist(ar, old[i][1], c) < 60 else 0.0)
                       + (p.get("dfs", 0.0) * back(i, c) if k == "EXPLORE" else 0.0)
                       + (opp(i, c) if k == "GOTO_WOUNDED" else 0.0)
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

    while len(saved) + len(lostw) < nw and t < ar.limit:
        event = t % 25 == 0
        for i in range(ND):
            if i in dead:
                continue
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
        if thd is None and (world & hd).sum() >= 0.95 * nhd:
            thd = t
        if tcov is None and (world & Z.reach).sum() >= 0.99 * nr:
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
        if event or gs != gkey or any(st[i] == "EXPLORE" and pos[i] == tgt[i] for i in range(ND)) \
                or any(st[i] == "IDLE" and busy[i] == t for i in range(ND)):
            for g in gs:
                decide(g)
        gkey = gs
        if rec is not None:
            rec.append(dict(t=t, pos=list(pos), kind=list(st), tgt=list(tgt), A=A.copy(), world=np.packbits(world),
                            own=np.packbits(seen.sum(0) == 1), path=[path(ar, pos[i], st[i], tgt[i]) for i in range(ND)],
                            found=set(found), taken=set(taken), saved=len(saved), know=stat == 2, gone=gone.copy(), q_of=list(q_of)))
        for i in range(ND):
            share[st[i]] += 1
            if busy[i] > t or i in dead:
                continue
            f = (ar.bdist, ar.bpred) if st[i] == "CARRY" else field(ar, tgt[i])
            sp = v[0] if st[i] == "EXPLORE" else v[2] if st[i] == "CARRY" else v[1]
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
            if ar is not Z and Z.killc[pos[i]]:             # entré dans la zone mortelle : mort, et tous le savent
                if log is not None:
                    log.death(t, i, pos[i], st[i])
                dead.add(i)
                tdead.append(t)
                if st[i] == "CARRY":
                    lostw.add(q_of[i])
                elif st[i] == "GOTO_WOUNDED":
                    gone[:, q_of[i]] = False
                st[i], q_of[i], tgt[i] = "DEAD", None, pos[i]
                for j in range(ND):
                    last[j][i] = (t, pos[i], "DEAD", pos[i], None)
                for q in lostw:
                    gone[:, q] = True
        if dead and ar is not Z:                            # la zone est connue : chemins de la vraie carte
            ar = Z
            for i in range(ND):
                if i not in dead and not Z.reach[pos[i]]:   # au bord de la zone : sur la case praticable la plus proche
                    ok = np.flatnonzero(Z.reach)
                    pos[i] = int(ok[np.argmin(np.hypot(*(Z.px[ok] - Z.px[pos[i]]).T))])
                if i not in dead and st[i] != "CARRY" and not np.isfinite(Z.field(tgt[i])[0][pos[i]]):
                    st[i], tgt[i], q_of[i] = "IDLE", pos[i], None
            gkey = None                                     # tout le monde redécide
        if log is not None:
            log.step(t, pos, st, tgt, [W[q] for q in found if q not in taken], float((world & Z.reach).sum()) / nr)
        t += DT
    n = sum(share.values())
    if log is not None:
        cov = float((world & Z.reach).sum()) / nr
        log.result = log.finish(t, list(saved.values()), nw, cov, len(dead),
                                score(Z, saved, cov, len(dead), max(saved.values()) if saved else None))
        log.result["summary"]["explo_double"] = round(100 * dup / max(dup + fresh, 1), 1)
    return dict(found=found, taken=taken, saved=saved, tcov=tcov, thd=thd, dead=len(dead), tdead=tdead, lostw=len(lostw), dup=dup / max(fresh + dup, 1), groups=float(np.mean(ngr)), end=t,
                wait=float(np.mean([taken[q] - found[q] for q in taken])) if taken else 0.0,
                share={k: round(100 * x / n) for k, x in share.items()}, dist=sum(trav))


_A = {}


def job(a):
    name, p, rng, seed = a
    if name not in _A:
        _A[name] = arena(name)
    r = run(_A[name], p, rng=rng, seed=seed)
    s = sorted(r["saved"].values())
    return dict(cost=cost(_A[name], r), last=s[-1] if s else None, mean=float(np.mean(s)) if s else None, n=len(s), nw=len(_A[name].wounded),
                marks=marks(s), tfound=max(r["found"].values()) if r["found"] else None, **{k: r[k] for k in ("dup", "groups", "wait", "tcov", "share", "dead", "thd")})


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
                      f" | tout trouvé {avg(L, 'tfound'):5.0f} | coin HD vu {avg(L, 'thd'):5.0f} | connu->pris {avg(L, 'wait'):4.0f} | exploré en double {100 * avg(L, 'dup'):4.0f} %"
                      f" | groupes {avg(L, 'groups'):.1f} | morts {avg(L, 'dead'):.1f}" + ("" if all(o["n"] == o["nw"] for o in L) else f"  SAUVÉS {[o['n'] for o in L]}/{L[0]['nw']}"))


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


def play_transport(ar, v=SPEED["mesuree"], rec=None, log=None):
    """Modèle A joué dans le temps : tous les blessés et toute la carte connus au pas 0, chaque drone suit sa liste.
    `log` : Logger (journal au format de perf/record_debug.py), blessés connus = ceux pas encore pris."""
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
        if log is not None:
            log.step(t, pos, st, tgt, [W[k] for k in range(len(W)) if k not in taken], 1.0)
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
    ap.add_argument("--log", help="transport : journal au format de perf/record_debug.py, sans vidéo")
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    os.chdir(ROOT)
    load = lambda r: (r, RULES[r]) if r in RULES else (os.path.splitext(os.path.basename(r))[0], json.load(open(r))["p"])
    if a.cmd == "transport" and a.log:
        ar = arena(a.maps[0])
        lg = Logger(ar, f"oracle {a.maps[0]}")
        r = play_transport(ar, SPEED[a.speed], log=lg)
        sv = list(r["saved"].values())
        res = lg.finish(r["end"], sv, len(ar.wounded) + len(ar.lost), 1.0, 0, score(ar, r["saved"], 1.0, 0, max(sv)))
        os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
        with open(a.log, "w") as h:
            json.dump(res, h)
        print(f"écrit {a.log} : sauvés {marks(res['summary']['rescues'])}, dernier {max(sv)}, "
              f"moyen {np.mean(sv):.0f}, score {res['summary']['score']}")
        return
    if a.cmd in ("video", "transport"):
        ar, rec, v = arena(a.maps[0]), [], SPEED[a.speed]
        if a.cmd == "transport":
            r, title = play_transport(ar, v, rec), f"{a.maps[0]}, MODELE ORACLE (tout connu au depart)"
        else:
            n, p = load((a.regle or ["postes + profondeur"])[0])
            g = (a.range or [250.0])[0]
            r, title = run(ar, p, v=v, rng=g, rec=rec), f"{a.maps[0]}, {n}, radio {g:.0f} px"
        video(ar, rec, r, a.out or f"debug_export/modele/{'modele_oracle' if a.cmd == 'transport' else 'modele_essaim'}_{a.maps[0].replace('+', '_')}.mp4", title)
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
