"""Première génération du modèle (02/12). Sert encore pour le MODÈLE ORACLE (partie A, fonction utilisée par
perf/modele/monde.borne) et les vitesses mesurées SPEED. Noms : docs/ESSAIM_ETAT.md.

Référence « presque optimale » d'une carte, SANS simulateur : vrais murs, trajectoires parfaites, radio parfaite, aucun
bouchon. Sert à savoir ce qu'une carte permet, et à comparer des règles en quelques secondes.

    python perf/reference.py MapFinal_2025_26_02 [--zones] [--speed bonne mesuree] [--k 2 3 4] [--log partie.json]

A. TRANSPORT SEUL : carte et blessés connus au pas 0, 10 drones au départ. Les allers-retours rangés pour finir au plus tôt,
   et la borne inférieure du dernier sauvetage (aucun agent ne fait mieux à cette vitesse).
B. EXPLORER ET RAMENER : 10 drones partagés. Le lidar (300 px, ligne de vue) découvre la carte et montre des objets ronds ;
   un blessé est CONFIRMÉ quand un drone le voit à SEM px ou moins : l'explorateur qui voit un rond va s'en approcher.
     plan  = carte connue d'avance, tournées de points de vue optimisées (recuit) : quasi-optimum de la couverture ;
     front = carte inconnue, frontières les plus proches réparties entre explorateurs.
   Règles de transport : POLICIES (c'est là qu'on ajoute une idée à tester).
Approximations : blessés immobiles à leur position de départ ; aucun faux blessé (les vrais drones et murs ronds ne trompent
personne) ; le chemin est le vrai plus court même par de l'inconnu ; HAND pas pour saisir et pour déposer ; avec --zones, la
zone mortelle est connue et contournée, les zones sans radio et sans GPS ne changent rien.
Sortie : tableau, et debug_export/reference/<carte>_<vitesse>.json (découvertes, ordre des sauvetages).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import cv2
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf")]

RES, RADIUS, DT, HAND, ND = 8, 13.0, 5, 10, 10
LIDAR = 300
SEM = 130            # portée sûre du sémantique : 35 rayons sur 360 degrés, donc 24 px entre rayons (un blessé) à 134 px
SPEED = {"bonne": (3.8, 3.8, 3.0),       # explorer, aller chercher, porter (px/pas) : 95 % de v_cruise et v_carry
         "mesuree": (3.3, 3.4, 2.4)}     # moyennes M02, F01, F02, F03 du 2026-12-02 (freinages et attentes compris)
# nom : (où attendent les libres, qui prend le blessé, choix du blessé, nb connus avant de partir, réserve au front)
POLICIES = {
    "trouveur ramène, libres à la base": ("base", "trouveur", "pres", 1, 0),
    "explorateur continue, libres à la base": ("base", "libre", "pres", 1, 0),
    "peloton, plus proche": ("front", "libre", "pres", 1, 0),
    "peloton, plus loin de la base": ("front", "libre", "loin", 1, 0),
    "peloton, trajet à vide évité": ("front", "libre", "evite", 1, 0),
    "peloton, trajet évité, réserve de 2": ("front", "libre", "evite", 1, 2),
    "peloton, attendre 5 connus": ("front", "libre", "evite", 5, 0),
    "peloton, attendre 10 connus": ("front", "libre", "evite", 10, 0),
}


class Arena:
    def __init__(self, name, zones):
        os.environ["SWARM_DEBUG"] = "0"
        from bench import find_map
        from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
        from swarm_rescue.solutions.my_drone_motionless import MyDroneMotionless
        import pyglet
        pyglet.options.dpi_scaling = "real"
        m = find_map(name)(drone_type=MyDroneMotionless, zones_config=(), seed=0)
        self.limit = m._max_timestep_limit
        m._max_timestep_limit = 1                           # un pas, drones immobiles : seulement pour l'image des murs
        GuiSR(the_map=m, draw_interactive=False, headless=True).run()
        img = m.explored_map._map_playground
        wall = (img[..., 0] if img.ndim == 3 else img) < 128
        H, W = wall.shape
        self.off = np.array((W / 2, H / 2))
        self.nx, self.ny = W // RES, H // RES
        (rx, ry), (sw, sh) = m._rescue_center_pos[0], (m._rescue_center.width, m._rescue_center.height)
        box = np.zeros((H, W), np.uint8)                    # le centre de secours est un obstacle : on le touche
        box[max(int(H / 2 - ry - sh / 2), 0):int(H / 2 - ry + sh / 2), max(int(rx - sw / 2 + W / 2), 0):int(rx + sw / 2 + W / 2)] = 1
        self.opaque = wall | (box > 0)
        cx, cy = np.arange(self.nx) * RES + RES // 2, np.arange(self.ny) * RES + RES // 2
        ok = cv2.distanceTransform((~self.opaque).astype(np.uint8), cv2.DIST_L2, 5)[np.ix_(cy, cx)].T >= RADIUS
        self.kill = None
        if zones and getattr(m, "_kill_zone", None) is not None:
            (kx, ky), kz = m._kill_zone_pos[0], m._kill_zone
            gx, gy = np.meshgrid(cx - W / 2, H / 2 - cy, indexing="ij")
            ok &= ~((abs(gx - kx) < kz.width / 2 + 20) & (abs(gy - ky) < kz.height / 2 + 20))
            self.kill = (kx, ky)
        idx = np.arange(self.nx * self.ny).reshape(self.nx, self.ny)
        R, C, D = [], [], []                                # graphe à 16 voisins (longueurs justes à 3 % près)
        for dx, dy, mid in ((1, 0, ()), (0, 1, ()), (1, 1, ((1, 0), (0, 1))), (1, -1, ((1, 0), (0, -1))),
                            (2, 1, ((1, 0), (1, 1))), (1, 2, ((0, 1), (1, 1))),
                            (2, -1, ((1, 0), (1, -1))), (1, -2, ((0, -1), (1, -1)))):
            i, j = np.meshgrid(np.arange(self.nx - dx), np.arange(max(0, -dy), self.ny - max(0, dy)), indexing="ij")
            k = ok[i, j] & ok[i + dx, j + dy]
            for a, b in mid:
                k = k & ok[i + a, j + b]
            R.append(idx[i, j][k]); C.append(idx[i + dx, j + dy][k])
            D.append(np.full(int(k.sum()), RES * math.hypot(dx, dy)))
        self.g = coo_matrix((np.concatenate(D), (np.concatenate(R), np.concatenate(C))), shape=(idx.size,) * 2).tocsr()
        self.ij = np.stack(np.unravel_index(np.arange(idx.size), idx.shape), 1)
        self.px = self.ij * RES + RES // 2
        self._f, self._v = {}, {}
        self.reach = ok.ravel()
        s0 = self.cell(m._drones_pos[0][0])[0]
        self.reach = np.isfinite(self.field(s0)[0])
        self.starts = [self.cell(p[0])[0] for p in m._drones_pos[:ND]]
        bd = cv2.distanceTransform(1 - box, cv2.DIST_L2, 5)[np.ix_(cy, cx)].T.ravel()
        src = np.flatnonzero(self.reach & (bd < RADIUS + 1.5 * RES))
        if not len(src):
            raise SystemExit("centre de secours inatteignable dans ce modèle")
        self.bdist, self.bpred, _ = dijkstra(self.g, directed=False, indices=src, return_predecessors=True, min_only=True)
        self.wounded, self.lost = [], []                    # (n°, case, position)
        for q, p in enumerate(m._wounded_persons_pos):
            p = p if np.ndim(p[0]) == 0 else p[0]
            c, d = self.cell(p)
            y, x = int(np.clip(H / 2 - p[1], 0, H - 1)), int(np.clip(p[0] + W / 2, 0, W - 1))
            (self.lost if d > 45 or box[y, x] else self.wounded).append((q, c, tuple(p)))

    def cell(self, xy):
        """(case praticable la plus proche, distance)."""
        ok = np.flatnonzero(self.reach)
        d = np.hypot(self.px[ok, 0] - (xy[0] + self.off[0]), self.px[ok, 1] - (self.off[1] - xy[1]))
        k = int(np.argmin(d))
        return int(ok[k]), float(d[k])

    def field(self, c):
        """(distance, case suivante) vers c depuis partout."""
        if c not in self._f:
            d, p = dijkstra(self.g, directed=False, indices=c, return_predecessors=True)
            self._f[c] = (d.astype(np.float32), p.astype(np.int32))
        return self._f[c]

    def see(self, c, rng=LIDAR):
        """Cases en ligne de vue depuis c, à rng px au plus."""
        if (c, rng) not in self._v:
            x, y = self.px[c]
            a = np.linspace(0, 2 * math.pi, 300, endpoint=False)[:, None]
            r = np.arange(0, rng + 1, 4)[None]
            X, Y = np.rint(x + r * np.cos(a)).astype(int), np.rint(y + r * np.sin(a)).astype(int)
            H, W = self.opaque.shape
            hit = (X < 0) | (X >= W) | (Y < 0) | (Y >= H) | self.opaque[np.clip(Y, 0, H - 1), np.clip(X, 0, W - 1)]
            vis = np.cumsum(hit, 1) == 0
            i, j = X[vis] // RES, Y[vis] // RES
            k = (i < self.nx) & (j < self.ny)
            n = self.ij[c] + np.array([(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)])   # ses voisines (rayons discrets)
            n = n[(n[:, 0] >= 0) & (n[:, 0] < self.nx) & (n[:, 1] >= 0) & (n[:, 1] < self.ny)]
            n = n[:, 0] * self.ny + n[:, 1]
            self._v[c, rng] = np.union1d(i[k] * self.ny + j[k], n[self.reach[n]])
        return self._v[c, rng]


def transport(ar, v, iters=20000, seed=0, nd=ND):
    """Modèle A : allers-retours indépendants, nd drones identiques (plus longs d'abord, puis échanges)."""
    tr = np.array([ar.bdist[c] / v[1] + ar.bdist[c] / v[2] + 2 * HAND for _, c, _ in ar.wounded])
    S = lambda L: float(sum(tr[j] for j in L))
    load = [[] for _ in range(nd)]
    for i in np.argsort(-tr):
        min(load, key=S).append(int(i))
    rng = np.random.default_rng(seed)
    for _ in range(iters):
        a, b = max(range(nd), key=lambda k: S(load[k])), int(rng.integers(nd))
        if a == b or not load[a]:
            continue
        A, B, j = list(load[a]), list(load[b]), int(rng.integers(len(load[b]) + 1))
        x = A.pop(int(rng.integers(len(A))))
        if j < len(B):
            A.append(B.pop(j))
        B.append(x)
        if max(S(A), S(B)) < max(S(load[a]), S(load[b])) - 1e-9:
            load[a], load[b] = A, B
    ends = sorted(float(e) for L in load for e in np.cumsum(sorted(tr[j] for j in L)))
    return tr, ends, max(float(tr.max()), float(tr.sum()) / nd), [sorted(L, key=lambda j: tr[j]) for L in load]


def viewpoints(ar):
    """Points de vue (réseau de 32 px) choisis un par un jusqu'à voir toutes les cases praticables visibles au lidar."""
    cand = [int(c) for c in np.flatnonzero(ar.reach) if not (ar.ij[c] % 4).any()]
    M = np.zeros((len(cand), ar.nx * ar.ny), bool)
    for i, c in enumerate(cand):
        M[i, ar.see(c)] = True
    allv = ar.reach.copy()
    left, out = allv & M.any(0), []
    while left.any():
        i = int(np.argmax(M[:, left].sum(1)))
        out.append(cand[i])
        left &= ~M[i]
    left = allv & ~M.any(0)                                 # recoins vus d'aucun point du réseau : y aller
    while left.any():
        c = int(np.flatnonzero(left)[0])
        out.append(c)
        left[ar.see(c)] = False
    return out, allv


def tours(ar, vp, k, seed=0, iters=40000):
    """k tournées ouvertes depuis le départ passant par tous les points de vue : la plus longue aussi courte que possible."""
    P = [ar.starts[0]] + vp
    D = np.array([[ar.field(a)[0][b] for b in P] for a in P])
    L = lambda T: float(sum(D[a, b] for a, b in zip([0] + T[:-1], T)))
    T = [[] for _ in range(k)]
    for i in sorted(range(1, len(P)), key=lambda i: -D[0, i]):
        _, t, j = min((L(T[t][:j] + [i] + T[t][j:]), t, j) for t in range(k) for j in range(len(T[t]) + 1))
        T[t].insert(j, i)
    rng = np.random.default_rng(seed)
    ln = [L(t) for t in T]
    E = lambda q: max(q) + 0.05 * sum(q)
    cur = best = E(ln)
    bt = [list(t) for t in T]
    for it in range(iters):
        temp = 60.0 * (1 - it / iters) + 0.1
        a = int(np.argmax(ln)) if rng.random() < .6 else int(rng.integers(k))
        b = int(rng.integers(k))
        if not T[a]:
            continue
        A = list(T[a])
        if a == b:
            i, j = sorted(int(x) for x in rng.integers(0, len(A) + 1, 2))
            A[i:j] = A[i:j][::-1]
            B = A
        else:
            B, i, n = list(T[b]), int(rng.integers(len(A))), int(rng.integers(1, 4))
            seg = A[i:i + n]
            del A[i:i + n]
            j = int(rng.integers(len(B) + 1))
            B[j:j] = seg if rng.random() < .5 else seg[::-1]
        q = list(ln)
        q[a], q[b] = L(A), L(B)
        e = E(q)
        if e < cur or rng.random() < math.exp((cur - e) / temp):
            T[a], T[b], ln, cur = A, B, q, e
            if e < best:
                best, bt = e, [list(t) for t in T]
    return [[P[i] for i in t] for t in bt]


def play(ar, v, allv, k, pol, plan=None):
    """Modèle B, par pas de DT. plan : tournées (carte connue) ; None : frontières (carte inconnue)."""
    where, who, rule, K, reserve = pol
    pos, st, tgt, own = list(ar.starts), ["libre"] * ND, [None] * ND, [None] * ND   # libre, explo, va, porte
    acc, busy, dist = [0.0] * ND, [0] * ND, [0.0] * ND
    seen = np.zeros(ar.nx * ar.ny, bool)
    tour = [list(x) for x in plan] if plan else None
    W = [c for _, c, _ in ar.wounded]
    near = [set(int(x) for x in ar.see(c, SEM)) for c in W]   # d'où le sémantique confirme le blessé
    rond, found, taken, saved = {}, {}, {}, {}                # vu au lidar, confirmé, pris en charge, sauvé
    total, cov, done, t = int(allv.sum()), [], None, 0
    D = lambda i, c: float(ar.field(c)[0][pos[i]])

    def frontier():
        s, u = (seen & ar.reach).reshape(ar.nx, ar.ny), (allv & ~seen).reshape(ar.nx, ar.ny)
        f = (s & (cv2.dilate(u.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)).astype(np.uint8)
        n, lab = cv2.connectedComponents(f)
        out = []
        for q in range(1, n):
            c = np.flatnonzero((lab == q).ravel())
            if len(c) >= 3:
                out.append((int(c[np.argmin(((ar.ij[c] - ar.ij[c].mean(0)) ** 2).sum(1))]), len(c)))
        return out or [(int(np.flatnonzero(u.ravel())[0]), 1)]

    while len(saved) < len(W) and t < 2 * ar.limit:
        for i in range(ND):
            seen[ar.see(pos[i])] = True
        for q, c in enumerate(W):
            if q not in rond and seen[c]:
                rond[q] = t
            if q not in found and any(p in near[q] for p in pos):
                found[q] = t
                rond.setdefault(q, t)
                if who == "trouveur":                       # le plus proche le ramène (un autre reprendra sa tournée)
                    e = [i for i in range(ND) if st[i] in ("explo", "libre")]
                    if e:
                        i = min(e, key=lambda i: D(i, c))
                        st[i], tgt[i], own[i], taken[q] = "va", q, None, t
        n = int((seen & allv).sum())
        cov.append(n / total)
        doubt = [q for q in rond if q not in found]         # ronds à aller confirmer
        if done is None and n >= 0.99 * total and len(found) == len(W):   # l'agent, lui, finirait la carte
            done = t
            for i in range(ND):
                if st[i] == "explo":
                    st[i], own[i] = "libre", None
        if tour is not None:                                # points de vue devenus inutiles : sautés
            for T in tour:
                T[:] = [c for c in T if (allv[ar.see(c)] & ~seen[ar.see(c)]).any()]
            for a, T in enumerate(tour):                    # tournée finie : la moitié de la plus longue (sa fin)
                big = max(tour, key=len)
                if not T and len(big) >= 2:
                    T[:] = big[len(big) - len(big) // 2:]
                    del big[len(big) - len(big) // 2:]
        # ---- transport
        kn = [q for q in found if q not in taken]
        fr = [i for i in range(ND) if st[i] == "libre" and busy[i] <= t]
        if kn and fr and (len(kn) >= K or done is not None or len(found) == len(W)):
            key = {"pres": lambda x: x[2], "loin": lambda x: (-x[3], x[2]), "evite": lambda x: x[2] - x[3]}[rule]
            while kn and fr:
                av = fr
                if reserve and done is None:
                    f = [i for i in fr if ar.bdist[pos[i]] > 250]
                    av = [i for i in fr if i not in f] + f[reserve:]
                    if not av:
                        break
                i, q, _, _ = min(((i, q, D(i, W[q]), float(ar.bdist[W[q]])) for i in av for q in kn), key=key)
                st[i], tgt[i], taken[q] = "va", q, t
                kn.remove(q)
                fr.remove(i)
        # ---- exploration : k explorateurs tant que ce n'est pas fini
        sent = set()
        if done is None:
            fl = [i for i in range(ND) if st[i] == "libre" and busy[i] <= t]
            if tour is not None:
                held = [own[i] for i in range(ND) if st[i] == "explo"]
                for a, T in enumerate(tour):
                    if T and a not in held and fl:
                        i = min(fl, key=lambda i: D(i, T[0]))
                        fl.remove(i)
                        st[i], own[i] = "explo", a
                ex = []
                for i in range(ND):
                    if st[i] == "explo":
                        if tour[own[i]]:
                            tgt[i] = tour[own[i]][0]
                            ex.append(i)
                        else:
                            st[i], own[i] = "libre", None
            else:
                ex = [i for i in range(ND) if st[i] == "explo"]
                if t % 25 == 0 or len(ex) < k or any(pos[i] == tgt[i] for i in ex):
                    F = frontier() if n < total else []
                    while len(ex) < k and fl and F:
                        i = min(fl, key=lambda i: min(D(i, f) for f, _ in F))
                        fl.remove(i)
                        ex.append(i)
                        st[i] = "explo"
                    todo, rem = list(ex), list(F)
                    while todo and rem:
                        i, f = min(((i, f) for i in todo for f in rem), key=lambda x: D(x[0], x[1][0])
                                   - 4.0 * min(x[1][1], 20) - (40 if tgt[x[0]] == x[1][0] else 0))
                        tgt[i] = f[0]
                        todo.remove(i)
                        rem = [g for g in rem if ar.field(f[0])[0][g[0]] > 60]
                    for i in todo:
                        st[i] = "libre"
                        ex.remove(i)
            used = set()                                    # un rond à confirmer : le drone disponible le plus proche y va
            for q in doubt:
                e = [i for i in range(ND) if st[i] in ("explo", "libre") and busy[i] <= t and i not in used]
                if e:
                    i = min(e, key=lambda i: D(i, W[q]))
                    used.add(i)
                    if st[i] == "explo":
                        tgt[i] = W[q]
                    else:                                   # drone libre : il y va sans devenir explorateur
                        sent.add(i)
                        acc[i] = move(ar, pos, i, ar.field(W[q]), v[1] * DT + acc[i], 0.0, dist)
        # ---- déplacements
        ex = [i for i in range(ND) if st[i] == "explo"]
        for i in range(ND):
            if busy[i] > t or i in sent:
                continue
            stop = 0.0
            if st[i] == "explo":
                f, sp = ar.field(tgt[i]), v[0]
            elif st[i] == "va":
                f, sp = ar.field(W[tgt[i]]), v[1]
            elif st[i] == "porte":
                f, sp = (ar.bdist, ar.bpred), v[2]
            elif where == "front" and ex:                   # peloton : 100 px derrière l'explorateur attribué
                f, sp, stop = ar.field(pos[ex[i % len(ex)]]), v[1], 100.0
            else:
                continue
            acc[i] = move(ar, pos, i, f, acc[i] + sp * DT, stop, dist)
            if st[i] == "va" and pos[i] == W[tgt[i]]:
                st[i], busy[i] = "porte", t + HAND
            elif st[i] == "porte" and f[1][pos[i]] < 0:
                saved[tgt[i]] = t + HAND
                st[i], busy[i] = "libre", t + HAND
        t += DT
    cov = np.array(cov)
    return dict(found=found, taken=taken, saved=saved, t99=done, dist=sum(dist),
                t90=int(np.argmax(cov >= .9)) * DT if (cov >= .9).any() else None)


def move(ar, pos, i, f, budget, stop, dist):
    """Avance le drone i le long du champ f ; retour : reste de déplacement à reporter."""
    while True:
        n = int(f[1][pos[i]])
        if n < 0 or f[0][pos[i]] <= stop:
            return 0.0
        s = float(f[0][pos[i]] - f[0][n])
        if s > budget:
            return budget
        budget -= s
        dist[i] += s
        pos[i] = n


def marks(s):
    s = sorted(int(x) for x in s)
    return " / ".join(str(x) for x in [s[n - 1] if len(s) >= n else "-" for n in (5, 10, 15)] + [s[-1] if s else "-"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("map")
    ap.add_argument("--zones", action="store_true", help="contourner la zone mortelle")
    ap.add_argument("--speed", nargs="+", choices=list(SPEED), default=["bonne"])
    ap.add_argument("--k", type=int, nargs="+", default=[2, 3, 4, 6])
    ap.add_argument("--log", help="log_*.json d'une vraie partie, pour comparer")
    a = ap.parse_args()
    os.chdir(ROOT)
    ar = Arena(a.map, a.zones)
    print(f"{a.map} : {len(ar.wounded)} blessés atteignables, exclus {[(q, p) for q, _, p in ar.lost]}, limite {ar.limit} pas, "
          f"zone mortelle {ar.kill}. Colonnes : 5e / 10e / 15e / dernier")
    if a.log:
        r = json.load(open(a.log))["summary"]["rescues"]
        print(f"  partie réelle : sauvés {marks(r)} ({len(r)})")
    vp, allv = viewpoints(ar)
    ids = [w[0] for w in ar.wounded]
    os.makedirs("debug_export/reference", exist_ok=True)
    for sp in a.speed:
        v = SPEED[sp]
        tr, ends, lb, _ = transport(ar, v)
        print(f"\nVitesse {sp} {v}\nA transport seul : sauvés {marks(ends)} ; borne inférieure du dernier {lb:.0f} ; "
              f"aller-retour le plus long {tr.max():.0f}, travail total {tr.sum():.0f} pas-drone")
        out = dict(map=a.map, zones=a.zones, speed=v, trips=dict(zip(ids, map(float, tr))), transport_ends=ends, runs=[])
        for k in a.k:
            T = tours(ar, vp, k)
            for mode, pl in (("plan", T), ("front", None)):
                for n, pol in POLICIES.items():
                    r = play(ar, v, allv, k, pol, pl)
                    out["runs"].append(dict(k=k, mode=mode, policy=n, t90=r["t90"], t99=r["t99"], dist=r["dist"],
                                            found={ids[q]: x for q, x in r["found"].items()},
                                            saved=[(ids[q], x) for q, x in sorted(r["saved"].items(), key=lambda z: z[1])]))
        print(f"B explorer et ramener ({len(vp)} points de vue) : meilleur nombre d'explorateurs k de chaque règle (dernier sauvetage)")
        for mode in ("plan", "front"):
            print("  carte connue" if mode == "plan" else "  carte inconnue")
            for n in POLICIES:
                R = [r for r in out["runs"] if r["mode"] == mode and r["policy"] == n]
                R = [r for r in R if len(r["saved"]) == len(ids)] or R
                r = min(R, key=lambda r: r["saved"][-1][1])
                e = [x for _, x in r["saved"]]
                print(f"    {n:39s} k={r['k']} exploré 90 % {r['t90']}, tout trouvé {r['t99']} | confirmés {marks(r['found'].values()):25s}"
                      f" | sauvés {marks(e):25s} moyenne {np.mean(e):.0f}" + ("" if len(e) == len(ids) else f"  INCOMPLET {len(e)}"))
        f = f"debug_export/reference/{a.map}{'_zones' if a.zones else ''}_{sp}.json"
        with open(f, "w", encoding="utf-8") as h:
            json.dump(out, h, indent=1, default=float)
        print("écrit", f)


if __name__ == "__main__":
    main()
