"""Route en deux passes contre un Dijkstra sur toute la grille 6 px : temps et longueur des routes.

    python perf/slam/route_bench.py

Carte : les vrais murs des parties enregistrées (debug_export/slam/*.npz), tout connu (pire cas), plus la finale
répétée 2 x 2 à la taille de MapGrande01.
"""
import math
import os
import sys
import time

import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "src"))
from swarm_rescue.solutions.agent_slam.route import CELL, RoutePlanner, cost_of   # noqa: E402


def load(name):
    z = np.load(os.path.join(ROOT, "debug_export", "slam", name + ".npz"))
    w = z["walls"].astype(np.uint8)                       # image 1 px, ligne 0 en haut
    W, H = w.shape[1], w.shape[0]
    small = cv2.resize((w * 255)[::-1], (W // 3, H // 3), interpolation=cv2.INTER_AREA)
    return np.where(small.T > 40, 3.0, -2.0).astype(np.float32)


def full_dijkstra(P, start):
    """Référence : une passe sur toute la grille 6 px."""
    w, h = P.n6
    cost = cost_of(P.occ[:w, :h], P.known[:w, :h], P.clear[:w, :h], False).ravel()
    idx = np.arange(w * h).reshape(w, h)
    rows, cols, vals = [], [], []
    for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
        a = idx[:w - dx, max(-dy, 0):h - max(dy, 0)].ravel()
        b = idx[dx:, max(dy, 0):h - max(-dy, 0)].ravel()
        v = 0.5 * math.hypot(dx, dy) * (cost[a] + cost[b])
        rows += [a, b]
        cols += [b, a]
        vals += [v, v]
    G = csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(w * h, w * h))
    s = P.cell(start)
    return dijkstra(G, indices=s[0] * h + s[1]).reshape(w, h)


def run(name, L):
    P = RoutePlanner((0.0, 0.0), L.shape, 1.0)
    t = time.perf_counter()
    P.update(L)
    P.plan((0.0, 0.0), False)
    build = time.perf_counter() - t
    rng = np.random.default_rng(1)
    free = np.argwhere((P.clear[:P.n6[0], :P.n6[1]] > 30))
    start = P.center(*free[len(free) // 7])
    tp, tf, td, ratio, miss = [], [], [], [], 0
    for _ in range(5):
        t = time.perf_counter()
        P.plan(start, False)
        tp.append(time.perf_counter() - t)
    t = time.perf_counter()
    D = full_dijkstra(P, start)
    td.append(time.perf_counter() - t)
    for ix, iy in free[rng.integers(0, len(free), 60)]:
        if not np.isfinite(D[ix, iy]) or D[ix, iy] > 1e4 or D[ix, iy] < 20:
            continue
        found = P.nearest_reachable(P.center(ix, iy), 6.0)
        if found is None:
            miss += 1
            continue
        ratio.append(found[0] / D[found[1]])
        t = time.perf_counter()
        P.path(found[1])
        tf.append(time.perf_counter() - t)
    r = np.array(ratio)
    print(f"{name:12s} {L.shape[0] * 3}x{L.shape[1] * 3} : tout construire {1e3 * build:.0f} ms | passe 1 "
          f"{1e3 * np.median(tp):.1f} ms | passe 2 {1e3 * np.median(tf):.1f} ms (max {1e3 * max(tf):.0f}) | "
          f"une passe 6 px {1e3 * td[0]:.0f} ms | coût passe 1 / optimum {np.median(r):.3f} "
          f"(p95 {np.percentile(r, 95):.3f}), {len(r)} cibles, {miss} manquées")


if __name__ == "__main__":
    for n in ("i01", "m02", "f01", "f02"):
        if os.path.exists(os.path.join(ROOT, "debug_export", "slam", n + ".npz")):
            run(n, load(n))
    big = load("f02")
    run("grande (f02 x4)", np.tile(big, (2, 2)))
