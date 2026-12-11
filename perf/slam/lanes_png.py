"""Voies de circulation hors ligne, sur une carte sauvegardée : routes de pièce à pièce dans les deux sens -> PNG + chiffres.

    python perf/slam/lanes_png.py [debug_export/slam/m02_map.npz] [--pairs 14] [--out voies_m02.png]
    python perf/slam/lanes_png.py --truth MapBouchon01 --out voies_bouchon.png     (vrais murs de la carte)

Pièces = composantes où la place au mur dépasse 45 px (un point par pièce, le plus dégagé), complétées par les points
les plus écartés (--points). Route brute (pl.lanes = False) en large pâle, route après la règle en trait fin. Paires au hasard entre pièces,
aller (rouge) et retour (bleu). Toute la route est faite en 3 px (FINE_LEN levé) pour voir la règle partout.
Fond : carte en log-odds (libre clair, mur sombre) ; vrais murs en rouge léger si l'enregistrement X.npz est à côté
de X_map.npz. Chiffres : écart signé à droite du milieu (rayons en travers de la marche), par largeur de passage.
"""
import argparse
import os
import sys

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "src"))
from swarm_rescue.solutions.agent_slam import route  # noqa: E402
from swarm_rescue.solutions.agent_slam.route import RoutePlanner  # noqa: E402


def ray(occ, org, p, d, res=3.0, mx=90.0):
    k = 0.0
    while k < mx:
        q = np.floor((p + d * k - org) / res).astype(int)
        if q[0] < 0 or q[1] < 0 or q[0] >= occ.shape[0] or q[1] >= occ.shape[1] or occ[q[0], q[1]]:
            return k
        k += res
    return mx


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map", nargs="?", default=os.path.join(ROOT, "debug_export", "slam", "m02_map.npz"))
    ap.add_argument("--pairs", type=int, default=14)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--points", type=int, default=6, help="au moins autant d'extrémités (complétées au plus écarté)")
    ap.add_argument("--out", default="voies_m02.png")
    ap.add_argument("--truth", default=None, help="carte du simulateur : vrais murs au lieu d'une carte sauvegardée")
    a = ap.parse_args()
    if a.truth:
        sys.path.insert(0, os.path.join(ROOT, "perf"))
        from fusion_offline import truth
        wall, size = truth(a.truth)                   # image (lignes = y vers le bas, colonnes = x)
        H, W = wall.shape
        w3 = cv2.resize(wall.astype(np.uint8), (W // 3, H // 3), interpolation=cv2.INTER_AREA) > 0
        L = np.where(w3[::-1].T, 5.0, -3.0).astype(np.float32)          # [ix, iy], y vers le haut
        org = np.array((-W / 2.0, -H / 2.0))
        true_walls = None
    else:
        z = np.load(a.map)
        L, org = z["L"], z["origin"]
        rec = a.map.replace("_map.npz", ".npz")        # enregistrement de la partie : vrais murs (image 1 px)
        true_walls = np.load(rec)["walls"] if rec != a.map and os.path.exists(rec) else None
    route.FINE_LEN = 1e5
    pl = RoutePlanner(org, L.shape, 1.0)
    pl.update(L, None)
    occ = L > 1.0
    clear = cv2.distanceTransform((~occ & (np.abs(L) > 0.3)).astype(np.uint8), cv2.DIST_L2, 5) * 3.0
    n, lab = cv2.connectedComponents((clear >= 45).astype(np.uint8))
    rooms = []
    for k in range(1, n):
        m = lab == k
        if m.sum() < 30:
            continue
        i, j = np.unravel_index(np.argmax(np.where(m, clear, 0)), m.shape)
        rooms.append(org + (np.array((i, j)) + 0.5) * 3.0)
    cand = np.argwhere(clear >= 20)                       # peu de pièces (carte de couloirs) : points les plus écartés
    while len(rooms) < a.points and len(cand):
        P0 = (cand + 0.5) * 3.0 + org
        dmin = np.min([np.linalg.norm(P0 - r, axis=1) for r in rooms], axis=0) if rooms else np.full(len(P0), 1e9)
        rooms.append(P0[int(np.argmax(dmin))])
    rng = np.random.default_rng(a.seed)
    pairs = set()
    while len(pairs) < min(a.pairs, len(rooms) * (len(rooms) - 1) // 2):
        i, j = sorted(rng.choice(len(rooms), 2, replace=False))
        pairs.add((int(i), int(j)))
    routes, offs, wid = [], [], []
    for i, j in sorted(pairs):
        for s, g, col in ((rooms[i], rooms[j], "r"), (rooms[j], rooms[i], "b")):
            pl.plan(s, False)
            f = pl.nearest_reachable(g, 40.0)
            if f is None:
                continue
            pl.lanes = False
            P0 = np.asarray(pl.path(f[1]))                # route brute (avant la règle), tracée pâle
            pl.lanes = True
            P = np.asarray(pl.path(f[1]))
            routes.append((P, col, P0))
            seg = np.diff(P, axis=0)
            for k in range(1, len(P) - 1):
                u = P[k + 1] - P[k - 1]
                nu = np.linalg.norm(u)
                if nu < 1e-6:
                    continue
                u /= nu
                r = np.array((u[1], -u[0]))
                dr, dl = ray(occ, org, P[k], r), ray(occ, org, P[k], -r)
                if dl + dr <= 120 and dr < 90 and dl < 90:
                    offs.append((dl - dr) / 2)
                    wid.append(dl + dr)
    offs, wid = np.array(offs), np.array(wid)
    print(f"{len(rooms)} pièces, {len(routes)} routes, {len(offs)} points en passage <= 120 px")
    for lo, hi in ((0, 45), (45, 60), (60, 75), (75, 90), (90, 121)):
        m = (wid >= lo) & (wid < hi)
        if m.any():
            print(f"  largeur {lo:3d}-{hi:3d} px : n {int(m.sum()):4d}, écart à droite moy {offs[m].mean():5.1f} px, "
                  f"à droite > 3 px {100 * (offs[m] > 3).mean():3.0f} %, à gauche > 3 px {100 * (offs[m] < -3).mean():3.0f} %")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ext = (org[0], org[0] + L.shape[0] * 3.0, org[1], org[1] + L.shape[1] * 3.0)
    img = 0.5 - np.clip(L, -4.0, 4.0) / 8.0                             # log-odds : libre clair, mur sombre, inconnu gris
    fig, ax = plt.subplots(figsize=(L.shape[0] / 25, L.shape[1] / 25), dpi=100)
    ax.imshow(img.T, origin="lower", cmap="gray", vmin=0, vmax=1, extent=ext, interpolation="nearest")
    if true_walls is not None:                                           # vrais murs, en rouge léger par-dessus
        H1, W1 = true_walls.shape
        ov = np.zeros((H1, W1, 4))
        ov[true_walls] = (1.0, 0.0, 0.0, 0.25)
        ax.imshow(ov, origin="upper", extent=(-W1 / 2, W1 / 2, -H1 / 2, H1 / 2), interpolation="nearest")
    for P, col, P0 in routes:
        ax.plot(P0[:, 0], P0[:, 1], col, lw=3.0, alpha=0.15)
        ax.plot(P[:, 0], P[:, 1], col, lw=0.9, alpha=0.85)
        k = len(P) // 2
        if k + 1 < len(P):
            ax.annotate("", P[k + 1], P[k], arrowprops=dict(arrowstyle="->", color=col, lw=1.2))
    for q in rooms:
        ax.plot(q[0], q[1], "go", ms=4)
    ax.set_title("voies : aller rouge, retour bleu ; pâle = route brute, fin = après la règle (rouler à droite)")
    out = a.out if os.path.dirname(a.out) else os.path.join(ROOT, "debug_export", "slam", a.out)
    fig.savefig(out, bbox_inches="tight")
    print("PNG :", out)


if __name__ == "__main__":
    main()
