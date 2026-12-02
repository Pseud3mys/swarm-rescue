"""Banc hors ligne de la fusion des couches de carte (gridmap.ChunkedMap.view), sans simulation.

    python perf/fusion_offline.py <bb.npz> <MapClasse> [--rules]

Rejoue le lidar enregistré (tous les --bb-lidar pas) de chaque drone, à sa pose ESTIMÉE, dans le vrai ScanIntegrator : une
couche par drone. Approximations : un scan sur 5 au lieu de 1 sur 2, corps masqués = vraies positions des drones (les
blessés ne le sont pas), poids selon `sig` enregistré. Compare ensuite des règles de fusion à la vraie carte des murs.
"""
import argparse
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf")]


def truth(name):
    """Cases contenant un mur (image des murs du simulateur) et cases loin de tout mur, dans la grille des drones."""
    os.environ["SWARM_DEBUG"] = "0"
    from bench import find_map
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.my_drone_motionless import MyDroneMotionless
    import pyglet
    pyglet.options.dpi_scaling = "real"
    m = find_map(name)(drone_type=MyDroneMotionless, zones_config=(), seed=0)
    m._max_timestep_limit = 1
    GuiSR(the_map=m, draw_interactive=False, headless=True).run()
    img = m.explored_map._map_playground
    img = img[..., 0] if img.ndim == 3 else img
    return img < 128, m._size_area


def layers(bb, size, every=1):
    from swarm_rescue.solutions.swarm.world import WorldModel
    from swarm_rescue.solutions.swarm.config import Params
    from swarm_rescue.solutions.swarm.perception import ScanIntegrator, _mask_bodies
    from swarm_rescue.solutions.swarm.schema import Pose
    z = np.load(bb)
    ang = np.radians(np.linspace(-180, 180, 181))
    p = Params()
    Wm = [WorldModel(i, size, 8, 16) for i in range(10)]
    S = [ScanIntegrator(w, p) for w in Wm]
    C = {k: z[k].reshape(-1, 10) for k in ("est_x", "est_y", "est_th", "sig", "true_x", "true_y", "t")}
    last = [None] * 10
    for q in range(0, len(z["lidar_t"]), every):
        t = int(z["lidar_t"][q])
        r_ = t - 1
        assert int(C["t"][r_, 0]) == t
        for i in range(10):
            x, y, th, sg = (float(C[k][r_, i]) for k in ("est_x", "est_y", "est_th", "sig"))
            L = z["lidar"][q, i].astype(float)
            if not np.isfinite(x) or not np.isfinite(L).any():
                continue
            if last[i] is not None and t - last[i][3] < 10 and np.hypot(x - last[i][0], y - last[i][1]) < 6 \
                    and abs(np.angle(np.exp(1j * (th - last[i][2])))) < np.radians(4):
                continue
            last[i] = (x, y, th, t)
            mask = None
            for j in range(10):
                if j != i and np.isfinite(C["true_x"][r_, j]):
                    dx, dy = C["true_x"][r_, j] - C["true_x"][r_, i], C["true_y"][r_, j] - C["true_y"][r_, i]
                    d = float(np.hypot(dx, dy))
                    if d < 330:
                        mask = _mask_bodies(mask, L, ang, np.arctan2(dy, dx) - th, d, 20.0)
            pose = Pose(x, y, th, cov=np.diag([sg ** 2, sg ** 2, 1e-4]))
            S[i].integrate(pose, L, ang, mask)
        yield t, Wm


def main():
    import cv2
    from dataclasses import replace
    from swarm_rescue.solutions.swarm.config import Params
    from swarm_rescue.solutions.swarm.pathing import PlanGrid
    from swarm_rescue.solutions.swarm.world import WorldModel
    ap = argparse.ArgumentParser()
    ap.add_argument("bb")
    ap.add_argument("map")
    ap.add_argument("--every-snap", type=int, default=500)
    ap.add_argument("--base", type=float, nargs=2, required=True, help="point de départ (zone de retour)")
    ap.add_argument("--cache", required=True, help="fichier .npz des couches reconstruites (lent : fait une seule fois)")
    a = ap.parse_args()
    img, size = truth(a.map)
    if not os.path.exists(a.cache):
        snaps = [(t, np.stack([w.map._layer(i).copy() for i, w in enumerate(Wm)])) for t, Wm in layers(a.bb, size)
                 if t % a.every_snap == 0]
        np.savez_compressed(a.cache, t=[x[0] for x in snaps], L=np.stack([x[1] for x in snaps]))
    z = np.load(a.cache)
    T = None
    print("frontières (vraies + fantômes) par réglage ; fantôme = aucun endroit réel (hors murs) dans l'inconnu voisin")
    for wall, k in ((8, 0.0), (5, 2.0), (8, 1.5), (8, 2.0), (8, 3.0), (12, 2.0)):
        p = replace(Params(), contested_wall=wall, contested_k=k)
        out = []
        for t, Ls in zip(z["t"], z["L"]):
            w = WorldModel(0, size, 8, 16)
            m = w.map
            m.layers = {i: Ls[i].copy() for i in range(len(Ls))}
            m._dirty.update((i, j) for i in range(m.ncx) for j in range(m.ncy))
            if T is None:
                H, W = img.shape
                T = np.zeros((m.W, m.H), bool)
                ys, xs = np.nonzero(img)
                ix, iy = m.world_to_cell(np.stack((xs + 0.5 - W / 2, H / 2 - ys - 0.5), 1))
                T[ix, iy] = True
                near = cv2.dilate(T.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
                _, lab = cv2.connectedComponents((~T).astype(np.uint8), connectivity=4)
                bx, by = (int(v[0]) for v in m.world_to_cell(a.base))
                real = lab == lab[bx, by]
            g = PlanGrid(w, p, np.array(a.base))
            g.solve()
            fr = g.frontiers(p.frontier_min_cells)
            _, ul = cv2.connectedComponents(g.unknown.astype(np.uint8), connectivity=8)
            ph = 0
            for x in fr:
                s = np.zeros(g.unknown.shape, np.uint8)
                s[x.cells] = 1
                ids = np.unique(ul[(cv2.dilate(s, np.ones((3, 3), np.uint8)) > 0) & g.unknown])
                ph += int((np.isin(ul, ids[ids > 0]) & real & ~near).sum() < 3)
            out.append((int(t), len(fr) - ph, ph))
        print(f"mur>={wall:2d} k={k} : vraies {sum(o[1] for o in out):3d} fantômes {sum(o[2] for o in out):3d} |",
              " ".join(f"{o[0]}:{o[1]}+{o[2]}" for o in out))


if __name__ == "__main__":
    main()
