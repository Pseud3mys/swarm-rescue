"""Tâches invisibles : blessés connus et frontières que le choix des tâches (gonflage normal) ne voit pas, alors qu'un chemin
existe au gonflage serré (inflate_cells_tight). Le drone ne les propose jamais, et rien ne le montre dans une vidéo.

    python perf/inatteignables.py <bb.npz> [<bb.npz> ...]   (bb enregistrée avec --bb-maps-all)

Lit la carte fusionnée de chaque drone (record_debug --bb-maps-all) et le journal log_*.json voisin (blessés connus, union des
drones, tous les 10 pas). Compte, par instantané et par drone vivant : blessés sans chemin normal mais avec chemin serré ;
frontières en plus au gonflage serré. Limites : murs disputés (couches séparées) non rejoués, donc frontières un peu surestimées.
"""
import argparse
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
SIZES = {"M02": (1113, 750), "F01": (1700, 1100), "F02": (1700, 1100), "F03": (1700, 1100)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bb", nargs="+")
    ap.add_argument("--min-t", type=int, default=250)
    a = ap.parse_args()
    from swarm_rescue.solutions.swarm.config import Params
    from swarm_rescue.solutions.swarm.pathing import PlanGrid
    from swarm_rescue.solutions.swarm.world import WorldModel
    p = Params()
    for f in a.bb:
        z = np.load(f)
        L = json.load(open(os.path.join(os.path.dirname(f), os.path.basename(f).replace("bb_", "log_").replace(".npz", ".json"))))
        W = {q[0]: q[1] for q in L["wounded"]}
        size = next(v for k, v in SIZES.items() if k in os.path.basename(f).upper())
        t, d = z["t"], z["drone"]
        n = wn = wb = extra = 0
        ex = []
        for s, tt in enumerate(z["maps_all_t"]):
            if tt < a.min_t:
                continue
            for i in range(z["maps_all"].shape[1]):
                k = np.nonzero((t == tt) & (d == i))[0]
                if z["known_all"][s, i, 0] < 0 or not len(k) or not np.isfinite(z["est_x"][k[0]]) or z["carry"][k[0]] > 0:
                    continue
                w = WorldModel(i, size, 8, 16)
                M = z["maps_all"][s, i]
                w.map._layer(0)[:M.shape[0], :M.shape[1]] = M
                w.map._dirty.update((x, y) for x in range(w.map.ncx) for y in range(w.map.ncy))
                xy = np.array((z["est_x"][k[0]], z["est_y"][k[0]]))
                g1, g0 = PlanGrid(w, p, xy), PlanGrid(w, p, xy, inflate=p.inflate_cells_tight)
                g1.solve()
                g0.solve()
                n += 1
                for q in W.get(int(tt) // 10 * 10, []):
                    wn += 1
                    if np.isfinite(g0.cost_to(np.array(q, float))) and not np.isfinite(g1.cost_to(np.array(q, float))):
                        wb += 1
                        ex.append((int(tt), i, tuple(q)))
                extra += max(len(g0.frontiers(p.frontier_min_cells)) - len(g1.frontiers(p.frontier_min_cells)), 0)
        print(f"{os.path.basename(f)[3:-4]:38s} | grilles (drone, instantané) {n:4d} | blessés connus examinés {wn:5d}, sans chemin "
              f"normal mais avec chemin serré {wb:3d} | frontières en plus au gonflage serré {extra:4d} | exemples {ex[:4]}")


if __name__ == "__main__":
    main()
