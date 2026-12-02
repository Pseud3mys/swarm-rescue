"""Retard et divergence des cartes entre drones (boîte noire enregistrée avec record_debug --bb --bb-maps-all).

    python perf/map_lag.py debug_export/<dossier>/bb_<partie>.npz [--size 1700 1100] [--from 0]

Pour chaque instantané (tous les --bb-map pas) et chaque drone :
  - retard : somme sur les origines o de (plus grande version connue de o dans l'essaim) - (ma version de o) : tuiles de
    carte publiées que je n'ai pas encore ;
  - frontières : nombre de frontières (pathing.frontiers) sur MA carte, depuis ma position (exploration en double
    possible si je suis seul à les voir) ;
  - diff : cases dont la classe (libre / inconnu / mur) diffère de la carte du drone le plus à jour.
Une frontière vue par un drone et pas par le plus à jour = retard de carte (il lui manque des tuiles) ou carte qui
diverge (couches contradictoires, murs érodés).
"""
from __future__ import annotations

import argparse
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))

SIZES = {"M01": (1113, 750), "M02": (1113, 750), "F01": (1700, 1100), "F02": (1700, 1100), "F03": (1700, 1100)}


def _cls(v):
    return np.where(v >= 5, 1, np.where(v <= -3, -1, 0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bb")
    ap.add_argument("--size", type=int, nargs=2, default=None, help="taille de la carte (px), sinon tirée du nom")
    ap.add_argument("--from", dest="t0", type=int, default=0)
    a = ap.parse_args()
    from swarm_rescue.solutions.swarm.world import WorldModel
    from swarm_rescue.solutions.swarm.config import Params
    from swarm_rescue.solutions.swarm.pathing import PlanGrid
    z = np.load(a.bb)
    if "maps_all" not in z.files:
        sys.exit("pas de cartes par drone : relancer record_debug avec --bb --bb-maps-all")
    size = a.size
    if size is None:
        base = os.path.basename(a.bb).upper()
        size = next((v for k, v in SIZES.items() if k in base), None)
        if size is None:
            sys.exit("taille de carte inconnue : --size W H")
    p = Params()
    M, K, T = z["maps_all"], z["known_all"], z["maps_all_t"]
    t, dr = z["t"], z["drone"]
    n = M.shape[1]
    print("pas   | par drone : retard de versions / frontières / cases qui diffèrent du plus à jour")
    for s in range(len(T)):
        if T[s] < a.t0:
            continue
        alive = [i for i in range(n) if K[s, i, 0] >= 0]
        if not alive:
            continue
        top = K[s, alive].max(axis=0)
        lag = {i: int((top - K[s, i]).clip(min=0).sum()) for i in alive}
        ref = min(alive, key=lambda i: lag[i])
        cref = _cls(M[s, ref].astype(int))
        cells = []
        for i in alive:
            w = WorldModel(i, tuple(size), 8, 16)
            w.map._layer(i)[:M.shape[2], :M.shape[3]] = M[s, i]
            w.map._dirty.update((x, y) for x in range(w.map.ncx) for y in range(w.map.ncy))
            sel = (dr == i) & (t == T[s])
            xy = (float(z["est_x"][sel][0]), float(z["est_y"][sel][0])) if sel.any() else (0.0, 0.0)
            g = PlanGrid(w, p, np.array(xy))
            g.solve()
            nf = len(g.frontiers(p.frontier_min_cells))
            diff = int((_cls(M[s, i].astype(int)) != cref).sum())
            cells.append(f"D{i} {lag[i]:4d}/{nf:2d}/{diff:4d}")
        print(f"{int(T[s]):5d} | " + "  ".join(cells))


if __name__ == "__main__":
    main()
