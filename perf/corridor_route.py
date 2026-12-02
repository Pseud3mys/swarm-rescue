"""Route dans un couloir étroit synthétique (hors ligne) : le chemin zigzague-t-il ? Quelques largeurs de couloir (en
cases libres de 8 px) et bords irréguliers comme en vrai.

    python perf/corridor_route.py
"""
import os
import sys


import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))
from swarm_rescue.solutions.swarm import pathing as PA  # noqa: E402
from swarm_rescue.solutions.swarm.config import Params  # noqa: E402
from swarm_rescue.solutions.swarm.world import WorldModel  # noqa: E402


def build(nfree, ragged):
    w = WorldModel(0, (800, 400))
    rng = np.random.default_rng(3)
    m = w.map
    W, H = m.W, m.H
    j0 = 20
    ix, iy = np.meshgrid(np.arange(0, W), np.arange(0, H), indexing="ij")
    free = (iy >= j0) & (iy < j0 + nfree)
    wall = (iy == j0 - 1) | (iy == j0 + nfree)
    if ragged:                                    # bords irréguliers : un mur épaissi d'une case par endroits
        bump = rng.random(W) < 0.15
        wall |= (iy == j0) & bump[ix]
        free &= ~wall
    m.add_evidence(0, ix[free], iy[free], -15.0)
    m.add_evidence(0, ix[wall], iy[wall], 15.0)
    y = lambda j: float(m.cell_to_world(np.array([0]), np.array([j]))[0][1])
    return w, y(j0), y(j0 + nfree - 1)


def run(label, w, y0, y1, P):
    mid = 0.5 * (y0 + y1)
    g = PA.PlanGrid(w, P, np.array((-340.0, mid)))
    g.solve()
    r = g.route_to(np.array((340.0, mid)), 0, 3.0)
    if r is None:
        print(f"{label:48s} pas de route")
        return
    P_ = r.pts
    ys = P_[(P_[:, 0] > -300) & (P_[:, 0] < 300)][:, 1]
    d = np.diff(P_[:, 1])
    d = d[np.abs(d) > 0.5]
    inv = int((np.sign(d[1:]) != np.sign(d[:-1])).sum()) if len(d) > 1 else 0
    off = sorted(set(int(round(v - mid)) for v in ys))
    print(f"{label:48s} points {len(P_):3d} | inversions {inv:3d} | écart au milieu {off}")


def main():
    P = Params()
    for nfree in (3, 4, 5):
        for ragged in (False, True):
            w, y0, y1 = build(nfree, ragged)
            name = f"{nfree} cases libres ({nfree * 8} px){', bords irréguliers' if ragged else ''}"
            run(name, w, y0, y1, P)
            keep, PA.PlanGrid._lanes = PA.PlanGrid._lanes, lambda self, d, params: None      # sans voies de circulation
            run("      sans voies", w, y0, y1, P)
            PA.PlanGrid._lanes = keep


if __name__ == "__main__":
    main()
