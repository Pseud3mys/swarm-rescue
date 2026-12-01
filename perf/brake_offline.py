"""Test hors ligne du freinage (controller._brake_guard) : lidar simulé sur des murs droits, boucle de vitesse
simplifiée (vitesse = vitesse freinée). Affiche la vitesse tenue et la distance aux murs.

    python perf/brake_offline.py
"""
import math
import os
import sys
from types import SimpleNamespace as NS

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))
from swarm_rescue.solutions.swarm.config import Params  # noqa: E402
from swarm_rescue.solutions.swarm.controller import PathFollower  # noqa: E402

P = Params()
C = PathFollower(P)
ANG = np.linspace(-math.pi, math.pi, 181)
A_B = P.brake_frac * P.accel_per_cmd
BODY = 12.0
NOISE = float(sys.argv[1]) if len(sys.argv) > 1 else 2.5   # px : bruit du lidar du simulateur
RNG = np.random.default_rng(7)


def lidar(x, y, walls):
    """walls : segments ((x0, y0), (x1, y1))."""
    r = np.full(len(ANG), 300.0)
    for i, a in enumerate(ANG):
        d = np.array((math.cos(a), math.sin(a)))
        for p0, p1 in walls:
            p0, e = np.array(p0, float), np.array(p1, float) - np.array(p0, float)
            den = d[0] * e[1] - d[1] * e[0]
            if abs(den) < 1e-9:
                continue
            w = p0 - (x, y)
            t, s = (w[0] * e[1] - w[1] * e[0]) / den, (w[0] * d[1] - w[1] * d[0]) / den
            if t > 0 and 0 <= s <= 1:
                r[i] = min(r[i], t)
    return r + RNG.normal(0.0, NOISE, len(r))


def run(name, start, want, walls, steps=40):
    x, y = start
    v = np.zeros(2)
    ymin = 1e9
    xs = []
    for _ in range(steps):
        out = C._brake_guard(NS(theta=0.0, pos=np.array((x, y))), lidar(x, y, walls), ANG, np.array(want, float), A_B)
        v = v + (out - v) * 0.5
        x, y = x + v[0], y + v[1]
        xs.append(x)
        for p0, p1 in walls:
            p0, p1 = np.array(p0, float), np.array(p1, float)
            e = p1 - p0
            s = np.clip(((x, y) - p0) @ e / (e @ e), 0, 1)
            ymin = min(ymin, float(np.linalg.norm((x, y) - (p0 + s * e))))
    print(f"{name:44s} vitesse finale {np.linalg.norm(v):4.2f} | parcouru {x - start[0]:6.1f} px | "
          f"au plus près du mur {ymin:5.1f} px (contact < {BODY:.0f}) | fin y {y:6.1f}")


def corridor(w):
    return [((-100, -w / 2), (900, -w / 2)), ((-100, w / 2), (900, w / 2))]


run("couloir 39 px, centré, tout droit", (0, 0), (3.0, 0), corridor(39))
run("couloir 39 px, décalé de 4 px", (0, 4), (3.0, 0), corridor(39))
run("couloir 39 px, vise de travers (10°)", (0, 0), (3.0, 0.53), corridor(39))
run("couloir 88 px, voie à 20 px du mur", (0, -22), (3.0, 0), corridor(88))
run("mur en biais à 30°", (0, 0), (3.0, 0), [((40, -50), (213, 50))])
run("mur seul longé à 18 px", (0, 18), (3.0, 0), [((-100, 0), (900, 0))])
run("mur en face à 80 px", (0, 0), (3.0, 0), [((80, -100), (80, 100))])
run("mur en biais à 45°", (0, 0), (3.0, 0), [((40, -60), (160, 60))])
run("bout de mur dépassant dans la bande (y=8)", (0, 0), (3.0, 0), [((80, 8), (80, 60))])
