"""M6, côté passant : le donneur pose le blessé (Giver), s'éloigne ; le passant longe l'obstacle sans s'arrêter et estime la
distance blessé -> obstacle à chaque pas où il le voit (repère du drone seulement). Une partie par appel.

    python perf/signaux/essai_m6_passant.py GAP [forme] [VITESSE] [LATERAL]
"""
from __future__ import annotations

import math
import sys

import numpy as np

from banc import Banc, goto, pose
from essai_m6_donneur import W, build, true_gap
from marqueur import Giver, gap_estimates, silhouette_gap

CLASSES = [13.0, 54.0, 89.0, 125.0]               # centre du blessé -> obstacle, mesuré côté donneur


def classify(v):
    return int(np.argmin([abs(v - c) for c in CLASSES]))


class Passer:
    def __init__(self, speed, lane_x):
        self.speed, self.lane_x, self.est = speed, lane_x, []
        self.t = 0

    def step(self, d):
        self.t += 1
        x, y, _ = pose(d)
        e = gap_estimates(d)
        sg = silhouette_gap(d)
        if e is not None:
            self.est.append((self.t, e[0], e[1], sg if sg is not None else float("nan")))
        return goto(d, (self.lane_x, y + 60), speed=self.speed, face=math.pi / 2, tol=0.0)[0]


BOUNDS = [(CLASSES[i] + CLASSES[i + 1]) / 2 for i in range(3)]          # 33, 71, 107


def sequential(col, truth, k=2.5, nmin=5):
    """Règle de décision au fil des pas : médiane courante et sa marge à la frontière de classe la plus proche ; on décide
    dès que marge > k x erreur-type (1,25 x MAD / racine n). Renvoie (pas de mesure utilisés, juste ?) ou None."""
    for n in range(nmin, len(col) + 1):
        x = col[:n]
        med = float(np.median(x))
        se = 1.25 * float(np.median(np.abs(x - med))) / math.sqrt(n) + 1.0
        margin = min(abs(med - b) for b in BOUNDS)
        if margin > k * se:
            return n, classify(med) == truth
    return None


def run(gap, shape="mur", speed=0.25, lateral=100.0):
    b = Banc(size=(900, 700), walls=build(shape), wounded=[(W - 200 + 32, 0)],
             drones=[((W - 200, 0), 0.0), ((W - 200 - lateral - 40, -300), math.pi / 2)], nocom=True)
    G, P = b.drones
    G.script = Giver(gap, leave_to=(W - 260, 300))
    while G.script.phase != "done" and b.t < 700:
        b.step(1)
    b.step(25)
    g, y = true_gap(b, shape)
    wx = W - g
    P.script = Passer(speed, wx - lateral)                   # voie parallèle à l'obstacle, à `lateral` px du blessé
    t0 = b.t
    b.step(260)
    E = np.array([[e[1], e[2], e[3]] for e in P.script.est])
    out = dict(gap_voulu=gap, vrai=round(g, 1), n=len(E), classe_vraie=classify(g))
    for k, name in ((0, "min"), (2, "silhouette")):
        if len(E):
            col = E[:, k]
            col = col[np.isfinite(col)]
            if not len(col):
                continue
            med = float(np.median(col))
            out[name] = dict(mediane=round(med, 1), ecart_type=round(float(col.std()), 1), mad=round(float(np.median(np.abs(col - med))), 1),
                             ok=classify(med) == classify(g), decision=sequential(col, classify(g)))
    b.close()
    return out


if __name__ == "__main__":
    gap = float(sys.argv[1])
    shape = sys.argv[2] if len(sys.argv) > 2 else "mur"
    speed = float(sys.argv[3]) if len(sys.argv) > 3 else 0.25
    lat = float(sys.argv[4]) if len(sys.argv) > 4 else 100.0
    print(run(gap, shape, speed, lat))
