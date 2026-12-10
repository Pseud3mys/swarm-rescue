"""M6, côté donneur : précision de la pose contre un obstacle. Une partie courte par appel.

    python perf/signaux/essai_m6_donneur.py GAP [forme]       # forme : mur | boite | pointe
"""
from __future__ import annotations

import math
import sys

import numpy as np

from banc import Banc, box
from marqueur import Giver

W = 300.0                                   # abscisse de la face de l'obstacle


def build(shape):
    if shape == "mur":
        return [((W, -330), (W, 330))]
    if shape == "boite":                    # boîte 120 x 120 centrée sur y = 0 : face ouest en x = W
        return box(W, -60, W + 120, 60)
    if shape == "pilier":                   # pilier de 40 x 40 centré sur y = 0 : petit obstacle isolé
        return box(W, -20, W + 40, 20)
    if shape == "coin":                     # coin rentrant : deux murs, le blessé est poussé dans l'angle (mur x = W, mur y = 60)
        return [((W, -330), (W, 330)), ((W - 330, 60), (W, 60))]
    raise ValueError(shape)


def true_gap(b, shape):
    p = b.wounded[0].true_position()
    return float(W - p[0]), float(p[1])


def run(gap, shape="mur"):
    b = Banc(size=(900, 700), walls=build(shape), wounded=[(W - 200 + 32, 0)], drones=[((W - 200, 0), 0.0)], nocom=True)
    G = b.drones[0]
    G.script = Giver(gap, leave_to=(W - 260, 250))
    while G.script.phase != "done" and b.t < 700:
        b.step(1)
    b.step(25)                                  # le blessé finit de glisser
    g, y = true_gap(b, shape)
    out = dict(gap_voulu=gap, centre_obstacle_vrai=round(g, 1), y=round(y, 1), D0=None if G.script.D0 is None else round(G.script.D0),
               pas=b.t, sante=G.drone_health)
    b.close()
    return out


if __name__ == "__main__":
    print(run(float(sys.argv[1]), sys.argv[2] if len(sys.argv) > 2 else "mur"))
