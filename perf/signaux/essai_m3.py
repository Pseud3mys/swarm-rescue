"""M3 : un blessé posé à un endroit précis d'un couloir dit quelque chose (côté gauche / centre / droite, près ou loin
de l'entrée). Une partie courte par appel.

Couloir : murs y = +-45 (largeur 90), x de 0 à 400, ouvert à l'ouest. Le déposeur prend le blessé (au centre, x = 60),
le porte à la cible (x, y), le lâche, recule. Le témoin vient de l'ouest, s'arrête à ~110 px et estime la position du
blessé avec ses capteurs seuls (GPS + sémantique + lidar), dans le repère du couloir (axe x, centre y = 0).

    python perf/signaux/essai_m3.py X Y        # cible
"""
from __future__ import annotations

import math
import sys

import numpy as np

from banc import Banc, box, brake, goto, pose
from canal_pince import wounded_seen

WALLS = [((0, 45), (400, 45)), ((0, -45), (400, -45)), ((400, -45), (400, 45))]


class Dropper:
    """Prend le blessé, le porte à (tx, ty) (blessé devant, cap +x), le lâche, recule de 60 px."""

    def __init__(self, tx, ty):
        self.t, self.k, self.phase = (tx, ty), 0, "take"

    def step(self, d):
        self.k += 1
        if self.phase == "take":
            c, dist = goto(d, (46, 0), grasp=1, face=0.0)
            if self.k > 25:
                self.phase, self.k = "carry", 0
            return c
        tgt = (self.t[0] - 40, self.t[1])
        if self.phase == "carry":
            c, dist = goto(d, tgt, grasp=1, face=0.0, speed=0.7, tol=2.0)
            if dist < 4 and self.k > 20:
                self.phase, self.k = "settle", 0
            return c
        if self.phase == "settle":
            c = brake(d, grasp=1)
            if self.k > 12:
                self.phase, self.k = "release", 0
            return c
        if self.phase == "release":
            c = brake(d, grasp=0)
            if self.k > 6:
                self.phase, self.k = "back", 0
            return c
        c, dist = goto(d, (tgt[0] - 60, tgt[1]), grasp=0, face=0.0, speed=0.6)
        if dist < 6:
            self.phase = "done"
        return c


class Witness:
    """Arrive de l'ouest à y = 0, s'arrête quand un blessé est vu à moins de 110 px, mesure pendant 30 pas."""

    def __init__(self):
        self.est, self.k0, self.stopped = [], None, False

    def step(self, d):
        ws = wounded_seen(d)
        x, y, _ = pose(d)
        near = [w for w in ws if math.hypot(w[0][0] - x, w[0][1] - y) < 110.0]
        if near or self.stopped:
            self.stopped = True
            self.est += [w[0] for w in ws]
            return brake(d)
        return goto(d, (x + 30, 0.0), face=0.0, speed=0.6)[0]


def run(tx, ty):
    b = Banc(size=(900, 400), walls=WALLS, wounded=[(60, 0)],
             drones=[((30, 0), 0.0), ((-250, 0), 0.0)], nocom=True)
    D, W = b.drones
    D.script, W.script = Dropper(tx, ty), Witness()
    w = b.wounded[0]
    b.step(250)
    p = w.true_position()
    est = np.mean(W.script.est, axis=0) if W.script.est else None
    out = dict(cible=(tx, ty), pose_vraie=(round(float(p[0])), round(float(p[1]))),
               estime=None if est is None else (round(float(est[0])), round(float(est[1]))),
               n_mesures=len(W.script.est), phase=D.script.phase, sante=(D.drone_health, W.drone_health))
    b.close()
    return out


if __name__ == "__main__":
    print(run(float(sys.argv[1]), float(sys.argv[2])))
