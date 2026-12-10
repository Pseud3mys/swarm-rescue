"""M6b : fin de mur. Donneur GiverEnd pose le blessé en contact (côté s, à `along` px de l'extrémité), passant lit read_wall_end.
    python essai_m6_fin.py SIDE ALONG
"""
from __future__ import annotations
import math, sys
import numpy as np
from banc import Banc, goto, pose
from marqueur_fin import GiverEnd, read_wall_end

XE = 0.0


class Passer:
    def __init__(self, y_lane, speed=0.35):
        self.y, self.speed, self.t, self.reads = y_lane, speed, 0, []

    def step(self, d):
        self.t += 1
        r = read_wall_end(d)
        if r:
            self.reads.append(r)
        return goto(d, (XE + 250, self.y), speed=self.speed, face=0.0, tol=0.0)[0]


def run(side, along, lateral=100.0):
    gy = 80.0 * side
    b = Banc(size=(900, 700), walls=[((-330, 0), (XE, 0))], wounded=[(-150, gy - 32 * side)],
             drones=[((-150, gy), -math.pi / 2 * side), ((-300, side * (lateral)), 0.0)], nocom=True)
    G, P = b.drones
    G.script = GiverEnd(side, along, leave_to=(-150, side * 300))
    while G.script.phase != "done" and b.t < 900:
        b.step(1)
    b.step(25)
    p = b.wounded[0].true_position()
    out = dict(side=side, along=along, phase=G.script.phase, pas=b.t, sante=G.drone_health, x_end_giver=G.script.log.get("x_end_giver"),
               vrai=(round(float(p[0]), 1), round(float(p[1]), 1), "along_vrai", round(XE - float(p[0]), 1)))
    P.script = Passer(side * lateral)
    b.step(300)
    R = P.script.reads
    import marqueur_fin; out["dbg"]=marqueur_fin._dbg[::6]
    out["n"] = len(R); out["cnt_side"] = (sum(r["side"] > 0 for r in R), sum(r["side"] < 0 for r in R)); out["trace"] = [(r["side"], round(r["along"])) for r in R][::4]
    if R:
        out["gap"] = round(float(np.median([r["gap"] for r in R])), 1)
        out["side_lu"] = int(np.sign(np.sum([r["side"] for r in R])))
        al = [r["along"] for r in R]
        out["along_med"] = round(float(np.median(al)), 1)
        out["along_mad"] = round(float(np.median(np.abs(al - np.median(al)))), 1)
    b.close()
    return out


if __name__ == "__main__":
    print(run(int(sys.argv[1]), float(sys.argv[2])))
