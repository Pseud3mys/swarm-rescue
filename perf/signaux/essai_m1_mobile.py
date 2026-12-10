"""M1 mobile : le porteur émet EN MARCHANT (la pince clignote pendant qu'il avance vers sa destination), le receveur lit
EN MARCHANT (il garde son cap de travail, vise seulement avec la rotation). Mesure : trames lues, blessé toujours tenu,
temps perdu par le porteur (zéro : il n'arrête pas sa route).

    python perf/signaux/essai_m1_mobile.py VITESSE_PORTEUR VITESSE_RECEVEUR [R]
"""
from __future__ import annotations

import math
import sys

from banc import Banc, goto, pose
from canal_pince import FlagReader
from proto import Msg, frame

MSG = Msg("BLESSE", 352.0, -96.0, 2)


class MovingCarrier:
    """Saisit le blessé (30 pas) puis marche vers l'ouest à `speed`, la pince suit la trame (3 fois, deux 1 entre)."""

    def __init__(self, speed):
        self.speed, self.k = speed, 0
        self.bits = []
        for _ in range(3):
            self.bits += frame(MSG) + [1, 1]
        self.j = 0
        self.t0 = None

    def step(self, d):
        self.k += 1
        x, y, _ = pose(d)
        if self.k <= 30:
            return goto(d, (4, 0), grasp=1, face=math.pi)[0]
        c = goto(d, (x - 80, y), speed=self.speed, grasp=1, face=math.pi)[0]
        if self.j < len(self.bits):
            c["grasper"] = self.bits[self.j]
            self.j += 1
        return c


def run(vc, vr, r=100.0):
    b = Banc(size=(1400, 700), wounded=[(22, 0)], drones=[((0, 0), math.pi), ((0, r), math.pi)])
    C, R = b.drones
    C.script = MovingCarrier(vc)
    reader = FlagReader()

    class Receiver:
        def step(self, d):
            x, y, _ = pose(d)
            c = goto(d, (x - 80, y), speed=vr, face=math.pi)[0]      # il continue sa route (même sens)
            c["rotation"] = reader.aim(d)
            return c
    R.script = Receiver()
    n = 30 + len(C.script.bits) + 10
    b.step(n, on_step=lambda bb: reader.observe(R, bb.t))
    ok = sum(1 for _, m, _ in reader.messages if m.same(MSG))
    bad = sum(1 for _, m, _ in reader.messages if not m.same(MSG))
    held = len(C.grasped_wounded_persons())
    wp, cp = b.wounded[0].true_position(), C.true_position()
    gap = math.hypot(wp[0] - cp[0], wp[1] - cp[1])
    dist_rc = math.hypot(*(a - c for a, c in zip(R.true_position(), cp)))
    out = dict(trames=f"{ok}/3", fausses=bad, tient=held, ecart_blesse=round(gap), parcouru=round(abs(cp[0])),
               distance_finale=round(dist_rc), sante=(C.drone_health, R.drone_health))
    b.close()
    return out


if __name__ == "__main__":
    vc, vr = float(sys.argv[1]), float(sys.argv[2])
    r = float(sys.argv[3]) if len(sys.argv) > 3 else 100.0
    print(f"porteur {vc} receveur {vr} r={r:.0f}", run(vc, vr, r))
