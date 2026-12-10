"""M1 par à-coups : le porteur marche, s'arrête, émet K bits avec la pince, repart. Le receveur marche dans le même sens
(même route), s'arrête quand il voit la pince s'ouvrir, lit pendant les arrêts du porteur, repart.

Mesure : trames lues, blessé toujours tenu, pas perdus par le porteur (arrivée à x = -DIST avec message moins sans),
pas perdus par le receveur (pas passés arrêté à cause de l'appel).

    python perf/signaux/essai_m1_rafales.py K [MARCHE] [R]      # K bits par arrêt, MARCHE pas de marche entre deux arrêts
"""
from __future__ import annotations

import math
import sys

import numpy as np

from banc import Banc, brake, goto, pose
from canal_pince import FlagReader, drones_seen
from proto import Msg, frame

MSG = Msg("BLESSE", 352.0, -96.0, 2)
DIST = 500.0


class BurstCarrier:
    def __init__(self, k, walk, repeats=2, speed=0.5, silent=False):
        self.k_bits, self.walk, self.speed, self.silent = k, walk, speed, silent
        self.bits = []
        for _ in range(repeats):
            self.bits += frame(MSG) + [1, 1]
        self.j = 0
        self.t = 0
        self.phase, self.leg = "take", 0
        self.t_arrive = None
        self.stopped = 0
        self.chunk_left = 0
        self.last_end = -999
        self.peer = None
        self.call_len = 14

    def step(self, d):
        self.t += 1
        x, y, _ = pose(d)
        if self.t_arrive is None and x < -DIST:
            self.t_arrive = self.t
        if self.phase == "take":
            c = goto(d, (4, 0), grasp=1, face=math.pi)[0]
            if self.t > 30:
                self.phase, self.leg = "walk", 0
            return c
        self.leg += 1
        if self.phase == "walk":
            c = goto(d, (x - 80, y), speed=self.speed, grasp=1, face=math.pi)[0]
            peers = drones_seen(d)
            _, _, th0 = pose(d)

            def abeam(q):          # pair de côté (60 à 120° du cap) : le blessé traîné derrière n'est pas masqué par moi
                rel = abs((math.atan2(q[1] - y, q[0] - x) - th0 + math.pi) % (2 * math.pi) - math.pi)
                return math.radians(70) <= rel <= math.radians(85) and math.hypot(q[0] - x, q[1] - y) < 115.0
            near = any(abeam(q) for q in peers)
            if not self.silent and near and self.j < len(self.bits) and self.leg >= self.walk:
                self.phase, self.leg = "brake", 0
            return c
        if self.phase in ("brake", "call", "emit"):      # à l'arrêt : se tourne vers le pair (blessé devant, pas caché)
            peers = drones_seen(d)
            if peers:
                self.peer = min(peers, key=lambda q: math.hypot(q[0] - x, q[1] - y))
        e = 0.0
        if self.peer is not None and self.phase in ("brake", "call", "emit"):
            _, _, th = pose(d)
            e = (math.atan2(self.peer[1] - y, self.peer[0] - x) - th + math.pi) % (2 * math.pi) - math.pi
        rot = 0.0                                       # pas de rotation : le pair est de côté, blessé visible
        if self.phase == "brake":                       # on s'arrête, pince fermée
            self.stopped += 1
            v = float(np.hypot(*d.measured_velocity()))
            c = brake(d, grasp=1)
            c["rotation"] = rot
            if (v < 0.25 and self.leg > 4) or self.leg > 40:
                need_call = True                                  # l appel sert aussi de délai : le receveur ne lit qu à l arrêt (fenêtre de 10 pas)
                self.phase, self.leg, self.chunk_left = ("call" if need_call else "emit"), 0, self.k_bits
            return c
        if self.phase == "call":                         # appel : pince lâchée un pas sur quatre, à l'arrêt
            self.stopped += 1
            c = brake(d, grasp=0 if self.leg % 4 == 0 else 1)
            c["rotation"] = rot
            if self.leg >= self.call_len:
                self.phase, self.leg = "emit", 0
            return c
        # emit
        self.stopped += 1
        b = self.bits[self.j]
        self.j += 1
        self.chunk_left -= 1
        c = brake(d, grasp=b)
        c["rotation"] = rot
        if self.chunk_left <= 0 or self.j >= len(self.bits):
            self.phase, self.leg = "walk", 0
            self.last_end = self.t
        return c


def run(k, walk, r=100.0, silent=False, speed=0.5, mode="follow"):
    x0 = 300.0 if mode == "static" else 0.0          # static : le porteur vient de l'est, le receveur l'attend à x = 0
    b = Banc(size=(1800, 700), wounded=[(x0 + 22, 0)], drones=[((x0, 0), math.pi), ((0, r), math.pi)])
    C, R = b.drones
    C.script = BurstCarrier(k, walk, silent=silent, speed=speed)
    reader = FlagReader()
    st = {"rstop": 0, "rmove": 0}

    class Receiver:
        def step(self, d):
            x, y, _ = pose(d)
            peers = drones_seen(d)
            if mode == "static" or not peers:
                c = brake(d)
            else:                                    # suit le porteur : même abscisse que lui
                px = min(peers, key=lambda q: math.hypot(q[0] - x, q[1] - y))[0]
                c = goto(d, (px, y), speed=0.6, tol=6.0)[0]
                st["rmove"] += 1
            c["rotation"] = reader.aim(d)
            return c
    R.script = Receiver()
    while C.script.t_arrive is None and b.t < 1500:
        b.step(1, on_step=lambda bb: reader.observe(R, bb.t, still_only=True))
    ok = sum(1 for _, m, _ in reader.messages if m.same(MSG))
    bad = sum(1 for _, m, _ in reader.messages if not m.same(MSG))
    out = dict(trames=ok, fausses=bad, tient=len(C.grasped_wounded_persons()), arrivee=C.script.t_arrive,
               bits_envoyes=C.script.j, arrets_porteur=C.script.stopped, receveur_actif=st["rmove"],
               sante=(C.drone_health, R.drone_health))
    b.close()
    return out


if __name__ == "__main__":
    k = int(sys.argv[1])                 # K = 0 : témoin sans message
    walk = int(sys.argv[2]) if len(sys.argv) > 2 else 40
    r = float(sys.argv[3]) if len(sys.argv) > 3 else 100.0
    mode = sys.argv[4] if len(sys.argv) > 4 else "follow"
    print(f"K={k} marche={walk} r={r:.0f} {mode}", run(max(k, 1), walk, r, silent=(k == 0), mode=mode))
