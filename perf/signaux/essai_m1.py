"""Essai M1 (drapeau de pince) : portée et angles.

L'émetteur saisit un blessé, puis envoie 3 fois un message. Le témoin est à r px, à l'angle phi du cap de l'émetteur
(0 = devant, côté blessé ; 180 = derrière, blessé caché par l'émetteur si celui-ci ne se tourne pas).

    python perf/signaux/essai_m1.py
"""
from __future__ import annotations

import math
import sys

from banc import Banc, brake, goto
from canal_pince import FlagReader, FlagSender
from proto import Msg

MSG = Msg("BLESSE", 352.0, -96.0, 2)


class Grab:
    """Saisit le blessé devant (30 pas), puis passe la main au script suivant."""

    def __init__(self, nxt, target):
        self.nxt, self.k, self.target = nxt, 0, target

    def step(self, d):
        self.k += 1
        if self.k <= 30:
            return goto(d, self.target, grasp=1, face=0.0)[0]
        return self.nxt.step(d)


def approach(d, reader, near=100.0):
    """Témoin : se rapproche à near px du blessé visé (rien si déjà plus près), freine sinon."""
    from banc import pose
    p = reader.focus(d)
    x, y, _ = pose(d)
    if p is None or math.hypot(p[0] - x, p[1] - y) <= near:
        return brake(d)
    dx, dy = p[0] - x, p[1] - y
    n = math.hypot(dx, dy)
    return goto(d, (p[0] - dx / n * near * 0.9, p[1] - dy / n * near * 0.9), speed=0.5)[0]


def run(r, phi_deg, face_peer, moving=False, aim=True):
    phi = math.radians(phi_deg)
    rx, ry = r * math.cos(phi), r * math.sin(phi)
    sx, sy = (rx + 200 * math.sin(phi), ry - 200 * math.cos(phi)) if moving else (rx, ry)   # en marche : vient de côté
    b = Banc(size=(900, 900), wounded=[(22, 0)], drones=[((0, 0), 0.0), ((sx, sy), phi + math.pi)])
    S, R = b.drones
    reader = FlagReader()
    send = FlagSender(MSG, repeats=3, face_peer=face_peer)
    S.script = Grab(send, (4, 0))
    class Watch:                                  # le témoin vise (aim) ; en marche : passe perpendiculairement
        def step(self, d):
            if moving and not reader.attention():  # en marche (~3 px/pas) tant que personne n'émet
                cmd = goto(d, (rx - 400 * math.sin(phi), ry + 400 * math.cos(phi)), speed=0.5)[0]
            else:                                  # quelqu'un émet (ou témoin fixe) : à 100 px au plus, je vise
                cmd = approach(d, reader)
            if aim:
                cmd["rotation"] = reader.aim(d)
            return cmd
    R.script = Watch()
    while not send.done and b.t < 500:
        b.step(1, on_step=lambda bb: reader.observe(R, bb.t))
    b.step(5, on_step=lambda bb: reader.observe(R, bb.t))
    run.last_t = b.t
    ok = [m for _, m, _ in reader.messages if m.same(MSG)]
    bad = [m for _, m, _ in reader.messages if not m.same(MSG)]
    held = len(S.grasped_wounded_persons())
    b.close()
    return len(ok), len(bad), held


if __name__ == "__main__" and len(sys.argv) > 1:      # cas difficiles seulement
    for r, phi, mv in ((150, 180, 0), (190, 135, 0), (190, 180, 0), (150, 90, 1), (190, 90, 1)):
        ok, bad, held = run(r, phi, True, moving=bool(mv))
        print(f"r={r} phi={phi} marche={mv} : {ok}/3 fausses {bad}  fin au pas {run.last_t}", flush=True)
    sys.exit(0)

if __name__ == "__main__":
    rows = []
    tot = [0, 0, 0]
    for r in (60, 100, 150, 190):
        for phi in (0, 45, 90, 135, 180):
            ok, bad, held = run(r, phi, True)
            tot[0] += ok; tot[1] += bad; tot[2] += 3
            print(f"r={r:3d} phi={phi:3d}  trames lues {ok}/3  fausses {bad}  tient={held}", flush=True)
    for r in (60, 100, 150, 190):
        ok, bad, held = run(r, 90, True, moving=True)  # le témoin part de r px sur le côté, passe à 3 px/pas
        tot[0] += ok; tot[1] += bad; tot[2] += 3
        print(f"témoin en marche r={r} : {ok}/3 fausses {bad}", flush=True)
    print("total", tot)
    sys.exit(0)
