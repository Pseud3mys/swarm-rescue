"""Essai M2 (danse) : une partie courte par appel.

    python perf/signaux/essai_m2.py R PHI [amp]      # témoin immobile à R px, direction PHI (degrés)
"""
from __future__ import annotations

import math
import sys

from banc import Banc, brake
from canal_danse import DanceReader, DanceSender
from proto import Msg

MSG = Msg("ZONE_RESTE", -208.0, 144.0, 3)


def run(r, phi_deg, amp=22.0, repeats=2):
    phi = math.radians(phi_deg)
    b = Banc(size=(700, 700), drones=[((0, 0), 0.3), ((r * math.cos(phi), r * math.sin(phi)), phi + math.pi)])
    S, R = b.drones
    send = DanceSender(MSG, repeats=repeats)
    S.script = send
    reader = DanceReader()

    class Watch:
        def step(self, d):
            cmd = brake(d)
            cmd["rotation"] = reader.aim(d) if b.t < 12 else 0.0    # visée au début, puis cap tenu
            return cmd
    R.script = Watch()
    while not send.done and b.t < 900:
        b.step(1, on_step=lambda bb: reader.observe(R, bb.t))
    b.step(10, on_step=lambda bb: reader.observe(R, bb.t))
    sent = send.syms
    got = reader.syms
    ok = sum(1 for _, m in reader.messages if m.same(MSG))
    bad = sum(1 for _, m in reader.messages if not m.same(MSG))
    errs = sum(1 for a, c in zip(sent, got) if a != c)
    hp = (S.drone_health, R.drone_health)
    t = b.t
    b.close()
    return dict(trames=f"{ok}/{repeats}", fausses=bad, symboles=f"{len(got)}/{len(sent)}", erreurs=errs,
                pas=t, perdu=reader.lost, sante=hp)


if __name__ == "__main__":
    r, phi = float(sys.argv[1]), float(sys.argv[2])
    amp = float(sys.argv[3]) if len(sys.argv) > 3 else 22.0
    print(f"r={r:.0f} phi={phi:.0f} amp={amp:.0f}", run(r, phi, amp))
