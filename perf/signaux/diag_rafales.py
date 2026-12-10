"""Diagnostic des à-coups : géométrie et détections brutes pendant une émission (une partie courte)."""
import math, sys
import essai_m1_rafales as E
from banc import Banc, brake, goto, pose
from canal_pince import FlagReader, drones_seen, wounded_seen
mode = sys.argv[1]
x0 = 300.0 if mode == "static" else 0.0
b = Banc(size=(1800, 700), wounded=[(x0 + 22, 0)], drones=[((x0, 0), math.pi), ((0, 100), math.pi)])
C, R = b.drones; C.script = E.BurstCarrier(37 if mode == "static" else 12, 30); rd = FlagReader()
class Rc:
    def step(self, d):
        x, y, _ = pose(d); peers = drones_seen(d)
        if mode == "static" or not peers: c = brake(d)
        else: c = goto(d, (min(peers, key=lambda q: math.hypot(q[0]-x, q[1]-y))[0], y), speed=0.6, tol=6.0)[0]
        c["rotation"] = rd.aim(d); return c
R.script = Rc(); log = []
stat = {"emit": 0, "seen": 0, "gated": 0, "wrong": 0}
def rec(bb):
    rd.observe(R, bb.t, still_only=True)
    if C.script.phase == "emit":
        ws = wounded_seen(R); stat["emit"] += 1; stat["seen"] += 1 if ws else 0
        tr = rd.tracks[0] if rd.tracks else None
        import numpy as np
        if tr and len(tr) > 3 and len(tr[3]) >= 10 and float(np.hypot(*(np.mean(tr[3][-4:],axis=0)-np.mean(tr[3][:4],axis=0))))/6.0 > 0.9: stat["gated"] += 1
        if ws and int(ws[0][1]) != (C.script.bits[C.script.j-1] if C.script.j else 1): stat["wrong"] += 1
    if C.script.phase == "emit" and bb.t % 6 == 0:
        sem = [(s.entity_type.name[0], round(float(s.distance)), round(math.degrees(s.angle))) for s in R.semantic_values()]
        log.append((bb.t, C.script.j, [round(v) for v in bb.truth(R)], [round(v) for v in bb.truth(C)],
                    [round(float(v)) for v in bb.wounded[0].true_position()], sem))
while b.t < 260: b.step(1, on_step=rec)
print(stat, 'trames', len(rd.messages))
from proto import frame
import essai_m1_rafales as E2
sent = ''.join(map(str, frame(E2.MSG)))
tr = rd.tracks[0]
print('envoyé  ', sent)
print('reçu(buf)', ''.join('.' if x is None else str(x) for x in tr[1].buf))
print('bits envoyés au total', C.script.j, 'longueur buf', len(tr[1].buf))
