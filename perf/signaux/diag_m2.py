"""Diagnostic M2 : erreur de position (repère du témoin) et suites envoyée / lue, une partie courte."""
import math, sys, numpy as np
from banc import Banc, brake
from canal_danse import DanceSender, DanceReader, drones_seen_body
from essai_m2 import MSG
r = float(sys.argv[1]) if len(sys.argv) > 1 else 100.0
b = Banc(size=(700, 700), drones=[((0, 0), 0.3), ((r * 0.707, r * 0.707), -2.3)])
S, R = b.drones; s = DanceSender(MSG, repeats=1); S.script = s; rd = DanceReader()
class W:
    def step(self, d): return brake(d)
R.script = W()
err = []; hopv = []
def rec(bb):
    rd.observe(R, bb.t)
    sp = np.array(bb.truth(S)); rp = np.array(bb.truth(R)); th = R.true_angle()
    v = sp - rp; c, s_ = math.cos(-th), math.sin(-th); tb = np.array([c*v[0]-s_*v[1], s_*v[0]+c*v[1]])
    ds = drones_seen_body(R)
    if ds: err.append(np.array(ds[0]) - tb)
while not s.done: b.step(1, on_step=rec)
b.step(10, on_step=rec)
E = np.array(err); print('erreur moyenne', E.mean(0).round(1), 'écart-type', E.std(0).round(1))
print('envoyés', ''.join(map(str, s.syms))); print('lus     ', ''.join(map(str, rd.syms)))
print('sauts lus (px)', [round(float(np.hypot(*h)), 1) for h in rd.hops])
