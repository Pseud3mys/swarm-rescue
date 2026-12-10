import math
from banc import Banc, goto
from canal_pince import FlagReader, FlagSender, wounded_seen, drones_seen
from essai_m1 import Grab, MSG, approach
r, phi = 190, math.pi
b = Banc(size=(900,900), wounded=[(22,0)], drones=[((0,0),0.0), ((r*math.cos(phi), r*math.sin(phi)), 0.0)])
S, R = b.drones
S.script = Grab(FlagSender(MSG, repeats=3, face_peer=True), (4,0))
rd = FlagReader()
class W:
    def step(self, d):
        c = approach(d, rd); c["rotation"] = rd.aim(d); return c
R.script = W()
rows=[]
def rec(bb):
    rd.observe(R, bb.t)
    wp = bb.wounded[0].true_position(); rp = R.true_position()
    rows.append((bb.t, round(math.hypot(wp[0]-rp[0], wp[1]-rp[1])), ''.join(str(int(f)) for _,f in wounded_seen(R)) or '.', len(drones_seen(S)), round(math.degrees(S.true_angle()))))
b.step(170, on_step=rec)
for x in rows[25::8]: print(x)
