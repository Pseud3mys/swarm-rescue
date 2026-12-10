import math, sys
from banc import Banc, goto
from canal_pince import FlagReader, FlagSender, wounded_seen
from essai_m1 import Grab, MSG
def diag(r, phi_deg, face, moving):
    phi = math.radians(phi_deg); rx, ry = r*math.cos(phi), r*math.sin(phi)
    b = Banc(size=(700,700), wounded=[(22,0)], drones=[((0,0),0.0), ((rx,ry), phi+math.pi)])
    S, R = b.drones
    S.script = Grab(FlagSender(MSG, repeats=3, face_peer=face), (4,0))
    if moving:
        class P:
            def step(self, d): return goto(d, (rx-300*math.sin(phi), ry+300*math.cos(phi)), speed=0.15)[0]
        R.script = P()
    rd = FlagReader(); syms = []; ntr=[]
    def rec(bb):
        rd.observe(R, bb.t)
        ws = wounded_seen(R)
        syms.append(''.join('1' if f else '0' for _, f in ws) or '.')
        ntr.append(len(rd.tracks))
    b.step(30+25+3*37+5, on_step=rec)
    wp = b.wounded[0].true_position(); sp = b.truth(S)
    print(r, phi_deg, face, moving, 'blessé', [round(float(v)) for v in wp], 'émetteur', [round(v) for v in sp], 'pistes', max(ntr))
    print('  ', ' '.join(syms[55:55+111]))
    b.close()
diag(150, 90, True, False); diag(100, 90, False, True)
