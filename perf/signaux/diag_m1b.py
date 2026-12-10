import math, numpy as np
from banc import Banc, goto
from canal_pince import FlagReader, FlagSender, wounded_seen
from essai_m1 import Grab, MSG
def diag(r, phi_deg, moving):
    phi = math.radians(phi_deg); rx, ry = r*math.cos(phi), r*math.sin(phi)
    b = Banc(size=(700,700), wounded=[(22,0)], drones=[((0,0),0.0), ((rx,ry), phi+math.pi)])
    S, R = b.drones
    S.script = Grab(FlagSender(MSG, repeats=3, face_peer=True), (4,0))
    rd = FlagReader()
    class W:
        def step(self, d):
            cmd = goto(d, (rx-300*math.sin(phi), ry+300*math.cos(phi)), speed=0.15)[0] if moving else goto(d,(rx,ry))[0]
            cmd["rotation"] = rd.aim(d); return cmd
    R.script = W()
    out=[]
    def rec(bb):
        rd.observe(R, bb.t)
        wp = bb.wounded[0].true_position(); rp = R.true_position(); th = R.true_angle()
        sp = S.true_position()
        bw = (math.atan2(wp[1]-rp[1], wp[0]-rp[0]) - th + math.pi) % (2*math.pi) - math.pi
        bs = (math.atan2(sp[1]-rp[1], sp[0]-rp[0]) - th + math.pi) % (2*math.pi) - math.pi
        rays = np.asarray(R.semantic().ray_angles)
        e = float(np.min(np.abs((rays-bw+math.pi)%(2*math.pi)-math.pi)))
        dw = math.hypot(wp[0]-rp[0], wp[1]-rp[1]); ds = math.hypot(sp[0]-rp[0], sp[1]-rp[1])
        seen = len(wounded_seen(R))>0
        f = rd.focus(R)
        out.append((bb.t, round(math.degrees(e),1), seen, round(dw), round(ds), round(math.degrees(bw-bs),1), f is not None))
    b.step(170, on_step=rec)
    print(r, phi_deg, moving)
    for row in out[50::6]: print('  ', row)
    b.close()
diag(150, 90, False); diag(100, 90, True)
