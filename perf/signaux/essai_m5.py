"""M5 : signaux passifs, sans rien émettre : ce qu'un témoin déduit du mouvement d'un drone vu (tracker de l'agent).

  - sens de passage (entre / sort d'une zone) : vitesse de la piste du `DroneTracker`, sa direction ;
  - porte-t-il un blessé ? : drapeau `grasped` du blessé vu à côté de lui ;
  - arrêté ou en marche : `Track.moved_speed`.

Le passeur traverse l'axe du témoin d'est en ouest ou d'ouest en est, à vitesse donnée, avec ou sans blessé.

    python perf/signaux/essai_m5.py SENS VITESSE PORTE      # SENS = 1 (vers +x) ou -1 ; PORTE = 0/1
"""
from __future__ import annotations

import math
import sys
from types import SimpleNamespace

import numpy as np

from banc import Banc, brake, goto, pose
from canal_pince import wounded_seen
from swarm_rescue.solutions.swarm.tracker import DroneTracker


class Passer:
    def __init__(self, sens, speed, carry):
        self.sens, self.speed, self.carry, self.k = sens, speed, carry, 0

    def step(self, d):
        self.k += 1
        x, y, _ = pose(d)
        tgt = (self.sens * 250.0, 60.0)
        face = 0.0 if self.sens > 0 else math.pi
        if self.carry and self.k < 25:                  # d'abord saisir le blessé posé devant lui
            return goto(d, (x + self.sens * 4, y), grasp=1, face=face)[0]
        return goto(d, tgt, speed=self.speed, grasp=1 if self.carry else 0, face=face)[0]


def run(sens, speed, carry):
    sx = -sens * 250.0
    wounded = [(sx + sens * 28, 60.0)] if carry else []
    b = Banc(size=(700, 300), wounded=wounded, drones=[((sx, 60.0), 0.0 if sens > 0 else math.pi), ((0.0, -60.0), 0.0)])
    P, Wt = b.drones
    P.script = Passer(sens, speed, carry)
    tk = DroneTracker()
    res = []

    def rec(bb):
        x, y, th = pose(Wt)
        sem = [SimpleNamespace(kind="drone", distance=float(s.distance), angle=float(s.angle))
               for s in (Wt.semantic_values() or []) if s.entity_type.name == "DRONE" and np.isfinite(s.distance)]
        lid = Wt.lidar_values()
        tk.update(bb.t, SimpleNamespace(pos=np.array([x, y]), theta=th), sem, lid, Wt.lidar().ray_angles)
        vis = tk.visible(bb.t, 1)
        carried = any(w[1] for w in wounded_seen(Wt))
        if vis:
            tr = vis[0]
            res.append((bb.t, float(tr.pos[0]), float(tr.vel[0]), tr.moved_speed(bb.t), carried, tr.n, float(tr.vel[1])))
    b.step(150, on_step=rec)
    ok_dir = [r for r in res if abs(r[1]) < 120 and r[5] >= 6 and abs(r[3]) > 0.5]
    sign = [1 if r[2] > 0 else -1 for r in ok_dir]
    right = sum(1 for s in sign if s == sens)
    mid = [r for r in res if abs(r[1]) < 60]
    car_ok = [r[4] for r in res if abs(r[1]) < 150 and r[5] >= 4]
    ang = [abs(math.degrees(math.atan2(r[6], r[2] * sens))) for r in ok_dir]
    out = dict(cap_erreur_deg=(round(float(np.mean(ang)), 1), round(float(np.percentile(ang, 90)), 1)) if ang else None, sens=sens, vitesse_vue=round(float(np.mean([r[3] for r in mid])), 2) if mid else None,
               sens_juste=f"{right}/{len(sign)}", porte_detecte=f"{sum(car_ok)}/{len(car_ok)}",
               vue_pas=len(res), sante=(P.drone_health, Wt.drone_health))
    b.close()
    return out


if __name__ == "__main__":
    print(run(int(sys.argv[1]), float(sys.argv[2]), bool(int(sys.argv[3]))))
