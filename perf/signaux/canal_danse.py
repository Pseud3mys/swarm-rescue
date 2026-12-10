"""M2 : la danse. Un drone arrêté fait des allers-retours de `amp` px depuis son point de repos, dans l'une de 4
directions du monde (0 : +x, 1 : +y, 2 : -x, 3 : -y) = 2 bits par aller-retour. Le retour au centre sépare les symboles :
pas d'horloge commune. Le témoin suit la position de l'émetteur (sémantique + lidar + son GPS) et lit la direction de
chaque écart.

Pas besoin de blessé. Le sémantique ne donne pas le cap d'un drone : seul son déplacement se lit.
"""
from __future__ import annotations

import math

import numpy as np

from banc import brake, goto, pose
from canal_pince import lidar_fix
from proto import PREAMBLE, Msg, StreamDecoder, frame

DIRS = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)]


def to_symbols(bits):
    if len(bits) % 2:
        bits = bits + [0]
    return [2 * bits[i] + bits[i + 1] for i in range(0, len(bits), 2)]


def world_cmd(d, ux, uy, g=1.0):
    """Poussée g dans la direction monde (ux, uy), traduite dans le repère du drone (boussole)."""
    _, _, th = pose(d)
    c, s = math.cos(-th), math.sin(-th)
    return {"forward": g * (c * ux - s * uy), "lateral": g * (s * ux + c * uy), "rotation": 0.0, "grasper": 0}


def hard_brake(d, k=0.8):
    v = d.measured_velocity()
    n = float(np.hypot(*v))
    if n < 1e-6:
        return world_cmd(d, 0.0, 0.0)
    g = min(1.0, k * n)
    return world_cmd(d, -v[0] / n, -v[1] / n, g)


class DanceSender:
    """Joue la trame de msg en SAUTS : chaque symbole = poussée `push` pas dans sa direction, freinage actif jusqu'à
    l'arrêt, pause `pause` pas. Déplacement net ~12 px par saut ; le drone dérive au fil du message (marche au hasard)."""

    def __init__(self, msg: Msg, repeats=2, push=7, pause=5, settle=15, max_brake=10, drift_max=55.0):
        self.syms = []
        for _ in range(repeats):
            self.syms += to_symbols(frame(msg))
        self.push, self.pause, self.settle, self.max_brake = push, pause, settle, max_brake
        self.drift_max = drift_max
        self.k = 0
        self.i = 0
        self.phase, self.leg = "push", 0
        self.done = False
        self.origin = []
        self.recenter = None      # direction du saut double en cours (sinon None)
        self.n_recenter = 0

    def step(self, d):
        self.k += 1
        if self.k <= self.settle:
            x, y, _ = pose(d)
            self.origin.append((x, y))
            return hard_brake(d)
        if self.i >= len(self.syms):
            self.done = True
            return hard_brake(d)
        self.leg += 1
        if self.phase == "push":
            u = DIRS[self.syms[self.i]] if self.recenter is None else self.recenter
            if self.leg >= (self.push if self.recenter is None else 2 * self.push):
                self.phase, self.leg = "brake", 0
            return world_cmd(d, *u)
        if self.phase == "brake":
            v = d.measured_velocity()
            if float(np.hypot(*v)) < 0.4 or self.leg >= self.max_brake:
                self.phase, self.leg = "pause", 0
            return hard_brake(d)
        if self.leg >= self.pause:
            self.phase, self.leg = "push", 0
            if self.recenter is None:
                self.i += 1
            self.recenter = None
            # dérive depuis le départ (GPS) : au-delà de drift_max (55 px), un saut double vers le départ (le lecteur l'ignore)
            x, y, _ = pose(d)
            ox, oy = np.mean(self.origin, axis=0)
            dx, dy = x - ox, y - oy
            if max(abs(dx), abs(dy)) > self.drift_max:
                self.recenter = (-math.copysign(1.0, dx), 0.0) if abs(dx) >= abs(dy) else (0.0, -math.copysign(1.0, dy))
                self.n_recenter += 1
        return hard_brake(d)


def drones_seen_body(d):
    """Drones vus, dans le repère du drone (ni GPS ni boussole) : [(x, y)] ; direction et distance au lidar ; centre =
    surface + 10 px ; rayons regroupés à 30 px."""
    pts = []
    for s in d.semantic_values() or []:
        if s.entity_type.name != "DRONE" or not np.isfinite(s.distance):
            continue
        a, r = lidar_fix(d, s.angle, s.distance)
        r += 10.0
        pts.append((r * math.cos(a), r * math.sin(a)))
    groups = []
    for p in pts:
        for g in groups:
            if math.hypot(g[0][0] - p[0], g[0][1] - p[1]) < 30.0:
                g.append(p)
                break
        else:
            groups.append([p])
    return [(float(np.mean([q[0] for q in g])), float(np.mean([q[1] for q in g]))) for g in groups]


class DanceReader:
    """Suit UN drone (le plus proche de sa dernière position), DANS MON REPÈRE : je ne tourne pas pendant la lecture
    (boussole et GPS ont un bruit lent de 4° et plusieurs px qui fausserait des sauts de 12 px). Repos = vitesse vue < `rest_v` px/pas sur 2 pas ;
    position de repos = moyenne des positions au repos. Un saut = d'un repos au suivant, s'il dépasse `hop_min` px :
    symbole = direction du déplacement net (4 secteurs de 90°)."""

    def __init__(self, rest_v=0.8, hop_min=6.0, hop_max=34.0):
        self.rest_v, self.hop_min, self.hop_max = rest_v, hop_min, hop_max
        self.p = None
        self.hist = []           # positions récentes, lissées
        self.raw = []
        self.rest = None         # position du dernier repos (moyenne)
        self.rest_pts = []
        self.moving = False
        self.dec = StreamDecoder()
        self.syms = []
        self.hops = []
        self.messages = []
        self.lost = 0
        self.th = []             # caps mesurés récents (pour passer un saut au repère du monde)

    def observe(self, d, t):
        self.th.append(pose(d)[2])
        self.th = self.th[-60:]
        seen = drones_seen_body(d)             # mesure directe sémantique + lidar (le filtre du tracker étale les sauts)
        if not seen:
            self.lost += 1
            return
        if self.p is None:
            self.p = min(seen, key=lambda q: math.hypot(q[0], q[1]))
        else:
            q = min(seen, key=lambda q: math.hypot(q[0] - self.p[0], q[1] - self.p[1]))
            if math.hypot(q[0] - self.p[0], q[1] - self.p[1]) > 40.0:
                self.lost += 1
                return
            self.p = q
        self.raw.append(np.array(self.p))
        self.raw = self.raw[-3:]
        self.hist.append(np.mean(self.raw, axis=0))          # lissé sur 3 pas
        self.hist = self.hist[-6:]
        if len(self.hist) < 4:
            return
        v = float(np.hypot(*(self.hist[-1] - self.hist[-4]))) / 3.0
        if v < self.rest_v:
            self.rest_pts.append(np.array(self.p))
            if self.moving and len(self.rest_pts) >= 2:          # arrivé : fin d'un saut
                new = np.mean(self.rest_pts, axis=0)
                if self.rest is not None:
                    h = new - self.rest
                    if self.hop_min <= float(np.hypot(*h)) <= self.hop_max:      # plus long : saut de recentrage
                        th = math.atan2(np.mean(np.sin(self.th)), np.mean(np.cos(self.th)))
                        s = int(round((math.atan2(h[1], h[0]) + th) / (math.pi / 2))) % 4
                        self.syms.append(s)
                        self.hops.append(h)
                        for b in (s >> 1, s & 1):
                            m = self.dec.push(t, b)
                            if m is not None:
                                self.messages.append((t, m))
                self.moving = False
                self.rest = new
            elif not self.moving:
                self.rest = np.mean(self.rest_pts[-6:], axis=0)
        else:
            if not self.moving:
                self.rest_pts = []
            self.moving = True

    def aim(self, d, gain=1.5):
        """Garde un rayon sémantique sur l'émetteur suivi."""
        if self.p is None:
            return 0.0
        b = math.atan2(self.p[1], self.p[0])
        rays = np.asarray(d.semantic().ray_angles)
        a = float(rays[int(np.argmin(np.abs((rays - b + math.pi) % (2 * math.pi) - math.pi)))])
        e = (b - a + math.pi) % (2 * math.pi) - math.pi
        return max(-1.0, min(1.0, gain * e))
