"""M1 : le drapeau de pince. Un porteur arrêté ouvre / ferme sa pince ; un témoin lit le drapeau `grasped` du blessé.

Émetteur : `FlagSender` (le drone tient déjà un blessé). Récepteur : `FlagReader.observe(d, t)` à chaque pas, puis
`reader.messages`.
"""
from __future__ import annotations

import math

import numpy as np

from banc import IDLE, brake, goto, pose
from proto import Msg, StreamDecoder, frame


def lidar_bearing(d, a_sem, r_sem, width=12.0):
    """Direction (repère du drone) affinée au lidar : moyenne des rayons lidar à moins de 12° de la direction
    sémantique dont la distance est celle de l'objet (à 12 px près). Le sémantique n'a que 35 rayons : un objet vu par
    un seul rayon a la direction de CE rayon, jusqu'à 5° du vrai centre."""
    lid = d.lidar_values()
    if lid is None:
        return a_sem
    A = np.asarray(d.lidar().ray_angles)
    rel = (A - a_sem + math.pi) % (2 * math.pi) - math.pi
    hit = (np.abs(rel) < math.radians(12.0)) & (np.abs(np.asarray(lid) - r_sem) < width)
    if not hit.any():
        return a_sem
    return a_sem + float(rel[hit].mean())


def lidar_fix(d, a_sem, r_sem, width=12.0):
    """(direction, distance) affinées au lidar : rayons à moins de 12° de la direction sémantique dont la distance est
    celle de l'objet (à `width` px près) ; direction = moyenne de leurs angles, distance = moyenne de leurs distances.
    Rien de tel : les valeurs sémantiques."""
    lid = d.lidar_values()
    if lid is None:
        return a_sem, r_sem
    lid = np.asarray(lid)
    A = np.asarray(d.lidar().ray_angles)
    rel = (A - a_sem + math.pi) % (2 * math.pi) - math.pi
    hit = (np.abs(rel) < math.radians(12.0)) & (np.abs(lid - r_sem) < width)
    if not hit.any():
        return a_sem, r_sem
    return a_sem + float(rel[hit].mean()), float(lid[hit].mean())


def wounded_seen(d):
    """Blessés vus par d : [(x, y monde), drapeau]. Rayons voisins regroupés à 25 px ; direction affinée au lidar ;
    centre = surface + 12 px."""
    sem = d.semantic_values() or []
    x, y, th = pose(d)
    pts = []
    for s in sem:
        if s.entity_type.name != "WOUNDED_PERSON" or not np.isfinite(s.distance):
            continue
        a = th + lidar_bearing(d, s.angle, s.distance)
        r = s.distance + 12.0
        pts.append((x + r * math.cos(a), y + r * math.sin(a), bool(s.grasped)))
    groups = []
    for p in pts:
        for g in groups:
            if math.hypot(g[0][0] - p[0], g[0][1] - p[1]) < 25.0:
                g.append(p)
                break
        else:
            groups.append([p])
    return [((float(np.mean([q[0] for q in g])), float(np.mean([q[1] for q in g]))), any(q[2] for q in g))
            for g in groups]


def wounded_seen_body(d):
    """Blessés vus, dans le REPÈRE DU DRONE (ni GPS ni boussole) : [((x, y), drapeau)] ; direction et distance affinées
    au lidar ; centre = surface + 12 px ; rayons regroupés à 25 px."""
    pts = []
    for s in d.semantic_values() or []:
        if s.entity_type.name != "WOUNDED_PERSON" or not np.isfinite(s.distance):
            continue
        a, r = lidar_fix(d, s.angle, s.distance)
        r += 12.0
        pts.append((r * math.cos(a), r * math.sin(a), bool(s.grasped)))
    groups = []
    for p in pts:
        for g in groups:
            if math.hypot(g[0][0] - p[0], g[0][1] - p[1]) < 25.0:
                g.append(p)
                break
        else:
            groups.append([p])
    return [((float(np.mean([q[0] for q in g])), float(np.mean([q[1] for q in g]))), any(q[2] for q in g))
            for g in groups]


def drones_seen(d):
    """Drones vus au sémantique : [(x, y monde du centre)] (rayons regroupés à 30 px ; direction affinée au lidar ;
    centre = surface + 10 px)."""
    sem = d.semantic_values() or []
    x, y, th = pose(d)
    pts = []
    for s in sem:
        if s.entity_type.name != "DRONE" or not np.isfinite(s.distance):
            continue
        a = th + lidar_bearing(d, s.angle, s.distance)
        r = s.distance + 10.0
        pts.append((x + r * math.cos(a), y + r * math.sin(a)))
    groups = []
    for p in pts:
        for g in groups:
            if math.hypot(g[0][0] - p[0], g[0][1] - p[1]) < 30.0:
                g.append(p)
                break
        else:
            groups.append([p])
    return [(float(np.mean([q[0] for q in g])), float(np.mean([q[1] for q in g]))) for g in groups]


class FlagSender:
    """Joue la trame de msg `repeats` fois (deux 1 entre deux trames), à l'arrêt, blessé tenu.

    Avant d'émettre : appel (pince lâchée un pas sur quatre) tant que le pair vu n'est pas à moins de `near` px (c'est
    lui qui s'approche ; s'il ne vient pas en 40 pas, j'y vais, pince fermée) ; je me tourne vers lui (blessé devant, entre nous : pas caché par mon corps) à 6° près.
    Le pair est mémorisé (dernière position vue) : les rayons sémantiques le perdent par moments."""

    def __init__(self, msg: Msg, repeats=3, face_peer=True, near=150.0, max_wait=200):
        self.bits = []
        for _ in range(repeats):
            self.bits += frame(msg) + [1, 1]
        self.face_peer, self.near, self.max_wait = face_peer, near, max_wait
        self.peer = None
        self.k = 0             # pas de préparation
        self.j = -1            # bit en cours (-1 : pas encore commencé)
        self.done = False

    def _update_peer(self, d):
        peers = drones_seen(d)
        if not peers:
            return
        x, y, _ = pose(d)
        ref = self.peer if self.peer is not None else (x, y)
        self.peer = min(peers, key=lambda q: math.hypot(q[0] - ref[0], q[1] - ref[1]))

    def step(self, d):
        if self.j >= len(self.bits):
            self.done = True
            return dict(brake(d), grasper=1)
        if self.j >= 0:
            b = self.bits[self.j]
            self.j += 1
            return dict(brake(d), grasper=b)
        self.k += 1
        self._update_peer(d)
        if self.peer is None:
            return dict(brake(d), grasper=1)
        x, y, th = pose(d)
        dist = math.hypot(self.peer[0] - x, self.peer[1] - y)
        # appel : arrêté, pince lâchée un pas sur quatre (un porteur normal ne lâche jamais) ; le témoin s'arrête et
        # s'approche ; je me tourne vers lui en attendant qu'il soit à moins de near px
        if dist > self.near and self.k > 40 and self.k < self.max_wait:     # il ne vient pas : j'y vais, pince fermée
            dx, dy = self.peer[0] - x, self.peer[1] - y
            self.k_moved = self.k
            return goto(d, (self.peer[0] - dx / dist * self.near * 0.7, self.peer[1] - dy / dist * self.near * 0.7),
                        speed=0.4, grasp=1)[0]
        moving = self.k - getattr(self, "k_moved", -99) < 8                  # juste arrêté : pas encore d'appel
        cmd = brake(d, grasp=0 if (self.k % 4 == 0 and not moving) else 1)
        e = 0.0
        if self.face_peer:
            e = (math.atan2(self.peer[1] - y, self.peer[0] - x) - th + math.pi) % (2 * math.pi) - math.pi
            cmd["rotation"] = max(-1.0, min(1.0, 2.0 * e))
        ready = dist <= self.near and abs(e) < math.radians(6.0) and abs(d.measured_angular_velocity()) < 0.02
        if (ready and self.k % 4 == 3) or self.k >= self.max_wait:
            self.j = 0
        return cmd


class FlagReader:
    """Pistes de blessés (monde, porte 30 px) ; à chaque pas, symbole = drapeau du blessé s'il est vu, None sinon."""

    def __init__(self, gate=30.0):
        self.gate = gate
        self.tracks = []          # [pos, StreamDecoder, dernier pas vu]
        self.messages = []        # (t, Msg, position du blessé)

    def observe(self, d, t, still_only=False, still_v=0.9):
        """still_only : n'avance le décodeur que si le blessé suivi est à l'arrêt (déplacement des positions moyennées sur 10 pas < still_v px/pas) ;
        pendant la marche du porteur son drapeau reste à 1 et ne compte pas."""
        seen = wounded_seen(d)
        used = set()
        for tr in self.tracks:
            best = None
            for i, (p, f) in enumerate(seen):
                if i in used:
                    continue
                dd = math.hypot(p[0] - tr[0][0], p[1] - tr[0][1])
                if dd < self.gate and (best is None or dd < best[0]):
                    best = (dd, i)
            if best is None:
                m = tr[1].push(t, None)
            else:
                used.add(best[1])
                p, f = seen[best[1]]
                tr[0] = p
                tr[2] = t
                if len(tr) < 4:
                    tr.append([])
                tr[3] = (tr[3] + [p])[-10:]
                moving = False
                if len(tr[3]) >= 10:         # extrémités moyennées sur 4 pas : le bruit de position (3 px) ne fait pas "bouger"
                    a0 = np.mean(tr[3][:4], axis=0)
                    a1 = np.mean(tr[3][-4:], axis=0)
                    moving = float(np.hypot(*(a1 - a0))) / 6.0 > still_v
                m = None if (still_only and moving) else tr[1].push(t, int(f))
            if m is not None:
                self.messages.append((t, m, tuple(tr[0])))
        for i, (p, f) in enumerate(seen):
            if i not in used:
                dec = StreamDecoder()
                dec.push(t, int(f))
                self.tracks.append([p, dec, t])
        self.tracks = [tr for tr in self.tracks if t - tr[2] < 200]

    def attention(self):
        """Un blessé porté dont le drapeau est passé à 0 dans les 40 derniers symboles : quelqu'un émet."""
        return any(0 in tr[1].buf[-40:] and 1 in tr[1].buf[-40:] for tr in self.tracks)

    def focus(self, d):
        """Piste à viser : blessé porté vu le plus récemment (drapeau à 1 ou à 0 dans les 40 derniers symboles), le plus
        proche ; None s'il n'y en a pas."""
        x, y, _ = pose(d)
        cand = [tr for tr in self.tracks if any(s == 1 for s in tr[1].buf)]    # a déjà été vu porté (piste gardée 200 pas)
        if not cand:
            return None
        return min(cand, key=lambda tr: math.hypot(tr[0][0] - x, tr[0][1] - y))[0]

    def aim(self, d, gain=1.5):
        """Rotation qui garde un rayon sémantique pile sur le blessé visé (35 rayons, 10,3° d'écart : à 150 px, un
        blessé de 24 px tombe sinon entre deux rayons). 0 si rien à viser."""
        p = self.focus(d)
        if p is None:
            return 0.0
        x, y, th = pose(d)
        b = (math.atan2(p[1] - y, p[0] - x) - th + math.pi) % (2 * math.pi) - math.pi
        rays = np.asarray(d.semantic().ray_angles)
        a = float(rays[int(np.argmin(np.abs((rays - b + math.pi) % (2 * math.pi) - math.pi)))])
        e = (b - a + math.pi) % (2 * math.pi) - math.pi
        return max(-1.0, min(1.0, gain * e))
