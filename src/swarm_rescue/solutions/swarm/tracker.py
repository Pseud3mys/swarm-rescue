"""Suivi des drones voisins par les capteurs (sans radio) : capteur sémantique + lidar.

Le capteur sémantique voit les drones à < 200 px (distance jusqu'à la SURFACE, direction discrétisée ~10°) ; le lidar
(181 rayons, sigma 2,5 px) recale la distance quand le rayon le plus proche en direction touche ce drone. Les détections
sont associées aux pistes existantes (plus proche voisin de la position prédite) et filtrées alpha-bêta (position,
vitesse). Sert à l'évitement quand la radio manque (zone sans communication), et plus tard à la détection des zones
(un voisin silencieux mais VU est vivant).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Track:
    pos: np.ndarray
    vel: np.ndarray
    t: int                 # dernier pas où il a été vu
    n: int = 1             # nombre de mises à jour


class DroneTracker:
    def __init__(self, radius: float = 10.0, gate: float = 30.0, keep: int = 5, alpha: float = 0.6, beta: float = 0.3):
        self.radius, self.gate, self.keep, self.alpha, self.beta = radius, gate, keep, alpha, beta
        self.tracks: list[Track] = []
        self._t = None

    def update(self, t: int, pose, semantic, lidar=None, angles=None) -> None:
        dt = 1 if self._t is None else max(t - self._t, 1)
        self._t = t
        dets = []
        for det in semantic:
            if det.kind != "drone" or det.distance <= 0.0:
                continue
            r = det.distance
            if lidar is not None and angles is not None and len(angles):
                i = int(np.argmin(np.abs((np.asarray(angles) - det.angle + math.pi) % (2 * math.pi) - math.pi)))
                if np.isfinite(lidar[i]) and abs(lidar[i] - r) < 15.0:
                    r = 0.5 * (r + float(lidar[i]))           # recalage lidar (même surface vue)
            a = pose.theta + det.angle
            dets.append(pose.pos + (r + self.radius) * np.array((math.cos(a), math.sin(a))))
        # un drone renvoie souvent plusieurs rayons sémantiques (directions voisines) : une détection par drone, sinon
        # des pistes fantômes décalées de 20-50 px (prises pour des drones muets : fausses épaves, faux évitements)
        merged = []
        for z in dets:
            for grp in merged:
                if float(np.linalg.norm(z - grp[0] / grp[1])) < 2.5 * self.radius:
                    grp[0] += z
                    grp[1] += 1
                    break
            else:
                merged.append([np.array(z, float), 1])
        dets = [g[0] / g[1] for g in merged]
        used = set()
        for tr in self.tracks:                                 # association : plus proche de la position prédite
            pred = tr.pos + tr.vel * dt
            best, bd = None, self.gate
            for k, z in enumerate(dets):
                d = float(np.linalg.norm(z - pred))
                if k not in used and d < bd:
                    best, bd = k, d
            if best is None:
                continue
            used.add(best)
            res = dets[best] - pred
            tr.pos = pred + self.alpha * res
            tr.vel = tr.vel + (self.beta / dt) * res
            tr.t, tr.n = t, tr.n + 1
        for k, z in enumerate(dets):
            if k not in used:
                self.tracks.append(Track(np.array(z, float), np.zeros(2), t))
        self.tracks = [tr for tr in self.tracks if t - tr.t <= self.keep]

    def visible(self, t: int, max_age: int = 2) -> list[Track]:
        return [tr for tr in self.tracks if t - tr.t <= max_age]
