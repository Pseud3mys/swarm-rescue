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
    trail: list = None     # [(t, x, y)] positions récentes (vitesse réelle sur ~10 pas, brain_avoid)

    def moved_speed(self, t: int, span: int = 10) -> float:
        """Vitesse moyenne réellement parcourue sur ~span pas (px/pas) ; 0 si trop peu d'historique. Moins bruitée que
        vel (direction sémantique discrétisée ~10°) : un drone arrêté ne semble plus avancer."""
        old = [q for q in (self.trail or ()) if t - q[0] >= span]
        if not old:
            return 0.0
        t0, x0, y0 = old[-1]
        return math.hypot(float(self.pos[0]) - x0, float(self.pos[1]) - y0) / max(t - t0, 1)


class DroneTracker:
    def __init__(self, radius: float = 14.0, gate: float = 30.0, keep: int = 5, alpha: float = 0.4, beta: float = 0.1,
                 lidar_bearing: bool = True, offset: float = 8.0):
        """lidar_bearing : direction de chaque détection prise au CENTRE des rayons lidar qui touchent le drone (2° entre
        rayons) au lieu de la direction sémantique (35 rayons, ~10° : +-9 px de côté à 100 px). offset : distance de la
        surface vue au centre du drone (8 px : sans biais, mesuré). Filtre alpha-bêta 0,4 / 0,1 (avant 0,6 / 0,3 :
        vitesse aussi bruitée que la vitesse d'un drone). Hors ligne (700 pas, carte de bouchon) : position méd
        8,5 -> 4,9 px, vitesse p90 4,0 -> 1,9 px/pas, biais radial +6 -> +1 px."""
        self.radius, self.gate, self.keep, self.alpha, self.beta = radius, gate, keep, alpha, beta
        self.lidar_bearing = lidar_bearing
        self.offset = offset
        self.tracks: list[Track] = []
        self._t = None

    def _bearing(self, a_sem: float, r: float, lidar, A) -> float:
        """Direction affinée au lidar : moyenne des directions des rayons, à moins de 9° de la direction sémantique, dont
        la distance est celle du drone (à 12 px près). Si ces rayons couvrent plus large qu'un drone (drone collé à un
        mur, deux drones côte à côte), on garde la direction sémantique."""
        rel = (A - a_sem + math.pi) % (2 * math.pi) - math.pi
        hit = (np.abs(rel) < math.radians(9.0)) & np.isfinite(lidar) & (np.abs(lidar - r) < 12.0)
        if not hit.any():
            return a_sem
        aa = rel[hit]
        half = math.atan2(self.radius, max(r, 1.0)) + math.radians(2.0)
        return a_sem + float(aa.mean()) if float(aa.max() - aa.min()) <= 2.0 * half else a_sem

    def update(self, t: int, pose, semantic, lidar=None, angles=None) -> None:
        dt = 1 if self._t is None else max(t - self._t, 1)
        self._t = t
        dets = []
        seen = [det for det in semantic if det.kind == "drone" and det.distance > 0.0]
        near = None                                            # rayon lidar le plus proche de chaque détection
        if seen and lidar is not None and angles is not None and len(angles):
            A = np.asarray(angles)
            da = np.array([det.angle for det in seen])
            near = np.argmin(np.abs((A[None, :] - da[:, None] + math.pi) % (2 * math.pi) - math.pi), axis=1)
        px0, py0 = float(pose.pos[0]), float(pose.pos[1])
        for k, det in enumerate(seen):
            r = det.distance
            a_det = det.angle
            if near is not None:
                i = int(near[k])
                if np.isfinite(lidar[i]) and abs(lidar[i] - r) < 15.0:
                    r = 0.5 * (r + float(lidar[i]))           # recalage lidar (même surface vue)
                if self.lidar_bearing:
                    a_det = self._bearing(det.angle, r, np.asarray(lidar, float), A)
            a = pose.theta + a_det
            sr = r + self.offset
            dets.append((px0 + sr * math.cos(a), py0 + sr * math.sin(a)))
        # un drone renvoie souvent plusieurs rayons sémantiques (directions voisines) : une détection par drone, sinon
        # des pistes fantômes décalées de 20-50 px (prises pour des drones muets : fausses épaves, faux évitements).
        # Nombres simples plutôt que vecteurs numpy de 2 éléments (même calcul, ~10 fois plus rapide)
        merged = []
        lim = 2.5 * self.radius
        for zx, zy in dets:
            for grp in merged:
                cx, cy = grp[0] / grp[2], grp[1] / grp[2]
                if math.sqrt((zx - cx) ** 2 + (zy - cy) ** 2) < lim:
                    grp[0] += zx
                    grp[1] += zy
                    grp[2] += 1
                    break
            else:
                merged.append([zx, zy, 1])
        dets = [(g[0] / g[2], g[1] / g[2]) for g in merged]
        used = set()
        for tr in self.tracks:                                 # association : plus proche de la position prédite
            qx, qy = float(tr.pos[0]) + float(tr.vel[0]) * dt, float(tr.pos[1]) + float(tr.vel[1]) * dt
            best, bd = None, self.gate
            for k, (zx, zy) in enumerate(dets):
                d = math.sqrt((zx - qx) ** 2 + (zy - qy) ** 2)
                if k not in used and d < bd:
                    best, bd = k, d
            if best is None:
                continue
            used.add(best)
            pred = np.array((qx, qy))
            res = np.array(dets[best]) - pred
            tr.pos = pred + self.alpha * res
            tr.vel = tr.vel + (self.beta / dt) * res
            tr.t, tr.n = t, tr.n + 1
            tr.trail = ((tr.trail or []) + [(t, float(tr.pos[0]), float(tr.pos[1]))])[-20:]
        for k, z in enumerate(dets):
            if k not in used:
                self.tracks.append(Track(np.array(z, float), np.zeros(2), t))
        self.tracks = [tr for tr in self.tracks if t - tr.t <= self.keep]

    def visible(self, t: int, max_age: int = 2) -> list[Track]:
        return [tr for tr in self.tracks if t - tr.t <= max_age]
