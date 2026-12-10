"""M6 : un blessé posé à une distance voulue d'un obstacle quelconque dit un message (2 bits = 4 classes de distance).

Donneur (Giver) : seulement ses capteurs. Il pousse le blessé contre l'obstacle en avançant (contact = le drone cale :
vitesse mesurée ~0 alors qu'il pousse), note la distance lidar avant D0 à ce moment (étalonnage en ligne : elle contient
le décalage drone-blessé, quel que soit l'obstacle), recule tenant le blessé jusqu'à D0 + g (le blessé est alors à g px
de l'obstacle), freine, attend, lâche, s'éloigne.

Passant (Passer) : lit la distance du blessé à l'obstacle le plus proche DANS SON REPÈRE (aucun GPS ni boussole :
leur bruit lent ne compte pas), à chaque pas où le blessé est vu ; médiane sur le passage.
"""
from __future__ import annotations

import math

import numpy as np

from banc import brake, goto, pose
from canal_pince import wounded_seen_body

R_W = 12.0          # rayon d'un blessé (px)


def fwd_lidar(d, half_deg=4.0):
    """Distance lidar droit devant (min sur +-half_deg), ou None."""
    lid = d.lidar_values()
    if lid is None:
        return None
    A = np.asarray(d.lidar().ray_angles)
    m = np.abs(A) <= math.radians(half_deg)
    v = np.asarray(lid)[m]
    v = v[np.isfinite(v)]
    return float(v.min()) if v.size else None


class Giver:
    """Phases : take, push (jusqu'au contact), back (jusqu'à D0 + gap), settle, release, leave."""

    def __init__(self, gap, leave_to, push_speed=0.35, settle=14):
        self.gap, self.leave_to, self.push_speed, self.settle = gap, leave_to, push_speed, settle
        self.phase, self.k = "take", 0
        self.D0 = None
        self.stall = 0
        self.log = {}

    def step(self, d):
        self.k += 1
        x, y, th = pose(d)
        v = float(np.hypot(*d.measured_velocity()))
        if self.phase == "take":
            c = goto(d, (x + 4, y), grasp=1, face=0.0)[0]
            if self.k > 30:
                self.phase, self.k = "push", 0
            return c
        if self.phase == "push":
            c = {"forward": self.push_speed, "lateral": 0.0, "rotation": 0.0, "grasper": 1}
            self.stall = self.stall + 1 if (self.k > 15 and v < 0.35) else 0
            if self.stall >= 8:
                self.D0 = fwd_lidar(d)
                self.log["D0"] = self.D0
                self.phase, self.k = "back", 0
            return c
        if self.phase == "back":
            f = fwd_lidar(d)
            target = (self.D0 or 0.0) + self.gap
            if self.gap <= 0:
                self.phase, self.k = "settle", 0
                return brake(d, grasp=1)
            if f is not None and f >= target - 8.0:
                self.phase, self.k = "settle", 0
                return brake(d, grasp=1)
            return {"forward": -0.25, "lateral": 0.0, "rotation": 0.0, "grasper": 1}
        if self.phase == "settle":
            c = brake(d, grasp=1)
            if self.k > self.settle and v < 0.1:
                self.phase, self.k, self.fbuf = ("trim" if self.gap > 0 else "release"), 0, []
            return c
        if self.phase == "trim":                         # ajustement fin : distance lidar avant moyennée, pas de 0,5 px
            f = fwd_lidar(d)
            if f is not None:
                self.fbuf = (self.fbuf + [f])[-8:]
            target = (self.D0 or 0.0) + self.gap
            cmd = brake(d, grasp=1)
            if len(self.fbuf) >= 8 and self.k > 6:
                err = target - float(np.mean(self.fbuf))     # > 0 : il faut reculer
                self.log["err_trim"] = err
                if abs(err) <= 1.0 or self.k > 70:
                    self.phase, self.k = "release", 0
                else:
                    cmd["forward"] = float(np.clip(-0.035 * err, -0.10, 0.10))
                    self.fbuf = self.fbuf[-4:]
            return cmd
        if self.phase == "release":
            c = brake(d, grasp=0)
            if self.k > 6:
                self.phase, self.k = "leave", 0
            return c
        c, dist = goto(d, self.leave_to, speed=0.5, grasp=0, face=0.0)
        if dist < 8:
            self.phase = "done"
        return c


def wall_points_body(d, exclude, margin_deg=9.0):
    """Points du lidar (repère du drone) qui ne sont PAS le blessé : on retire les rayons dans +-margin_deg du blessé
    quand leur distance est celle du blessé (à 18 px)."""
    lid = d.lidar_values()
    if lid is None:
        return np.zeros((0, 2))
    A = np.asarray(d.lidar().ray_angles)
    L = np.asarray(lid)
    ok = np.isfinite(L) & (L < 295.0)
    bx, by = exclude
    rb = math.hypot(bx, by)
    ab = math.atan2(by, bx)
    rel = np.abs((A - ab + math.pi) % (2 * math.pi) - math.pi)
    near_w = (rel < math.radians(margin_deg)) & (np.abs(L - rb) < 18.0)
    keep = ok & ~near_w
    return np.stack([L[keep] * np.cos(A[keep]), L[keep] * np.sin(A[keep])], axis=1)


def gap_estimate(d, max_range=170.0):
    """Estimation de la distance centre du blessé -> obstacle le plus proche, dans le repère du drone ; None si rien."""
    ws = wounded_seen_body(d)
    if not ws:
        return None
    (bx, by), _ = min(ws, key=lambda w: math.hypot(*w[0]))
    if math.hypot(bx, by) > max_range:
        return None
    pts = wall_points_body(d, (bx, by))
    if len(pts) < 3:
        return None
    dist = np.hypot(pts[:, 0] - bx, pts[:, 1] - by)
    return float(dist.min())


def gap_estimates(d, max_range=170.0, near=110.0):
    """(min, droite) : deux estimations de la distance centre du blessé -> obstacle, repère du drone.
    min : point lidar le plus proche (biaisé vers le haut par l'échantillonnage, sensible aux autres objets) ;
    droite : les points lidar à moins de `near` px du blessé, ajustés par une droite (PCA) ; distance perpendiculaire
    du blessé à cette droite, si les points sont bien alignés (axe long >= 4 x axe court), sinon le min."""
    ws = wounded_seen_body(d)
    if not ws:
        return None
    (bx, by), _ = min(ws, key=lambda w: math.hypot(*w[0]))
    if math.hypot(bx, by) > max_range:
        return None
    pts = wall_points_body(d, (bx, by))
    if len(pts) < 3:
        return None
    dist = np.hypot(pts[:, 0] - bx, pts[:, 1] - by)
    dmin = float(dist.min())
    near_pts = pts[dist < near]
    if len(near_pts) < 6:
        return dmin, dmin
    # points du mur le plus proche seulement : ceux à moins de dmin + 35 px
    sel = near_pts[np.hypot(near_pts[:, 0] - bx, near_pts[:, 1] - by) < dmin + 35.0]
    if len(sel) < 6:
        return dmin, dmin
    c = sel.mean(axis=0)
    u, sv, vt = np.linalg.svd(sel - c, full_matrices=False)
    if sv[1] > 0 and sv[0] / sv[1] < 4.0:
        return dmin, dmin
    n = vt[1]                                    # normale de la droite
    return dmin, float(abs((bx - c[0]) * n[0] + (by - c[1]) * n[1]))


def silhouette_gap(d, max_range=170.0):
    """Écart entre la silhouette lidar du blessé et l'obstacle le plus proche (repère du drone, lidar seul pour l'écart :
    pas de biais de la distance sémantique). Silhouette = rayons à moins de 14 deg du blessé dont la distance est celle du
    blessé (a 16 px près) ; obstacle = les autres rayons (< 295 px). Renvoie l'écart minimal entre les deux ensembles de
    points, ou None."""
    ws = wounded_seen_body(d)
    if not ws:
        return None
    (bx, by), _ = min(ws, key=lambda w: math.hypot(*w[0]))
    rb = math.hypot(bx, by)
    if rb > max_range:
        return None
    lid = d.lidar_values()
    if lid is None:
        return None
    A = np.asarray(d.lidar().ray_angles)
    L = np.asarray(lid)
    ok = np.isfinite(L) & (L < 295.0)
    ab = math.atan2(by, bx)
    rel = np.abs((A - ab + math.pi) % (2 * math.pi) - math.pi)
    on_w = ok & (rel < math.radians(14.0)) & (np.abs(L - (rb - 12.0)) < 16.0)
    wall = ok & ~on_w
    if on_w.sum() < 2 or wall.sum() < 3:
        return None
    P = np.stack([L * np.cos(A), L * np.sin(A)], axis=1)
    S, Wp = P[on_w], P[wall]
    dd = np.hypot(S[:, None, 0] - Wp[None, :, 0], S[:, None, 1] - Wp[None, :, 1])
    return float(dd.min())
