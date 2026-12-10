"""M6b : blessé en CONTACT avec la fin d'un mur (ou le jambage d'une porte). 4 classes = (côté, près / loin de l'extrémité).

Pourquoi le contact : sur les 324 blessés des 19 cartes du dépôt, aucun n'est à moins de 14,5 px (centre) d'un mur
(minimum naturel 15 px) ; un blessé réellement collé (13,2 px) ne peut donc pas être pris pour un blessé naturel. Le code
est dans le LIEU du contact :
    côté   : le blessé est à gauche ou à droite de la direction mur -> extrémité (t), de la normale n du mur
    près   : à 25 px de l'extrémité ; loin : à 110 px (seuils de lecture : < 65 px près, > 85 px loin)

Donneur (GiverEnd) : tient le blessé face au mur à ~80 px, longe le mur vers l'extrémité (il sait de quel côté elle est),
détecte la fin du mur au saut de son lidar avant, revient de `a` px (GPS relatif, sur 100 px), pousse le blessé contre le
mur jusqu'au calage, lâche, s'éloigne.
Passant : lecture dans son repère (aucun GPS, aucune boussole).
"""
from __future__ import annotations

import math

import numpy as np

from banc import brake, goto, pose
from canal_danse import world_cmd
from canal_pince import wounded_seen_body
from marqueur import fwd_lidar, silhouette_gap, wall_points_body


class GiverEnd:
    def __init__(self, side, along, end_dir=(1.0, 0.0), leave_to=(0.0, 0.0), push_speed=0.3):
        self.side, self.along, self.end_dir, self.leave_to, self.push_speed = side, along, end_dir, leave_to, push_speed
        self.phase, self.k = "take", 0
        self.heading = -math.pi / 2 if side > 0 else math.pi / 2          # face au mur
        self.f_ref = None
        self.jump = 0
        self.x_end = None
        self.stall = 0
        self.log = {}

    def step(self, d):
        self.k += 1
        x, y, th = pose(d)
        v = float(np.hypot(*d.measured_velocity()))
        ex, ey = self.end_dir
        if self.phase == "take":
            e = (self.heading - th + math.pi) % (2 * math.pi) - math.pi
            c = {"forward": 0.25 if self.k < 25 else 0.0, "lateral": 0.0, "rotation": max(-1.0, min(1.0, 2.0 * e)), "grasper": 1}
            if self.k > 40:
                self.phase, self.k = "strafe", 0
            return c
        if self.phase == "strafe":                          # longe le mur vers l'extrémité, cap tenu vers le mur
            alpha = math.radians(50.0) * (1 if self.side > 0 else -1)          # rayon oblique vers l'extrémité
            lid = d.lidar_values()
            A = np.asarray(d.lidar().ray_angles)
            f = float(np.asarray(lid)[int(np.argmin(np.abs(A - alpha)))]) if lid is not None else None
            if self.k == 8:
                self.f_ref = f
            c = world_cmd(d, ex, ey, 0.30)
            c["grasper"] = 1
            e = (self.heading - th + math.pi) % (2 * math.pi) - math.pi
            c["rotation"] = max(-1.0, min(1.0, 2.0 * e))
            if self.k > 10 and self.f_ref is not None and f is not None:
                self.jump = self.jump + 1 if f > self.f_ref + 40.0 else 0
                if self.jump >= 2:                          # le rayon vient de passer l'extrémité : elle est à f_ref sin(alpha) devant
                    off = self.f_ref * math.sin(math.radians(50.0))
                    self.x_end = (x + ex * off, y + ey * off)
                    self.log["x_end_giver"] = (round(self.x_end[0], 1), round(self.x_end[1], 1))
                    self.phase, self.k = "back", 0
            return c
        if self.phase == "back":                            # revient de `along` px (le long du mur), cap tenu
            tx = self.x_end[0] - ex * self.along
            ty = self.x_end[1] - ey * self.along
            c, dist = goto(d, (tx, ty), speed=0.35, grasp=1, face=self.heading, tol=2.0)
            c["grasper"] = 1
            if dist < 3.0 and v < 0.3 and self.k > 5:
                self.phase, self.k, self.stall = "push", 0, 0
            return c
        if self.phase == "push":                            # contre le mur, jusqu'au calage
            fx, fy = (0.0, -1.0) if self.side > 0 else (0.0, 1.0)
            c = world_cmd(d, fx, fy, self.push_speed)
            c["grasper"] = 1
            e = (self.heading - th + math.pi) % (2 * math.pi) - math.pi
            c["rotation"] = max(-1.0, min(1.0, 2.0 * e))
            self.stall = self.stall + 1 if (self.k > 12 and v < 0.35) else 0
            if self.stall >= 8:
                self.phase, self.k = "release", 0
            return c
        if self.phase == "release":
            c = brake(d, grasp=0)
            if self.k > 6:
                self.phase, self.k = "leave", 0
            return c
        c, dist = goto(d, self.leave_to, speed=0.5, grasp=0, face=self.heading)
        if dist < 8:
            self.phase = "done"
        return c


_dbg = []


def read_wall_end(d, contact_max=6.5):
    """Lecture d'un blessé collé à une fin de mur, repère du drone seulement. Renvoie un dict ou None :
    gap (silhouette), side (+1 / -1 : gauche / droite de la direction mur -> extrémité), along (px depuis l'extrémité),
    cls = 2 * (side > 0) + (along > 65)."""
    sg = silhouette_gap(d)
    if sg is None or sg > contact_max:
        return None
    ws = wounded_seen_body(d)
    if not ws:
        return None
    (bx, by), _ = min(ws, key=lambda w: math.hypot(*w[0]))
    P = wall_points_body(d, (bx, by))
    if len(P) < 8:
        return None
    dist = np.hypot(P[:, 0] - bx, P[:, 1] - by)
    near = P[dist < 60.0]
    if len(near) < 5:
        return None
    c = near.mean(axis=0)
    u_, sv, vt = np.linalg.svd(near - c, full_matrices=False)
    if sv[1] > 0 and sv[0] / sv[1] < 4.0:
        return None                                          # pas un mur plat
    u = vt[0]
    n = np.array([-u[1], u[0]])
    if (-c[0]) * n[0] + (-c[1]) * n[1] < 0:
        n = -n                                               # normale vers l'observateur (même face que le blessé)
    rel = P - c
    perp = np.abs(rel @ n)
    line = P[(perp < 10.0) & (np.hypot(*(P - np.array([bx, by])).T) < 220.0)]
    if len(line) < 6:
        return None
    foot = np.array([bx, by]) - ((np.array([bx, by]) - c) @ n) * n
    s = (line - foot) @ u
    smin, smax = float(s.min()), float(s.max())
    lid = np.asarray(d.lidar_values())
    A = np.asarray(d.lidar().ray_angles)

    def libre(e):                                            # le mur s'arrête-t-il vraiment en `e` (le rayon voit au-delà) ?
        q = foot + u * (e + math.copysign(18.0, e))
        r = math.hypot(*q)
        if r > 270.0:
            return False                                     # trop loin pour trancher : coupé par la portée, pas une extrémité
        i = int(np.argmin(np.abs(((A - math.atan2(q[1], q[0])) + math.pi) % (2 * math.pi) - math.pi)))
        return (not np.isfinite(lid[i])) or lid[i] > r + 12.0

    cands = [e for e in (smin, smax) if libre(e)]
    if not cands:
        return None
    ext = min(cands, key=abs)
    if abs(ext) > 170.0:
        return None
    t = u * math.copysign(1.0, ext)
    side = 1 if (t[0] * n[1] - t[1] * n[0]) > 0 else -1
    along = abs(ext)
    if False: _dbg.append((round(float((np.array([bx,by])-c)@n),1),round(float(np.hypot(*(np.array([bx,by])-foot))),1),round(float(smin)),round(float(smax)),[round(float(v),2) for v in u]))
    return dict(gap=sg, side=side, along=along, cls=2 * (1 if side > 0 else 0) + (1 if along > 65.0 else 0))
