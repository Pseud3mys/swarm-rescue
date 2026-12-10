"""Lecture d'un blessé collé, SANS carte, GPS ni boussole : le passant regarde le mur au lidar, dans son repère.

Nom lu = (repère, côté, rang)
    repère : "sortant" (la face s'arrête, on voit au-delà : bout de mur ou angle extérieur)
             "rentrant" (la face bute sur un mur : angle intérieur)
             "bout"     (face courte entre deux angles sortants : chant d'un mur épais, petit bloc)
    côté   : +1 droite / -1 gauche  (face à l'extrémité depuis l'ouvert ; pour "bout" : moitié de la face)
    rang   : "près" / "loin" de l'extrémité (seuil 65 px) ; "" pour "bout"
L'épaisseur du mur n'intervient pas : seule la face touchée est utilisée.
"""
from __future__ import annotations

import math

import numpy as np

from canal_pince import wounded_seen_body
from marqueur import wall_points_body

SEUIL_PRES = 65.0
CHANT_MAX = 65.0                 # un chant (bout de mur) est court ; au-delà c'est une face


def droite_de(h):
    return np.array([h[1], -h[0]])


def _face(P, w):
    """Droite du mur que le blessé touche : meilleure droite (par paires de points proches) passant à ~13 px de lui.
    Renvoie (point, direction, normale vers l'observateur) ou None."""
    near = P[np.hypot(*(P - w).T) < 45.0]
    if len(near) < 4:
        return None
    best = None
    for i in range(len(near)):
        for j in range(i + 1, len(near)):
            u = near[j] - near[i]
            L = float(np.hypot(*u))
            if L < 8:
                continue
            u = u / L
            n = np.array([-u[1], u[0]])
            if -near[i] @ n < 0:
                n = -n                                           # l'observateur (origine) est du côté libre
            dw = float((w - near[i]) @ n)
            if not 6.0 <= dw <= 21.0:
                continue
            inl = near[np.abs((near - near[i]) @ n) < 4.0]
            score = len(inl) - 0.1 * abs(dw - 13.0)
            if best is None or score > best[0]:
                best = (score, inl, n)
    if best is None or len(best[1]) < 4:
        return None
    inl, n = best[1], best[2]
    c = inl.mean(axis=0)
    u = np.linalg.svd(inl - c, full_matrices=False)[2][0]
    nn = np.array([-u[1], u[0]])
    if nn @ n < 0:
        nn = -nn
    return c, u, nn


def lire(d):
    """((repère, côté, rang), distance à l'extrémité) ou None."""
    ws = wounded_seen_body(d)
    lid = d.lidar_values()
    if not ws or lid is None:
        return None
    lid, A = np.asarray(lid), np.asarray(d.lidar().ray_angles)
    w = np.array(min(ws, key=lambda x: math.hypot(*x[0]))[0])
    P = wall_points_body(d, (float(w[0]), float(w[1])))
    P = P[np.hypot(*(P - w).T) > 15.5] if len(P) else P          # points du blessé lui-même
    if len(P) < 6:
        return None
    f = _face(P, w)
    if f is None:
        return None
    c, u, n = f
    foot = w - ((w - c) @ n) * n
    on = P[np.abs((P - c) @ n) < 5.0]
    s = np.sort((on - foot) @ u)
    s = s[np.abs(s) < 220.0]
    if len(s) < 4:
        return None
    k = int(np.argmin(np.abs(s)))
    lo = hi = k                                                  # suite de points sans trou autour du pied
    ombre = lambda a, b: a < 25.0 and b > -25.0 and b - a <= 75.0      # trou fait par le blessé : pas une extrémité
    while lo > 0 and (s[lo] - s[lo - 1] <= 28.0 or ombre(s[lo - 1], s[lo])):
        lo -= 1
    while hi < len(s) - 1 and (s[hi + 1] - s[hi] <= 28.0 or ombre(s[hi], s[hi + 1])):
        hi += 1

    def bord(e, sg):                                             # nature de l'extrémité e (sens sg le long de u)
        t = u * sg
        # rentrant : un mur monte depuis l'extrémité, du côté libre
        rel = P - (foot + u * e)
        up, al = rel @ n, rel @ t
        mur = (up > 9.0) & (up < 60.0) & (np.abs(al) < 10.0)
        if int(mur.sum()) >= 3 and float(up[mur].min()) < 22.0:        # il touche l'extrémité : pas un mur d'en face
            return "rentrant"
        q = foot + u * (e + sg * 18.0) - n * 1.0
        r = float(np.hypot(*q))
        if r > 270.0:
            return None                                          # trop loin : coupé par la portée
        i = int(np.argmin(np.abs(((A - math.atan2(q[1], q[0])) + math.pi) % (2 * math.pi) - math.pi)))
        return "sortant" if (not np.isfinite(lid[i])) or lid[i] > r + 12.0 else None

    ends = [(abs(float(s[lo])), -1, bord(float(s[lo]), -1)), (abs(float(s[hi])), 1, bord(float(s[hi]), 1))]
    a, b = ends
    if a[2] == b[2] == "sortant" and a[0] + b[0] <= CHANT_MAX:   # chant : moitié gauche / droite de la face
        mid = foot + u * float(s[lo] + s[hi]) / 2
        off = float((w - mid) @ droite_de(-n))
        if abs(off) < 4.0:
            return None
        return ("bout", 1 if off > 0 else -1, ""), abs(off)
    near, other = sorted(ends)
    if near[2] is None:
        return None                                              # l'extrémité la plus proche n'est pas identifiée
    if other[2] is not None and other[0] < near[0] + 20.0:
        return None                                              # au milieu de la face : ambigu
    t = u * near[1]
    side = 1 if (t[0] * n[1] - t[1] * n[0]) > 0 else -1
    return (near[2], side, "près" if near[0] < SEUIL_PRES else "loin"), near[0]
