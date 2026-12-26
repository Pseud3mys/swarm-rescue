"""Suivi de la route et filtre de sécurité. Version grossière (README § 7 à 9 : la cible).

- follow : vitesse voulue le long de la route (freine avant les virages et l'arrivée).
- wall_faces : les murs vus comme des droites (forces.py, guard.py).
- safety : ancien filtre de sécurité, un rond ; en partie, c'est guard.py (reste : bancs, approche de pair.py).
"""
from __future__ import annotations

import math

import numpy as np

from .config import ACC, ACC_CARRY, DRAG, DRONE_R, SAFE_R, V_MAX, V_MAX_CARRY   # noqa: F401 (réexportés)

BODY = DRONE_R        # px : corps du drone (nom gardé pour les modules qui l'importent d'ici)


def follow(path, pos, carrying: bool, v_cap: float = None, seen: float = None) -> np.ndarray:
    """Vitesse voulue (monde, px/pas).

    v_cap : plafond du mode ; seen : px de route déjà vus devant (pouvoir s'arrêter avant l'inconnu)."""
    vmax = V_MAX_CARRY if carrying else V_MAX
    if v_cap is not None:
        vmax = min(vmax, v_cap)
    if seen is not None:
        vmax = min(vmax, max(math.sqrt(2.0 * (0.10 if carrying else 0.30) * max(seen - 20.0, 0.0)), 2.0))
    brake = 0.10 if carrying else 0.30
    if len(path) < 2:
        d = path[-1] - pos
        n = float(np.linalg.norm(d))
        return d / max(n, 1e-6) * min(vmax, 0.12 * n)
    # point visé : premier sommet pas encore atteint
    k = 1
    while k < len(path) - 1 and np.linalg.norm(path[k] - pos) < 12.0:
        k += 1
    d = path[k] - pos
    n = float(np.linalg.norm(d))
    u = d / max(n, 1e-6)
    # plafond : ralentir avant chaque virage à venir et à l'arrivée
    v, s, prev = vmax, n, u
    for i in range(k, len(path)):
        if i + 1 < len(path):
            seg = path[i + 1] - path[i]
            m = float(np.linalg.norm(seg))
            nxt = seg / max(m, 1e-6)
            vi = 1.5 + (vmax - 1.5) * max(0.0, float(prev @ nxt)) ** 3
        else:
            m, nxt, vi = 0.0, prev, 1.0
        v = min(v, math.sqrt(vi * vi + 2.0 * brake * s))
        s, prev = s + m, nxt
        if s > 250.0:
            break
    return u * v


FACE_REACH = 95.0      # px : murs cherchés jusque-là
TIGHT = 3.0            # px laissés de chaque côté quand le passage ne permet pas SAFE_R
GUARD_BODY = DRONE_R + 1.0   # px : idem SAFE_R pour un rayon sur un drone ou un blessé porté (les forces tiennent l'écart)


FACE_BAND = 6.0        # px : écart d'un impact à la droite de son mur (bruit du lidar : 2,5 px)
FACE_FOOT = 12.0       # px : le mur est vu à moins de ça du pied de la perpendiculaire (sinon c'est son bout que j'ai devant)


def wall_faces(P, reach, most=4, band=FACE_BAND, rough=3.5):
    """Murs vus comme des droites. P : impacts (n, 2) autour de moi ; reach : jusqu'à quelle distance chercher un mur.
    -> [(normale vers le mur, distance, rayons de ce mur)]. Un rayon seul se trompe de 2,5 px,
    et le plus proche d'un mur est toujours le plus faux : la droite, elle, est juste à moins de 1 px. Les impacts
    restants (bouts de mur, piliers, coins) sont à traiter un par un. band, rough : écart à la droite et écart type admis ; plus
    serrés pour des impacts débruités (guard.Scans)."""
    out = []
    r = np.hypot(P[:, 0], P[:, 1])
    left = r < reach
    allp = np.ones(len(P), bool)
    for _ in range(most):
        if int(left.sum()) < 5:
            break
        i = int(np.argmin(np.where(left, r, np.inf)))
        n = P[i] / max(float(r[i]), 1e-6)
        near = allp & (np.hypot(P[:, 0] - P[i, 0], P[:, 1] - P[i, 1]) < 25.0)
        on = near
        for whole in (False, True, True):                    # droite des voisins, puis de tout le mur
            if whole:
                on = allp & (np.abs(P @ n - dist) < band)
            if int(on.sum()) < 5:
                break
            Q = P[on]
            c = Q.mean(0)
            X = Q - c
            sxx, syy, sxy = float(X[:, 0] @ X[:, 0]), float(X[:, 1] @ X[:, 1]), float(X[:, 0] @ X[:, 1])
            a = 0.5 * math.atan2(2.0 * sxy, sxx - syy)      # direction du mur
            n = np.array((-math.sin(a), math.cos(a)))
            dist = float(c @ n)
            if dist < 0.0:
                n, dist = -n, -dist
        left[i] = False
        if int(on.sum()) < 5:
            continue
        t = P[on] @ np.array((-n[1], n[0]))
        lo, hi = float(t.min()), float(t.max())
        rms = math.sqrt(float(np.mean((P[on] @ n - dist) ** 2)))
        if hi - lo < 16.0 or rms > rough or int((np.abs(t) < FACE_FOOT).sum()) < 3:
            continue
        on = allp & (np.abs(P @ n - dist) < band + 0.02 * r)
        out.append((n, dist, on))
        allp &= ~on
        left &= ~on
    return out


def _unit(u):
    return u / max(math.hypot(float(u[0]), float(u[1])), 1.0)


def safety(cmd_body: np.ndarray, vel_body: np.ndarray, lidar, angles, ignore, carrying: bool, soft=None, body=None,
           body_vel=None) -> np.ndarray:
    """cmd, vitesse : repère du drone. Chaque rayon limite la vitesse vers lui à ce qu'on peut encore freiner.

    Un mur droit (wall_faces) compte pour une seule limite, vers lui : le longer ne freine pas la marche. cmd peut dépasser
    le disque unité : ce qu'un mur refuse est retiré d'abord, et la poussée ainsi libérée va au reste.
    Dernier frein seulement : glisser le long d'un mur ou d'un drone est l'affaire des forces (forces.py).
    soft : rayons sur un blessé, approchés de plus près (le toucher ne coûte rien).
    body, body_vel : rayons sur un autre drone ou le blessé qu'il porte, et sa vitesse (n, 2) dans mon repère : s'il
    s'éloigne, je peux le suivre d'autant."""
    acc = ACC_CARRY if carrying else ACC
    brake = 0.6 * acc
    guard = SAFE_R
    r = np.asarray(lidar, float)
    use = np.isfinite(r) & (r < 150.0)
    if ignore is not None:
        use &= ~ignore
    if not use.any():
        return _unit(cmd_body)
    au = angles[use]
    N = np.column_stack((np.cos(au), np.sin(au)))
    d = r[use]
    room = d - guard
    if soft is not None:
        room = room + 4.0 * soft[use]
    away = np.zeros(len(d))
    if body is not None:
        room = np.where(body[use], d - GUARD_BODY, room)
        away = np.maximum((body_vel[use] * N).sum(1), 0.0) * body[use]
    P = d[:, None] * N
    solid = np.ones(len(d), bool) if body is None else ~body[use]
    if soft is not None:
        solid &= ~soft[use]
    at = np.flatnonzero(solid)
    keep = np.ones(len(d), bool)
    faces = wall_faces(P[at], FACE_REACH)
    if faces:                                          # un mur : une seule limite, vers lui (le longer ne freine pas)
        g = [guard] * len(faces)
        for i, fi in enumerate(faces):                 # passage étroit : la garde se partage entre les deux murs
            for fj in faces:
                if float(fi[0] @ fj[0]) < -0.9:
                    g[i] = min(g[i], 0.5 * (fi[1] + fj[1]) - TIGHT)
        for f in faces:
            keep[at[f[2]]] = False
        N = np.vstack((N[keep], [f[0] for f in faces]))
        room = np.concatenate((room[keep], [f[1] - gi for f, gi in zip(faces, g)]))
        away = np.concatenate((away[keep], np.zeros(len(faces))))
    vlim = np.where(room > 0, np.sqrt(2.0 * brake * np.maximum(room, 0.0)), np.maximum(0.2 * room, -1.0)) + away
    b = (vlim - DRAG * (N @ vel_body)) / acc      # contrainte : N u <= b

    def solve(c):
        c = c.copy()
        for k in range(20):
            viol = N @ c - b
            i = int(np.argmax(viol))
            vi = float(viol[i])
            if vi <= 1e-3:
                break
            c = c - vi * N[i]
            m = math.hypot(float(c[0]), float(c[1]))
            if m > 1.0 and k > 4:
                c = c / m
        return _unit(c)

    return solve(cmd_body)
