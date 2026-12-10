"""Suivi de la route et filtre de sécurité. Version grossière (README § 7 à 9 : la cible).

- follow : vitesse voulue le long de la route (freine avant les virages et l'arrivée).
- safety : commande modifiée le moins possible pour pouvoir s'arrêter avant chaque impact lidar.
"""
from __future__ import annotations

import math

import numpy as np

BODY = 14.0           # px : corps du drone
V_MAX, V_MAX_CARRY = 11.0, 3.6
ACC, ACC_CARRY = 0.55, 0.18
DRAG = 0.95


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


def safety(cmd_body: np.ndarray, vel_body: np.ndarray, lidar, angles, ignore, carrying: bool) -> np.ndarray:
    """cmd, vitesse : repère du drone. Chaque rayon limite la vitesse vers lui à ce qu'on peut encore freiner."""
    acc = ACC_CARRY if carrying else ACC
    brake = 0.6 * acc
    r = np.asarray(lidar, float)
    use = np.isfinite(r) & (r < 150.0)
    if ignore is not None:
        use &= ~ignore
    u = cmd_body.copy()
    if not use.any():
        return u
    N = np.stack((np.cos(angles[use]), np.sin(angles[use])), 1)
    gap = r[use] - BODY - 4.0
    vlim = np.where(gap > 0, np.sqrt(2.0 * brake * np.maximum(gap, 0.0)), np.maximum(0.2 * gap, -1.0))
    b = (vlim - DRAG * (N @ vel_body)) / acc            # contrainte : N u <= b
    for _ in range(20):
        viol = N @ u - b
        i = int(np.argmax(viol))
        if viol[i] <= 1e-3:
            break
        u = u - viol[i] * N[i]
        m = float(np.linalg.norm(u))
        if m > 1.0:
            u = u / m
    return u
