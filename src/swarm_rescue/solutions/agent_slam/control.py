"""Contrôleur prédictif (README § 8 et 9.1) : suivi de route, vitesse et sécurité en un seul calcul.

À chaque pas, une centaine de conduites candidates sont simulées avec la physique exacte du simulateur
(v' = 0,95 v + a u, u dans le disque unité) : HORIZON pas de conduite, puis freinage jusqu'à l'arrêt. Une candidate
est refusée si le disque du drone touche un impact lidar à un moment de cette trajectoire. Parmi les autres, on garde
celle qui avance le plus sur la route ; seule sa première commande est envoyée.

Conséquences :
- la vitesse dans les virages n'est pas réglée à part : une vitesse trop forte dérive ou touche, et perd ;
- chaque commande envoyée garde un moyen de s'arrêter sans toucher (le freinage a été vérifié) ;
- le filtre de sécurité est la même chose : on ne freine que si la trajectoire touche vraiment.
"""
from __future__ import annotations

import math

import numpy as np

from .config import ACC, ACC_CARRY, DRAG, SAFE_R, V_MAX, V_MAX_CARRY   # table physique unique

SAFE = SAFE_R             # px : centre du drone -> impact lidar (corps : 12 à 17 px)
HORIZON = 12              # pas de conduite simulés avant le freinage
TAIL = 26                 # pas de freinage au plus
LOOK = np.array((24.0, 48.0, 90.0, 140.0))                        # px devant sur la route
SPEED = np.array((1.0, 0.7, 0.45, 0.25, 0.1))                     # part de la vitesse max
_ANG = np.arange(12) * (2 * math.pi / 12)
FREE_DIR = np.stack((np.cos(_ANG), np.sin(_ANG)), 1)             # sorties de secours, hors route
FREE_SPEED = (0.35,)
HIT_CELL = 5.0            # px : un impact gardé par case (les rayons proches se doublent)


def _arc(path):
    seg = np.diff(path, axis=0)
    length = np.maximum(np.linalg.norm(seg, axis=1), 1e-6)
    return seg, length, np.concatenate(([0.0], np.cumsum(length)))


class _Route:
    """La route échantillonnée tous les 4 px : projection et point visé se lisent dans des tables."""

    def __init__(self, path, pos, reach: float):
        if len(path) < 2:
            path = np.array((pos, path[-1]))
        seg, length, s = _arc(path)
        t = np.clip(((pos - path[:-1]) * seg).sum(1) / length ** 2, 0.0, 1.0)
        gap = np.linalg.norm(path[:-1] + seg * t[:, None] - pos, axis=1)
        k = int(np.flatnonzero(gap <= gap.min() + 4.0)[-1]) if len(gap) else 0
        self.s0 = s[k] + t[k] * length[k]
        self.end = s[-1]
        lo, hi = max(self.s0 - 24.0, 0.0), min(self.s0 + reach, self.end)
        self.s = np.append(np.arange(lo, hi, 4.0), hi)
        self.p = np.stack((np.interp(self.s, s, path[:, 0]), np.interp(self.s, s, path[:, 1])), 1)

    def project(self, X, i):
        """Indice de table du point de route le plus proche, cherché autour de l'indice précédent (pas de saut à
        travers un mur quand la route fait demi-tour)."""
        w = np.clip(i[:, None] + np.arange(-3, 7)[None, :], 0, len(self.s) - 1)
        d = ((self.p[w] - X[:, None, :]) ** 2).sum(2)
        j = np.argmin(d, 1)
        rows = np.arange(len(X))
        return w[rows, j], d[rows, j]


def drive(pos, vel, path, hits, carrying: bool, v_cap: float = None, seen: float = None, want=None,
          radius=None) -> np.ndarray:
    """Commande (repère monde, disque unité).

    hits : impacts lidar (monde) ; radius : marge par impact (défaut SAFE) ; seen : px de route vus devant (mode
    prudent : s'arrêter avant) ; want : vitesse imposée (approche à vue), la route est alors ignorée."""
    pos, vel = np.asarray(pos, float), np.asarray(vel, float)
    acc = ACC_CARRY if carrying else ACC
    vmax = V_MAX_CARRY if carrying else V_MAX
    if v_cap is not None:
        vmax = min(vmax, v_cap)
    route = None if want is not None or path is None else _Route(np.asarray(path, float), pos, 360.0)

    # ---- candidates : (visée, vitesse) le long de la route, puis des directions libres
    if route is not None:
        look = np.repeat(LOOK, len(SPEED))
        v_route = np.tile(SPEED * vmax, len(LOOK))
        fixed = np.concatenate([FREE_DIR * f * vmax for f in FREE_SPEED] + [np.zeros((1, 2))])
    else:
        look = v_route = np.zeros(0)
        base = np.zeros(2) if want is None else np.asarray(want, float)
        fixed = np.concatenate([base[None] * f for f in (1.0, 0.7, 0.4)]
                               + [FREE_DIR * f * vmax for f in FREE_SPEED] + [np.zeros((1, 2))])
    nr, n = len(look), len(look) + len(fixed)

    # ---- impacts qui comptent
    P = np.asarray(hits, float).reshape(-1, 2)
    rad = np.full(len(P), SAFE) if radius is None else np.asarray(radius, float)
    if len(P):
        d0 = np.linalg.norm(P - pos, axis=1)
        speed = float(np.linalg.norm(vel))
        reach = max(speed, vmax) * HORIZON + 130.0
        near = d0 < reach
        P, rad, d0 = P[near], rad[near], d0[near]
        key = np.floor(P / HIT_CELL).astype(np.int64)
        _, keep = np.unique(key[:, 0] * 100003 + key[:, 1], return_index=True)
        P, rad, d0 = P[keep], rad[keep], d0[keep]
        rad = np.minimum(rad, d0 - 0.3)                # déjà dans la marge : seul s'en rapprocher est interdit

    X = np.repeat(pos[None], n, 0)
    V = np.repeat(vel[None], n, 0)
    idx = None
    if route is not None:
        i0 = int(np.argmin(((route.p - pos) ** 2).sum(1)[:max(int(40 / 4), 1)]))
        idx = np.full(n, i0)
    traj = np.empty((HORIZON + TAIL, n, 2))
    first = None
    s_end = off_end = off_sum = None
    off_sum = np.zeros(n)
    steps = 0
    for k in range(HORIZON + TAIL):
        if k < HORIZON:
            des = np.empty((n, 2))
            if nr:
                ahead = np.minimum(route.s[idx[:nr]] + look, route.end)
                j = np.minimum(np.searchsorted(route.s, ahead), len(route.s) - 1)
                d = route.p[j] - X[:nr]
                dist = np.linalg.norm(d, axis=1)
                brake = np.sqrt(2.0 * 0.6 * acc * np.maximum(route.end - route.s[idx[:nr]], 0.0)) + 1.0
                des[:nr] = d / np.maximum(dist, 1e-6)[:, None] * np.minimum(v_route, brake)[:, None]
            des[nr:] = fixed
            U = (des - DRAG * V) / acc
        else:                                           # freinage : à l'opposé de la vitesse
            U = -DRAG * V / acc
        m = np.linalg.norm(U, axis=1)
        U = U / np.maximum(m, 1.0)[:, None]
        if k == 0:
            first = U.copy()
        V = DRAG * V + acc * U
        X = X + V
        traj[k] = X
        steps = k + 1
        if route is not None and k < HORIZON:
            idx, d2 = route.project(X, idx)
            off = np.sqrt(d2)
            off_sum += off
            if k == HORIZON - 1:
                s_end, off_end = route.s[idx], off
        if k >= HORIZON and np.abs(V).max() < 0.15:
            break
    traj = traj[:steps]

    # ---- contacts le long de chaque trajectoire
    if len(P):
        at = np.r_[0:min(steps, 9), 10:steps:2]          # tous les pas au début, puis un sur deux
        T = traj[at].reshape(-1, 2).astype(np.float32)
        P, rad = P.astype(np.float32), rad.astype(np.float32)
        d2 = (T ** 2).sum(1)[:, None] - 2.0 * T @ P.T + (P ** 2).sum(1)[None, :]
        pen = np.maximum(rad[None, :] - np.sqrt(np.maximum(d2, 0.0)), 0.0).max(1).reshape(len(at), n)
        worst = pen.max(0)
        when = np.where(worst > 0, at[np.argmax(pen > 0, 0)], steps)
    else:
        worst, when = np.zeros(n), np.full(n, steps)
    safe = worst <= 0.0
    if seen is not None and route is not None:          # prudent : le freinage finit dans ce qu'on a vu
        j, _ = route.project(traj[-1], idx)
        safe &= route.s[j] - route.s0 <= max(seen - SAFE, 12.0)

    # ---- note
    if route is not None:
        score = (s_end - route.s0) - 0.5 * off_end - 1.0 * off_sum / HORIZON
        score[nr:] -= 5.0                               # une direction libre seulement si la route ne passe pas
    else:
        target = np.zeros(2) if want is None else np.asarray(want, float)
        v1 = DRAG * vel + acc * first
        score = -np.linalg.norm(v1 - target, axis=1)
    if safe.any():
        score = np.where(safe, score, -np.inf)
    else:                                               # rien n'est sûr : toucher le plus tard, le moins fort
        score = when * 10.0 - worst
    return first[int(np.argmax(score))]
