"""Conduite à courbes (essai, option « courbe ») : route lissée, vitesse selon la courbure, filtre du disque balayé.

Finit le banc drive.py sans perdre de vie, mais plus lent que l'ancien suivi en zone connue (5,2 contre 6,2 px/pas).
"""
from __future__ import annotations

import math

import numpy as np

from .config import ACC, ACC_CARRY, DRAG, DRONE_R, SAFE_R, V_MAX, V_MAX_CARRY   # table physique unique

BODY = DRONE_R        # px : corps du drone
STEP = 8.0            # px entre deux points de la trajectoire
ROOM = 28.0           # px : distance aux murs que le lissage ne réduit pas
TURN = 0.7            # part de la poussée pour tourner
SAFE = SAFE_R         # px : rayon du disque balayé (corps : 12 à 17 px selon la direction)


def _stop_table(brake: float):
    """Distance parcourue en freinant depuis v, avec v' = DRAG v - brake à chaque pas."""
    v = np.linspace(0.0, 14.0, 281)
    d = np.zeros_like(v)
    for i in range(1, len(v)):
        nxt = max(DRAG * v[i] - brake, 0.0)
        d[i] = nxt + np.interp(nxt, v[:i], d[:i])
    return v, d


_STOP = {False: _stop_table(0.6 * ACC), True: _stop_table(0.6 * ACC_CARRY)}   # 60 % de la poussée pour freiner


def v_for(dist, v_end, carrying: bool):
    """Vitesse max maintenant pour être à `v_end` dans `dist` px."""
    v, d = _STOP[carrying]
    return np.interp(dist + np.interp(v_end, v, d), d, v)


def shape(path, clear, origin, cell: float, iters: int = 40, reach: float = 400.0):
    """Points tous les STEP px sur `reach` px, puis lissés là où cela n'approche pas des murs."""
    if len(path) < 2:
        return path
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))))
    q = np.arange(0.0, min(s[-1], reach), STEP)
    q = np.append(q, min(s[-1], reach))
    pts = np.stack((np.interp(q, s, path[:, 0]), np.interp(q, s, path[:, 1])), 1)
    hi = np.array(clear.shape) - 1

    def room(p):
        c = np.clip(((p - origin) / cell).astype(int), 0, hi)
        return clear[c[:, 0], c[:, 1]]

    if len(pts) < 3:
        return pts
    need = np.minimum(room(pts), ROOM)
    for _ in range(iters):
        new = 0.5 * pts[1:-1] + 0.25 * (pts[:-2] + pts[2:])
        ok = room(new) >= need[1:-1]
        pts[1:-1][ok] = new[ok]
    return pts


def profile(pts, carrying: bool, v_cap=None, v_end: float = 3.0):
    """Vitesse max en chaque point de la trajectoire : courbure, puis freinage en remontant."""
    vmax = V_MAX_CARRY if carrying else V_MAX
    if v_cap is not None:
        vmax = min(vmax, v_cap)
    n = len(pts)
    v = np.full(n, vmax)
    if n >= 3:
        seg = np.diff(pts, axis=0)
        length = np.maximum(np.linalg.norm(seg, axis=1), 1e-6)
        h = np.arctan2(seg[:, 1], seg[:, 0])
        turn = np.abs((np.diff(h) + math.pi) % (2 * math.pi) - math.pi)
        kappa = turn / (0.5 * (length[1:] + length[:-1]))
        v[1:-1] = np.minimum(vmax, np.sqrt(TURN * (ACC_CARRY if carrying else ACC) / np.maximum(kappa, 1e-6)))
    v[-1] = min(v_end, vmax)
    ds = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    for i in range(n - 2, -1, -1):
        v[i] = min(v[i], float(v_for(ds[i], v[i + 1], carrying)))
    return v


def follow(pts, vlim, pos, vel, carrying: bool, seen: float = None) -> np.ndarray:
    """Vitesse voulue (monde, px/pas) sur la trajectoire `pts` de vitesses max `vlim`.

    seen : px de route déjà vus devant (mode découverte : pouvoir s'arrêter avant l'inconnu)."""
    if len(pts) < 2:
        d = pts[-1] - pos
        n = float(np.linalg.norm(d))
        return d / max(n, 1e-6) * min(2.0, 0.12 * n)
    seg = np.diff(pts, axis=0)
    length = np.maximum(np.linalg.norm(seg, axis=1), 1e-6)
    t = np.clip(((pos - pts[:-1]) * seg).sum(1) / length ** 2, 0.0, 1.0)
    gap = np.linalg.norm(pts[:-1] + seg * t[:, None] - pos, axis=1)
    k = int(np.argmin(gap))
    speed = float(np.linalg.norm(vel))
    s = np.concatenate(([0.0], np.cumsum(length)))
    here = s[k] + t[k] * length[k]
    # vitesse : celle du profil un peu devant (le temps que la commande agisse)
    v = float(np.interp(here + 2.0 * speed, s, vlim))
    if seen is not None:
        v = min(v, max(float(v_for(max(seen - SAFE, 0.0), 0.0, carrying)), 2.0))
    ahead = here + max(2.5 * speed, 14.0)
    aim = np.array((np.interp(ahead, s, pts[:, 0]), np.interp(ahead, s, pts[:, 1])))
    d = aim - pos
    return d / max(float(np.linalg.norm(d)), 1e-6) * v


def command(want, vel, carrying: bool) -> np.ndarray:
    """Poussée (monde) vers la vitesse `want`. Si elle sature, la correction de côté passe avant l'accélération."""
    u = (want - DRAG * vel) / (ACC_CARRY if carrying else ACC)
    if np.linalg.norm(u) <= 1.0:
        return u
    n = float(np.linalg.norm(want))
    if n < 0.5:
        return u / np.linalg.norm(u)
    axis = want / n
    along = float(u @ axis)
    side = u - along * axis
    m = float(np.linalg.norm(side))
    if m >= 1.0:
        return side / m
    rest = math.sqrt(1.0 - m * m)
    return side + axis * min(max(along, -rest), rest)


_FAN = np.radians(np.array([0, 5, -5, 10, -10, 18, -18, 28, -28, 40, -40, 55, -55, 75, -75, 100, -100, 135, -135, 180]))


def safety(cmd_body, vel_body, lidar, angles, ignore, carrying: bool, safe=SAFE) -> np.ndarray:
    """cmd, vitesse : repère du drone. La vitesse après la commande doit pouvoir s'arrêter avant tout impact lidar
    que le disque du drone rencontrerait dans sa direction ; sinon, la vitesse permise la plus proche."""
    acc = ACC_CARRY if carrying else ACC
    r = np.asarray(lidar, float)
    use = np.isfinite(r) & (r < 280.0)
    if ignore is not None:
        use &= ~ignore
    if not use.any():
        return cmd_body
    P = np.stack((r[use] * np.cos(angles[use]), r[use] * np.sin(angles[use])), 1)
    rad = np.broadcast_to(np.asarray(safe, float), r.shape)[use]    # marge par rayon (plus large sur un drone)
    want = DRAG * vel_body + acc * cmd_body
    speed = float(np.linalg.norm(want))
    if speed < 1e-3:
        return cmd_body
    heading = math.atan2(want[1], want[0]) + _FAN
    D = np.stack((np.cos(heading), np.sin(heading)), 1)
    along = D @ P.T
    perp2 = (P ** 2).sum(1)[None, :] - along ** 2
    inside = r[use] < rad                       # déjà dans la marge : seul s'en rapprocher est interdit
    hit = np.where(inside, along > 0.3 * r[use], (along > 0) & (perp2 < rad ** 2))
    free = np.where(hit, along - np.sqrt(np.maximum(rad ** 2 - perp2, 0.0)), 1e4).min(1)
    v, d = _STOP[carrying]
    allowed = np.interp(np.maximum(free, 0.0), v + d, v)            # un pas à cette vitesse, puis freinage
    if speed <= allowed[0] + 1e-6:
        return cmd_body
    cand = D * np.minimum(allowed, speed)[:, None]
    # la vitesse permise qui avance le plus dans la direction voulue (longer le mur plutôt que s'arrêter devant)
    gain = cand @ (want / speed) - 0.05 * speed * np.abs(_FAN)
    best = int(np.argmax(gain)) if gain.max() > 0.2 else int(np.argmin(np.linalg.norm(cand - want, axis=1)))
    u = (cand[best] - DRAG * vel_body) / acc
    m = float(np.linalg.norm(u))
    return u / m if m > 1.0 else u
