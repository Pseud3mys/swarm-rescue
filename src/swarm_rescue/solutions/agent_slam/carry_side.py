"""Côté du blessé en portant (devant / derrière) et bascule derrière -> devant en route : les décisions seules (pures,
testées dans tests/agent_slam/test_carry_side.py). La conduite est dans pilots.py (`Porteur`, `Remorque`), l'appel
dans handling.py (`Hand._carry_side`).

Vocabulaire (choix d'Alexandre, 18/12) : « devant » = le blessé devant le drone, sur la route, le drone pousse
(défaut historique) ; « derrière » = remorque : le drone marche devant, nez tourné vers le blessé, le blessé traîne sur
la route faite. Le blessé est TOUJOURS devant le nez (la pince est à l'avant) : « derrière » veut dire que le drone
avance à reculons.

Option (config.CARRY_SIDE, variable SLAM_CARRY_SIDE) :
    devant    (défaut) : comme avant, demi-tour sur place après la saisie si le blessé n'est pas du côté de la route ;
    derriere  : remorque jusqu'à TURN_ARRIVE px de la fin (bancs) ;
    auto      : à la saisie, le côté qui ne demande pas de rotation ; en derrière, bascule en marche vers devant au
                premier tronçon où elle passe (largeur, ligne droite, personne autour), au plus tard avant la dépose.
"""
from __future__ import annotations

import math

import numpy as np

from .config import FLIP_CROWD, FLIP_CROWD_R, FLIP_LEN, FLIP_SWEEP, FLIP_WIDTH

REAR_ANGLE = math.radians(100.0)   # blessé à plus de ça de la direction de la route : derrière (sinon devant)
STRAIGHT = 0.5                     # rad : virage cumulé permis sur le tronçon de bascule
AHEAD = 40.0                       # px : direction de la route mesurée jusque-là
FRONT_OK = 0.45                    # rad : bascule finie quand le blessé est à moins de ça de la route devant
PROBE = 3.0                        # px : pas de la sonde latérale


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def route_dir(path, pos, ahead: float = AHEAD):
    """Direction (vecteur unité) du drone vers le point de la route à `ahead` px, None si pas de route."""
    if path is None or len(path) < 2:
        return None
    P = np.vstack((np.asarray(pos, float), np.asarray(path, float)[1:]))
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.concatenate(([0.0], np.cumsum(seg)))
    if s[-1] < 1e-6:
        return None
    a = min(ahead, float(s[-1]))
    q = np.array((np.interp(a, s, P[:, 0]), np.interp(a, s, P[:, 1])))
    d = q - P[0]
    n = float(np.linalg.norm(d))
    return d / n if n > 1e-6 else None


def load_angle(theta, off, path, pos):
    """Angle (rad, 0..π) entre la direction du blessé tenu (cap + off) et la route devant ; None sans route."""
    u = route_dir(path, pos)
    if u is None:
        return None
    return abs(_wrap(theta + off - math.atan2(u[1], u[0])))


def side_at_grasp(theta, off, path, pos) -> str:
    """Le côté qui ne demande pas de rotation : « derriere » si le blessé est à l'opposé de la route (le drone est venu
    de là où il repart, cas courant), « devant » sinon (et dans le doute)."""
    a = load_angle(theta, off, path, pos)
    return "derriere" if a is not None and a > REAR_ANGLE else "devant"


def front_reached(theta, off, path, pos) -> bool:
    a = load_angle(theta, off, path, pos)
    return a is None or a < FRONT_OK


def _lookup(clear, origin, cell, Q):
    c = np.floor((np.asarray(Q, float) - origin) / cell).astype(int)
    c[..., 0] = np.clip(c[..., 0], 0, clear.shape[0] - 1)
    c[..., 1] = np.clip(c[..., 1], 0, clear.shape[1] - 1)
    return clear[c[..., 0], c[..., 1]]


def lateral_free(p, n, clear, origin, cell, reach: float = 90.0) -> float:
    """Place libre (px) depuis p le long de la normale n jusqu'au premier mur de la grille de route (cases dont la place
    au mur est sous une demi-case : le mur lui-même)."""
    a = np.arange(PROBE, reach + 0.1, PROBE)
    Q = np.asarray(p, float)[None, :] + a[:, None] * np.asarray(n, float)[None, :]
    bad = _lookup(clear, origin, cell, Q) < 0.5 * cell
    return float(a[np.argmax(bad)] - PROBE) if bad.any() else reach


def flip_place(path, pos, clear, origin, cell, drones=(), length: float = FLIP_LEN, width: float = FLIP_WIDTH,
               sweep: float = FLIP_SWEEP, crowd_r: float = FLIP_CROWD_R, crowd: int = FLIP_CROWD,
               straight: float = STRAIGHT):
    """Le tronçon de route qui part du drone permet-il la bascule en marche ? -> (oui, sens de rotation du cap +1 / -1, raison).

    La bascule fait passer le blessé d'arrière en avant par UN côté (celui du sens de rotation) : il balaie un
    demi-disque de rayon `sweep` (levier + rayon du blessé) de ce côté. Il faut, sur `length` px de route :
      - une ligne presque droite (virage cumulé < `straight`) ;
      - une largeur de couloir (mur à mur, en travers de la route) >= `width` ;
      - de la place du côté de la rotation >= `sweep` (on prend le côté le plus large) ;
      - moins de `crowd` autres drones à moins de `crowd_r` px du drone (ils ne savent pas se doubler en couloir)."""
    if path is None or len(path) < 2 or clear is None:
        return False, 0, "route"
    pos = np.asarray(pos, float)
    if crowd and sum(float(np.linalg.norm(np.asarray(p, float) - pos)) < crowd_r for p in drones) >= crowd:
        return False, 0, "monde"
    P = np.vstack((pos, np.asarray(path, float)[1:]))
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.concatenate(([0.0], np.cumsum(seg)))
    if s[-1] < length:
        return False, 0, "court"
    a = np.arange(0.0, length + 0.1, 10.0)
    Q = np.stack((np.interp(a, s, P[:, 0]), np.interp(a, s, P[:, 1])), 1)
    d = np.diff(Q, axis=0)
    h = np.arctan2(d[:, 1], d[:, 0])
    if len(h) > 1 and float(np.abs(_wrap(np.diff(h))).sum()) > straight:
        return False, 0, "virage"
    left = right = 1e9
    for i in range(0, len(Q) - 1, 2):
        t = d[min(i, len(d) - 1)] / max(float(np.linalg.norm(d[min(i, len(d) - 1)])), 1e-9)
        nl = np.array((-t[1], t[0]))
        fl = lateral_free(Q[i], nl, clear, origin, cell)
        fr = lateral_free(Q[i], -nl, clear, origin, cell)
        left, right = min(left, fl), min(right, fr)
    if left + right < width:
        return False, 0, "etroit"
    if max(left, right) < sweep:
        return False, 0, "etroit"
    # le blessé, derrière (angle π par rapport à la marche), passe à gauche (π/2) puis devant (0) : rotation horaire
    return True, (-1 if left >= right else 1), "ok"
