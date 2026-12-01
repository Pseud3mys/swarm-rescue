"""Petites fonctions de géométrie partagées (tirées de brain.py)."""
from __future__ import annotations

import math

import numpy as np

from .schema import Route


POS_CELL = 24.0          # px : grain des identités par position (portes, passages, régions, zones sans radio)


def pos_key(xy) -> tuple:
    """Identité d'un lieu = sa position arrondie à POS_CELL : deux drones qui l'observent à quelques px près (cartes
    un peu différentes) la désignent pareil, sans rien diffuser de plus que la carte."""
    return ("g", int(round(float(xy[0]) / POS_CELL)), int(round(float(xy[1]) / POS_CELL)))


def _truncate(r: Route, back: float, here) -> Route:
    """Raccourcit la route de `back` px depuis sa fin (le suiveur s'arrête derrière le meneur).
    Si elle est plus courte que ça, route réduite au point courant : on attend sur place."""
    P, E = r.pts, r.eta
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    left = back
    i = len(P) - 1
    while i > 0 and seg[i - 1] <= left:
        left -= seg[i - 1]
        i -= 1
    if i == 0:
        p0 = np.asarray(here, float)
        return Route(np.array([p0, p0]), np.array([r.t0, r.t0]), (float(p0[0]), float(p0[1])), r.t0)
    a, b = P[i - 1], P[i]
    end = b + (a - b) * (left / max(seg[i - 1], 1e-9))
    pts = np.vstack([P[:i], end[None, :]])
    eta = np.r_[E[:i], E[i]]
    return Route(pts, eta, (float(end[0]), float(end[1])), r.t0)


def _closest_on_polyline(P: np.ndarray, x: np.ndarray):
    """Point de la polyligne P (N, 2) le plus proche de x, et sa distance."""
    best, bd = P[0], float(np.linalg.norm(P[0] - x))
    for a, b in zip(P[:-1], P[1:]):
        ab = b - a
        L2 = float(ab @ ab)
        s = 0.0 if L2 < 1e-9 else float(np.clip((x - a) @ ab / L2, 0.0, 1.0))
        q = a + s * ab
        d = float(np.linalg.norm(x - q))
        if d < bd:
            best, bd = q, d
    return best, bd


def _wrap_angle(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def stop_speed(room: float, tau: float, a: float) -> float:
    """Vitesse maximale (px/pas) pour pouvoir s'arrêter dans `room` px : temps de réaction `tau` (pas) puis freinage à
    `a` px/pas² (énergie cinétique : distance de freinage v² / 2a). Solution de tau v + v² / 2a = room."""
    room = max(float(room), 0.0)
    return a * (-tau + math.sqrt(tau * tau + 2.0 * room / a))
