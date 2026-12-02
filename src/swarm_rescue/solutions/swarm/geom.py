"""Petites fonctions de géométrie partagées (tirées de brain.py)."""
from __future__ import annotations

import math

import numpy as np




POS_CELL = 24.0          # px : grain des identités par position (portes, passages, régions, zones sans radio)


def pos_key(xy) -> tuple:
    """Identité d'un lieu = sa position arrondie à POS_CELL : deux drones qui l'observent à quelques px près (cartes
    un peu différentes) la désignent pareil, sans rien diffuser de plus que la carte."""
    return ("g", int(round(float(xy[0]) / POS_CELL)), int(round(float(xy[1]) / POS_CELL)))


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
