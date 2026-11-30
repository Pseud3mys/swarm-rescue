"""Trafic sur une route : ce qu'un drone peut savoir, au moment où il part, de ce qui va le ralentir.

Sert à ESTIMER une durée de trajet (portage, retour) au-delà de longueur / vitesse : passages traversés (keypoints,
par classe), drones annonçant (radio) une traversée des mêmes passages en sens inverse, drones garés près du but. Les
estimations sont d'abord MESURÉES (brain.carry_log -> perf/carry_pred.py : quelles grandeurs prédisent la durée réelle)
avant de servir aux décisions (dépose, choix des tâches, postes).

Limite connue : seuls les drones à jour (état récent, souvent ceux de mon réseau) annoncent leur route ; `known` donne
la part de l'essaim dont on connaît la route, pour juger si l'estimation tient.
"""
from __future__ import annotations

import math

import numpy as np


def _closest(P: np.ndarray, x: np.ndarray):
    """(abscisse curviligne du point de P le plus proche de x, distance)."""
    best_s, bd, s0 = 0.0, float("inf"), 0.0
    for a, b in zip(P[:-1], P[1:]):
        ab = b - a
        L2 = float(ab @ ab)
        u = 0.0 if L2 < 1e-9 else float(np.clip((x - a) @ ab / L2, 0.0, 1.0))
        q = a + u * ab
        d = float(np.linalg.norm(x - q))
        if d < bd:
            best_s, bd = s0 + u * math.sqrt(L2), d
        s0 += math.sqrt(L2)
    return best_s, bd


def crossings(P: np.ndarray, chokes, tol: float = 40.0) -> list:
    """Passages traversés par la polyligne P : [(choke, abscisse d'entrée, sens +1/-1)] dans l'ordre de la route.
    Traversé = ses deux premières entrées à moins de `tol` de la route ; sens = ordre de passage des entrées."""
    out = []
    if P is None or len(P) < 2:
        return out
    for c in chokes or ():
        if len(c.entrances) < 2:
            continue
        s0, d0 = _closest(P, np.asarray(c.entrances[0], float))
        s1, d1 = _closest(P, np.asarray(c.entrances[1], float))
        if max(d0, d1) > tol or abs(s1 - s0) < 1.0:
            continue
        out.append((c, min(s0, s1), 1 if s1 > s0 else -1))
    out.sort(key=lambda x: x[1])
    return out


def route_features(P: np.ndarray, chokes, others, t: int, goal_xy, me: int, horizon: int = 300,
                   fresh: int = 30) -> dict:
    """Grandeurs connues au départ d'un trajet le long de P (route planifiée, px). `others` : états des autres drones."""
    P = np.asarray(P, float)
    L = float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum()) if len(P) >= 2 else 0.0
    mine = crossings(P, chokes)
    f = {"L": round(L, 1), "known": 0, "near_goal": 0}
    for k in ("un", "deux", "large"):
        f["n_" + k] = sum(1 for c, _, _ in mine if c.cls == k)
        f["opp_" + k] = 0
        f["same_" + k] = 0
    for a in others:
        if a.origin == me or t - a.t > fresh:
            continue
        f["known"] += 1
        if goal_xy is not None and math.dist(a.pos, goal_xy) < 150.0:
            f["near_goal"] += 1
        R = [np.asarray(a.pos, float)] + [np.array((q.x, q.y)) for q in a.route if t <= q.eta <= t + horizon]
        if len(R) < 2 or not mine:
            continue
        theirs = {id(c): d for c, _, d in crossings(np.array(R), [c for c, _, _ in mine])}
        for c, _, d in mine:
            if id(c) in theirs:
                f[("opp_" if theirs[id(c)] != d else "same_") + c.cls] += 1
    return f
