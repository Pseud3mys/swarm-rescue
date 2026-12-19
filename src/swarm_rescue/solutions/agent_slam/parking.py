"""Parking « aimants » : chaque place attire un drone, chaque drone repousse les autres. Pur numpy, sans Body.

Trois règles simples, les mêmes chez tous, sans plan global (docs/parking.md) :

1. Places. Une grille fixe dans la zone de retour (Body._home_spots), la même chez tous.
2. Qui va où (radio, clé ("spot",)). Chaque drone qui rentre annonce sa place et sa distance à elle. Une place
   appartient au drone le plus proche d'elle parmi ceux qui l'annoncent (égalité : le plus petit numéro). Je prends
   la place libre (à moi, ou que personne de plus proche n'annonce) la moins chère : distance - K_DEPTH x profondeur.
   La profondeur d'une place est sa distance au centre de secours (bornée) : on remplit le fond, l'entrée reste
   libre pour ceux qui arrivent. Je garde ma place tant qu'elle est libre et pas plus chère que la meilleure + HYST.
   Garé, je ne regarde que les places voisines : une voisine libre plus au fond (SLIDE_MIN px) -> j'y glisse
   (un trou au fond se remplit de proche en proche, l'entrée se libère).
3. Conduite près de la place (approche finale, sans route) : vitesse vers la place, plus une répulsion des drones
   à moins de REP_R px (distance respectable, même entre deux drones qui visent des places voisines). Le filtre
   de sécurité lidar reste le dernier mot.
"""
from __future__ import annotations

import math

import numpy as np

K_DEPTH = 1.5           # px de trajet acceptés en plus par px de profondeur gagnée (> 1 : le fond d'abord)
DEPTH_MAX = 240.0       # px : profondeur bornée (au-delà, toutes les places se valent)
HYST = 12.0             # px : je garde ma place si elle ne coûte pas plus que ça de plus que la meilleure
SLIDE_MIN = 10.0        # px de profondeur gagnés au moins pour glisser vers une place voisine (garé)
NEIGH = 1.6             # x pas de la grille : places voisines (garé : glissement)
CLAIM_R = 20.0          # px : une place annoncée est la place de la grille la plus proche, à moins de ça
REP_R = 36.0            # px entre centres : en deçà, deux drones se repoussent (corps 2 x 14 + 8)
REP_V = 1.5             # px/pas de répulsion au contact
V_MAX = 2.0             # px/pas au plus en approche finale (le contact coûte 1 pv, quelle que soit la vitesse)


def depths(S, rescue) -> np.ndarray:
    """Profondeur de chaque place : distance au centre de secours, bornée ; sans centre connu : 0 partout."""
    S = np.asarray(S, float)
    if rescue is None:
        return np.zeros(len(S))
    return np.minimum(np.linalg.norm(S - np.asarray(rescue, float)[:2], axis=1), DEPTH_MAX)


def claim_index(S, p) -> int | None:
    """Place de la grille annoncée en `p` (la plus proche, à moins de CLAIM_R), ou None."""
    S = np.asarray(S, float)
    if len(S) == 0:
        return None
    d = np.linalg.norm(S - np.asarray(p, float)[:2], axis=1)
    j = int(np.argmin(d))
    return j if d[j] < CLAIM_R else None


def free_mask(me: int, d_me, claims: dict) -> np.ndarray:
    """Places libres pour moi. d_me : ma distance à chaque place ; claims : autre -> (place, sa distance à elle).
    Une place est prise si un autre l'annonce en étant plus près d'elle que moi (égalité : plus petit numéro)."""
    free = np.ones(len(d_me), bool)
    for o, (j, d) in claims.items():
        if o == me or j is None or not 0 <= j < len(d_me):
            continue
        if d < d_me[j] - 1e-6 or (abs(d - d_me[j]) <= 1e-6 and o < me):
            free[j] = False
    return free


def choose(me: int, pos, S, depth, claims: dict, current: int | None, parked: bool) -> int | None:
    """Ma place (indice dans S), d'après les règles 2 (en tête du module). None : aucune place libre."""
    S = np.asarray(S, float)
    if len(S) == 0:
        return None
    pos = np.asarray(pos, float)[:2]
    d_me = np.linalg.norm(S - pos, axis=1)
    free = free_mask(me, d_me, claims)
    if parked and current is not None and free[current]:          # garé : glisser vers une voisine plus au fond
        step = _grid_step(S)
        near = np.linalg.norm(S - S[current], axis=1) < NEIGH * step
        ok = free & near & (depth > depth[current] + SLIDE_MIN)
        if not ok.any():
            return current
        cand = np.flatnonzero(ok)
        return int(cand[np.argmax(depth[cand] - 1e-3 * d_me[cand])])
    if not free.any():
        return None
    cost = d_me - K_DEPTH * depth
    cost = np.where(free, cost, np.inf)
    best = int(np.argmin(cost))
    if current is not None and free[current] and cost[current] <= cost[best] + HYST:
        return current
    return best


def _grid_step(S) -> float:
    """Pas de la grille : distance médiane d'une place à sa plus proche voisine."""
    if len(S) < 2:
        return 45.0
    D = np.linalg.norm(S[:, None, :] - S[None, :, :], axis=2)
    np.fill_diagonal(D, np.inf)
    return float(np.median(D.min(axis=1)))


def magnet(pos, spot, others, v_max: float = V_MAX) -> np.ndarray:
    """Vitesse voulue (monde) : attirée par la place, repoussée par les drones à moins de REP_R px (règle 3)."""
    pos = np.asarray(pos, float)
    e = np.asarray(spot, float) - pos
    n = float(np.linalg.norm(e))
    v = e / n * min(v_max, 0.12 * n + 0.3) if n > 1.0 else np.zeros(2)
    for q in others:
        d = pos - np.asarray(q, float)
        dist = float(np.linalg.norm(d))
        if 1e-3 < dist < REP_R:
            v = v + d / dist * REP_V * (REP_R - dist) / REP_R
    sp = float(np.linalg.norm(v))
    return v / sp * v_max if sp > v_max else v
