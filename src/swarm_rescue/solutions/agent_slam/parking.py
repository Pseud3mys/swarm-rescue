"""Parking « aimants » : chaque place attire un drone, chaque drone repousse les autres. Pur numpy, sans Body.

Trois règles simples, les mêmes chez tous, sans plan global (docs/parking.md) :

1. Places. Une grille fixe dans la zone de retour (Body._home_spots), la même chez tous.
2. Qui va où (radio, clé ("spot",)). Chaque drone qui rentre annonce sa place, le pas où il l'a prise et sa distance
   à elle à ce moment. Une place est à celui qui l'a prise le premier ; pris dans la même fenêtre de CLAIM_WIN pas
   (fin de partie : tous rentrent ensemble), au plus proche ; puis au plus petit numéro. Une place prise ne change
   plus de main, personne ne se la dispute en route. Je garde ma place tant qu'elle est à moi. Sinon j'en prends une
   libre :
   - loin (hors de la zone de retour, à plus de NEAR_R px de toute place) : la plus LOIN de moi. On arrive tous du
     même côté, donc la zone se remplit par le fond et l'entrée reste libre pour ceux qui arrivent après (sinon les
     premiers garés bouchent le passage vers les places du fond) ;
   - dans la zone ou tout près : la plus PROCHE (je ne traverse pas les garés).
3. Conduite près de la place (approche finale, sans route) : vitesse vers la place, plus une répulsion des drones
   à moins de REP_R px (distance respectable, même entre deux drones qui visent des places voisines). Le filtre
   de sécurité lidar reste le dernier mot.
"""
from __future__ import annotations

import numpy as np

CLAIM_R = 20.0          # px : une place annoncée est la place de la grille la plus proche, à moins de ça
CLAIM_WIN = 20          # pas : deux places prises dans la même fenêtre : au plus proche
NEAR_R = 60.0           # px : à moins de ça d'une place (ou dans la zone), je prends la place libre la plus proche
REP_R = 36.0            # px entre centres : en deçà, deux drones se repoussent (corps 2 x 14 + 8)
REP_V = 1.5             # px/pas de répulsion au contact
V_MAX = 2.0             # px/pas au plus en approche finale (le contact coûte 1 pv, quelle que soit la vitesse)


def claim_index(S, p) -> int | None:
    """Place de la grille annoncée en `p` (la plus proche, à moins de CLAIM_R), ou None."""
    S = np.asarray(S, float)
    if len(S) == 0 or p is None:
        return None
    d = np.linalg.norm(S - np.asarray(p, float)[:2], axis=1)
    j = int(np.argmin(d))
    return j if d[j] < CLAIM_R else None


def _key(t0, d0, who):
    return (int(t0) // CLAIM_WIN, float(d0), who)


def taken_mask(me: int, n: int, claims: dict, mine=None) -> np.ndarray:
    """Places prises par un autre. claims : autre -> (place, pas où il l'a prise, sa distance à elle alors) ;
    mine : (place, pas, distance) à moi. Une place est à qui l'a prise le premier (même fenêtre : au plus proche,
    puis au plus petit numéro)."""
    taken = np.zeros(n, bool)
    for o, (j, t0, d0) in claims.items():
        if o == me or j is None or not 0 <= j < n:
            continue
        if mine is not None and mine[0] == j and _key(mine[1], mine[2], me) < _key(t0, d0, o):
            continue                                       # je l'ai prise avant lui : elle reste à moi
        taken[j] = True
    return taken


def choose(me: int, pos, S, claims: dict, current=None, inside: bool = False) -> int | None:
    """Ma place (indice dans S), d'après la règle 2 (en tête du module). current : (place, pas où je l'ai prise, ma
    distance à elle alors) ou None. None : aucune place libre."""
    S = np.asarray(S, float)
    if len(S) == 0:
        return None
    taken = taken_mask(me, len(S), claims, current)
    if current is not None and current[0] is not None and not taken[current[0]]:
        return int(current[0])                             # ma place est toujours à moi : je la garde
    if taken.all():
        return None
    d = np.linalg.norm(S - np.asarray(pos, float)[:2], axis=1)
    near = inside or float(d.min()) < NEAR_R
    d = np.where(taken, np.nan, d)
    return int(np.nanargmin(d)) if near else int(np.nanargmax(d))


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
