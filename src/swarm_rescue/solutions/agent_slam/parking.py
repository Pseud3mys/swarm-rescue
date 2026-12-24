"""Parking « aimants » : chaque place attire un drone, chaque drone repousse les autres. Pur numpy, sans Body.

Trois règles simples, les mêmes chez tous, sans plan global (docs/parking.md) :

1. Places. Une grille fixe dans la zone de retour (Body._home_spots), la même chez tous.
2. Qui va où (radio, clé ("spot",)). Chaque drone qui rentre annonce sa place, le pas où il l'a prise et sa distance
   à elle à ce moment. Une place est à celui qui l'a prise le premier ; pris dans la même fenêtre de CLAIM_WIN pas
   (fin de partie : tous rentrent ensemble), au plus proche ; puis au plus petit numéro. Une place prise ne change
   plus de main, personne ne se la dispute en route. Je garde ma place tant qu'elle est à moi et qu'aucune place libre
   n'est plus proche de moi d'au moins un pas de grille (écarté pour un porteur, poussé : l'aimant le plus proche
   gagne, pas de traversée de la zone). Sinon je prends la place libre la plus PROCHE de moi (essayé : « la plus loin » pour remplir par le fond ; avec deux entrées,
   MapDepose01 nord et sud, les drones traversaient toute la zone et perdaient des pv en longeant les garés).
   Échange (glissement) : garé, si un drone qui rentre vise une place VOISINE de la mienne et que la mienne est sur son
   chemin (il est plus près de ma place que de la sienne), à moins de SWAP_R px de moi, je prends la sienne avec sa
   priorité (sa clé, un poil devant) : il voit sa place prise et prend la plus proche libre, la mienne. Je glisse
   d'une place vers le fond, il se gare à l'entrée ; personne ne traverse un garé.
3. Conduite près de la place (approche finale, sans route) : vitesse vers la place, plus une répulsion des drones
   à moins de REP_R px (distance respectable, même entre deux drones qui visent des places voisines). Le filtre
   de sécurité lidar reste le dernier mot.
"""
from __future__ import annotations

import numpy as np

CLAIM_R = 20.0          # px : une place annoncée est la place de la grille la plus proche, à moins de ça
CLAIM_WIN = 20          # pas : deux places prises dans la même fenêtre : au plus proche
NEIGH = 1.6             # x pas de la grille : places voisines (échange)
SWAP_R = 80.0           # px : un drone qui rentre à moins de ça de moi peut m'échanger ma place
SWAP_GAIN = 10.0        # px : ma place est sur son chemin si elle est plus proche de lui que la sienne d'au moins ça
PARKED_R = 22.0         # px : un drone à moins de ça de sa place y est garé (pas d'échange avec lui)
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


def choose(me: int, pos, S, claims: dict, current=None) -> int | None:
    """Ma place (indice dans S), d'après la règle 2 (en tête du module). current : (place, pas où je l'ai prise, ma
    distance à elle alors) ou None. None : aucune place libre."""
    S = np.asarray(S, float)
    if len(S) == 0:
        return None
    taken = taken_mask(me, len(S), claims, current)
    if taken.all():
        return None
    d = np.linalg.norm(S - np.asarray(pos, float)[:2], axis=1)
    best = int(np.nanargmin(np.where(taken, np.nan, d)))
    c = None if current is None else current[0]
    if c is not None and not taken[c] and d[c] < d[best] + grid_step(S):
        return int(c)                                      # ma place est toujours à moi et pas bien plus loin : je la garde
    return best


def grid_step(S) -> float:
    """Pas de la grille : distance médiane d'une place à sa plus proche voisine."""
    S = np.asarray(S, float)
    if len(S) < 2:
        return 45.0
    D = np.linalg.norm(S[:, None, :] - S[None, :, :], axis=2)
    np.fill_diagonal(D, np.inf)
    return float(np.median(D.min(axis=1)))


def swap(pos, mine: int, S, claims: dict, where: dict):
    """Échange (règle 2) vu du garé : -> (place, pas, distance) à reprendre (la clé de l'autre, un poil devant), ou
    None. claims : autre -> (place, pas, distance) ; where : autre -> sa position."""
    S = np.asarray(S, float)
    pos = np.asarray(pos, float)[:2]
    step = grid_step(S)
    best = None
    for o, (j, t0, d0) in claims.items():
        p = where.get(o)
        if j is None or j == mine or p is None or not 0 <= j < len(S):
            continue
        p = np.asarray(p, float)[:2]
        if float(np.linalg.norm(S[j] - S[mine])) > NEIGH * step or float(np.linalg.norm(p - S[j])) <= PARKED_R:
            continue                                       # pas une voisine, ou il y est déjà
        if float(np.linalg.norm(p - pos)) > SWAP_R:
            continue
        gain = float(np.linalg.norm(p - S[j])) - float(np.linalg.norm(p - S[mine]))
        if gain >= SWAP_GAIN and (best is None or gain > best[0]):
            best = (gain, (int(j), int(t0), float(d0) - 1.0))
    return None if best is None else best[1]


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
