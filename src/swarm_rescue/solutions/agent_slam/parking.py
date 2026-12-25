"""Parking « aimants » : chaque place attire un drone, chaque drone repousse les autres. Pur numpy, sans Body.

Trois règles, les mêmes chez tous (docs/parking.md) :

1. Places. Une grille fixe dans la zone de retour (Body._home_spots), la même chez tous.
2. Qui va où : une seule affectation pour tous les drones qui rentrent (`assign`). Chacun annonce par radio (clé
   ("spot",)) sa place, sa position et s'il est arrivé près de la zone ; chacun refait le même calcul sur ces annonces
   (la sienne comprise, telle que les autres l'ont reçue) et trouve donc la même réponse.
   - Les drones arrivés (garés, ou à moins de NEAR_R px de route de la première place) se partagent les places au moindre total
     des distances AU CARRÉ : plusieurs décalages d'une place coûtent moins qu'un long trajet. Un nouveau prend l'entrée,
     toute la ligne se décale d'un cran en même temps vers la place libre, et personne ne se croise.
   - Rester ne coûte rien à un garé, même un peu poussé, et changer de place coûte KEEP : un garé ne bouge que pour
     faire de la place. Adopter le résultat ne fait que baisser son coût : le calcul refait redonne le même.
   - Les drones encore loin prennent ce qui reste et ne font bouger personne.
3. Conduite près de la place (approche finale, sans route) : vitesse vers la place, plus une répulsion des drones
   à moins de REP_R px (distance respectable, même entre deux drones qui visent des places voisines). Le filtre
   de sécurité lidar reste le dernier mot.
"""
from __future__ import annotations

import numpy as np
from scipy.optimize import linear_sum_assignment

CLAIM_R = 20.0          # px : une place annoncée est la place de la grille la plus proche, à moins de ça
NEAR_R = 150.0          # px de route jusqu'à la zone : en deçà je suis arrivé, les garés se décalent pour moi
NEAR_OUT = 300.0        # px de route : arrivé, je ne redeviens « loin » qu'au-delà
KEEP = 15.0 ** 2        # px² : ce que coûte un changement de place (les annonces bougent un peu : pas d'aller-retour)
PARKED_R = 22.0         # px : un drone à moins de ça de sa place y est garé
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


def route_to_zone(pos, path, S, step: float = 45.0) -> float:
    """Route qu'il me reste jusqu'à la zone : jusqu'au premier point à moins d'un pas de grille d'une place, la mienne
    ou non. Pas jusqu'à MA place : au fond, elle est loin même pour un drone arrêté à l'entrée derrière les garés.
    À vol d'oiseau, un drone derrière un mur ferait bouger les garés. path : ma route, ou None (tout droit)."""
    S = np.asarray(S, float)
    pos = np.asarray(pos, float)[:2]
    if path is None or len(path) < 2:
        return max(float(np.linalg.norm(S - pos, axis=1).min()) - step, 0.0)
    q = np.asarray(path, float)[:, :2]
    q = np.vstack([pos, q[int(np.argmin(np.linalg.norm(q - pos, axis=1))):]])
    near = np.linalg.norm(q[:, None] - S[None], axis=2).min(axis=1) <= step
    run = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))])
    return float(run[int(np.argmax(near))]) if near.any() else float("inf")


def assign(S, drones: dict, held=()) -> dict:
    """Règle 2 : -> {drone: place (indice dans S)}, le même résultat chez tous pour les mêmes annonces.
    drones : drone -> (position, sa place actuelle ou None, arrivé ?) ; held : places gardées par des drones écartés
    pour un porteur. S'il manque des places, des drones sont absents du résultat."""
    S = np.asarray(S, float)
    free = [j for j in range(len(S)) if j not in set(held)]
    out = {}
    for arrived in (True, False):                          # les arrivés d'abord, les autres prennent ce qui reste
        ids = sorted(o for o, v in drones.items() if bool(v[2]) is arrived)
        if not ids or not free:
            continue
        C = np.zeros((len(ids), len(free)))
        for i, o in enumerate(ids):
            p, cur, _ = drones[o]
            p = np.asarray(p, float)[:2]
            d = np.linalg.norm(S[free] - p, axis=1)
            own = np.asarray(free) == cur
            C[i] = (d ** 2 if arrived else d) + np.where(own, 0.0, KEEP if arrived else KEEP ** 0.5)
            C[i][own & (d <= PARKED_R)] = 0.0              # garé, même un peu poussé : rester ne lui coûte rien
        C += 1e-6 * np.arange(len(free))                   # départage identique chez tous
        for i, k in zip(*linear_sum_assignment(C)):
            out[ids[i]] = free[k]
        free = [j for j in free if j not in out.values()]
    return out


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
