"""Navette : un drone libre du groupe va porter les nouvelles à un coéquipier hors contact, quand ça vaut le détour.

QUAND (déclencheur pondéré, comme DORA) : la valeur de ce que je sais et que je PRÉDIS qu'il ignore,
    blessés  : ww par blessé orphelin (connu, libre, personne du groupe n'y va) qu'il ignore, s'il peut le prendre
               (il explore ou il est libre) ;
    carte    : wc x le temps qu'il passera, après la rencontre, à aller vers des cibles que je sais déjà explorées
               (faux fronts : sa carte ne les connaît pas, la mienne si) ;
    (la zone mortelle n'y est pas : un mort est connu de tous aussitôt)
comparée au coût du détour (aller au point de rencontre et revenir : 2 x le trajet) ; on part si le gain net dépasse
nmin. OÙ (rendez-vous) : le premier point de sa trajectoire prévue (prediction.py) que la navette atteint avant lui.
Pas de navette s'il passera de toute façon à portée d'un drone immobile du groupe avant (rendez-vous naturel), ni plus
de nmax navettes à la fois, ni deux vers le même destinataire. La navette est rendue libre dès qu'elle rejoint son
destinataire (mise en commun faite), ou s'il n'est pas passé nwait pas après l'heure prévue.
"""
from __future__ import annotations

import numpy as np

from .monde import dist


def revenues(P, g):
    for m in list(P.nav):
        if m not in g:
            continue
        j, c, tau = P.nav[m]
        if j in g:
            P.stats["navette : rencontre"] += 1
        elif j in P.dead or P.t > tau + P.p["nwait"]:
            P.stats["navette : manquée"] += 1
        else:
            continue
        P.st[m], P.tgt[m], P.q_of[m] = "IDLE", P.pos[m], None
        del P.nav[m]


def _faux(P, myunk, f):
    """Cible f déjà explorée dans ma carte (aucune case inconnue praticable autour)."""
    ar = P.ar
    a, b = ar.ij[f]
    return not myunk[max(a - 3, 0):a + 4, max(b - 3, 0):b + 4].any()


def lancer(P, g, rest, pred):
    p, ar, t, i0 = P.p, P.ar, P.t, g[0]
    if not rest or len(P.nav) >= p["nmax"]:
        return rest
    _, traj, etapes = pred
    myunk = (ar.reach & ~P.seen[i0]).reshape(ar.nx, ar.ny)
    pris = {P.q_of[i] for i in g if P.st[i] in ("GOTO_WOUNDED", "CARRY")}
    orph = [q for q in range(P.nw) if P.stat[i0, q] == 2 and not P.gone[i0, q] and q not in P.taken and q not in pris]
    dest = {x[0] for x in P.nav.values()}
    fixes = [P.pos[k] for k in g if P.st[k] in ("IDLE", "RELAY")]
    best = None
    for j, T in traj.items():
        if j in dest:
            continue
        sj = P.last[i0][j][2]
        nb = [q for q in orph if not P.kw[i0, j, q]]
        fx = [(f, a, b) for f, a, b in etapes[j] if b > t and _faux(P, myunk, f)]
        vw = p["ww"] * len(nb) if sj in ("EXPLORE", "IDLE", "RELAY") else 0.0
        if vw == 0 and not fx:
            continue
        futur = [(c, tau) for c, tau in T if tau >= t]
        for m in rest:
            meet = None
            for c, tau in futur:
                arr = t + dist(ar, P.pos[m], c) / P.v1
                if arr <= tau + 20:
                    meet = (c, tau, arr)
                    break
            if meet is None:
                continue
            c, tau, arr = meet
            if any(np.hypot(*(ar.px[x] - ar.px[k])) < 0.8 * P.rng for x, tx in futur if tx <= arr for k in fixes if k != P.pos[m]):
                P.stats["navette : inutile (rencontre naturelle)"] += 1
                continue
            vc = p["wc"] * sum(b - max(a, tau) for f, a, b in fx if b > tau)
            gain = vw + vc - 2 * (arr - t)
            if gain > p["nmin"] and (best is None or gain > best[0]):
                best = (gain, m, j, c, tau)
    if best is None:
        return rest
    _, m, j, c, tau = best
    P.st[m], P.tgt[m], P.q_of[m] = "NAVETTE", c, None
    P.nav[m] = (j, c, tau)
    P.stats["navette : départ"] += 1
    return [x for x in rest if x != m]


def rejoindre(P, g, rest, pred):
    """V2 : un drone resté libre (frontières couvertes par des absents) va à la rencontre de l'absent dont on a les plus
    vieilles nouvelles, au plus tôt sur sa trajectoire prédite : il rapporte sa carte et lui donne la nôtre. Un drone par
    absent. -> drones restés libres."""
    ar, t, i0 = P.ar, P.t, g[0]
    traj = pred[1] if pred is not None else {}
    dest = {x[0] for x in P.nav.values()}
    absents = sorted((j for j in traj if j not in dest and j not in P.dead), key=lambda j: P.last[i0][j][0])
    rest = list(rest)
    for j in absents:
        if not rest:
            break
        best = None
        for c, tau in (x for x in traj[j] if x[1] >= t):
            for m in rest:
                arr = t + dist(ar, P.pos[m], c) / P.v1
                if arr <= tau + 20 and (best is None or arr < best[0]):
                    best = (arr, m, c, tau)
            if best is not None:
                break
        if best is None:
            continue
        _, m, c, tau = best
        P.st[m], P.tgt[m], P.q_of[m] = "NAVETTE", c, None
        P.nav[m] = (j, c, tau)
        P.stats["rejoindre un absent"] += 1
        rest.remove(m)
    return rest
