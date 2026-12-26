"""Ce qui reste à voir de ma zone, et ce que coûte de la finir ou de la laisser.

Zone = une région du graphe partagé (semantic_regions.py) et tout ce qu'on n'atteint, depuis la base, qu'en passant par
elle (sous-arbre des plus courts chemins) : on la finit sans ressortir par son entrée. Une salle au fond d'une autre
compte donc avec elle, et une salle qui a une entrée plus courte ailleurs n'en fait pas partie.

  finir   : trajet (px) pour aller voir tout ce qui reste, de proche en proche ;
  laisser : trajet (px) de la base à la zone, qu'un drone devra refaire plus tard ; 0 si un autre y explore. Si un
            autre blessé attend, il faudra revenir par ici de toute façon : seul compte le trajet de ce blessé à la zone.

Je finis la plus grande de mes zones emboîtées où « finir » coûte moins que « laisser » (`to_finish`). Rien à régler : au
fond de la carte une salle se finit, près de la base ou devant une zone immense la règle s'efface d'elle-même. De même
quand plus de blessés attendent dans le coin que je ne peux en porter : le transport presse, et on repassera.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

import numpy as np

from .gridmap import COV_SEM_R
from .route import CELL

DETOUR = 1.2            # route / vol d'oiseau entre deux frontières d'une même zone


@dataclass
class Zone:
    gid: tuple                                 # région d'entrée
    todo: list = field(default_factory=list)   # frontières qui restent (indices de la liste donnée)
    finish: float = 0.0                        # px
    leave: float = 0.0                         # px
    regions: set = field(default_factory=set)


def tour(pos, frs) -> float:
    """Trajet (px) pour voir tout ce qui reste derrière les frontières `frs`, au plus proche d'abord. Depuis une frontière
    on voit à COV_SEM_R : derrière, on n'avance que pour ce qui dépasse."""
    left, at, total, first = list(frs), np.asarray(pos, float), 0.0, True
    while left:
        d = [f.cost if first else DETOUR * float(np.hypot(*(f.point - at))) for f in left]
        i = int(np.argmin(d))
        f = left.pop(i)
        total += d[i] + f.behind * CELL * CELL / (2.0 * COV_SEM_R)
        at, first = f.point, False
    return total


def beyond(graph, gid) -> set:
    """Régions dont le plus court chemin depuis la base passe par `gid` (elle comprise)."""
    out = {gid}
    kids: dict = {}
    for g, p in graph.parent.items():
        kids.setdefault(p, []).append(g)
    todo = [gid]
    while todo:
        for g in kids.get(todo.pop(), ()):
            if g not in out:
                out.add(g)
                todo.append(g)
    return out


def _from(graph, gid) -> dict:
    """Trajet (px, par le graphe des régions) de `gid` à chaque région."""
    dist, pq = {gid: 0.0}, [(0.0, gid)]
    while pq:
        d, g = heapq.heappop(pq)
        if d > dist[g]:
            continue
        for h, w in graph.adj[g]:
            if d + w < dist.get(h, math.inf):
                dist[h] = d + w
                heapq.heappush(pq, (d + w, h))
    return dist


def to_finish(sem, pos, frs, others=(), waiting=(), slack: float = 0.0):
    """La zone que je dois finir avant toute autre tâche, ou None.
    frs : frontières ouvertes (Frontier) ; others : cibles d'exploration des autres drones ; waiting : blessés qui
    attendent encore quelqu'un, sans celui que je prendrai ; slack : px d'avance à la zone que je suis en train de finir
    (pas d'aller-retour)."""
    g = sem.graph
    me = None if g is None else sem.gid_at(pos)
    if me is None or me not in g.parent or not frs:
        return None
    where = [sem.gid_at(f.point) for f in frs]
    busy = {sem.gid_at(p) for p in others}
    hurt = {sem.gid_at(p) for p in waiting}
    best, seen = None, 0
    for gid in reversed(g.path(me)):                     # de la région où je suis à celle de la base
        inside = beyond(g, gid)
        if (busy | hurt) & inside:                       # quelqu'un y est, ou y viendra
            break
        todo = [i for i, r in enumerate(where) if r in inside]
        if len(todo) == seen:                            # rien de plus que dans la zone d'avant
            continue
        seen = len(todo)
        leave = g.dist[gid]
        if hurt:
            near = _from(g, gid)
            leave = min(leave, min(near.get(h, math.inf) for h in hurt))
        cost = tour(pos, [frs[i] for i in todo])
        if cost - slack < leave:
            best = Zone(gid, todo, cost, leave, inside)
    return best
