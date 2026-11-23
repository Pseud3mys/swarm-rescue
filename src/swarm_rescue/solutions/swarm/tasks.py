"""Tâches à un seul élu : identité stable, règle d'arbitrage UNIQUE, génération au fil de l'eau (alloc_mode "tasks").

Inspiré de CBBA / CBAA (Choi, Brunet & How 2009 ; version asynchrone ACBBA) : chaque drone tient au plus une tâche,
l'annonce dans l'état qu'il publie déjà à chaque pas (AgentState.task, AgentState.bid), et la même règle tranche
partout, sans chef. Les états sont des registres par drone relayés par le gossip (CRDT « dernier écrivain ») : toutes
les copies convergent malgré coupures, fusions de réseaux, doublons. Un bail (`lease`) libère les tâches d'un drone
dont on n'a plus de nouvelles.

Identité (pas de rayon) :
  - blessé : ("w", origine, id local) = plus petite clé de piste de son groupe fusionné (world.fuse_tracks, ordre
    déterministe : mêmes pistes -> même identifiant chez tous) ;
  - zone à explorer : une frontière CONNEXE (PlanGrid.frontiers) ; ("z", i, j) = case de `zone_size` px de sa plus
    petite cellule (même identité chez tous les drones qui ont la même carte ; deux frontières = deux explorateurs) ;
  - meneur suivi (mode plan) : ("f", meneur).

Règle (la même pour tous, sur la même grandeur) : enchère = coût de MON chemin jusqu'à CETTE tâche (px, carte et
murs compris). Une tâche revient à la plus petite enchère, puis au plus petit identifiant. Le tenant la garde tant
qu'on ne le bat pas ; pour la prendre, il faut le battre de `claim_margin` (pas de clignotement entre deux drones de
coût voisin). L'enchère annoncée monte quand le drone n'avance plus : un drone bloqué cède sa tâche au lieu de bloquer
les autres.
"""
from __future__ import annotations

import math
from typing import Iterable, Optional

import numpy as np

from .schema import AgentState, Mission, MissionKind, ObjKind, ObjState


def wounded_id(obj) -> tuple:
    return ("w",) + tuple(min(obj.sources))


def zone_id(xy, size: float) -> tuple:
    return ("z", int(math.floor(xy[0] / size)), int(math.floor(xy[1] / size)))


def task_of(m: Mission, world, size: float) -> tuple:
    """Identité de la tâche d'une mission (vide : tâche non exclusive : relais, base, porter, retour ...)."""
    if m.kind == MissionKind.FOLLOW and m.peer >= 0:
        return ("f", m.peer)
    if m.kind == MissionKind.EXPLORE and m.target is not None:
        return zone_id(m.target, size)
    if m.kind in (MissionKind.GOTO_WOUNDED, MissionKind.DROP) and m.target is not None:
        best, bd = None, 40.0
        for o in world.objects_view(ObjKind.WOUNDED):
            d = math.dist(o.pos, m.target)
            if d < bd:
                best, bd = o, d
        return wounded_id(best) if best is not None else ("wxy", round(m.target[0] / 40), round(m.target[1] / 40))
    return ()


def claims(agents: Iterable[AgentState], me: int, t: int, lease: int) -> dict:
    """Annuaire : tâche -> meilleure réservation valable d'un AUTRE drone (bail `lease`)."""
    out = {}
    for a in agents:
        if a.origin == me or t - a.t > lease or a.health <= 0 or not a.task or not math.isfinite(a.bid):
            continue
        cur = out.get(a.task)
        if cur is None or (a.bid, a.origin) < (cur.bid, cur.origin):
            out[a.task] = a
    return out


def mine(tid: tuple, my_cost: float, me: int, holder: Optional[AgentState], holding: bool, margin: float) -> bool:
    """LA règle d'arbitrage. `holder` : meilleure réservation d'un autre sur `tid` ; `holding` : je la tiens déjà."""
    if holder is None:
        return True
    if holding:
        return (my_cost, me) < (holder.bid, holder.origin)
    return my_cost < holder.bid - margin


def build(world, grid, p, banned, t: int) -> list:
    """Tâches visibles d'ici : [(préférence, coût, tid, mission)]. `coût` = longueur pondérée de MON chemin (px) : la
    grandeur ARBITRÉE entre drones (enchère). `préférence` = coût moins les bonus (blessé prioritaire, grande frontière) :
    seulement l'ordre de MES choix, jamais comparée à l'enchère d'un autre (un bonus rendait les coûts négatifs :
    enchères toutes à 0, chacun se croyait gagnant)."""
    res = grid.m.res
    out = []
    for o in world.objects_view(ObjKind.WOUNDED):
        if o.state != ObjState.SEEN or banned(np.array(o.pos), t):
            continue
        c = grid.cost_to(np.array(o.pos))
        if math.isfinite(c):
            out.append(((c - p.wounded_bonus) * res, c * res, wounded_id(o),
                        Mission(MissionKind.GOTO_WOUNDED, tuple(o.pos), t)))
    # zones : morceaux de frontière regroupés à moins de `frontier_spacing` (lien simple) = UNE zone, un explorateur
    # (comme l'espacement des voies du plan d'équipe) ; identité = case de la plus petite cellule de la zone
    frs = [fx for fx in grid.frontiers(p.frontier_min_cells)]
    pos = [grid.m.cell_to_world(np.array([fx.cell[0]]), np.array([fx.cell[1]]))[0] for fx in frs]
    parent = list(range(len(frs)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for i in range(len(frs)):
        for j in range(i + 1, len(frs)):
            if np.linalg.norm(frs[i].pos - frs[j].pos) < p.frontier_spacing:
                parent[root(i)] = root(j)
    zones = {}
    for i, fx in enumerate(frs):
        xy = pos[i]
        if banned(xy, t):
            continue
        r = root(i)
        members = [frs[k] for k in range(len(frs)) if root(k) == r]
        ref = min(min(zip(*m.cells)) if m.cells is not None and len(m.cells[0]) else m.cell for m in members)
        tid = zone_id(grid.m.cell_to_world(np.array([ref[0]]), np.array([ref[1]]))[0], p.zone_size)
        score = (fx.cost - p.frontier_size_gain * sum(m.size for m in members)) * res
        if tid not in zones or fx.cost * res < zones[tid][1]:
            zones[tid] = (score, fx.cost * res, tid, Mission(MissionKind.EXPLORE, (float(xy[0]), float(xy[1])), t))
    out += list(zones.values())
    out.sort(key=lambda x: (x[0], x[2]))
    return out
