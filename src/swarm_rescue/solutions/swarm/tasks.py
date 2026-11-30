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
  - meneur suivi (mode plan) : ("f", meneur) ; tâches de connectivité (mode tasks, `conn_tasks`) : ("k", meneur)
    garder connecté un meneur isolé, ("b", groupe, groupe) pont entre deux groupes radio.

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

from . import zones as zones_mod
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
    """Annuaire : tâche -> meilleure réservation valable d'un AUTRE drone (bail `lease`).
    Blessé : la réservation vaut aussi jusqu'à l'heure d'arrivée annoncée sur sa route (+ bail, 600 pas au plus). Un
    drone sorti de portée radio en allant le chercher (pièce isolée) n'est pas mort : on sait quand il doit y être ;
    sans ça, sa réservation tombait 10 pas après la coupure et un drone à 700 px partait chercher le même blessé."""
    out = {}
    for a in agents:
        if a.origin == me or a.health <= 0 or not a.task or not math.isfinite(a.bid):
            continue
        valid = lease
        if a.task[0] == "w" and a.route:
            valid = max(lease, min(a.route[-1].eta - a.t + lease, 600))
        if t - a.t > valid:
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


def _connectivity(world, grid, p, t, book, net, me) -> list:
    """Tâches de connectivité, déduites du graphe radio RÉELLEMENT entendu (`net` : liens heard des états < lease) :
      - ("k", meneur) : garder connecté un meneur qui tient une zone et n'a pas plus d'un lien réel (binôme de sécurité :
        il voit s'il entre dans une zone mortelle ou sans radio) ; inutile en région dense ;
      - ("b", a, b) : pont entre mon groupe et un autre groupe connu, à tâches actives, quand un seul drone suffit
        (les deux drones les plus proches de chaque groupe à moins de 2 portées) : point milieu.
    Elles disparaissent d'elles-mêmes quand le graphe se reconnecte (mule de données, autre drone)."""
    res = grid.m.res
    out = []
    deg = {n: len(net.neighbors(n)) for n in net.nodes}
    for tid, a in book.items():
        if tid[0] == "z" and deg.get(a.origin, 0) <= 1:
            c = grid.cost_to(np.array(a.pos))
            if math.isfinite(c):
                out.append((c * res + p.conn_pref, c * res, ("k", a.origin),
                            Mission(MissionKind.FOLLOW, (float(a.pos[0]), float(a.pos[1])), t, a.origin)))
    comps = net.components()
    mine = next((c for c in comps if me in c), {me})
    busy = {a.origin for a in book.values()}
    for other in comps:
        if other is mine or not (other & busy):
            continue
        pa = min(((x, y) for x in mine for y in other if x in net.nodes and y in net.nodes),
                 key=lambda q: math.dist(net.nodes[q[0]], net.nodes[q[1]]), default=None)
        if pa is None or math.dist(net.nodes[pa[0]], net.nodes[pa[1]]) > 2 * p.comp_link:
            continue
        mid = (np.array(net.nodes[pa[0]]) + np.array(net.nodes[pa[1]])) / 2.0
        c = grid.cost_to(mid)
        if math.isfinite(c):
            out.append((c * res + p.conn_pref, c * res, ("b", min(mine), min(other)),
                        Mission(MissionKind.RELAY, (float(mid[0]), float(mid[1])), t)))
    return out


def build(world, grid, p, banned, t: int, book: dict = None, net=None, me: int = -1) -> list:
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
    # vérification : un voisin s'est tu d'un coup (brain._watch_silences) -> UN drone va voir, depuis l'extérieur, si
    # son épave est là, immobile (zone mortelle) ; il reparle -> zone sans radio, la tâche disparaît
    for o, (x, y, ux, uy) in getattr(world, "verify", {}).items():
        for back in (p.verify_back, 0.5 * p.verify_back, 0.0):
            q = np.array((x - back * ux, y - back * uy))
            c = grid.cost_to(q)
            if math.isfinite(c):
                out.append(((c - p.verify_bonus) * res, c * res, ("v", o),
                            Mission(MissionKind.RELAY, (float(q[0]), float(q[1])), t)))
                break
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
        # bonus de taille plafonné : sans plafond, une grande frontière (120 cellules = 1900 px) passait devant un blessé
        # à 143 px (blessés orphelins pendant 500 pas)
        score = (fx.cost - p.frontier_size_gain * min(sum(m.size for m in members), p.frontier_size_cap)) * res
        if tid not in zones or fx.cost * res < zones[tid][1]:
            zones[tid] = (score, fx.cost * res, tid, Mission(MissionKind.EXPLORE, (float(xy[0]), float(xy[1])), t))
    book = book or {}
    held = [(a.mission.target, a.origin) for tid, a in book.items() if tid[0] == "z" and a.mission.target is not None]
    by_gate = {zones_mod.gate_id(g): zc for zc in getattr(world, "nocom_zones", {}).values() for g in zc.gates}
    topo = getattr(world, "topo", None)
    nz = getattr(world, "nocom_zones", {})
    my_zone = None                             # zone sans radio où je suis déjà (j'y garde mes tâches)
    if p.nocom_cap > 0 and nz:
        mz = zones_mod.zone_of(topo, nz, grid.m.cell_to_world(np.array([grid.start[0]]), np.array([grid.start[1]]))[0])
        my_zone = mz.zid if mz is not None else None
    for tid, z in list(zones.items()):
        if p.nocom_cap > 0 and nz:
            zc = zones_mod.zone_of(topo, nz, z[3].target)
            if zc is not None and zc.zid != my_zone \
                    and len((zc.inside | zc.heading) - {world.me}) >= p.nocom_cap:
                del zones[tid]                         # plafond : assez de drones dans cette zone sans radio
                continue
        # information complémentaire (Burgard et al. 2005) : une zone proche de celle d'un autre explorateur rapporte
        # moins de nouveau (son lidar en couvrira une partie) -> préférence plus haute, en proportion du recouvrement
        if p.trail_gain > 0.0:                 # déjà vue par un autre (trace récente à portée) : moins à gagner
            if any(math.dist(z[3].target, (x, y)) < p.trail_radius
                   for a in world.others() for _, x, y in a.trail):
                zones[tid] = (zones[tid][0] + p.trail_gain,) + zones[tid][1:]
                z = zones[tid]
        if p.nocom_cost > 0.0:                 # devant une entrée de zone sans radio : on n'y va pas tous
            x, y = z[3].target
            for gx, gy, ux, uy in world.nocom_gates():
                along = (x - gx) * ux + (y - gy) * uy
                if 0.0 < along < p.nocom_range and abs((x - gx) * uy - (y - gy) * ux) < p.nocom_range:
                    k = 1                      # nocom_count : x (1 + drones déjà dedans ou en route, moi exclu)
                    zc = by_gate.get(zones_mod.gate_id((gx, gy, ux, uy))) if p.nocom_count else None
                    if zc is not None:
                        k += len((zc.inside | zc.heading) - {world.me})
                    zones[tid] = (zones[tid][0] + p.nocom_cost * k,) + zones[tid][1:]
                    z = zones[tid]
                    break
        if p.burgard_gain > 0.0:
            gain = sum(max(0.0, 1.0 - math.dist(z[3].target, q) / p.burgard_range) for q, _ in held)
            zones[tid] = (z[0] + p.burgard_gain * gain,) + z[1:]
    out += list(zones.values())
    if p.conn_tasks and net is not None:
        out += _connectivity(world, grid, p, t, book, net, me)
    out.sort(key=lambda x: (x[0], x[2]))
    return out
