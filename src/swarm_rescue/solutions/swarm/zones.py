"""Zones sans radio partagées : entrées, zones et drones comptés dedans.

Une « entrée » n'est pas une porte de la carte topologique : c'est un endroit de la LIMITE de la zone sans radio, là où
des drones ont perdu (ou retrouvé) leur radio. Faits diffusés (état publié de chaque drone, mémoire fusionnée en ajout
seulement et relayée : chacun republie tout ce qu'il connaît) :
  - gates : passages observés (x, y, ux, uy) : ma dernière position avec radio, u vers l'intérieur ;
  - links : (passage d'entrée, passage de sortie) d'un drone entré par l'un et ressorti par l'autre : même zone.
Chaque drone en déduit la même structure, sans rien diffuser de plus :
  - entrée = passages à moins de nocom_merge_px l'un de l'autre (de proche en proche), tournés du même côté : plusieurs
    passages côte à côte dessinent peu à peu la ligne de la limite ;
  - région d'une entrée (in_entry) : bulle juste après chaque passage (nocom_bubble_r autour du point à
    nocom_bubble_ahead vers l'intérieur), plus un rectangle DERRIÈRE la ligne (nocom_front px devant, nocom_depth px
    derrière : portée lidar), large de la ligne plus nocom_margin de chaque côté (il s'élargit avec les passages
    fusionnés), ou centré sur le couloir quand des murs le bordent (nocom_room). Un drone qui s'y tait est attendu (pas
    de soupçon), une épave possible n'y est pas crédible, perdre la
    radio dedans n'est pas une zone nouvelle ;
  - zone = entrées reliées par un lien (union-find) ; jamais par simple proximité de deux entrées, ni par la topologie ;
  - dedans : drone tu dont la dernière position est dans la région d'une entrée, ou dont la route annoncée y entrait ;
    en route : drone qui parle dont la route annoncée traverse la ligne d'une entrée vers l'intérieur, ou dont la cible
    est dans la région d'une entrée.
Fonctions pures (pas d'état) : testables hors ligne.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .geom import pos_key


@dataclass
class Entry:
    eid: tuple                                   # identité : pos_key du plus petit passage
    gates: list                                  # passages [(x, y, ux, uy)]
    c: tuple = (0.0, 0.0)                        # centre des passages
    u: tuple = (1.0, 0.0)                        # direction moyenne vers l'intérieur
    smin: float = 0.0                            # étendue des passages le long de la ligne (px, depuis c)
    smax: float = 0.0
    lo: float = 0.0                              # largeur du rectangle le long de la ligne (px, depuis c) : le couloir
    hi: float = 0.0                              # s'il est mesuré, sinon les passages + nocom_margin

    def frame(self, xy):
        """(along, lateral) de xy dans le repère de l'entrée : along > 0 = derrière la ligne (dans la zone)."""
        dx, dy = xy[0] - self.c[0], xy[1] - self.c[1]
        return dx * self.u[0] + dy * self.u[1], -dx * self.u[1] + dy * self.u[0]


@dataclass
class NoComZone:
    zid: tuple                                   # plus petite identité d'entrée de la zone
    entries: list = field(default_factory=list)  # [Entry]
    links: list = field(default_factory=list)    # liens (passage d'entrée, passage de sortie) qui la relient
    inside: set = field(default_factory=set)     # drones dedans (tus)
    heading: set = field(default_factory=set)    # drones en route vers elle

    @property
    def gates(self) -> list:
        return [g for e in self.entries for g in e.gates]

    @property
    def count(self) -> int:
        return len(self.inside | self.heading)


def _find(parent, k):
    while parent[k] != k:
        parent[k] = parent[parent[k]]
        k = parent[k]
    return k


def entries_of(gates, p, room=None) -> list:
    """Passages -> entrées (union-find : moins de nocom_merge_px, tournés du même côté). `room(xy, (dx, dy))` : distance
    au premier mur de la carte dans une direction (None : pas de carte). Le rectangle est centré sur le couloir où sont
    les passages (murs de part et d'autre de la ligne à moins de nocom_room px) ; sinon (lieu dégagé, ou pas de carte)
    les passages plus nocom_margin de chaque côté."""
    gates = sorted(set(gates))
    parent = list(range(len(gates)))
    for i, a in enumerate(gates):
        for j in range(i + 1, len(gates)):
            b = gates[j]
            if math.hypot(a[0] - b[0], a[1] - b[1]) < p.nocom_merge_px and a[2] * b[2] + a[3] * b[3] > 0.0:
                ri, rj = _find(parent, i), _find(parent, j)
                if ri != rj:
                    parent[max(ri, rj)] = min(ri, rj)
    groups = {}
    for i, g in enumerate(gates):
        groups.setdefault(_find(parent, i), []).append(g)
    out = []
    for gs in groups.values():
        n = len(gs)
        cx, cy = sum(g[0] for g in gs) / n, sum(g[1] for g in gs) / n
        ux, uy = sum(g[2] for g in gs), sum(g[3] for g in gs)
        nu = math.hypot(ux, uy)
        u = (ux / nu, uy / nu) if nu > 1e-6 else (gs[0][2], gs[0][3])
        e = Entry(pos_key(min(gs)), gs, (cx, cy), u)
        lat = [e.frame(g)[1] for g in gs]
        e.smin, e.smax = min(lat), max(lat)
        e.lo, e.hi = e.smin - p.nocom_margin, e.smax + p.nocom_margin
        if room is not None:                     # couloir : murs à gauche et à droite de la ligne, depuis son milieu
            mid = (cx - u[1] * 0.5 * (e.smin + e.smax), cy + u[0] * 0.5 * (e.smin + e.smax))
            dl, dr = room(mid, (u[1], -u[0])), room(mid, (-u[1], u[0]))
            if dl < p.nocom_room and dr < p.nocom_room:
                m0 = 0.5 * (e.smin + e.smax)
                e.lo, e.hi = min(m0 - dl, e.smin), max(m0 + dr, e.smax)
        out.append(e)
    return sorted(out, key=lambda e: e.eid)


def in_entry(e: Entry, xy, p) -> bool:
    """xy est-il dans la région de l'entrée e (bulle après un passage, ou rectangle derrière la ligne) ?"""
    for g in e.gates:
        if math.hypot(xy[0] - g[0] - p.nocom_bubble_ahead * g[2], xy[1] - g[1] - p.nocom_bubble_ahead * g[3]) \
                < p.nocom_bubble_r:
            return True
    along, lat = e.frame(xy)
    return -p.nocom_front < along < p.nocom_depth and e.lo < lat < e.hi


def on_line(e: Entry, xy, u, p) -> bool:
    """xy (passage orienté u) est-il sur le prolongement de la ligne de l'entrée e : même orientation, à moins de
    nocom_front de la ligne, jusqu'à nocom_line_px de ses bouts ? Même limite de zone : pas une zone nouvelle."""
    along, lat = e.frame(xy)
    return (u[0] * e.u[0] + u[1] * e.u[1] > 0.5 and abs(along) < p.nocom_front
            and e.smin - p.nocom_line_px < lat < e.smax + p.nocom_line_px)


def route_enters(e: Entry, pts, p) -> bool:
    """La polyligne pts traverse-t-elle la ligne de l'entrée e vers l'intérieur (dans la largeur du rectangle) ?"""
    for a, b in zip(pts[:-1], pts[1:]):
        fa, fb = e.frame(a), e.frame(b)
        if fa[0] < 0.0 <= fb[0]:
            s = fa[0] / (fa[0] - fb[0]) if fb[0] != fa[0] else 0.0
            lat = fa[1] + s * (fb[1] - fa[1])
            if e.lo < lat < e.hi:
                return True
    return False


def group(gates, links, p, room=None) -> dict:
    """Entrées -> zones (union-find sur les liens seulement). Clé : identité de la zone."""
    ents = entries_of(gates, p, room)
    of = {g: k for k, e in enumerate(ents) for g in e.gates}
    parent = list(range(len(ents)))
    for a, b in links:
        if a in of and b in of:
            ra, rb = _find(parent, of[a]), _find(parent, of[b])
            if ra != rb:
                parent[max(ra, rb)] = min(ra, rb)
    zs = {}
    for k, e in enumerate(ents):
        zs.setdefault(_find(parent, k), []).append(e)
    out = {}
    for es in zs.values():
        z = NoComZone(min(e.eid for e in es), es)
        z.links = sorted({(a, b) for a, b in links if a in of and b in of and ents[of[a]] in es})
        out[z.zid] = z
    return out


def zone_at(zones: dict, xy, p):
    """Zone dont la région d'une entrée contient xy (None sinon)."""
    for z in zones.values():
        if any(in_entry(e, xy, p) for e in z.entries):
            return z
    return None


def count_drones(zones: dict, agents, t: int, p, dead=()) -> dict:
    """Remplit inside / heading de chaque zone à partir de l'état connu des autres drones (pas le mien). Un drone compte
    dans une zone au plus."""
    for z in zones.values():
        z.inside, z.heading = set(), set()
    for a in agents:
        if a.health <= 0 or a.origin in dead:
            continue
        silent = t - a.t >= p.lease
        if t - a.t > p.nocom_silent_max:
            continue                                 # état périmé : on ne sait plus où il est
        route = [a.pos] + [(w.x, w.y) for w in a.route]
        for z in zones.values():
            if silent:
                if any(in_entry(e, a.pos, p) or route_enters(e, route, p) for e in z.entries):
                    z.inside.add(a.origin)
                    break
            elif any(route_enters(e, route, p) or (a.mission.target is not None and in_entry(e, a.mission.target, p))
                     for e in z.entries):
                z.heading.add(a.origin)
                break
    return zones


def describe(zones: dict) -> list:
    """Forme compacte des zones (journal : reconstruire après coup, perf/zone_trace.py) : [(zone, [(entrée, cx, cy, ux,
    uy, lo, hi, [[x, y, ux, uy] des passages])], dedans, en route, [[x0, y0, x1, y1] des liens])] ; lo / hi : largeur du
    rectangle le long de la ligne."""
    return [(list(z.zid), [(list(e.eid), round(e.c[0]), round(e.c[1]), round(e.u[0], 2), round(e.u[1], 2),
                            round(e.lo), round(e.hi), [[round(g[0]), round(g[1]), g[2], g[3]] for g in e.gates])
                           for e in z.entries],
             sorted(z.inside), sorted(z.heading),
             [[round(a[0]), round(a[1]), round(b[0]), round(b[1])] for a, b in z.links])
            for z in sorted(zones.values(), key=lambda z: z.zid)]
