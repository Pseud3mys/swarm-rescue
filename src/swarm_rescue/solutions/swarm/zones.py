"""Zones sans radio partagées : portes regroupées en zones, et drones comptés dans chaque zone.

Faits diffusés (état publié de chaque drone, en ajout seulement) :
  - gates : ses points d'entrée / sortie de zone sans radio (x, y, ux, uy), u vers l'intérieur ;
  - links : à chaque passage terminé, (porte d'entrée, porte de sortie) : les deux portes donnent sur la MÊME zone.
Chaque drone en déduit la même structure, sans rien diffuser de plus :
  - identité d'une porte = sa position, en cases de 24 px (comme les passages de keypoints) ;
  - zone = composante des portes reliées (union-find sur les liens) ; identité = sa plus petite porte ;
  - dedans : drone tu dont la dernière position est à une porte de la zone (ou juste derrière), qui y entrait ;
  - en route : drone qui parle et dont la cible annoncée est derrière une porte de la zone (compté AVANT d'entrer :
    évite que plusieurs explorateurs y entrent à la suite sans se voir).
Fonctions pures (pas d'état) : testables hors ligne (perf/nocom_offline.py).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

CELL = 24.0                    # px : grain d'identité des portes (comme keypoints.Choke.id)
NEAR_GATE = 80.0               # px : un drone tu à moins de ça d'une porte (ou derrière) est compté dans la zone


def gate_id(g) -> tuple:
    """Identité d'une porte : sa position arrondie (deux drones qui l'observent à quelques px près la partagent)."""
    return ("g", int(round(g[0] / CELL)), int(round(g[1] / CELL)))


@dataclass
class NoComZone:
    zid: tuple                                   # plus petite identité de porte de la zone
    gates: list = field(default_factory=list)    # [(x, y, ux, uy)]
    inside: set = field(default_factory=set)     # drones dedans (tus, entrés par une de ses portes)
    heading: set = field(default_factory=set)    # drones en route vers elle (cible annoncée derrière une porte)

    @property
    def count(self) -> int:
        return len(self.inside | self.heading)


def group_gates(gates, links) -> dict:
    """Portes -> zones (union-find sur les liens). Les portes à moins d'une case l'une de l'autre sont la même."""
    gid = {}
    for g in gates:
        gid.setdefault(gate_id(g), g)
    parent = {k: k for k in gid}

    def root(k):
        while parent[k] != k:
            parent[k] = parent[parent[k]]
            k = parent[k]
        return k

    for a, b in links:
        if a in parent and b in parent:
            ra, rb = root(a), root(b)
            if ra != rb:
                parent[max(ra, rb)] = min(ra, rb)        # la plus petite identité représente la zone
    zones = {}
    for k, g in gid.items():
        r = root(k)
        zones.setdefault(r, NoComZone(r)).gates.append(g)
    return zones


def behind(xy, g, depth: float, half_width: float) -> bool:
    """xy est-il derrière la porte g (côté intérieur, dans une bande de profondeur `depth`) ?"""
    x, y, ux, uy = g
    along = (xy[0] - x) * ux + (xy[1] - y) * uy
    return 0.0 < along < depth and abs((xy[0] - x) * uy - (xy[1] - y) * ux) < half_width


def count_drones(zones: dict, agents, t: int, lease: int, depth: float, dead=()) -> dict:
    """Remplit inside / heading de chaque zone à partir de l'état connu des autres drones (et du mien)."""
    for z in zones.values():
        z.inside, z.heading = set(), set()
    for a in agents:
        if a.health <= 0 or a.origin in dead:
            continue
        silent = t - a.t >= lease
        for z in zones.values():
            for g in z.gates:
                if silent:
                    d = math.hypot(a.pos[0] - g[0], a.pos[1] - g[1])
                    going_in = a.vel[0] * g[2] + a.vel[1] * g[3] > 0.0
                    if (d < NEAR_GATE and going_in) or behind(a.pos, g, depth, depth):
                        z.inside.add(a.origin)
                        break
                elif a.mission.target is not None and behind(a.mission.target, g, depth, depth):
                    z.heading.add(a.origin)
                    break
    return zones
