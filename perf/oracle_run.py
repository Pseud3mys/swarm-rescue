"""AGENT ORACLE (ancien nom : information parfaite) : partie avec le VRAI agent (vraie physique, vrais déplacements, évitement, enchères, dépose) :
chaque drone connaît d'avance la carte vraie et la position des blessés libres. Mesure ce que coûtent le transport, la
répartition des tâches, le trafic et les collisions, sans la recherche. Ce n'est pas une borne théorique.

    python perf/oracle_run.py --map MapFinal_2025_26_02 --seed 7 --zones KILL_ZONE --comm-range 0 --steps 0 \
        --tag F02_oracle_s7 --out debug_export/<dossier> --bb

Mêmes options que perf/record_debug.py (ce script ne fait que l'adapter). Ce qui est injecté :
  - carte : murs vrais du simulateur (explored_map._map_playground) + zones mortelles en mur, dans une couche
    d'origine ORACLE identique chez tous (jamais émise : personne ne la publie) ; l'écriture lidar est coupée ;
    world.near plein (aucun amas suspect à aller voir) : plus aucune frontière, donc plus d'exploration ;
  - blessés : position vraie de chaque blessé libre (ni porté, ni sauvé), tous les INJECT_EVERY pas, comme une
    observation précise (piste propre à chaque drone, fusionnée comme les autres) ;
  - zones sans GPS : inchangées (l'agent s'estime comme d'habitude). Zones sans radio : à ne pas passer en --zones.
Le score d'exploration n'a pas de sens ici : comparer les blessés sauvés et les instants de sauvetage.
"""
from __future__ import annotations

import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import bench  # noqa: E402
import record_debug  # noqa: E402
import swarm_rescue.solutions.drone as drone_mod  # noqa: E402
from swarm_rescue.solutions.swarm import gridmap  # noqa: E402
from swarm_rescue.solutions.swarm.schema import MAX_ORIGINS, ObjKind  # noqa: E402

ORACLE = MAX_ORIGINS - 1      # origine de la couche vraie (les drones vont de 0 à 9)
INJECT_EVERY = 2
S = {"map": None, "truth": None}


def _map_hook():
    """Garde l'instance de carte construite par record_debug (find_map est appelé dans son main)."""
    find0 = bench.find_map

    def find(name):
        cls = find0(name)

        def make(*a, **k):
            m = cls(*a, **k)
            S["map"] = m
            return m
        return make
    bench.find_map = find


def _truth(gm) -> np.ndarray | None:
    """Couche vraie (W, H) int8 : +CLIP mur (une case est un mur si un seul de ses pixels l'est), -CLIP libre."""
    if S["truth"] is not None:
        return S["truth"]
    the_map = S["map"]
    em = the_map.explored_map
    mp = getattr(em, "_map_playground", None)
    if mp is None or mp.size == 0:
        return None
    mp = mp[..., 0] if mp.ndim == 3 else mp
    wall = mp < 128                                    # (lignes, colonnes), ligne 0 = haut (y max)
    H, W = wall.shape
    for (cx, cy), sx, sy in _kill_rects(the_map):      # zones mortelles actives : en mur
        c0, c1 = int(cx - sx / 2 + W / 2), int(cx + sx / 2 + W / 2)
        r0, r1 = int(H / 2 - (cy + sy / 2)), int(H / 2 - (cy - sy / 2))
        wall[max(r0, 0):r1, max(c0, 0):c1] = True
    up = wall[::-1, :]                                 # ligne r = y + H/2
    R = gm.res
    Wp, Hp = int(gm.W * R), int(gm.H * R)
    pad = np.ones((Hp, Wp), bool)                      # hors de l'arène : mur
    pad[:min(H, Hp), :min(W, Wp)] = up[:Hp, :Wp]
    occ = pad.reshape(gm.H, int(R), gm.W, int(R)).any(axis=(1, 3)).T     # (W, H) : (ix, iy)
    S["truth"] = np.where(occ, gridmap.CLIP, -gridmap.CLIP).astype(np.int8)
    S["n_wall"] = int(occ.sum())
    return S["truth"]


def _kill_rects(the_map):
    """[(centre, largeur, hauteur)] des zones mortelles AJOUTÉES à la carte (selon --zones)."""
    from swarm_rescue.simulation.elements.sensor_disablers import KillZone, ZoneType
    if ZoneType.KILL_ZONE not in the_map._zones_config:
        return []
    out = []
    for name, z in vars(the_map).items():
        if isinstance(z, KillZone):
            base, _, num = name.rpartition("_")         # comme record_debug.draw_zones
            pos = getattr(the_map, name + "_pos", None) or \
                (getattr(the_map, f"{base}_pos_{num}", None) if num.isdigit() else None)
            if pos is None:
                continue
            w, h = z.texture.width, z.texture.height
            out.append(((float(pos[0][0]), float(pos[0][1])), float(w), float(h)))
    S["kills"] = out
    return out


def _inject(drone) -> None:
    b = drone._brain
    t = drone._t
    w = b.world
    gm = w.map
    if not getattr(b, "_oracle_map", False):
        tr = _truth(gm)
        if tr is None:
            return
        gm.layers[ORACLE] = tr.copy()
        gm._dirty.update((cx, cy) for cx in range(gm.ncx) for cy in range(gm.ncy))
        b._mark_near((0.0, 0.0), 0)                   # crée near / seen_t / disque comme l'agent
        w.near[:] = True
        b.scan.integrate = lambda *a, **k: 0          # carte connue : plus d'écriture lidar
        b._oracle_map = True
    if t % INJECT_EVERY:
        return
    for wp in S["map"]._wounded_persons:
        if getattr(wp, "removed", False) or wp.grasped_by or getattr(wp, "_playground", 1) is None:
            continue
        p = wp.position
        w.observe_object(ObjKind.WOUNDED, (float(p[0]), float(p[1])), t, cov=np.eye(2) * 4.0)


def main():
    _map_hook()
    ctl0 = drone_mod.SwarmDrone.control

    def control(self):
        self._ensure_brain()
        _inject(self)
        return ctl0(self)
    drone_mod.SwarmDrone.control = control
    record_debug.main()
    print("ORACLE murs", S.get("n_wall"), "zones mortelles", S.get("kills"))


if __name__ == "__main__":
    main()
