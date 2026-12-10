"""Audit : sur chaque carte du dépôt, distance de chaque blessé (centre) à l'obstacle le plus proche, comparée aux 4 classes
du marqueur M6. Un blessé « naturel » dont la distance tombe dans la fenêtre d'une classe serait lu comme un message.

    python perf/signaux/audit_cartes.py [tolerance_px]
"""
from __future__ import annotations

import os
import sys

import numpy as np

from banc import ROOT, _window  # noqa: F401  (chemins, fenêtre cachée commune)
from swarm_rescue.simulation.gui_map.closed_playground import ClosedPlayground

_orig_init = ClosedPlayground.__init__


def _init(self, *a, **k):
    k.setdefault('window', _window())
    _orig_init(self, *a, **k)


ClosedPlayground.__init__ = _init
from swarm_rescue.simulation.drone.drone_motionless import DroneMotionless
from swarm_rescue.simulation.elements.normal_wall import NormalBox, NormalWall
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson

# distance centre du blessé -> obstacle le plus proche (vraie), pour des écarts voulus 0 / 35 / 70 / 105 px (essai_m6_donneur)
CLASSES = [13.0, 54.0, 89.0, 125.0]


def two_walls(pg, p, min_angle=50.0):
    """(d1, d2) : distance au mur le plus proche, puis au plus proche mur dans une AUTRE direction (> min_angle deg)."""
    import math
    hits = []
    for sh in pg.space.shapes:
        ent = pg.get_entity_from_shape(sh)
        if not isinstance(ent, (NormalWall, NormalBox)):
            continue
        q = sh.point_query((float(p[0]), float(p[1])))
        if q.distance <= 0:
            continue
        v = (q.point[0] - p[0], q.point[1] - p[1])
        hits.append((float(q.distance), math.atan2(v[1], v[0])))
    hits.sort()
    if not hits:
        return 1e9, 1e9
    d1, a1 = hits[0]
    for d, a in hits[1:]:
        if abs((a - a1 + math.pi) % (2 * math.pi) - math.pi) > math.radians(min_angle):
            return d1, d
    return d1, 1e9


def wall_distance(pg, p):
    best = 1e9
    for sh in pg.space.shapes:
        ent = pg.get_entity_from_shape(sh)
        if not isinstance(ent, (NormalWall, NormalBox)):
            continue
        q = sh.point_query((float(p[0]), float(p[1])))
        best = min(best, float(q.distance))
    return best


def main():
    tol = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0
    sys.path.insert(0, os.path.join(ROOT, "perf"))
    from map_screenshots import all_maps
    rows, total, hits, nook, contact_n = [], 0, 0, 0, 0
    alld = []
    for name, cls in sorted(all_maps().items()):
        if name in ("MapRandom",):
            continue
        try:
            m = cls(drone_type=DroneMotionless, zones_config=())
        except Exception as e:                       # noqa: BLE001
            print(f"{name:28s} ignorée ({type(e).__name__})")
            continue
        pg = m._playground
        ws = [e for e in pg.elements if isinstance(e, WoundedPerson)]
        ds = [wall_distance(pg, w.true_position()) for w in ws]
        tw = [two_walls(pg, w.true_position()) for w in ws]
        contact = [(round(a), round(b)) for a, b in tw if a <= 20.0]
        if contact:
            print(f"   {name}: collés (d1 <= 20) : (d1, d2) = {contact}")
        nook += sum(1 for a, b in tw if a <= 20.0 and b <= 70.0)
        contact_n += len(contact)
        ncl = [min(range(4), key=lambda k: abs(d - CLASSES[k])) for d in ds]
        bad = [i for i, d in enumerate(ds) if abs(d - CLASSES[ncl[i]]) <= tol]
        alld += ds
        total += len(ds)
        hits += len(bad)
        rows.append((name, len(ds), len(bad), [round(d) for d in ds], [ncl[i] for i in bad]))
        print(f"{name:28s} {len(ds):2d} blessés, {len(bad):2d} dans une fenêtre (+-{tol:.0f}) classes {[ncl[i] for i in bad]}"
              f"  distances {[round(d) for d in ds]}")
    a = np.array(alld)
    print("blessés naturels par fenêtre de +-3 px (centre -> mur) :")
    dens = [(int(((a >= c - 3) & (a <= c + 3)).sum()), c) for c in range(12, 90)]
    print("  " + " ".join(f"{c}:{n}" for n, c in dens if c % 3 == 0))
    # trois fenêtres les moins peuplées au-dessus du contact, écartées d'au moins 14 px
    pick = []
    for n, c in sorted(dens):
        if c >= 20 and all(abs(c - q) >= 14 for _, q in pick):
            pick.append((n, c))
        if len(pick) == 3:
            break
    print("  fenêtres les moins peuplées (n, centre) :", sorted(pick, key=lambda x: x[1]), "| contact (<= 14.5) :", int((a <= 14.5).sum()), "sur", len(a))
    print(f"collés a un mur (d1 <= 20) : {contact_n} sur {total} ; dont aussi a moins de 70 px d'un second mur : {nook}")
    print(f"TOTAL : {hits} blessés sur {total} lus comme un message (fenêtre +-{tol:.0f} px autour de {CLASSES})")


if __name__ == "__main__":
    main()
