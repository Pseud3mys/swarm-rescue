"""Où « rapprocher les blessés du trafic » et « gérer les passages étroits » serviraient-ils ? (journaux de record_debug)

    python perf/opportunity.py --map MapFinal_2023_24_01 debug_export/runs_analysis/log_F_tasks_seed7.json [...]

1. Trajets à vide : pour chaque blessé, distance faite à vide par le drone qui va le chercher (GOTO_WOUNDED), et
   « occasions manquées » : un AUTRE drone est passé à < 150 px du blessé déjà connu, puis s'est éloigné en se
   rapprochant de la base (il aurait pu l'emporter en chemin).
2. Délai découverte -> fin de la piste libre (pris), selon la distance du blessé à la base.
3. Largeur de passage (vraie carte des murs ; plus grand dégagement à 30 px autour) : 1 drone (< 25) / 2 drones
   (< 45) / ouvert ; part de
   l'espace libre et part des drones immobiles (embouteillages) dans chaque classe.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
MOVING = {"EXPLORE", "GOTO_WOUNDED", "CARRY", "DROP", "VERIFY", "RETURN"}


def truth_clearance(map_name):
    """Dégagement (px) de la vraie carte : image des murs du simulateur, y vers le haut."""
    os.environ["SWARM_DEBUG"] = "0"
    os.chdir(ROOT)
    import cv2
    import numpy as np
    from bench import find_map
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.my_drone_motionless import MyDroneMotionless
    import pyglet
    pyglet.options.dpi_scaling = "real"
    m = find_map(map_name)(drone_type=MyDroneMotionless, zones_config=(), seed=0)
    m._max_timestep_limit = 1
    GuiSR(the_map=m, draw_interactive=False, headless=True).run()
    # murs déjà rendus pendant la partie (la fenêtre est fermée ensuite)
    img = m.explored_map._map_playground
    img = img[..., 0] if img.ndim == 3 else img
    free = (img >= 128).astype(np.uint8)
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5)
    # largeur du passage : plus grand dégagement à 30 px autour (pas la distance au mur le plus proche)
    return cv2.dilate(dist, np.ones((61, 61), np.uint8)), free.shape


def analyse(path, clear, shape, base):
    d = json.load(open(path))
    tr, wd = d["trace"], d["wounded"]
    H, W = shape
    out = {"name": os.path.basename(path)[4:-5]}
    # 3. dégagement
    def cls(x, y):
        c = clear[min(max(int(H / 2 - y), 0), H - 1), min(max(int(x + W / 2), 0), W - 1)]
        return "1 drone" if c < 25 else ("2 drones" if c < 45 else "ouvert")
    stuck, moving = collections.Counter(), collections.Counter()
    for t, dr, x, y, v, kind, tg, carry in tr:
        if kind in MOVING:
            k = cls(x, y)
            moving[k] += 1
            if v < 0.5:
                stuck[k] += 1
    out["clearance"] = {k: (round(100 * moving[k] / max(sum(moving.values()), 1)),
                            round(100 * stuck[k] / max(moving[k], 1), 1)) for k in ("1 drone", "2 drones", "ouvert")}
    # 1-2. blessés : découverte, fin de piste libre, trajets à vide, occasions manquées
    first, last = {}, {}
    for t, known in wd:
        for w in known:
            k = (round(w[0] / 40), round(w[1] / 40))
            first.setdefault(k, (t, w))
            last[k] = t
    by_t = collections.defaultdict(list)
    for row in tr:
        by_t[row[0]].append(row)
    prev = {}
    empty, missed, delays = collections.Counter(), collections.Counter(), []
    for t in sorted(by_t):
        for row in by_t[t]:
            _, dr, x, y, v, kind, tg, carry = row
            if dr in prev:
                px, py, pk = prev[dr]
                if kind == "GOTO_WOUNDED" and tg:
                    for k, (t0, w) in first.items():
                        if math.dist(w, tg) < 60:
                            empty[k] += math.dist((px, py), (x, y))
                # occasion : passé près d'un blessé libre connu, puis se rapproche de la base, sans le porter
                if not carry and kind in ("EXPLORE", "IDLE", "RELAY", "VERIFY", "RETURN") and math.dist((x, y), base) < \
                        math.dist((px, py), base) - 5:
                    for k, (t0, w) in first.items():
                        if t0 <= t <= last[k] and math.dist((px, py), w) < 150:
                            missed[k] += 1
            prev[dr] = (x, y, kind)
    rows = []
    for k, (t0, w) in first.items():
        rows.append((round(math.dist(w, base)), last[k] - t0, round(empty[k]), missed[k]))
    rows.sort()
    out["wounded"] = rows
    out["empty_total"] = round(sum(empty.values()))
    out["missed_any"] = sum(1 for r in rows if r[3] > 0)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapFinal_2023_24_01")
    ap.add_argument("--base", type=float, nargs=2, default=(793.0, 58.0), help="centre de secours (px)")
    ap.add_argument("logs", nargs="+")
    a = ap.parse_args()
    logs = [os.path.abspath(p) for p in a.logs]
    clear, shape = truth_clearance(a.map)
    for p in logs:
        r = analyse(p, clear, shape, tuple(a.base))
        print(f"## {r['name']}")
        print("- dégagement : classe -> (% du temps des drones en mouvement, % de ce temps à l'arrêt) :", r["clearance"])
        print(f"- distance à vide vers les blessés : {r['empty_total']} px au total ; blessés avec occasion manquée : "
              f"{r['missed_any']}/{len(r['wounded'])}")
        print("- par blessé (distance à la base, délai découverte -> pris, à vide px, occasions) :")
        for row in r["wounded"]:
            print("   ", row)
        print()


if __name__ == "__main__":
    main()
