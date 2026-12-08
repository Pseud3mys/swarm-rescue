"""Trous d'exploration en fin de partie (cartes à 1 drone), avec le calcul officiel rejoué sur la vraie trajectoire.

    python perf/explo_trous.py MapIntermediate01 "debug_export/<dossier>/bb_*.npz"

Par partie : exploration au fil des pas, pas où 97 % est dépassé, dernier gain, fin du dernier EXPLORE,
trous restants (surface, position en coordonnées du monde). Écrit trous_<partie>.png à côté de la boîte noire
(rouge = jamais couvert, bleu = trajectoire).
"""
import glob
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import cv2
import numpy as np

from bench import find_map
from swarm_rescue.solutions.drone import SwarmDrone
import pyglet
pyglet.options.dpi_scaling = "real"          # après l'import d'arcade (sinon fenêtre 0 px)

the_map = find_map(sys.argv[1])(drone_type=SwarmDrone, zones_config=(), seed=0)
em = the_map.explored_map
em.initialize_walls(the_map.playground)
walls = em._map_playground
H, W = walls.shape
reach = em._compute_reachable_pixels()

for f in sorted(glob.glob(sys.argv[2])):
    z = np.load(f)
    t = z["t"].astype(int)
    px = np.round(z["true_x"] + W / 2).astype(int)
    py = np.round(H / 2 - z["true_y"]).astype(int)
    kinds = [str(k) for k in z["kind__vocab"]]
    kind = [kinds[k] if k >= 0 else "?" for k in z["kind"]]

    em.reset()
    curve, last_i = [], 0
    for i in range(len(t)):
        if i:
            cv2.line(em._map_explo_lines, (int(px[i - 1]), int(py[i - 1])), (int(px[i]), int(py[i])), (0, 0, 0))
        if i % 50 == 0 or i == len(t) - 1:
            curve.append((int(t[i]), em.score() * 100))
    final = curve[-1][1]
    over = next((s for s, v in curve if v > 97), None)
    last_gain = next((s for s, v in curve if v >= final - 0.05), None)
    explore = [int(t[i]) for i in range(len(t)) if kind[i] == "EXPLORE"]
    phases = []                                        # (mission, premier pas, dernier pas)
    for i in range(len(t)):
        if phases and phases[-1][0] == kind[i]:
            phases[-1][2] = int(t[i])
        else:
            phases.append([kind[i], int(t[i]), int(t[i])])

    holes = ((walls == 255) & (em._map_explo_zones == 0)).astype(np.uint8)
    n, lab, st, cen = cv2.connectedComponentsWithStats(holes)
    big = sorted(((st[k, cv2.CC_STAT_AREA], round(cen[k][0] - W / 2), round(H / 2 - cen[k][1]))
                  for k in range(1, n)), reverse=True)[:5]

    name = os.path.basename(f)[3:-4]
    print(f"{name}: explo {final:.1f}  >97 au pas {over}  dernier gain {last_gain}  dernier EXPLORE "
          f"{explore[-1] if explore else None}")
    print("   courbe  ", " ".join(f"{s}:{v:.0f}" for s, v in curve if s % 200 < 50))
    print("   missions", " ".join(f"{k}[{a}-{b}]" for k, a, b in phases if b - a >= 20))
    print("   trous   ", " ".join(f"{100 * a / reach:.1f}%@({x},{y})" for a, x, y in big if a / reach > 0.001))

    img = cv2.cvtColor(walls, cv2.COLOR_GRAY2BGR)
    img[holes == 1] = (60, 60, 230)
    img[em._map_explo_lines == 0] = (200, 90, 0)
    cv2.imwrite(os.path.join(os.path.dirname(f), f"trous_{name}.png"), img)
