"""Banc des postes de blessé collé (agent_slam/wallmsg.py, wallmap.py) en vol réel : un drone explore (explore.py) ;
tous les `--every` pas, on compare au même point les noms d'après NOTRE carte et d'après la VRAIE carte (mêmes règles,
même point de vue fixe devant le poste) :
  - carte   : postes choisis dans notre carte (wallmap.postes_carte) ; nom relu dans la vraie carte ;
  - scan    : postes choisis au scan brut (selecteur d'origine, wallmsg.candidats) ; nom relu dans la vraie carte.
Juste = même nom. Faux = autre nom (le pire : un lecteur lira autre chose). Illisible = la vraie carte ne dit rien.

    python perf/slam/wallmsg_bench.py --map MapMedium02 --steps 1500 --every 50
"""
from __future__ import annotations

import argparse
import collections
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapMedium02")
    ap.add_argument("--steps", type=int, default=1500)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--every", type=int, default=50)
    a = ap.parse_args()
    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"
    os.chdir(ROOT)
    import numpy as np
    from bench import find_map
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.agent_slam.drone import SlamDrone
    from swarm_rescue.solutions.agent_slam.explore import Explorer
    from swarm_rescue.solutions.agent_slam import wallmap
    from swarm_rescue.solutions.agent_slam.wallmsg import candidats
    import pyglet
    pyglet.options.dpi_scaling = "real"

    R = dict(n=0, res={"carte": collections.Counter(), "scan": collections.Counter()}, ms={"carte": [], "scan": []})

    class Truth:                                    # vraie carte sur la grille du drone
        def __init__(self, G):
            img = the_map.explored_map._map_playground
            walls = (img[..., 0] if img.ndim == 3 else img) < 128
            W, H = G.L.shape
            ix, iy = np.mgrid[0:W, 0:H]
            xy = G.cell_center(ix, iy)
            col = (xy[..., 0] + walls.shape[1] / 2).astype(int)
            row = (walls.shape[0] / 2 - xy[..., 1]).astype(int)
            ok = (col >= 0) & (col < walls.shape[1]) & (row >= 0) & (row < walls.shape[0])
            self.L = np.where(ok, 5.0, 5.0).astype(np.float32)
            self.L[ok] = np.where(walls[row[ok], col[ok]], 5.0, -5.0)
            self.origin, self.res = G.origin, G.res

    def judge(kind, postes, T, lo):
        for q in postes:
            got = wallmap.lire_carte(T, lo, q["p"], q["p"] + q["n"] * wallmap.VIEW[0])
            R["res"][kind]["illisible" if got is None else "juste" if got[0] == q["nom"] else "faux"] += 1

    class Probe(SlamDrone):
        def control(self):
            if self._brain is None:
                self._brain = Explorer(self.size_area, "ancien")
            cmd = super().control()
            R["n"] += 1
            nav = self._brain.nav
            if nav.pos is None or R["n"] % a.every or R["n"] < 100:
                return cmd
            G = nav.slam.render_map()
            T = Truth(G)
            lo = nav.p.lo_occ
            t0 = time.perf_counter()
            pc = wallmap.postes_carte(G, lo, nav.pos)
            R["ms"]["carte"].append(1e3 * (time.perf_counter() - t0))
            judge("carte", pc, T, lo)
            t0 = time.perf_counter()
            th = nav.pose.theta
            c, s = math.cos(th), math.sin(th)
            Rm = np.array([[c, -s], [s, c]])
            ps = [dict(nom=q["nom"], p=nav.pos + Rm @ q["p"], n=Rm @ q["n"])
                  for q in candidats(self.lidar_values(), self.lidar().ray_angles)]
            R["ms"]["scan"].append(1e3 * (time.perf_counter() - t0))
            judge("scan", ps, T, lo)
            return cmd

    the_map = find_map(a.map)(drone_type=Probe, zones_config=(), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    for d in list(the_map.drones)[1:]:
        the_map.playground.remove(d, definitive=True)
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()
    gui.run()
    for k in ("carte", "scan"):
        c = R["res"][k]
        tot = max(sum(c.values()), 1)
        print(f"RESULTAT {a.map} {k:5s} : {tot} postes proposés ; juste {100 * c['juste'] / tot:.0f} %, "
              f"faux {100 * c['faux'] / tot:.0f} %, illisible {100 * c['illisible'] / tot:.0f} % ; "
              f"{np.mean(R['ms'][k] or [0]):.1f} ms par appel")


if __name__ == "__main__":
    main()
