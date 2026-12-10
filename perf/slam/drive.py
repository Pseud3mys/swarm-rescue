"""Banc de conduite de la base, sans mission : un drone parcourt deux fois la même boucle de points imposés.

    python perf/slam/drive.py --map MapMedium02

1er tour : mode prudent, la carte se découvre ; 2e tour : mode libre, zone connue. Les points sont les positions des blessés de la carte puis le
départ (lues dans le simulateur : banc seulement). Mesures par tour : pas, vitesse moyenne, contacts (points de vie),
distance minimale au mur. Temps de calcul rapportés au simulateur (peu sensibles à la charge du PC).
"""
from __future__ import annotations

import argparse
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf")]

REACHED = 45.0            # px : point atteint


def free_points(the_map, start, wounded, n):
    """Points au hasard (toujours les mêmes) : reliés au départ, à 45 px des murs et 80 px des blessés."""
    import cv2
    import numpy as np
    img = the_map.explored_map._map_playground
    walls = (img[..., 0] if img.ndim == 3 else img) < 128
    H, W = walls.shape
    d = cv2.distanceTransform((~walls).astype(np.uint8), cv2.DIST_L2, 5)
    _, lab = cv2.connectedComponents((d > 24).astype(np.uint8))
    home = lab[int(H / 2 - start[1]), int(start[0] + W / 2)]
    rows, cols = np.nonzero((d > 45) & (lab == home))
    rng = np.random.default_rng(5)
    out, cur = [], start
    while len(out) < n - 1:
        i = rng.integers(len(rows))
        p = np.array((cols[i] - W / 2, H / 2 - rows[i]), float)
        if 250 < np.linalg.norm(p - cur) and all(np.linalg.norm(p - w) > 80 for w in wounded):
            out.append(p)
            cur = p
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapMedium02")
    ap.add_argument("--steps", type=int, default=3000)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--ctl", choices=("ancien", "courbe", "mpc"), default="ancien")
    ap.add_argument("--points", type=int, default=7)
    a = ap.parse_args()

    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"
    os.chdir(ROOT)
    import cv2
    import numpy as np
    from bench import find_map
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.agent_slam.base import Navigator
    from swarm_rescue.solutions.agent_slam.drone import SlamDrone
    import pyglet
    pyglet.options.dpi_scaling = "real"

    S = dict(points=[], i=0, lap=0, pos=[], lap_of=[], health=[], ms=[], laps=2)

    class Driver:
        """Remplace la mission : va au point suivant."""
        def __init__(self, size_area):
            self.nav = Navigator(size_area, controller=a.ctl)

        def step(self, f):
            nav = self.nav
            if nav.update(f) is None:
                return 0.0, 0.0, 0.0, 0
            goal = S["points"][S["i"]]
            if np.linalg.norm(nav.pos - goal) < REACHED:
                S["i"] += 1
                if S["i"] == len(S["points"]):
                    S["i"], S["lap"] = 0, S["lap"] + 1
                goal = S["points"][S["i"]]
                nav.clear_goal()
            if S["lap"] >= S["laps"]:
                return 0.0, 0.0, 0.0, 0
            if nav.due(f.t):
                nav.replan(f.t, False)
                nav.set_goal(goal, 90.0)
            nav.mode = "prudent" if S["lap"] == 0 else "libre"
            fwd, lat = nav.command(f)
            if os.environ.get("DRIVE_DEBUG") and f.t % 100 == 0:
                print(f"pas {f.t} pos {np.round(nav.pos).astype(int)} but {np.round(goal).astype(int)} "
                      f"coût {nav.cost_to(goal, 90.0)} route {None if nav.path is None else np.round(nav.path[:4]).astype(int).tolist()} "
                      f"cmd {fwd:.2f},{lat:.2f}")
            return fwd, lat, 0.0, 0

    class Probe(SlamDrone):
        def control(self):
            if self._brain is None:
                self._brain = Driver(self.size_area)
                S["points"] = S["make"]()
            t0 = time.perf_counter()
            cmd = super().control()
            S["ms"].append(1e3 * (time.perf_counter() - t0))
            S["pos"].append(np.array(self.true_position(), float))
            S["health"].append(float(self.drone_health))
            S["lap_of"].append(S["lap"])
            return cmd

    the_map = find_map(a.map)(drone_type=Probe, zones_config=(), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    start = np.array(the_map.drones[0].true_position(), float)
    wounded = [np.array(w[0] if isinstance(w[0], (tuple, list)) else w, float) for w in the_map._wounded_persons_pos]
    for d in list(the_map.drones)[1:]:
        the_map.playground.remove(d, definitive=True)
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()
    S["make"] = lambda: free_points(the_map, start, wounded, a.points) + [start]   # la carte naît au 1er pas
    t_run = time.perf_counter()
    gui.run()
    t_run = time.perf_counter() - t_run

    P, lap, H = np.array(S["pos"]), np.array(S["lap_of"]), np.array(S["health"])
    img = the_map.explored_map._map_playground
    walls = (img[..., 0] if img.ndim == 3 else img) < 128
    d_wall = cv2.distanceTransform((~walls).astype(np.uint8), cv2.DIST_L2, 5)
    col = np.clip((P[:, 0] + walls.shape[1] / 2).astype(int), 0, walls.shape[1] - 1)
    row = np.clip((walls.shape[0] / 2 - P[:, 1]).astype(int), 0, walls.shape[0] - 1)
    dist = d_wall[row, col]
    step = np.concatenate(([0.0], np.linalg.norm(np.diff(P, axis=0), axis=1)))
    sim = (1e3 * t_run - sum(S["ms"])) / max(len(P), 1)
    print(f"BANC {a.map} {a.ctl} : {len(S['points'])} points par tour ; agent {np.mean(S['ms']):.1f} ms/pas = "
          f"{100 * np.mean(S['ms']) / sim:.0f} % du simulateur")
    for k, name in ((0, "découverte"), (1, "zone connue")):
        sel = lap == k
        if not sel.any():
            continue
        idx = np.flatnonzero(sel)
        done = "" if lap.max() > k else f" (NON FINI, point {S['i']}/{len(S['points'])})"
        print(f"  tour {k + 1} {name:11s} : {sel.sum()} pas{done}, {step[sel].sum():.0f} px, vitesse moyenne "
              f"{step[sel].mean():.1f} (p90 {np.percentile(step[sel], 90):.1f}), santé perdue "
              f"{H[max(idx[0] - 1, 0)] - H[idx[-1]]:.0f}, mur au plus près {np.percentile(dist[sel], 1):.0f} px (p1)")


if __name__ == "__main__":
    main()
