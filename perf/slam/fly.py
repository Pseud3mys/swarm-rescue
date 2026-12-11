"""Un drone seul vole de bout en bout (sans fenêtre) : agent_slam ou l'ancien agent, mêmes mesures.

    python perf/slam/fly.py --map MapIntermediate01 --steps 1500
    python perf/slam/fly.py --map MapIntermediate01 --agent old
"""
from __future__ import annotations

import argparse
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapIntermediate01")
    ap.add_argument("--agent", choices=("slam", "old"), default="slam")
    ap.add_argument("--steps", type=int, default=1500)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--zones", nargs="*", default=[])
    ap.add_argument("--every", type=int, default=0, help="affiche l'état tous les N pas")
    a = ap.parse_args()

    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"     # mesures seulement
    os.chdir(ROOT)
    import numpy as np
    from bench import find_map
    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    if a.agent == "slam":
        from swarm_rescue.solutions.agent_slam.drone import SlamDrone as Base
    else:
        from swarm_rescue.solutions.drone import SwarmDrone as Base
    import pyglet
    pyglet.options.dpi_scaling = "real"                   # APRÈS l'import d'arcade

    R = dict(pos=[], err=[], health=[], ms=[], carry=[], inside=False)

    class Probe(Base):
        def control(self):
            t0 = time.perf_counter()
            cmd = super().control()
            R["ms"].append(self.ms[-1] if hasattr(self, "_ms_sense") else 1e3 * (time.perf_counter() - t0))   # agent_slam : SLAM + control
            true = np.array(self.true_position(), float)
            R["pos"].append(true)
            R["health"].append(float(self.drone_health))
            R["carry"].append(len(self.grasped_wounded_persons()) > 0)
            R["inside"] = bool(self.is_inside_return_area)
            b = self._brain
            if a.agent == "slam" and b.slam.traj:
                est = np.array(b.slam.traj[-1][1:3])
                R["err"].append(float(np.linalg.norm(est - true)))
                if a.every and len(R["pos"]) % a.every == 0:
                    print(f"pas {len(R['pos'])} {b.kind:8s} pos {np.round(true).astype(int)} "
                          f"but {None if b.goal is None else np.round(b.goal).astype(int)} "
                          f"porte {R['carry'][-1]} santé {R['health'][-1]:.0f} blessés connus {len(b.wounded)}")
            elif a.agent == "old" and b.ekf.initialized:
                R["err"].append(float(np.linalg.norm(b.ekf.pose().pos - true)))
            return cmd

    the_map = find_map(a.map)(drone_type=Probe, zones_config=tuple(ZoneType[z] for z in a.zones), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    for d in list(the_map.drones)[1:]:
        the_map.playground.remove(d, definitive=True)
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()
    t_run = time.perf_counter()
    gui.run()
    t_run = time.perf_counter() - t_run

    P = np.array(R["pos"])
    carry = np.array(R["carry"])
    step = np.linalg.norm(np.diff(P, axis=0), axis=1)
    drops = [int(i) for i in np.flatnonzero(carry[:-1] & ~carry[1:])]
    err = np.array(R["err"])
    print(f"RESULTAT {a.agent} {a.map} seed {a.seed} : {len(P)} pas")
    print(f"  sauvés {int(getattr(gui, 'rescued_number', 0))} (pas des lâchers {drops}) ; "
          f"exploré {the_map.explored_map.score() * 100:.0f} % ; dans la zone de retour à la fin : {R['inside']}")
    print(f"  santé perdue {R['health'][0] - R['health'][-1]:.0f} ; vitesse px/pas : à vide "
          f"{step[~carry[1:]].mean() if (~carry[1:]).any() else 0:.1f}, portant "
          f"{step[carry[1:]].mean() if carry[1:].any() else 0:.1f}, max {step.max():.1f}")
    print(f"  erreur de pose p50 / p95 : {np.median(err):.1f} / {np.percentile(err, 95):.1f} px ; "
          f"agent {np.mean(R['ms']):.1f} ms/pas (p99 {np.percentile(R['ms'], 99):.0f})")
    # le simulateur sert d'étalon : les temps en % de lui dépendent peu de la charge du PC
    sim = (1e3 * t_run - sum(R["ms"])) / max(len(P), 1)
    print(f"  simulateur {sim:.1f} ms/pas ; agent = {100 * np.mean(R['ms']) / sim:.0f} % du simulateur")
    if the_map.drones:
        import cv2
        img = the_map.explored_map._map_playground
        walls = (img[..., 0] if img.ndim == 3 else img) < 128
        d_wall = cv2.distanceTransform((~walls).astype(np.uint8), cv2.DIST_L2, 5)
        if a.agent == "slam":
            G = the_map.drones[0]._brain.slam.render_map()
            ij = np.argwhere(G.L > G.p.lo_occ)
            xy = G.cell_center(ij[:, 0], ij[:, 1])
        else:                                             # carte 8 px de l'ancien (seuil de bench.py)
            m = the_map.drones[0]._brain.world.map
            ij = np.argwhere(m.view().astype(np.int32) >= 5)
            xy = m.cell_to_world(ij[:, 0], ij[:, 1])
        col = np.clip((xy[:, 0] + walls.shape[1] / 2).astype(int), 0, walls.shape[1] - 1)
        row = np.clip((walls.shape[0] / 2 - xy[:, 1]).astype(int), 0, walls.shape[0] - 1)
        d = d_wall[row, col]
        print(f"  carte ({3 if a.agent == 'slam' else 8} px) : cases mur à plus de 8 px d'un vrai mur {100 * (d > 8).mean():.1f} %, "
              f"à 3 px près {100 * (d <= 3).mean():.0f} %, {len(d)} cases")
    if a.agent == "old" and the_map.drones:
        tm = {k: 1e3 * v / len(P) for k, v in the_map.drones[0]._brain.timing.items() if k != "n_plan"}
        print("  par poste, ms/pas (% du simulateur) : "
              + ", ".join(f"{k} {v:.1f} ({100 * v / sim:.0f} %)" for k, v in tm.items()))
    if a.agent == "slam":
        b = the_map.drones[0]._brain if the_map.drones else None
        if b is not None:
            st = getattr(b.nav.planner, "stats", None)
        if st:
            print(f"  route : {st['plans']} calculs, {st['blocs'] / max(st['plans'], 1):.1f} blocs refaits par calcul, {st.get('forces', 0)} refaits forcés")
        print("  par poste, ms/pas (% du simulateur) : "
              + ", ".join(f"{k} {v / len(P):.1f} ({100 * v / len(P) / sim:.0f} %)" for k, v in b.time_ms.items()))


if __name__ == "__main__":
    main()
