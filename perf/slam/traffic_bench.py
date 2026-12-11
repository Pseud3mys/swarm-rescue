"""Banc des drones entre eux (agent_slam/avoid.py) : TOUS les drones de la carte avec le cerveau brain.py, sans radio.
Mesures (vérité) : pas-paires de contact (centres < 30 px), vie perdue, sauvés, pas-drone de bouchon (un autre à
moins de 60 px et les deux à moins de 0,3 px/pas), ms/pas par drone.

    python perf/slam/traffic_bench.py --map MapBouchon01 --steps 1500 [--avoid] [--no-gap]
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
    ap.add_argument("--map", default="MapBouchon01")
    ap.add_argument("--steps", type=int, default=1500)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--avoid", action="store_true")
    ap.add_argument("--no-gap", action="store_true", help="sans les règles de bouchon B / D (avoid.keep_gap)")
    ap.add_argument("--video", help="vidéo du simulateur (.mp4)")
    ap.add_argument("--n",type=int, default=0, help="nombre de drones gardés (0 : tous)")
    a = ap.parse_args()
    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"
    os.chdir(ROOT)
    import numpy as np
    from bench import find_map
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.agent_slam.brain import Brain
    from swarm_rescue.solutions.agent_slam.drone import SlamDrone
    import pyglet
    pyglet.options.dpi_scaling = "real"

    R = dict(ms=[], contact=0, jam=0, t=0, prev={}, run={}, long=[])

    class Probe(SlamDrone):
        def control(self):
            if self._brain is None:
                self._brain = Brain(self.size_area, t_limit=a.steps)
                self._brain.nav.avoid = a.avoid
                self._brain.nav.gap = not a.no_gap
            t0 = time.perf_counter()
            cmd = super().control()
            R["ms"].append(self.ms[-1] if self.ms else 0.0)          # SLAM (define_message_for_all) + control
            if self is the_map.drones[0]:
                check()
            return cmd

    def check():
        ds = [d for d in the_map.drones if not d.is_dead]
        P = np.array([d.true_position() for d in ds], float).reshape(-1, 2)
        V = np.array([np.linalg.norm(P[i] - R["prev"].get(id(d), P[i])) for i, d in enumerate(ds)])
        R["prev"] = {id(d): P[i] for i, d in enumerate(ds)}
        for i in range(len(ds)):
            for j in range(i + 1, len(ds)):
                dd = float(np.linalg.norm(P[i] - P[j]))
                R["contact"] += dd < 30.0
                if dd < 30.0:
                    b = R.setdefault("bins", {})
                    b[R["t"] // 250] = b.get(R["t"] // 250, 0) + 1
                    w = R.setdefault("where", {})
                    key = (tuple((np.round((P[i] + P[j]) / 2 / 50) * 50).astype(int).tolist()),
                           bool(ds[i].grasped_wounded_persons()) + bool(ds[j].grasped_wounded_persons()),
                           ds[i]._brain.kind, ds[j]._brain.kind)
                    w[key] = w.get(key, 0) + 1
                jam = dd < 60.0 and V[i] < 0.3 and V[j] < 0.3
                R["jam"] += jam
                k = (id(ds[i]), id(ds[j]))                  # blocages longs : paire immobile de suite > 20 pas
                R["run"][k] = R["run"].get(k, 0) + 1 if jam else 0
                if R["run"][k] == 21:
                    R["long"].append((R["t"], tuple(np.round((P[i] + P[j]) / 2).astype(int).tolist())))
        R["t"] += 1

    the_map = find_map(a.map)(drone_type=Probe, zones_config=(), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    if a.n:
        for d in list(the_map.drones)[a.n:]:
            the_map.playground.remove(d, definitive=True)
    hp0 = None
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True,
                filename_video_capture=os.path.abspath(a.video) if a.video else None)
    the_map.explored_map.reset()
    hp0 = sum(d.drone_health for d in the_map.drones)
    gui.run()
    hp = sum(d.drone_health for d in the_map.drones)
    dead = sum(d.is_dead for d in the_map.drones)
    print(f"RESULTAT {a.map} {'avec' if a.avoid else 'sans'} évitement, {'sans' if a.no_gap else 'avec'} B/D : {len(the_map.drones)} drones, {R['t']} pas, "
          f"contacts {R['contact']} pas-paires, bouchon {R['jam']} pas-paires, vie perdue {hp0 - hp}, morts {dead}, "
          f"sauvés {int(getattr(gui, 'rescued_number', 0))}/{len(the_map._wounded_persons) + int(getattr(gui, 'rescued_number', 0))}, "
          f"{np.mean(R['ms']):.1f} ms/pas/drone ; contacts par 250 pas {dict(sorted(R.get('bins', {}).items()))}")
    print(f"  blocages > 20 pas : {len(R['long'])} (pas, lieu) {R['long'][:10]}")
    top = sorted(R.get("where", {}).items(), key=lambda e: -e[1])[:8]
    print("  contacts (lieu, porteurs, missions) :", top)


if __name__ == "__main__":
    main()
