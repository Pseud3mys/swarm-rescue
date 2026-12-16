"""Banc des zones (agent_slam/zones.py) avec les vraies zones de la carte, un drone, cerveau brain.py :
passages radio / GPS trouvés (distance au vrai bord, sens vers l'intérieur juste ?), liens entrée -> sortie, épaves
possibles, vie perdue / mort, coût de la sémantique.

    python perf/slam/zone_bench.py --map MapMedium02 --steps 2500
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
    ap.add_argument("--map", default="MapMedium02")
    ap.add_argument("--steps", type=int, default=2500)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--zones", default="com,gps,kill", help="zones actives : com, gps, kill")
    ap.add_argument("--victim", action="store_true", help="un 2e drone va mourir dans la zone mortelle (témoin : drone 0)")
    a = ap.parse_args()
    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"
    os.chdir(ROOT)
    import numpy as np
    from bench import find_map
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.solutions.agent_slam.brain import Brain
    from swarm_rescue.solutions.agent_slam.drone import SlamDrone
    import pyglet
    pyglet.options.dpi_scaling = "real"

    R = dict(n=0, ms=[], hp=[], alive=0)

    def rect(attr):
        z, p = getattr(the_map, attr, None), getattr(the_map, attr + "_pos", None)
        if z is None or p is None:
            return None
        (cx, cy), _ = p
        w, h = z.texture.width, z.texture.height
        return cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2

    class Probe(SlamDrone):
        def control(self):
            if self._brain is None:
                self._brain = Brain(self.size_area, t_limit=a.steps)
                if a.victim and self is the_map.drones[1]:       # la victime : droit dans la zone mortelle
                    kz = rect("_kill_zone")
                    pts = [np.array((x, y)) for x in np.linspace(kz[0] + 10, kz[1] - 10, 5)
                           for y in np.linspace(kz[2] + 10, kz[3] - 10, 5)]
                    br = self._brain

                    def go(f, pos):                              # un point de la zone que la route atteint
                        for q in sorted(pts, key=lambda q: float(np.linalg.norm(q - pos))):
                            if br._set("explore", q, 8.0):
                                break
                        return False
                    br._decide = go
                elif a.victim:                                   # le témoin : radio simulée, il sait qui se tait
                    v = the_map.drones[1]
                    self._brain.zones.missing = lambda t: [1] if v.is_dead else []
            if a.victim and self is not the_map.drones[0]:
                return super().control()
            if a.victim and len(the_map.drones) > 1:                # radio simulée : je l'entends à moins de 250 px
                v = the_map.drones[1]
                vp, me = np.array(v.true_position(), float), np.array(self.true_position(), float)
                if not v.is_dead and np.linalg.norm(vp - me) < 250.0:
                    self._brain.zones.heard(1, R["n"], vp, np.array(v.true_velocity(), float))
            t0 = time.perf_counter()
            cmd = super().control()
            R["ms"].append(self.ms[-1] if self.ms else 0.0)          # SLAM (define_message_for_all) + control
            R["n"] += 1
            R["hp"].append(self.drone_health)
            return cmd

    kinds = {"com": ZoneType.NO_COM_ZONE, "gps": ZoneType.NO_GPS_ZONE, "kill": ZoneType.KILL_ZONE}
    zc = tuple(kinds[k] for k in a.zones.split(",") if k)
    the_map = find_map(a.map)(drone_type=Probe, zones_config=zc, seed=a.seed)
    the_map._max_timestep_limit = a.steps
    for d in list(the_map.drones)[2 if a.victim else 1:]:
        the_map.playground.remove(d, definitive=True)
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()
    gui.run()
    drone = the_map.drones[0] if the_map.drones else None
    b = drone._brain if drone is not None else None
    if b is None:
        print("RESULTAT pas de drone")
        return

    def judge(g, r):
        x0, x1, y0, y1 = r
        x, y, ux, uy = g
        dx = max(x0 - x, 0, x - x1)
        dy = max(y0 - y, 0, y - y1)
        inside = x0 <= x <= x1 and y0 <= y <= y1
        dist = -min(x - x0, x1 - x, y - y0, y1 - y) if inside else float(np.hypot(dx, dy))
        c = np.array(((x0 + x1) / 2, (y0 + y1) / 2))
        k = 1.0 + 25.0 / max(np.hypot(ux, uy), 1e-6)
        q = np.array((x + 25 * ux, y + 25 * uy))
        into = x0 <= q[0] <= x1 and y0 <= q[1] <= y1
        return f"bord à {dist:+.0f} px, sens {'vers l intérieur' if into else 'FAUX'}"

    zr = {"radio": rect("_no_com_zone"), "gps": rect("_no_gps_zone")}
    for kind in ("radio", "gps"):
        for g in b.zones.gates[kind]:
            print(f"  passage {kind} {g} : {judge(g, zr[kind]) if zr[kind] else 'zone inconnue'}")
        print(f"  liens {kind} : {len(b.zones.links[kind])}")
    if a.victim:
        v = the_map.drones[1] if len(the_map.drones) > 1 else None
        print(f"  victime : {'absente' if v is None else f'morte {v.is_dead}, en {np.round(v.true_position()).astype(int).tolist()}'} ; "
              f"disques {[(round(x), round(y), round(r), c) for x, y, r, c in b.zones.discs]} ; témoin en "
              f"{np.round(drone.true_position()).astype(int).tolist()}")
    print(f"  épaves possibles : {[(np.round(w.pos).astype(int).tolist(), w.t_last - w.t_first, w.confirmed) for w in b.zones.wrecks]}")
    print(f"  journal zones : {b.zones.log[:12]}")
    sem = b.sem
    ev = {k: len(sem._own_ev[k]) for k in ("radio", "gps")}
    print(f"  sémantique : bords envoyés {ev}, {len(sem.passages)} passages, {np.mean(b.sem_ms or [0]):.1f} ms par mise "
          f"à jour (max {np.max(b.sem_ms or [0]):.0f}), soit {np.sum(b.sem_ms or [0]) / max(R['n'], 1):.2f} ms/pas")
    kz = rect("_kill_zone")
    if kz:
        print(f"  zone mortelle vraie : {np.round(kz).astype(int).tolist()}")
    print(f"RESULTAT {a.map} zones {a.zones} : {R['n']} pas, vie perdue {R['hp'][0] - R['hp'][-1]}, "
          f"mort {'oui' if R['hp'][-1] <= 0 else 'non'}, agent {np.mean(R['ms']):.1f} ms/pas, "
          f"passages radio {len(b.zones.gates['radio'])} gps {len(b.zones.gates['gps'])}")


if __name__ == "__main__":
    main()
