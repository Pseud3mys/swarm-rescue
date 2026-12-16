"""Banc de la pose au mur (handling_wall.py) et de la relecture (wallmap.LecteurCarte), vrais capteurs : cerveau
d'essai = brain.py dont chaque blessé saisi est collé au poste le plus proche de l'endroit où on l'a pris.

Par pose : pas de la manœuvre (saisi -> fini), nom visé, écart du vrai blessé au vrai mur (13 px attendu),
nom d'après la VRAIE carte au vrai point (juste / faux / illisible), nom relu par le drone (track.msg).

    python perf/slam/wall_bench.py --map MapBlesse01 --steps 2000
"""
from __future__ import annotations

import argparse
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapBlesse01")
    ap.add_argument("--steps", type=int, default=2000)
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args()
    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"
    os.chdir(ROOT)
    import cv2
    import numpy as np
    from bench import find_map
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.agent_slam.brain import Brain
    from swarm_rescue.solutions.agent_slam.drone import SlamDrone
    from swarm_rescue.solutions.agent_slam import wallmap
    import pyglet
    pyglet.options.dpi_scaling = "real"

    R = dict(n=0, poses=[], hp=[])

    def truth(G):
        img = the_map.explored_map._map_playground
        walls = (img[..., 0] if img.ndim == 3 else img) < 128
        W, H = G.L.shape
        ix, iy = np.mgrid[0:W, 0:H]
        xy = G.cell_center(ix, iy)
        col = (xy[..., 0] + walls.shape[1] / 2).astype(int)
        row = (walls.shape[0] / 2 - xy[..., 1]).astype(int)
        ok = (col >= 0) & (col < walls.shape[1]) & (row >= 0) & (row < walls.shape[0])
        T = type("T", (), {})()
        T.L = np.full((W, H), 5.0, np.float32)
        T.L[ok] = np.where(walls[row[ok], col[ok]], 5.0, -5.0)
        T.origin, T.res = G.origin, G.res
        if "dw" not in R:
            R["dw"] = cv2.distanceTransform((~walls).astype(np.uint8), cv2.DIST_L2, 5)
        return T

    def wall_dist(w):
        dw = R["dw"]
        c = int(np.clip(w[0] + dw.shape[1] / 2, 0, dw.shape[1] - 1))
        r = int(np.clip(dw.shape[0] / 2 - w[1], 0, dw.shape[0] - 1))
        return float(dw[r, c])

    class Probe(SlamDrone):
        def control(self):
            if self._brain is None:
                self._brain = Brain(self.size_area, t_limit=a.steps)
                self._brain.brain.on_hand_event = lambda body, t, kind, data=None: (   # saisi : poser au mur
                    body.drop_at(body.nav.pos.copy(), mur=True) if kind == "grasped" else None)
                self._brain.read_walls = True
            b = self._brain
            before = b.hand.state
            cmd = super().control()
            R["n"] += 1
            R["hp"].append(self.drone_health)
            h = b.hand
            if before == "tenu" or (h.state == "porte" and before != "porte"):
                R["t_take"] = R["n"]
            if h.state == "fini" and before != "fini" and h.mode == "pose":
                nom = next((s.split(" ", 1)[1] for _, s in reversed(h.log) if s.startswith("poste ")), None)
                R["poses"].append(dict(t=R["n"], pas=R["n"] - R.get("t_take", R["n"]), nom=nom, track=h.track,
                                       log=[e for e in h.log[-8:]], check=R["n"] + 30))
            for p in R["poses"]:
                if p.get("check") == R["n"] and p["track"] is not None:
                    tw = np.array([w.true_position() for w in the_map._wounded_persons], float)
                    w = tw[int(np.argmin(np.linalg.norm(tw - p["track"].pos, axis=1)))]
                    G = b.nav.slam.render_map()
                    me = np.array(self.true_position(), float)
                    T = truth(G)
                    got = wallmap.lire_carte(T, b.p.lo_occ, w, me)
                    ours = wallmap.lire_carte(G, b.p.lo_occ, w, me)
                    nT, nG = wallmap.normale(T, b.p.lo_occ, w, me), wallmap.normale(G, b.p.lo_occ, w, me)
                    p["diag"] = (f"notre carte au vrai point {None if ours is None else ours[0]} ; normale vraie "
                                 f"{None if nT is None else np.round(nT, 2).tolist()} nôtre {None if nG is None else np.round(nG, 2).tolist()}")
                    p.update(err=float(np.linalg.norm(w - p["track"].pos)), mur=wall_dist(w),
                             vrai=None if got is None else got[0])
            return cmd

    the_map = find_map(a.map)(drone_type=Probe, zones_config=(), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    for d in list(the_map.drones)[1:]:
        the_map.playground.remove(d, definitive=True)
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()
    gui.run()
    ok = 0
    for p in R["poses"]:
        q = p["track"]
        msg = getattr(q, "msg", None) if q is not None else None
        juste = p["nom"] is not None and p.get("vrai") is not None and str(p.get("vrai")) == p["nom"]
        ok += juste
        print(f"  pose au pas {p['t']} ({p['pas']} pas) visé {p['nom']} ; vrai {p.get('vrai')} ; mur à "
              f"{p.get('mur', float('nan')):.0f} px ; piste à {p.get('err', float('nan')):.0f} px ; relu {msg} "
              f"{getattr(q, 'votes', {}) if q is not None else ''} ; {p['log'][-6:]}\n      {p.get('diag')}")
    b = the_map.drones[0]._brain
    print(f"  fin : frontières {len(b.nav.frontiers())}, liste noire {len(b.blacklist)}, blessés à prendre "
          f"{len(b.wounded)}, pistes {[(np.round(q.pos).astype(int).tolist(), q.cat, q.lost) for q in b.slam.tracker.tracks]}, "
          f"posés {[np.round(p).astype(int).tolist() for p in b.posed_at]}")
    print(f"  fin : main {b.hand.state}, cerveau {b.kind}, événements {b.events[-6:]}, main {b.hand.log[-6:]}")
    print(f"RESULTAT {a.map} : {len(R['poses'])} poses, nom juste (vraie carte) {ok}, vie perdue {R['hp'][0] - R['hp'][-1]}")


if __name__ == "__main__":
    main()
