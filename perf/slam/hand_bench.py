"""Banc des manœuvres de blessé (agent_slam/handling.py) : un drone, la mission minimale (brain.py), parties sans fenêtre.

    python perf/slam/hand_bench.py --map MapBlesse01 --steps 2500 --side devant --turn arrivee
    python perf/slam/hand_bench.py --map MapBlesse01 --side derriere --turn route --every 50

Mesures (vérité du simulateur, hors control()) : par blessé, pas de l'approche (vise -> saisi), du portage
(saisi -> déposé) ; échecs ; vie perdue ; contacts du blessé porté avec les murs (pas où il frotte) ; sauvés ; ms/pas.
Journal de mission (`--every`) : état de Hand, position, cap, blessé tenu.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapBlesse01")
    ap.add_argument("--steps", type=int, default=2500)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--side", default=None, choices=("devant", "derriere", "auto"),
                    help="côté du blessé porté (défaut : config.CARRY_SIDE, variable SLAM_CARRY_SIDE)")
    ap.add_argument("--turn", default="arrivee", choices=("arrivee", "route"))
    ap.add_argument("--every", type=int, default=0)
    ap.add_argument("--pick", action="store_true", help="saisie du côté qui met le blessé dans l'axe de la route")
    ap.add_argument("--log",action="store_true", help="journal complet de la main et du cerveau")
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

    R = dict(n=0, hp=[], ms=[], carry=[], rub=0, states=[], ghost=0, checks=0, held_err=[])

    class Probe(SlamDrone):
        def control(self):
            if self._brain is None:
                self._brain = Brain(self.size_area, t_limit=a.steps, side=a.side, turn=a.turn)
                self._brain.hand.pick = a.pick
            t0 = time.perf_counter()
            cmd = super().control()
            self._bench_cmd = {k: round(float(v), 2) for k, v in cmd.items()} if isinstance(cmd, dict) else cmd
            R["ms"].append(self.ms[-1] if self.ms else 0.0)          # SLAM (define_message_for_all) + control
            R["n"] += 1
            if R["hp"] and self.drone_health < R["hp"][-1]:         # contact : quand, où, dans quel état
                R.setdefault("hits", []).append((R["n"], self._brain.hand.state, self._brain.nav.pilot,
                                                 self._brain.nav.carry_side,
                                                 np.round(np.array(self.true_position(), float)).astype(int).tolist()))
            R["hp"].append(self.drone_health)
            held = self.grasped_wounded_persons()
            if held and not (R["carry"] and R["carry"][-1]):          # saisie : où est le blessé sur le drone (vrai)
                wv = np.array(held[0].true_position(), float) - np.array(self.true_position(), float)
                R.setdefault("grab", []).append((round(math.degrees((math.atan2(wv[1], wv[0]) - self.true_angle()
                                                                     + math.pi) % (2 * math.pi) - math.pi)),
                                                 round(float(np.linalg.norm(wv)), 1)))
            R["carry"].append(bool(held))
            b = self._brain
            R["states"].append(b.hand.state)
            if held:                                          # le blessé porté touche-t-il un mur ? (rayon ~13 px)
                if "dw" not in R:
                    import cv2
                    img = the_map.explored_map._map_playground
                    walls = (img[..., 0] if img.ndim == 3 else img) < 128
                    R["dw"] = cv2.distanceTransform((~walls).astype(np.uint8), cv2.DIST_L2, 5)
                w = np.array(held[0].true_position(), float)
                dw = R["dw"]
                c = int(np.clip(w[0] + dw.shape[1] / 2, 0, dw.shape[1] - 1))
                r = int(np.clip(dw.shape[0] / 2 - w[1], 0, dw.shape[0] - 1))
                R["rub"] += int(dw[r, c] < 14.0)
            if R["n"] % 10 == 0 and b.nav.pos is not None:     # pistes : obstacles fantômes, piste du blessé porté
                tw = np.array([w.true_position() for w in the_map._wounded_persons], float).reshape(-1, 2)
                for p_, _ in b.nav.bodies:
                    R["ghost"] += int(len(tw) == 0 or np.linalg.norm(tw - p_, axis=1).min() > 30.0)
                R["checks"] += 1
                q = b.hand.track
                if held and q is not None:
                    R["held_err"].append(float(np.linalg.norm(q.pos - np.array(held[0].true_position(), float))))
            if a.every and R["n"] % a.every == 0 and b.nav.pos is not None:
                tp = np.array(self.true_position(), float)
                print(f"t {R['n']} {b.kind:8s} main {b.hand.state:8s} pos {np.round(tp).astype(int).tolist()} cap "
                      f"{math.degrees(self.true_angle()):.0f} porte {bool(held)} vie {self.drone_health} "
                      f"blessés {len(b.wounded)}" + (lambda w: f" blessé/drone {math.degrees((math.atan2(w[1], w[0]) - self.true_angle() + math.pi) % (2 * math.pi) - math.pi):.0f}° {np.linalg.norm(w):.0f} px pilote {b.nav.pilot} {b.nav.carry_side} {getattr(b.nav.pilots[b.nav.pilot], 'dbg', None)} v {np.round(self.true_velocity(),1).tolist()} lid {float(np.min(self.lidar_values())):.0f}@{math.degrees(self.lidar_rays_angles()[int(np.argmin(self.lidar_values()))]):.0f} cmd {getattr(self, '_bench_cmd', None)} tr {None if b.nav.tr_dbg is None else tuple(round(x, 2) if isinstance(x, float) else x for x in b.nav.tr_dbg)}")(
                          np.array(held[0].true_position(), float) - tp) if held else "", flush=True)
                if held and b.hand.state == "depose":
                    rc = the_map._rescue_center
                    print(f"   blessé vrai {np.round(held[0].true_position()).astype(int).tolist()} estimé "
                          f"{np.round(b.hand.load()).astype(int).tolist()} cible {np.round(b.hand.target).astype(int).tolist()} "
                          f"centre vrai {np.round(rc.position).astype(int).tolist()} taille {rc.size if hasattr(rc, 'size') else '?'} "
                          f"cmd {[round(cmd[k], 2) for k in ('forward', 'lateral', 'rotation')]}", flush=True)
            return cmd

    the_map = find_map(a.map)(drone_type=Probe, zones_config=(), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    for d in list(the_map.drones)[1:]:
        the_map.playground.remove(d, definitive=True)
    R['n_w'] = len(the_map._wounded_persons)
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()
    gui.run()
    b = the_map.drones[0]._brain if the_map.drones else None
    ev = b.events if b else []
    print(f"RESULTAT {a.map} {a.side}/{a.turn} : {R['n']} pas, sauvés {int(getattr(gui, 'rescued_number', 0))}"
          f"/{R['n_w']}, vie perdue {R['hp'][0] - R['hp'][-1]}, "
          f"blessé porté contre un mur {R['rub']} pas, agent {np.mean(R['ms']):.1f} ms/pas")
    t_vise = t_saisi = None
    for t, what, det in ev:
        if what == "vise":
            t_vise = t
        elif what == "saisi":
            t_saisi = t
            print(f"  saisi au pas {t} ({t - t_vise if t_vise is not None else '?'} pas d'approche) en {det}")
        elif what == "dépose":
            print(f"  déposé au pas {t} ({t - t_saisi if t_saisi is not None else '?'} pas de portage) en {det}")
        elif what == "échec":
            print(f"  échec au pas {t} : {det}")
    he = np.array(R["held_err"] or [np.nan])
    print(f"  pistes : obstacles fantômes (blessé suivi à plus de 30 px de tout vrai blessé) {R['ghost']} sur "
          f"{R['checks']} contrôles ; piste du blessé porté : écart médian {np.nanmedian(he):.1f} px, max {np.nanmax(he):.1f}")
    print(f"  contacts (pas, main, pilote, côté, position) : {R.get('hits', [])}")
    carry = np.array(R["carry"])
    print(f"  saisies (angle du blessé / cap en degrés, distance px) : {R.get('grab')}")
    print(f"  pas en portant {int(carry.sum())} ; journal de la main (fin) : {b.hand.log[-6:] if b else None}")
    if b:
        sides = [(t, w) for t, w in b.hand.log if isinstance(w, str) and w.split()[0] in ("côté", "bascule", "devant",
                                                                                         "décoincement", "demi-tour")]
        print(f"  côté du blessé (main.side {b.hand.side}) : {b.hand.n_flip} bascules, {b.hand.n_unstick} décoincements ; {sides}")
    if b and a.log:
        print("  journal complet :", b.hand.log)
        print("  événements :", b.events)


if __name__ == "__main__":
    main()
