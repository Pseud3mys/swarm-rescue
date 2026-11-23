"""Banc de performance et de qualité, sans fenêtre (voir perf/README.md).

    python perf/bench.py                                   # MapMedium02, 300 pas, graine 7
    python perf/bench.py --map MapFinal_2025_26_02 --steps 300
    python perf/bench.py --zones NO_GPS_ZONE --set sm_trim=0 --set int_move_px=0
    python perf/bench.py --debug                           # + coût de la fenêtre de debug (rendue hors écran)
    python perf/bench.py --profile                         # + cProfile : fonctions de la solution les plus chères

Sortie : une ligne `RESULT {json}` (à comparer avant / après un changement) + un tableau lisible.
  temps (ms par pas de simulation, tous drones confondus) : drones (est / map / plan / ctl = Brain.timing),
  debug (fenêtre), sim (le reste : physique, capteurs, boucle arcade) ;
  qualité : erreur de pose moyenne / p90 (px), erreur de cap (°), murs de la carte fusionnée à > 8 px d'un vrai mur
  (%), cellules libres en plein mur, exploration (%), blessés sauvés.
"""
from __future__ import annotations

import argparse
import functools
import importlib
import json
import math
import os
import pkgutil
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))


def parse():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", default="MapMedium02", help="nom de classe d'une carte de swarm_rescue.maps")
    ap.add_argument("--steps", type=int, default=300)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--zones", nargs="*", default=[], help="NO_GPS_ZONE NO_COM_ZONE KILL_ZONE")
    ap.add_argument("--set", action="append", default=[], metavar="PARAM=VAL",
                    help="surcharge d'un champ de swarm/config.py Params (répétable)")
    ap.add_argument("--debug", action="store_true", help="mesurer aussi la fenêtre de debug (chemin update() réel)")
    ap.add_argument("--profile", action="store_true", help="cProfile, top des fonctions de la solution")
    ap.add_argument("--no-quality", action="store_true", help="ne pas calculer la qualité de carte (plus rapide)")
    return ap.parse_args()


def find_map(name):
    import swarm_rescue.maps as maps
    for m in pkgutil.iter_modules(maps.__path__):
        if m.name.startswith("map_"):
            mod = importlib.import_module(f"swarm_rescue.maps.{m.name}")
            if hasattr(mod, name):
                return getattr(mod, name)
    import test_maps                                   # cartes de test de perf/ (ex. MapMedium02NoCom)
    if hasattr(test_maps, name):
        return getattr(test_maps, name)
    raise SystemExit(f"carte inconnue : {name}")


def main():
    a = parse()
    try:
        sys.stdout.reconfigure(encoding="utf-8")           # console Windows (cp1252)
    except Exception:
        pass
    os.environ["SWARM_DEBUG"] = "0"                       # pas de fenêtre ni de trace debug_export
    if a.debug:
        os.environ["QT_QPA_PLATFORM"] = "offscreen"
        os.environ.setdefault("QT_QPA_FONTDIR", r"C:\Windows\Fonts")
    os.chdir(ROOT)
    import numpy as np
    import swarm_rescue.solutions.drone as drone_mod
    from swarm_rescue.solutions.swarm.config import Params

    ov = {}
    for kv in a.set:
        k, v = kv.split("=", 1)
        cur = getattr(Params(), k)
        ov[k] = type(cur)(float(v)) if isinstance(cur, (int, float)) and not isinstance(cur, bool) else \
            (v.lower() in ("1", "true", "yes") if isinstance(cur, bool) else v)
    drone_mod.Params = functools.partial(Params, **ov)

    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.drone import SwarmDrone
    import pyglet
    pyglet.options.dpi_scaling = "real"                    # APRÈS l'import d'arcade (sinon fenêtre 0 px, Windows)

    the_map = find_map(a.map)(drone_type=SwarmDrone, zones_config=tuple(ZoneType[z] for z in a.zones), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    em = the_map.explored_map
    upd0 = em.update_drones
    S = {"view": None, "dbg": 0.0, "err": [], "drones": None}

    def upd(drones):
        upd0(drones)
        ds = [d for d in drones if getattr(d, "_brain", None) is not None]
        S["drones"] = ds
        for d in ds:
            b = d._brain
            if d.removed or not b.ekf.initialized:
                continue
            pz = b.ekf.pose()
            S["err"].append((float(np.hypot(*(pz.pos - d.true_position()))),
                             abs(math.degrees((pz.theta - d.true_angle() + math.pi) % (2 * math.pi) - math.pi))))
        if a.debug and ds:
            from swarm_rescue.solutions.debug_view import SwarmDebugView
            t0 = time.perf_counter()
            if S["view"] is None:
                S["view"] = SwarmDebugView(1)
            S["view"].update(ds, len(S["err"]))
            S["dbg"] += time.perf_counter() - t0

    em.update_drones = upd
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    em.reset()
    prof = None
    if a.profile:
        import cProfile
        prof = cProfile.Profile()
        prof.enable()
    t0 = time.perf_counter()
    gui.run()
    wall = time.perf_counter() - t0
    if prof is not None:
        prof.disable()

    n = max(gui.elapsed_timestep if hasattr(gui, "elapsed_timestep") else a.steps, 1)
    tm = {}
    for d in S["drones"] or []:
        for k, v in d._brain.timing.items():
            if k != "n_plan":
                tm[k] = tm.get(k, 0.0) + v
    drones_ms = {k: round(1000 * v / n, 1) for k, v in tm.items()}
    tot_drones = sum(drones_ms.values())
    dbg_ms = round(1000 * S["dbg"] / n, 1)
    wall_ms = 1000 * wall / n
    out = dict(map=a.map, steps=n, seed=a.seed, zones=a.zones, overrides=ov, wall_s=round(wall, 1),
               ms_per_step=round(wall_ms, 1), drones_ms=drones_ms, drones_total_ms=round(tot_drones, 1),
               debug_ms=dbg_ms, sim_ms=round(wall_ms - tot_drones - dbg_ms, 1),
               explo=round(em.score() * 100, 1), rescued=int(getattr(gui, "rescued_number", 0)))
    E = np.array(S["err"]) if S["err"] else np.zeros((1, 2))
    out.update(pos_err=round(float(E[:, 0].mean()), 2), pos_err_p90=round(float(np.percentile(E[:, 0], 90)), 2),
               cap_err=round(float(E[:, 1].mean()), 2))
    if not a.no_quality and S["drones"]:
        out.update(map_quality(em, S["drones"]))
    print("RESULT " + json.dumps(out))
    print(f"\n{a.map} {n} pas, {len(S['drones'] or [])} drones : {wall_ms:.0f} ms/pas")
    print(f"  drones {tot_drones:.0f} ms ({drones_ms}) | debug {dbg_ms:.0f} ms | sim {out['sim_ms']:.0f} ms")
    print(f"  pose {out['pos_err']} px (p90 {out['pos_err_p90']}), cap {out['cap_err']}° | "
          f"explo {out['explo']}% | sauvés {out['rescued']}"
          + (f" | murs faux {out['wall_bad_pct']}% | libres dans un mur {out['free_in_wall']}" if "wall_bad_pct" in out
             else ""))
    if prof is not None:
        top_solution(prof)


def map_quality(em, drones):
    """Carte fusionnée de chaque drone vs vérité (image des murs du simulateur, y vers le haut)."""
    import cv2
    import numpy as np
    truth = em._map_playground
    truth = truth[..., 0] if truth.ndim == 3 else truth
    wall = truth < 128
    H, W = wall.shape
    d_wall = cv2.distanceTransform((~wall).astype(np.uint8), cv2.DIST_L2, 5)
    depth = cv2.distanceTransform(wall.astype(np.uint8), cv2.DIST_L2, 5)
    bad, frees = [], []
    for d in drones:
        m = d._brain.world.map
        v = m.view().astype(np.int32)
        for sel, acc in ((v >= 5, bad), (v <= -3, frees)):
            c = np.argwhere(sel)
            xy = m.cell_to_world(c[:, 0], c[:, 1])
            col = np.clip((xy[:, 0] + W / 2).astype(int), 0, W - 1)
            row = np.clip((H / 2 - xy[:, 1]).astype(int), 0, H - 1)
            acc.append(float((d_wall[row, col] > 8).mean()) if acc is bad and len(c) else
                       int((wall[row, col] & (depth[row, col] > 4)).sum()))
    return dict(wall_bad_pct=round(100 * float(np.mean(bad)), 2), free_in_wall=round(float(np.mean(frees)), 1))


def top_solution(prof, n=25):
    import pstats
    st = pstats.Stats(prof).stats
    rows = [(v[3], v[2], v[1], k) for k, v in st.items() if "solutions" in k[0]]
    print("\ncProfile (code de la solution) : cumul s | propre s | appels | fonction")
    for ct, tt, nc, k in sorted(rows, reverse=True)[:n]:
        print(f"  {ct:7.2f} {tt:7.2f} {nc:8d}  {os.path.basename(k[0])}:{k[1]} {k[2]}")
    rows.sort(key=lambda r: -r[1])
    print("\n... triées par temps propre :")
    for ct, tt, nc, k in rows[:n]:
        print(f"  {ct:7.2f} {tt:7.2f} {nc:8d}  {os.path.basename(k[0])}:{k[1]} {k[2]}")


if __name__ == "__main__":
    main()
