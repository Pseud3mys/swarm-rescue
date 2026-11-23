"""Illustration de l'estimateur de pose : erreur réelle vs incertitude annoncée (±3σ), périodes sans GPS en gris.

    # 1) enregistrer une partie (sans fenêtre) : vraie pose, pose estimée, covariance, GPS dispo, pour chaque drone
    python perf/plot_estimator.py record --zones NO_GPS_ZONE --steps 1000 --out %USERPROFILE%/swarm_debug/est_nogps.npz
    python perf/plot_estimator.py record --steps 400 --set rot_drift_deg=1e9 --out %USERPROFILE%/swarm_debug/est_avant.npz
    # 2) tracer un drone (par défaut : celui qui passe le plus de temps sans GPS), une ou plusieurs parties superposées
    python perf/plot_estimator.py plot %USERPROFILE%/swarm_debug/est_nogps.npz --png fig.png
    python perf/plot_estimator.py plot %USERPROFILE%/swarm_debug/est_avant.npz %USERPROFILE%/swarm_debug/est_apres.npz --drone 2 --t 250 360 --png f.png
"""
from __future__ import annotations

import argparse
import functools
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def record(a):
    os.environ["SWARM_DEBUG"] = "0"
    os.chdir(ROOT)
    import numpy as np
    import swarm_rescue.solutions.drone as drone_mod
    from swarm_rescue.solutions.swarm.config import Params
    from bench import find_map
    ov = {k: (v if isinstance(getattr(Params(), k), str) else type(getattr(Params(), k))(float(v)))
          for k, v in (kv.split("=", 1) for kv in a.set)}
    drone_mod.Params = functools.partial(Params, **ov)
    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.drone import SwarmDrone
    import pyglet
    pyglet.options.dpi_scaling = "real"
    the_map = find_map(a.map)(drone_type=SwarmDrone, zones_config=tuple(ZoneType[z] for z in a.zones), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    em = the_map.explored_map
    upd0 = em.update_drones
    rows = []           # t, drone, xt, yt, tht, xe, ye, the, sxx, syy, sxy, stt, gps, carrying

    def upd(drones):
        upd0(drones)
        for d in drones:
            b = getattr(d, "_brain", None)
            if b is None or d.removed or not b.ekf.initialized:
                continue
            p = b.ekf.pose()
            tp = d.true_position()
            rows.append((d._t, b.me, tp[0], tp[1], d.true_angle(), p.x, p.y, p.theta, p.cov[0, 0], p.cov[1, 1],
                         p.cov[0, 1], p.cov[2, 2], float(b.ekf.gps_ok), float(bool(d.grasped_wounded_persons()))))

    em.update_drones = upd
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    em.reset()
    gui.run()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    np.savez_compressed(a.out, rows=np.array(rows, float), label=a.label or os.path.basename(a.out))
    print("saved", a.out, len(rows), "lignes")


def plot(a):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    runs = [(np.load(f)["rows"], str(np.load(f)["label"])) for f in a.files]
    R0 = runs[0][0]
    drone = a.drone
    if drone is None:                                    # celui qui passe le plus de pas sans GPS
        ids = np.unique(R0[:, 1]).astype(int)
        drone = int(max(ids, key=lambda i: float(((R0[:, 1] == i) & (R0[:, 12] == 0)).sum())))
    fig, ax = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)
    for k, (R, lab) in enumerate(runs):
        D = R[R[:, 1] == drone]
        if a.t:
            D = D[(D[:, 0] >= a.t[0]) & (D[:, 0] <= a.t[1])]
        t = D[:, 0]
        ex, ey = D[:, 5] - D[:, 2], D[:, 6] - D[:, 3]
        err = np.hypot(ex, ey)
        s_xy = np.sqrt(np.maximum(0.5 * (D[:, 8] + D[:, 9]), 0))
        eth = np.degrees((D[:, 7] - D[:, 4] + np.pi) % (2 * np.pi) - np.pi)
        s_th = np.degrees(np.sqrt(np.maximum(D[:, 11], 0)))
        c = f"C{k}"
        ax[0].plot(t, err, c, lw=1.2, label=f"{lab} : erreur de position")
        ax[0].plot(t, 3 * s_xy, c, lw=0.8, ls="--", label=f"{lab} : 3σ annoncé")
        ax[1].plot(t, eth, c, lw=1.2, label=f"{lab} : erreur de cap")
        ax[1].fill_between(t, -3 * s_th, 3 * s_th, color=c, alpha=0.15, lw=0, label=f"{lab} : ±3σ annoncé")
        if k == 0:                                       # périodes sans GPS / en portant (première partie)
            for col, lab2, alpha in ((12, "sans GPS", 0.12), (13, "porte un blessé", 0.08)):
                on = D[:, col] == (0 if col == 12 else 1)
                if on.any():
                    for axx in ax:
                        axx.fill_between(t, 0, 1, where=on, transform=axx.get_xaxis_transform(),
                                         color="k" if col == 12 else "orange", alpha=alpha, lw=0,
                                         label=lab2 if axx is ax[0] else None)
    ax[0].set_ylabel("px")
    ax[1].set_ylabel("degrés")
    ax[1].set_xlabel("pas de simulation")
    ax[0].set_title(a.title or f"Drone {drone} : erreur réelle et incertitude de l'EKF")
    for axx in ax:
        axx.grid(alpha=0.3)
        axx.legend(fontsize=7, loc="upper left", ncol=2)
    fig.tight_layout()
    fig.savefig(a.png, dpi=130)
    print("figure", a.png, "drone", drone)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record")
    r.add_argument("--map", default="MapMedium02")
    r.add_argument("--steps", type=int, default=1000)
    r.add_argument("--seed", type=int, default=7)
    r.add_argument("--zones", nargs="*", default=[])
    r.add_argument("--set", action="append", default=[])
    r.add_argument("--label", default="")
    r.add_argument("--out", required=True)
    p = sub.add_parser("plot")
    p.add_argument("files", nargs="+")
    p.add_argument("--drone", type=int)
    p.add_argument("--t", type=int, nargs=2)
    p.add_argument("--title", default="")
    p.add_argument("--png", required=True)
    a = ap.parse_args()
    record(a) if a.cmd == "record" else plot(a)


if __name__ == "__main__":
    main()
