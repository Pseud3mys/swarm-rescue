"""Enregistre une partie (l'ancien agent pilote) pour le banc de rejeu de agent_slam.

    python perf/slam/record.py --map MapFinal_2025_26_02 --steps 2000 --out debug_export/slam/f02.npz
    python perf/slam/record.py --map MapMedium02 --zones NO_GPS_ZONE --kick 150 --out debug_export/slam/m02_kick.npz

Par défaut un drone seul : les 9 autres sont retirés de la carte au départ. --drones N en garde N (banc de la com,
étape 4c) : chaque drone a ses données sous le préfixe `d<k>_`, plus `heard` (masque des drones dont il a reçu un
message à ce pas) ; `load_multi` (replay.py) les relit. --freeze K : le drone K ne bouge pas (banc « prison » :
il ne voit le monde que par la com). À chaque pas, on garde ce que le drone reçoit (lidar, odomètre,
GPS, boussole, sémantique), la commande qu'il envoie, la vraie pose, la santé, le portage et la pose estimée par
l'ancien agent (référence « en vrai »). Le GPS et la boussole valent NaN quand ils sont coupés.

--kick N : tous les N pas, un choc provoqué (vitesse ajoutée de --kick-v px/pas et cap tourné de ±--kick-deg), noté
dans `kick`. Sert à tester la reprise après un choc imprévu.

La vraie carte des murs (image 1 px du simulateur) est enregistrée avec, pour les mesures de carte.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf")]

N_SEM = 35


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapFinal_2025_26_02")
    ap.add_argument("--steps", type=int, default=2000)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--zones", nargs="*", default=[])
    ap.add_argument("--kick", type=int, default=0)
    ap.add_argument("--kick-v", type=float, default=5.0)
    ap.add_argument("--kick-deg", type=float, default=15.0)
    ap.add_argument("--drones", type=int, default=1)
    ap.add_argument("--freeze", type=int, nargs="*", default=[], help="drones immobiles (prison) : capteurs gardés")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()

    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"      # outil de mesure : lit la vraie pose dans control()
    os.chdir(ROOT)
    import numpy as np
    from bench import find_map
    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.drone import SwarmDrone, _kind
    import pyglet
    pyglet.options.dpi_scaling = "real"                   # APRÈS l'import d'arcade (sinon fenêtre 0 px, Windows)

    rng = np.random.default_rng(a.seed + 1000)
    keys = ("t", "true", "gps", "compass", "odom", "lidar", "sem", "cmd", "carry", "health", "comm", "old", "old_cov",
            "kick", "heard")
    KK = {}                                                # identifiant du drone -> ses listes
    angles_box = {}
    kind_code = {"wounded": 1, "rescue": 2, "drone": 3}

    class Rec(SwarmDrone):
        def control(self):
            K = KK.setdefault(int(self.identifier), {k: [] for k in keys})
            t = self._t
            m = 0
            for snd, msg in self.communicator.received_messages:
                if msg is not None:
                    m |= 1 << int(snd.agent.identifier)
            K["heard"].append(m)
            K["t"].append(t)
            K["true"].append((*self.true_position(), self.true_angle()))
            g = self.measured_gps_position()
            K["gps"].append((np.nan, np.nan) if g is None else tuple(g))
            c = self.measured_compass_angle()
            K["compass"].append(np.nan if c is None else float(c))
            K["odom"].append((np.nan,) * 3 if self.odometer_is_disabled() else tuple(self.odometer_values()))
            K["lidar"].append(np.full(181, np.nan) if self.lidar_is_disabled()
                              else np.array(self.lidar_values(), np.float32))
            if "a" not in angles_box:
                angles_box["a"] = np.array(self.lidar_rays_angles(), float)
            sem = np.zeros((N_SEM, 4), np.float32)
            for i, d in enumerate((self.semantic_values() or [])[:N_SEM]):
                k = kind_code.get(_kind(d.entity_type), 0)
                sem[i] = (k, d.distance, d.angle, float(bool(d.grasped)))
            K["sem"].append(sem)
            K["carry"].append(len(self.grasped_wounded_persons()) > 0)
            K["health"].append(float(self.drone_health))
            K["comm"].append(not self.communicator_is_disabled())
            cmd = super().control()
            if int(self.identifier) in a.freeze:                   # prison : il ne bouge pas, il voit par la com
                cmd = {"forward": 0.0, "lateral": 0.0, "rotation": 0.0, "grasper": 0}
            K["cmd"].append((cmd["forward"], cmd["lateral"], cmd["rotation"], cmd["grasper"]))
            b = self._brain
            if b is not None and b.ekf.initialized:
                p = b.ekf.pose()
                K["old"].append((p.x, p.y, p.theta))
                K["old_cov"].append(p.cov.astype(np.float32))
            else:
                K["old"].append((np.nan,) * 3)
                K["old_cov"].append(np.full((3, 3), np.nan, np.float32))
            kicked = 0
            if a.kick and t > 0 and t % a.kick == 0:              # choc provoqué : effet sur le pas suivant
                body = self.base._pm_body
                ang = rng.uniform(0, 2 * math.pi)
                body.velocity = (body.velocity[0] + a.kick_v * math.cos(ang),      # px/pas (cf. true_velocity)
                                 body.velocity[1] + a.kick_v * math.sin(ang))
                body.angle = body.angle + math.radians(a.kick_deg) * (1 if rng.random() < 0.5 else -1)
                kicked = 1
            K["kick"].append(kicked)
            return cmd

    the_map = find_map(a.map)(drone_type=Rec, zones_config=tuple(ZoneType[z] for z in a.zones), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    pg = the_map.playground
    for d in list(the_map.drones)[a.drones:]:
        pg.remove(d, definitive=True)
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    t0 = time.time()
    gui.run()
    dt = time.time() - t0
    img = the_map.explored_map._map_playground
    img = img[..., 0] if img.ndim == 3 else img
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    ids = sorted(KK)
    if a.drones == 1:
        out = {k: np.array(v) for k, v in KK[ids[0]].items()}
        extra = out
    else:
        extra = {f"d{i}_{k}": np.array(v) for i in ids for k, v in KK[i].items()}
        extra["ids"] = np.array(ids)
        out = {k: np.array(v) for k, v in KK[ids[0]].items()}          # résumé affiché : premier drone
    np.savez_compressed(a.out, angles=angles_box.get("a"), walls=(img < 128), size=np.array(the_map._size_area),
                        map=a.map, zones=" ".join(a.zones), seed=a.seed, **extra)
    T = out["true"]
    O = out["old"]
    ok = np.isfinite(O[:, 0])
    err = np.hypot(O[ok, 0] - T[ok, 0], O[ok, 1] - T[ok, 1])
    print(f"{a.out} : {len(T)} pas en {dt:.0f} s ; sans GPS {np.isnan(out['gps'][:, 0]).mean() * 100:.0f} % ; "
          f"portant {out['carry'].mean() * 100:.0f} % ; chocs provoqués {int(out['kick'].sum())} ; "
          f"santé {out['health'][0]:.0f} -> {out['health'][-1]:.0f} ; ancien agent erreur p50 {np.median(err):.1f} "
          f"p95 {np.percentile(err, 95):.1f} px")
    if a.drones > 1:
        for i in ids:
            h = np.array(KK[i]["heard"])
            print(f"   drone {i} : {len(h)} pas, entend en moyenne {np.mean([bin(int(x)).count('1') for x in h]):.1f} "
                  f"drones, radio coupée {100 * (1 - np.mean(KK[i]['comm'])):.0f} %, santé {KK[i]['health'][-1]:.0f}")


if __name__ == "__main__":
    main()
