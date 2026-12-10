"""Banc du contrôleur sans simulateur : physique exacte, lidar bruité calculé sur les vrais murs, route du planificateur.

    python perf/slam/ctl_bench.py                      # les deux contrôleurs, deux cartes
    python perf/slam/ctl_bench.py --maps f02 --ctl mpc

Cartes : vrais murs des parties enregistrées (debug_export/slam/*.npz). Parcours : points tirés au hasard (même
graine), tout connu. Contact : un mur à moins de BODY px du centre (compté au plus tous les 30 pas, comme le jeu).
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [os.path.join(ROOT, "src"), HERE]
from route_bench import load                                                    # noqa: E402
from swarm_rescue.solutions.agent_slam import control, motion                   # noqa: E402
from swarm_rescue.solutions.agent_slam.route import RoutePlanner                # noqa: E402

BODY = 14.0
ANGLES = np.linspace(-math.pi, math.pi, 181)
R = np.arange(4.0, 301.0, 1.5)


class World:
    def __init__(self, name):
        z = np.load(os.path.join(ROOT, "debug_export", "slam", name + ".npz"))
        self.wall = z["walls"].astype(bool)                       # 1 px, ligne 0 en haut
        self.H, self.W = self.wall.shape
        self.dist = cv2.distanceTransform((~self.wall).astype(np.uint8), cv2.DIST_L2, 5)
        self.L = load(name)                                       # 3 px, [ix, iy], origine au coin bas gauche
        self.origin = np.array((-self.W / 2, -self.H / 2))

    def rc(self, xy):
        col = np.clip((xy[..., 0] + self.W / 2).astype(int), 0, self.W - 1)
        row = np.clip((self.H / 2 - xy[..., 1]).astype(int), 0, self.H - 1)
        return row, col

    def lidar(self, pos, rng):
        pts = pos + R[None, :, None] * np.stack((np.cos(ANGLES), np.sin(ANGLES)), 1)[:, None, :]
        hit = self.wall[self.rc(pts)]
        d = np.where(hit.any(1), R[np.argmax(hit, 1)], 300.0)
        return d + rng.normal(0.0, 2.5, len(d))


def tour(world, planner, n, seed):
    rng = np.random.default_rng(seed)
    free = np.argwhere(planner.clear[:planner.n6[0], :planner.n6[1]] > 30)
    pts, cur = [], None
    while len(pts) < n + 1:
        p = planner.center(*free[rng.integers(len(free))])
        if cur is None:
            pts.append(p)
            cur = p
            continue
        planner.plan(cur, False)
        found = planner.nearest_reachable(p, 6.0)
        if found is not None and 200 < np.linalg.norm(p - cur) < 900 and found[0] < 400:
            pts.append(p)
            cur = p
    return pts


def run(world, name, ctl, n_goals=14, seed=3):
    planner = RoutePlanner(world.origin, world.L.shape, 1.0)
    planner.update(world.L)
    planner.plan(world.origin + (50.0, 50.0), False)
    goals = tour(world, planner, n_goals, seed)
    rng = np.random.default_rng(11)
    pos, vel = goals[0].copy(), np.zeros(2)
    k, t, path = 1, 0, None
    contacts, last = 0, -100
    speeds, near, ms = [], [], []
    while k < len(goals) and t < 5000:
        if np.linalg.norm(pos - goals[k]) < 45.0:
            k, path = k + 1, None
            continue
        if path is None or t % 5 == 0:
            planner.plan(pos, False)
            found = planner.nearest_reachable(goals[k], 60.0)
            path = planner.path(found[1])
        r = world.lidar(pos, rng)
        t0 = time.perf_counter()
        if ctl == "ancien":                                       # suivi + filtre commités (cap 0)
            want = motion.follow(path, pos, False)
            u = (want - 0.95 * vel) / 0.55
            u = u / max(np.linalg.norm(u), 1.0)
            u = motion.safety(u, vel, r, ANGLES, None, False)
        else:
            sel = r < 299.0
            hits = pos + r[sel, None] * np.stack((np.cos(ANGLES[sel]), np.sin(ANGLES[sel])), 1)
            u = control.drive(pos, vel, path, hits, False)
        ms.append(1e3 * (time.perf_counter() - t0))
        vel = 0.95 * vel + 0.55 * u
        new = pos + vel
        d = float(world.dist[world.rc(new)])
        if d < BODY:                                              # contact : le drone est arrêté
            if t - last >= 30:
                contacts, last = contacts + 1, t
            vel = -0.3 * vel
            new = pos
        pos = new
        speeds.append(float(np.linalg.norm(vel)))
        near.append(d)
        t += 1
    done = "" if k == len(goals) else f" (NON FINI, {k - 1}/{n_goals})"
    print(f"{name:4s} {ctl:7s} : {t:5d} pas{done}, vitesse moyenne {np.mean(speeds):4.1f} (p90 "
          f"{np.percentile(speeds, 90):4.1f}), contacts {contacts:2d}, mur au plus près p1 {np.percentile(near, 1):3.0f} px, "
          f"contrôle {np.mean(ms):.1f} ms/pas (p99 {np.percentile(ms, 99):.1f})", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--maps", nargs="*", default=["m02", "f02"])
    ap.add_argument("--ctl", nargs="*", default=["ancien", "mpc"])
    a = ap.parse_args()
    for name in a.maps:
        w = World(name)
        for ctl in a.ctl:
            run(w, name, ctl)
