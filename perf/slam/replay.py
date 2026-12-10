"""Banc de rejeu de agent_slam : rejoue une partie enregistrée (perf/slam/record.py) avec plusieurs estimateurs.

    python perf/slam/replay.py debug_export/slam/i01.npz
    python perf/slam/replay.py debug_export/slam/*.npz --nogps          # GPS et boussole coupés après 20 pas
    python perf/slam/replay.py debug_export/slam/m02k.npz --only new --steps 800

Estimateurs :
  old_live : pose de l'ancien agent pendant la partie (avec son recalage sur sa carte) ; absent avec --nogps ;
  old_ekf  : filtre de l'ancien agent seul (odomètre, commande, GPS, boussole), sans lidar ;
  new1     : agent_slam étape 1 (prévision + recalage scan -> sous-carte, GPS dans le filtre, pas de graphe) ;
  new      : agent_slam étape 2 (repère local + graphe de poses, GPS / boussole avec biais, fermetures de boucle) ;
             « en ligne » = pose au moment même ; « final » = trajectoire lissée par le graphe final (carte finale).

Mesures :
  pose : erreur de position p50 / p95 / max (px), avec GPS, sans GPS, en portant ; cap p50 / p95 (°) ;
  carte : reconstruite en 3 px avec la trajectoire FINALE de chaque estimateur (même insertion pour tous), comparée
          aux vrais murs : part des cases murs à <= 3 px d'un vrai mur (justes) et à > 6 px (fausses), distance
          des cases murs au vrai mur (moyenne, p95 ; 0 = parfait), part des vrais murs vus qui sont dans la carte ;
  temps : ms par pas de l'estimateur (moyenne, p99, max).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src")]

from swarm_rescue.solutions.agent_slam.config import Params            # noqa: E402
from swarm_rescue.solutions.agent_slam.gridmap import Grid, mask_bodies  # noqa: E402
from swarm_rescue.solutions.agent_slam.slam import Frame, Slam         # noqa: E402


def load(path, nogps: bool, steps: int):
    z = np.load(path, allow_pickle=False)
    D = {k: z[k] for k in z.files}
    n = len(D["t"]) if not steps else min(steps, len(D["t"]))
    for k in ("t", "true", "gps", "compass", "odom", "lidar", "sem", "cmd", "carry", "health", "old", "kick", "comm"):
        if k in D:
            D[k] = D[k][:n]
    D["gps_on"] = np.isfinite(D["gps"][:, 0])
    if nogps:
        D["gps"] = D["gps"].copy()
        D["compass"] = D["compass"].copy()
        D["gps"][20:] = np.nan
        D["compass"][20:] = np.nan
        D["gps_on"] = np.isfinite(D["gps"][:, 0])
    return D


def load_multi(path, steps: int = 0):
    """Partie à plusieurs drones (record.py --drones N) : liste de D, un par drone, comme `load`."""
    z = np.load(path, allow_pickle=False)
    out = []
    for i in z["ids"].tolist():
        D = {k: z[k] for k in ("angles", "walls", "size", "map", "zones", "seed")}
        pre = f"d{i}_"
        for k in z.files:
            if k.startswith(pre):
                D[k[len(pre):]] = z[k]
        n = len(D["t"]) if not steps else min(steps, len(D["t"]))
        for k in list(D):
            if k not in ("angles", "walls", "size", "map", "zones", "seed"):
                D[k] = D[k][:n]
        D["gps_on"] = np.isfinite(D["gps"][:, 0])
        D["id"] = i
        out.append(D)
    return out


def frames(D):
    n = len(D["t"])
    for i in range(n):
        g = D["gps"][i]
        c = D["compass"][i]
        o = D["odom"][i]
        L = D["lidar"][i]
        last = D["cmd"][i - 1][:3] if i > 0 else (0.0, 0.0, 0.0)
        yield Frame(t=int(D["t"][i]), odom=None if not np.all(np.isfinite(o)) else o.astype(float),
                    gps=None if not np.all(np.isfinite(g)) else g.astype(float),
                    compass=None if not np.isfinite(c) else float(c),
                    lidar=None if not np.isfinite(L).any() else L.astype(float), angles=D["angles"],
                    sem=D["sem"][i], carrying=bool(D["carry"][i]), last_cmd=tuple(float(v) for v in last))


def run_old_ekf(D):
    from swarm_rescue.solutions.swarm.config import Params as OP
    from swarm_rescue.solutions.swarm.estimator import PoseEKF
    p = OP()
    ekf = PoseEKF(p)
    out, tm = [], []
    for f in frames(D):
        t0 = time.perf_counter()
        fwd, lat, rot = f.last_cmd
        contact = f.lidar is not None and float(np.nanmin(f.lidar)) < p.contact_range
        ekf.predict(f.odom, f.gps is not None, f.compass is not None, (fwd, lat), rot,
                    accel=p.accel_per_cmd_carry if f.carrying else p.accel_per_cmd, carrying=f.carrying, contact=contact)
        ekf.update_gps(f.gps, f.compass)
        ekf.update_compass(f.compass)
        tm.append(1e3 * (time.perf_counter() - t0))
        if ekf.initialized:
            q = ekf.pose()
            out.append((q.x, q.y, q.theta))
        else:
            out.append((np.nan,) * 3)
    return np.array(out), np.array(tm), {}


def run_new(D, params=None):
    W, H = (int(v) for v in D["size"])
    s = Slam((W, H), params)
    out = []
    for f in frames(D):
        q = s.step(f)
        out.append((np.nan,) * 3 if q is None else (q.x, q.y, q.theta))
    n = max(len(out), 1)
    tsec = {k: round(v / n, 2) for k, v in s.tsec.items()}
    return np.array(out), np.array(s.timing), dict(s.stats, submaps=len(s.submaps.all), ms=tsec, slam=s)


def final_trajectory(est, extra):
    """Trajectoire finale (étape 2 : celle du graphe optimisé si présente)."""
    s = extra.get("slam")
    if s is not None and hasattr(s, "final_trajectory"):
        return s.final_trajectory(len(est))
    return est


def pose_metrics(D, est):
    T = D["true"]
    ok = np.isfinite(est[:, 0])
    e = np.hypot(est[:, 0] - T[:, 0], est[:, 1] - T[:, 1])
    eth = np.degrees(np.abs((est[:, 2] - T[:, 2] + np.pi) % (2 * np.pi) - np.pi))
    out = {}
    for name, sel in (("tout", ok), ("gps", ok & D["gps_on"]), ("sans_gps", ok & ~D["gps_on"]),
                      ("portant", ok & D["carry"].astype(bool))):
        if sel.sum() < 5:
            continue
        out[name] = (float(np.median(e[sel])), float(np.percentile(e[sel], 95)), float(e[sel].max()), int(sel.sum()))
    out["cap"] = (float(np.median(eth[ok])), float(np.percentile(eth[ok], 95)))
    # erreur relative (RPE) : erreur sur le déplacement de t à t + 100 pas, vu depuis la pose de t (dérive, sans le
    # décalage d'ensemble) ; c'est elle qui compte pour la cohérence entre la pose et la carte récente
    k = 100
    i = np.nonzero(ok[:-k] & ok[k:])[0]
    if len(i) > 10:
        def rel(P):
            c, s_ = np.cos(P[i, 2]), np.sin(P[i, 2])
            dx, dy = P[i + k, 0] - P[i, 0], P[i + k, 1] - P[i, 1]
            return np.stack((c * dx + s_ * dy, -s_ * dx + c * dy), 1)
        r = np.hypot(*(rel(est) - rel(T)).T)
        out["rpe100"] = (float(np.median(r)), float(np.percentile(r, 95)))
    return out


_TRUTH = {}


def truth_fields(D):
    key = (str(D["map"]), tuple(D["size"]))
    if key not in _TRUTH:
        walls = D["walls"]
        Hh, Ww = walls.shape
        dist = cv2.distanceTransform((~walls).astype(np.uint8), cv2.DIST_L2, 5)   # px jusqu'au mur vrai le plus proche
        _TRUTH[key] = (walls, dist, Ww, Hh)
    return _TRUTH[key]


def map_metrics(D, traj, params: Params):
    W, H = (int(v) for v in D["size"])
    m = 30.0
    g = Grid((-W / 2 - m, -H / 2 - m), (int(math.ceil((W + 2 * m) / params.res)), int(math.ceil((H + 2 * m) / params.res))),
             params)
    last = None
    for i in range(len(traj)):
        x, y, th = traj[i]
        L = D["lidar"][i]
        if not np.isfinite(x) or not np.isfinite(L).any():
            continue
        if last is not None and math.hypot(x - last[0], y - last[1]) < params.insert_move_px \
                and abs(th - last[2]) < math.radians(params.insert_turn_deg) and i - last[3] < params.insert_max_period:
            continue
        last = (x, y, th, i)
        g.insert(x, y, th, L, D["angles"], mask_bodies(L, D["angles"], D["sem"][i], params))
    return grid_metrics(D, g, params), g


def grid_metrics(D, g, params: Params) -> dict:
    """Murs d'une grille comparés aux vrais murs (voir l'en-tête)."""
    walls, dist, Ww, Hh = truth_fields(D)
    occ = g.L > params.lo_occ
    ix, iy = np.nonzero(occ)
    c = g.cell_center(ix, iy)
    xs = np.clip(np.round(c[:, 0] + Ww / 2 - 0.5).astype(int), 0, Ww - 1)
    ys = np.clip(np.round(Hh / 2 - c[:, 1] - 0.5).astype(int), 0, Hh - 1)
    d = dist[ys, xs]
    # vrais murs vus : pixels de mur à moins de 4 px d'une case libre connue (le drone les a eus en face)
    free = (g.L < -1.0).astype(np.uint8)
    free_img = np.zeros((Hh, Ww), np.uint8)
    fx, fy = np.nonzero(free)
    fc = g.cell_center(fx, fy)
    fxs = np.clip(np.round(fc[:, 0] + Ww / 2 - 0.5).astype(int), 0, Ww - 1)
    fys = np.clip(np.round(Hh / 2 - fc[:, 1] - 0.5).astype(int), 0, Hh - 1)
    free_img[fys, fxs] = 1
    free_img = cv2.dilate(free_img, np.ones((9, 9), np.uint8))
    seen_wall = walls & (free_img > 0)
    occ_img = np.zeros((Hh, Ww), np.uint8)
    occ_img[ys, xs] = 1
    occ_img = cv2.dilate(occ_img, np.ones((5, 5), np.uint8))
    n_seen = int(seen_wall.sum())
    found = float((seen_wall & (occ_img > 0)).sum()) / max(n_seen, 1)
    ecart = float(np.mean(d)) if len(d) else 0.0           # px : distance moyenne des cases murs au vrai mur
    ecart95 = float(np.percentile(d, 95)) if len(d) else 0.0
    return {"justes": float((d <= 3.0).mean()) if len(d) else 0.0, "fausses": float((d > 6.0).mean()) if len(d) else 0.0,
            "ecart": ecart, "ecart95": ecart95, "trouves": found, "cases": int(len(d)),
            "connu": int((np.abs(g.L) > 0.5).sum())}


def fmt_pose(pm):
    s = []
    for k in ("tout", "gps", "sans_gps", "portant"):
        if k in pm:
            a, b, c, n = pm[k]
            s.append(f"{k} {a:5.1f}/{b:5.1f}/{c:5.1f}")
    s.append(f"cap {pm['cap'][0]:.2f}/{pm['cap'][1]:.2f}°")
    if "rpe100" in pm:
        s.append(f"dérive/100 pas {pm['rpe100'][0]:.1f}/{pm['rpe100'][1]:.1f}")
    return " | ".join(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--nogps", action="store_true")
    ap.add_argument("--steps", type=int, default=0)
    ap.add_argument("--only", nargs="*", default=None)
    ap.add_argument("--no-map", action="store_true")
    ap.add_argument("--json", default=None, help="ajoute les résultats à ce fichier (une ligne JSON par partie)")
    ap.add_argument("--png", default=None, help="dossier : cartes reconstruites (nouveau) en image")
    a = ap.parse_args()
    params = Params()
    for path in a.files:
        D = load(path, a.nogps, a.steps)
        name = os.path.basename(path)
        print(f"\n=== {name} ({D['map']} {D['zones']}) {len(D['t'])} pas ; sans GPS {100 * (~D['gps_on']).mean():.0f} % ; "
              f"portant {100 * D['carry'].mean():.0f} % ; chocs provoqués {int(D['kick'].sum())} ; "
              f"santé {D['health'][0]:.0f}->{D['health'][-1]:.0f}" + (" ; GPS coupé au rejeu" if a.nogps else ""))
        runs = {}
        if not a.nogps:
            runs["old_live"] = (D["old"], None, {})
        runs["old_ekf"] = run_old_ekf(D)
        from dataclasses import replace
        if not a.only or "new1" in a.only:
            runs["new1"] = run_new(D, replace(params, use_graph=False))
        runs["new"] = run_new(D, params)
        rows = {}
        for k, (est, tm, extra) in runs.items():
            if a.only and k not in a.only:
                continue
            traj = final_trajectory(est, extra)
            pm = pose_metrics(D, traj)
            if k == "new" and extra.get("slam") is not None and extra["slam"].p.use_graph:
                print(f"{'new':9s} en ligne : {fmt_pose(pose_metrics(D, est))}")
                k_lab = "new final"
            else:
                k_lab = k
            line = f"{k_lab:9s} pose p50/p95/max : {fmt_pose(pm)}"
            if tm is not None:
                line += f" | {np.mean(tm):.2f} ms/pas (p99 {np.percentile(tm, 99):.1f}, max {tm.max():.0f})"
            print(line)
            row = {"pose": pm, "ms": float(np.mean(tm)) if tm is not None else None}
            if not a.no_map:
                mm, g = map_metrics(D, traj, params)
                row["carte"] = mm
                print(f"{'':9s} carte : justes {100 * mm['justes']:.0f} % | fausses {100 * mm['fausses']:.1f} % | "
                      f"écart au vrai mur moyen {mm['ecart']:.1f} px, p95 {mm['ecart95']:.1f} px | vrais murs trouvés {100 * mm['trouves']:.0f} %")
                if a.png and k == "new":
                    os.makedirs(a.png, exist_ok=True)
                    img = (np.clip(-g.L.T[::-1] * 20 + 128, 0, 255)).astype(np.uint8)
                    cv2.imwrite(os.path.join(a.png, name.replace(".npz", ("_nogps" if a.nogps else "") + ".png")), img)
            st = {kk: v for kk, v in extra.items() if kk != "slam"}
            if st:
                print(f"{'':9s} {st}")
            rows[k] = row
        if a.json:
            with open(a.json, "a", encoding="utf-8") as fh:
                fh.write(json.dumps({"file": name, "nogps": a.nogps, "res": rows}) + "\n")


if __name__ == "__main__":
    main()
