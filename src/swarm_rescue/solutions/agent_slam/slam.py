"""Localisation et carte, un pas à la fois (README § 5).

Deux repères (principe de Cartographer) :
  - LOCAL : le filtre de prévision (predict.py) et les sous-cartes y vivent. Chaque scan est recalé sur la sous-carte de
    référence (scanmatch.py) et la mesure va au filtre. Le repère local est continu et dérive lentement ; le GPS et la
    boussole n'y entrent pas (sauf pour l'initialiser).
  - GLOBAL : le graphe de poses (posegraph.py) relie des nœuds (tous les `node_period` pas) par le mouvement mesuré en
    local, les ancre au GPS et à la boussole (biais AR(1) modélisés) et ajoute les fermetures de boucle (recalage sur
    une ancienne sous-carte). Pose globale = correction du graphe ∘ pose locale.

`use_graph = False` : étape 1 (GPS et boussole dans le filtre, pas de graphe), gardée pour comparer.

Entrée de `step` : un `Frame` (ce que le drone reçoit au pas t, plus la commande envoyée au pas t-1, que l'odomètre de
ce pas mesure).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from .config import Params
from .gridmap import Grid, mask_bodies
from .posegraph import PoseGraph, compose, inverse, relative, wrap
from .predict import PoseEKF, PX, PY, TH, VX, VY
from .scanmatch import match, scan_points, search
from .schema import Pose
from .submap import SubmapSet


@dataclass
class Frame:
    t: int
    odom: Optional[np.ndarray]          # (dist, alpha, dtheta) ou None
    gps: Optional[np.ndarray]           # (x, y) ou None (zone sans GPS)
    compass: Optional[float]
    lidar: Optional[np.ndarray]         # 181 distances
    angles: np.ndarray                  # 181 angles (repère du drone)
    sem: Optional[np.ndarray]           # (n, 4) : type, distance, angle, porté
    carrying: bool
    last_cmd: tuple                     # (avant, latéral, rotation) envoyée au pas précédent


class Slam:
    def __init__(self, size_area, params: Optional[Params] = None):
        self.p = p = params or Params()
        self.size = size_area
        self.ekf = PoseEKF(p)
        self.submaps = SubmapSet(p)
        self.graph = PoseGraph(p)
        self.T_gl = np.zeros(3)             # global <- local
        self.traj_local: list = []          # (t, x, y, th) local, chaque pas
        self.traj: list = []                # (t, x, y, th) global, en ligne (ce que l'agent utilise)
        self._last_ins = None
        self._bad = 0
        self._shock_prev = 0
        self._fails = 0                     # pas sans recalage depuis le dernier nœud
        self._gps_n = self._cmp_n = 0       # pas avec GPS / boussole depuis le dernier nœud qui en avait
        self._last_node_t = -10 ** 9
        self._last_opt_t = 0
        self._last_full_t = 0
        self._last_loop_t = 0
        self._pts = None
        self.stats = {"match": 0, "search": 0, "fail": 0, "rej": 0, "forced": 0, "loop_try": 0, "loop_ok": 0,
                      "loop_amb": 0, "opt": 0}
        self.timing: list = []
        self.tsec: dict = {}                # ms cumulées par poste (prévision, recalage, insertion, graphe, boucle)
        W, H = size_area
        m = 30.0
        self.grid = Grid((-W / 2 - m, -H / 2 - m), (int(math.ceil((W + 2 * m) / p.res)),
                                                    int(math.ceil((H + 2 * m) / p.res))), p)

    # ------------------------------------------------------------------ un pas
    def _lap(self, name, t):
        now = time.perf_counter()
        self.tsec[name] = self.tsec.get(name, 0.0) + 1e3 * (now - t)
        return now

    def step(self, f: Frame):
        t0 = time.perf_counter()
        tl = t0
        p, ekf = self.p, self.ekf
        fwd, lat, rot = f.last_cmd
        ekf.predict(f.odom, f.gps is not None, f.compass is not None, (fwd, lat), rot,
                    accel=p.accel_per_cmd_carry if f.carrying else p.accel_per_cmd, carrying=f.carrying,
                    contact=self._contact(f))
        if not p.use_graph or not ekf.initialized:
            ekf.update_gps(f.gps, f.compass)
            ekf.update_compass(f.compass)
            if not ekf.initialized and f.t >= 2:              # pas de GPS au départ : repère local arbitraire
                ekf.update_gps(np.zeros(2), 0.0 if f.compass is None else f.compass)
        if f.gps is not None:
            self._gps_n += 1
        if f.compass is not None:
            self._cmp_n += 1
        if not ekf.initialized:
            self.timing.append(1e3 * (time.perf_counter() - t0))
            return None
        shocks = ekf.stats["odo_shock"] + ekf.stats["rot_shock"] + ekf.stats["rot_drift"]
        shock = shocks > self._shock_prev
        self._shock_prev = shocks

        mask = mask_bodies(f.lidar, f.angles, f.sem, p) if f.lidar is not None else None
        pts = scan_points(f.lidar, f.angles, mask, p) if f.lidar is not None else None
        self._pts = pts
        tl = self._lap("prévision", tl)
        pose0 = ekf.pose()
        skip = (p.sm_skip_period > 1 and f.t % p.sm_skip_period != 0 and not f.carrying and not shock
                and self._bad == 0 and pose0.cov[2, 2] < p.sm_skip_sig_th ** 2)
        matched = self._frontend(pts, shock) if not skip else True
        tl = self._lap("recalage", tl)
        if not matched:
            self._fails += 1

        pose = ekf.pose()
        loc = np.array((pose.x, pose.y, pose.theta))
        self.traj_local.append((f.t, *loc))
        new_submap = False
        if f.lidar is not None and self._should_insert(f.t, pose):
            self._last_ins = (f.t, pose.x, pose.y, pose.theta)
            n0 = len(self.submaps.all)
            self.submaps.insert(f.t, pose.x, pose.y, pose.theta, f.lidar, f.angles, mask,
                                (pose.sigma, math.sqrt(max(pose.cov[2, 2], 0.0))))
            new_submap = len(self.submaps.all) > n0
        tl = self._lap("insertion", tl)
        if p.use_graph:
            if new_submap or f.t - self._last_node_t >= p.node_period:
                k = self._add_node(f, loc)
                if new_submap:
                    self.submaps.all[-1].node = k
                if f.t - self._last_loop_t >= p.loop_period and pts is not None:
                    self._last_loop_t = f.t
                    ok = self._try_loop(k, pts)
                    tl = self._lap("boucle", tl)
                    if ok:
                        # la fermeture contredit-elle nettement le graphe ? alors la vieille carte doit bouger : complet
                        full = self.graph.loop_residual(self.graph.edges[-1]) > p.loop_full_m2
                        self._optimize(f.t, iters=4, full=full)
                if f.t - self._last_opt_t >= p.opt_period:
                    self._optimize(f.t, full=f.t - self._last_full_t >= p.opt_full_period)
            tl = self._lap("graphe", tl)
            g = compose(self.T_gl, loc)
        else:
            g = loc
        self.traj.append((f.t, *g))
        if p.global_insert and f.lidar is not None and self._last_ins is not None and self._last_ins[0] == f.t:
            self.grid.insert(g[0], g[1], g[2], f.lidar, f.angles, mask)
        self.timing.append(1e3 * (time.perf_counter() - t0))
        return Pose(float(g[0]), float(g[1]), float(g[2]), float(pose.vx), float(pose.vy), pose.cov, f.gps is not None)

    # ------------------------------------------------------------------ recalage local
    def _frontend(self, pts, shock) -> bool:
        p, ekf = self.p, self.ekf
        ref = self.submaps.reference()
        if pts is None or ref is None:
            return False
        levels = ref.field.get(ref.grid)
        pose = ekf.pose()
        prior = (pose.x, pose.y, pose.theta)
        wide = shock or self._bad >= p.csm_bad_streak
        sig = (max(3 * pose.sigma, 6.0), max(3 * math.sqrt(max(pose.cov[2, 2], 0.0)), math.radians(3.0)))
        coarse = self._bad > 0 or pose.sigma > p.sm_coarse_sig or pose.cov[2, 2] > p.sm_coarse_sig_th ** 2
        res = (search(levels, ref.grid.origin, p.res, pts, prior, p) if wide
               else match(levels, ref.grid.origin, p.res, pts, prior, p, prior_sig=sig, coarse_first=coarse))
        self.stats["search" if wide else "match"] += 1
        if res is None:
            self._bad += 1
            self.stats["fail"] += 1
            return False
        z, R, score = res
        if not p.use_graph:
            # étape 1 : le repère de la sous-carte a l'erreur de pose de sa création
            R = R + np.diag((ref.sig[0] ** 2, ref.sig[0] ** 2, ref.sig[1] ** 2))
        ok = ekf.update_pose(z, R)
        if not ok and wide:                                 # après un choc : la recherche l'emporte
            ekf.P[:3, :3] += np.diag((100.0, 100.0, math.radians(10) ** 2))
            ok = ekf.update_pose(z, R)
            self.stats["forced"] += 1
        if ok:
            self._bad = 0
        else:
            self._bad += 1
            self.stats["rej"] += 1
        return ok

    # ------------------------------------------------------------------ graphe
    def _add_node(self, f: Frame, loc) -> int:
        p, G = self.p, self.graph
        k = G.add_node(f.t, loc, compose(self.T_gl, loc), gps=None if f.gps is None else np.asarray(f.gps, float),
                       compass=f.compass, gps_n=self._gps_n, cmp_n=self._cmp_n)
        if f.gps is not None:
            self._gps_n = 0
        if f.compass is not None:
            self._cmp_n = 0
        if k > 0:
            prev = G.nodes[k - 1]
            z = relative(prev.local, loc)
            n = max(f.t - prev.t, 1)
            sxy = p.seq_sig_xy + p.seq_sig_xy_dist * math.hypot(z[0], z[1]) + p.seq_sig_xy_fail * self._fails
            sth = math.sqrt(p.seq_sig_th ** 2 + self._fails * p.seq_sig_th_fail ** 2)
            G.add_edge(k - 1, k, z, np.diag((1 / sxy ** 2, 1 / sxy ** 2, 1 / sth ** 2)))
        self._fails = 0
        self._last_node_t = f.t
        return k

    def _try_loop(self, k: int, pts) -> bool:
        """Recalage du scan du nœud k sur la plus proche des anciennes sous-cartes (repère global)."""
        p, G = self.p, self.graph
        X = G.nodes[k].x
        cands = []
        old = self.submaps.all[:max(len(self.submaps.all) - p.loop_skip, 0)]
        for s in old:
            a = getattr(s, "node", None)
            if a is None or not s.finished:
                continue
            Xa = G.nodes[a].x
            d = math.hypot(Xa[0] - X[0], Xa[1] - X[1])
            if d < p.loop_radius:
                cands.append((d, s, a))
        if not cands:
            return False
        d, s, a = min(cands, key=lambda c: c[0])
        self.stats["loop_try"] += 1
        La, Xa = G.nodes[a].local, G.nodes[a].x
        prior = compose(La, relative(Xa, X))                  # pose du nœud dans le repère de la sous-carte
        levels = s.field.get(s.grid)
        res = search(levels, s.grid.origin, p.res, pts, prior, p, win_xy=p.loop_xy, win_th=p.loop_th)
        if res is None:
            return False
        z, R, score = res
        if score < p.loop_min_score:
            return False
        if math.sqrt(max(np.linalg.eigvalsh(R[:2, :2]))) > p.loop_max_sig:
            self.stats["loop_amb"] += 1
            return False
        rel = relative(La, z)
        J = _rel_jac(La)
        Rr = J @ R @ J.T + np.diag((0.5 ** 2, 0.5 ** 2, math.radians(0.2) ** 2))
        G.add_edge(a, k, rel, np.linalg.inv(Rr), robust=True, kind="loop")
        self.stats["loop_ok"] += 1
        return True

    def _optimize(self, t: int, iters: int = 2, full: bool = False) -> None:
        G = self.graph
        if len(G.nodes) < 2:
            return
        G.optimize(iters, window=0 if full else self.p.opt_window)
        if full:
            self._last_full_t = t
            self.stats["opt_full"] = self.stats.get("opt_full", 0) + 1
        last = G.nodes[-1]
        self.T_gl = compose(last.x, inverse(last.local))
        self._last_opt_t = t
        self.stats["opt"] += 1

    # ------------------------------------------------------------------ sorties
    def final_trajectory(self, n: int) -> np.ndarray:
        """Trajectoire globale de chaque pas avec le graphe FINAL (lissée après coup) ; NaN avant l'initialisation."""
        out = np.full((n, 3), np.nan)
        if self.p.use_graph and self.graph.nodes:
            self.graph.optimize(6)                           # lissage final complet (mesure, hors temps réel)
        if not self.p.use_graph:
            for t, x, y, th in self.traj:
                if t < n:
                    out[t] = (x, y, th)
            return out
        G = self.graph
        if not G.nodes:
            return out
        tn = [nd.t for nd in G.nodes]
        q = 0
        for t, x, y, th in self.traj_local:
            while q + 1 < len(tn) and tn[q + 1] <= t:
                q += 1
            nd = G.nodes[q]
            if t < n:
                out[t] = compose(nd.x, relative(nd.local, (x, y, th)))
        return out

    def render_map(self) -> Grid:
        """Carte globale 3 px : assemblage des sous-cartes, chacune déplacée par la correction de son nœud d'ancrage."""
        p = self.p
        out = Grid(self.grid.origin, self.grid.shape, p)
        G = self.graph
        for s in self.submaps.all:
            a = getattr(s, "node", None)
            C = compose(G.nodes[a].x, inverse(G.nodes[a].local)) if (p.use_graph and a is not None) else np.zeros(3)
            c, sn = math.cos(C[2]), math.sin(C[2])
            # case de la sous-carte (u, v) -> monde local -> monde global -> case globale
            o_s, o_g, r = s.grid.origin, out.origin, p.res
            A = np.array(((c, -sn), (sn, c)))
            # x_g = A (o_s + r (u + 0,5)) + C_xy ;  u_g = (x_g - o_g) / r - 0,5
            M = np.zeros((2, 3))
            M[:, :2] = A
            M[:, 2] = (A @ (o_s + 0.5 * r) + C[:2] - o_g) / r - 0.5
            # cv2 travaille en (colonne, ligne) = (iy, ix) : on permute
            P = np.array(((0, 1), (1, 0)))
            Mc = np.zeros((2, 3))
            Mc[:, :2] = P @ M[:, :2] @ P
            Mc[:, 2] = P @ M[:, 2]
            out.L += 0.5 * cv2.warpAffine(s.grid.L, Mc, (out.L.shape[1], out.L.shape[0]), flags=cv2.INTER_LINEAR,
                                          borderMode=cv2.BORDER_CONSTANT, borderValue=0.0)
        np.clip(out.L, p.lo_min, p.lo_max, out=out.L)
        return out

    # ------------------------------------------------------------------ utilitaires
    def _contact(self, f: Frame) -> bool:
        if f.lidar is not None:
            r = np.asarray(f.lidar, float)
            r = r[np.isfinite(r)]
            if r.size and float(r.min()) < self.p.contact_range:
                return True
        return False

    def _should_insert(self, t, pose) -> bool:
        if self._last_ins is None:
            return True
        t0, x0, y0, th0 = self._last_ins
        p = self.p
        return (math.hypot(pose.x - x0, pose.y - y0) >= p.insert_move_px
                or abs((pose.theta - th0 + math.pi) % (2 * math.pi) - math.pi) >= math.radians(p.insert_turn_deg)
                or t - t0 >= p.insert_max_period)


def _rel_jac(a):
    """Jacobien de relative(a, z) par rapport à z (rotation de -a.th)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array(((c, s, 0.0), (-s, c, 0.0), (0.0, 0.0, 1.0)))
