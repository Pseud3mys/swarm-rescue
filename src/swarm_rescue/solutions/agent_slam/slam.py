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
import zlib
import time
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from .config import Params
from .gridmap import Grid, mask_bodies
from .isolated import IsolatedFilter
from .posegraph import PoseGraph, compose, inverse, relative, wrap
from .predict import PoseEKF, PX, PY, TH, VX, VY
from .scanmatch import match, scan_points, search
from .schema import Pose
from .submap import SubmapSet
from .tracks import Tracker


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
        self.tracker = Tracker()             # blessés et drones suivis (tracks.py)
        self.isolated = IsolatedFilter()     # petits corps mobiles non reconnus (isolated.py)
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
        # carte globale entretenue par morceaux (render_map) : somme non bornée des sous-cartes plaquées, et pour
        # chaque sous-carte ce qui y a été ajouté (correction, version, copie de sa grille si elle bougeait encore)
        self._sum = np.zeros(self.grid.shape, np.float32)
        self._rend: dict = {}
        self.render_dirty: list = []        # boîtes (ix0, ix1, iy0, iy1) changées depuis le dernier take_dirty()
        self.render_dirty_remote: list = [] # idem, par des sous-cartes reçues
        # com (README § 10.3) : sous-cartes reçues des autres drones, gardées compressées, plaquées dans la même carte
        self.remote: dict = {}              # (origine, sid) -> dict(origin, box, q (octets), C)
        # 4c.3 : recalage croisé. (origine, sid) -> dict(ok, mine = sid de ma sous-carte, z = repère local de l'autre
        # dans mon repère local) ; file des sous-cartes reçues à recaler ; décalages par origine (triés par sid)
        self.xreg: dict = {}
        self._xq: list = []
        self._xc = None                     # centre (mon global) de la dernière sous-carte essayée
        self._links: list = []              # 4d : (index du facteur, clé de la sous-carte reçue, z, mon nœud)
        self._xd_done: dict = {}            # ma sous-carte -> clés reçues déjà essayées sur elle
        self._xoff: dict = {}               # origine -> (sids recalées, décalages (x, y, cap)) ; refait à la demande
        self._pub: dict = {}                # sid -> correction C publiée
        self._pub_ver: dict = {}            # sid -> version de grille publiée (("fin",) : finie, publiée)
        self._last_active_pub = -10 ** 9
        self._last_pose_pub = -10 ** 9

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

        mask = hide = None                  # mask : corps reconnus, hors carte ; hide : plus les doutes, hors recalage
        if f.lidar is not None:
            pose0 = ekf.pose()
            g0 = compose(self.T_gl, np.array((pose0.x, pose0.y, pose0.theta)))
            mask = (mask_bodies(f.lidar, f.angles, f.sem, p)
                    | self.tracker.update(f.t, g0, f.lidar, f.angles, f.sem, self._is_wall))
            hide = mask | self.isolated(g0, f.lidar, f.angles, mask)
        pts = scan_points(f.lidar, f.angles, hide, p) if f.lidar is not None else None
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

    def _is_wall(self, pts) -> np.ndarray:
        """Points (global) déjà mur dans la carte assemblée, à une case près."""
        u = np.floor((pts - self.grid.origin) / self.p.res).astype(int)
        W, H = self._sum.shape
        out = np.zeros(len(pts), bool)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                x, y = np.clip(u[:, 0] + dx, 0, W - 1), np.clip(u[:, 1] + dy, 0, H - 1)
                out |= self._sum[x, y] > self.p.lo_occ
        return out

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
        if self._links:
            self._refresh_links()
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

    def _watch_openings(self, L) -> None:
        """Passage ouvert : des cases de mur établies (au-dessus de `open_solid` depuis `open_age` dessins) vues
        franchement libres. Chaque groupe d'au moins `open_min_px` de long donne un événement (pas, centre monde,
        longueur px) dans `openings`. Les fentes d'une grille (18 px) n'en sont pas."""
        p = self.p
        black = L > p.open_solid
        if getattr(self, "_age", None) is None:
            self._age = np.zeros(L.shape, np.uint16)
            self.openings: list = []
        opened = (self._age >= p.open_age) & (L < p.open_free)
        np.add(self._age, 1, out=self._age, where=black & (self._age < 60000))
        self._age[~black] = 0
        if opened.any():
            n, lab, st, cen = cv2.connectedComponentsWithStats(opened.view(np.uint8), connectivity=8)
            t = self.traj[-1][0] if self.traj else 0
            for k in range(1, n):
                size = max(st[k, cv2.CC_STAT_WIDTH], st[k, cv2.CC_STAT_HEIGHT]) * p.res
                if size >= p.open_min_px:
                    c = self.grid.origin + (cen[k][::-1] + 0.5) * p.res      # (colonne, ligne) = (iy, ix)
                    self.openings.append((t, c, float(size)))

    def _hide_bodies(self, L) -> list:
        """Efface de la carte rendue (pas des sous-cartes) les cases noires sous un corps suivi : ses points ont pu être
        inscrits avant qu'il soit reconnu (vu de loin, collé à un mur). -> boîtes à redessiner (avant et maintenant)."""
        p, o, r = self.p, self.grid.origin, self.p.res
        W, H = L.shape
        boxes, now = [], []
        t = self.traj[-1][0] if self.traj else 0
        for q in self.tracker.bodies():
            c = q.at(t)
            rad = p.drone_hide_px if q.kind == 3 else p.wounded_hide_px
            lo = np.maximum(np.floor((c - rad - o) / r).astype(int), 0)
            hi = np.minimum(np.ceil((c + rad - o) / r).astype(int) + 1, (W, H))
            if (hi <= lo).any():
                continue
            gx, gy = np.mgrid[lo[0]:hi[0], lo[1]:hi[1]]
            inside = ((o[0] + (gx + 0.5) * r - c[0]) ** 2 + (o[1] + (gy + 0.5) * r - c[1]) ** 2) <= rad ** 2
            sub = L[lo[0]:hi[0], lo[1]:hi[1]]
            sub[inside & (sub > 0)] = 0.0
            now.append((int(lo[0]), int(hi[0]), int(lo[1]), int(hi[1])))
        boxes = [b for b in getattr(self, "_body_boxes", []) + now]
        self._body_boxes = now
        return boxes

    def _same_place(self, a, b) -> bool:
        """Correction assez proche de celle déjà plaquée pour ne pas replaquer la sous-carte : une fraction de case
        ne change rien d'utile et replaquer partout après chaque optimisation fait des pics de calcul (carte, route)."""
        p = self.p
        return (math.hypot(a[0] - b[0], a[1] - b[1]) < p.render_move_px
                and abs(wrap(a[2] - b[2])) < math.radians(p.render_turn_deg))

    def render_map(self) -> Grid:
        """Carte globale 3 px : assemblage des sous-cartes, chacune déplacée par la correction de son nœud d'ancrage.

        Incrémental : une sous-carte n'est replaquée que si son contenu ou sa correction a changé, et seulement sur son
        emprise ; son ancienne contribution est retirée. Le coût suit ce qui bouge, pas la taille de la carte.
        `render_dirty` donne les boîtes de cases changées (pour la carte sémantique)."""
        p = self.p
        G = self.graph
        dirty = []
        for s in self.submaps.all:
            a = getattr(s, "node", None)
            C = compose(G.nodes[a].x, inverse(G.nodes[a].local)) if (p.use_graph and a is not None) else np.zeros(3)
            old = self._rend.get(s.id)
            if old is not None and old["version"] == s.grid.version and self._same_place(old["C"], C):
                continue
            if old is not None:
                dirty.append(self._plaque(old["L"] if old["L"] is not None else s.grid.L, s.grid.origin, old["C"],
                                          old["box"], -1.0))
            box = _used_box(s.grid.L)
            if box is None:
                continue
            dirty.append(self._plaque(s.grid.L, s.grid.origin, C, box, 1.0))
            self._rend[s.id] = dict(version=s.grid.version, C=C.copy(), box=box,
                                    L=None if s.finished else s.grid.L.copy())
        self._index_offsets()
        rdirty = []
        for k, r in self.remote.items():                     # sous-cartes des autres drones
            if r["q"] is None or r["C"] is None:
                continue
            C, w = self.remote_placement(k)
            old = self._rend.get(("r",) + k)
            if old is not None and old["q"] is r["q"] and old["w"] == w and self._same_place(old["C"], C):
                continue
            if old is not None:                               # retirer ce qui avait été plaqué (ancienne version)
                rdirty.append(self._plaque(self._remote_L(old), old["origin"], old["C"], old["box"], -old["w"]))
            if w > 0:
                rdirty.append(self._plaque(self._remote_L(r), r["origin"], C, r["box"], w))
            self._rend[("r",) + k] = dict(C=np.array(C, float), q=r["q"], box=r["box"], origin=r["origin"], w=w)
        out = Grid(self.grid.origin, self.grid.shape, p)
        np.clip(self._sum, p.lo_min, p.lo_max, out=out.L)
        self._watch_openings(out.L)                                                # portes ouvertes
        dirty += self.isolated.apply(out.L, self.grid.origin, p.res, p.lo_occ)     # petits groupes en doute
        dirty += self._hide_bodies(out.L)                                          # blessés et drones suivis
        self.render_dirty += [d for d in dirty if d is not None]
        self.render_dirty_remote += [d for d in rdirty if d is not None]
        return out

    # ------------------------------------------------------------------ com (étape 4c)
    def _correction(self, s):
        a = getattr(s, "node", None)
        if not self.p.use_graph or a is None:
            return np.zeros(3)
        G = self.graph
        return compose(G.nodes[a].x, inverse(G.nodes[a].local))

    def comm_out(self, t: int, neighbors: bool = False) -> list:
        """Ce que ce drone publie [(flux, clé, données, octets)] :
          - chaque sous-carte finie, une fois (compressée, avec sa correction) ;
          - si un voisin est à portée (`neighbors`), les sous-cartes EN COURS dès qu'elles ont changé, au plus tous les
            `comm_active_period` pas : deux drones qui se parlent n'ont pas d'écart de carte (même clé : la version
            suivante remplace la précédente) ;
          - les corrections qui ont bougé, tous les `comm_pose_period` pas."""
        p, out = self.p, []
        active_ok = neighbors and t - self._last_active_pub >= p.comm_active_period
        if active_ok:
            self._last_active_pub = t
        for s in self.submaps.all:
            v = self._pub_ver.get(s.id)
            if v == ("fin",) or (not s.finished and (not active_ok or v == s.grid.version)):
                continue
            self._pub_ver[s.id] = ("fin",) if s.finished else s.grid.version
            box = _used_box(s.grid.L)
            if box is None:
                continue
            C = self._correction(s)
            q = np.clip(np.round(s.grid.L[box[0]:box[1], box[2]:box[3]] / p.comm_q), -127, 127).astype(np.int8)
            z = zlib.compress(q.tobytes(), 6)
            data = (tuple(float(v) for v in s.grid.origin), box, z, tuple(float(v) for v in C))
            out.append(("carte", ("sub", s.id), data, len(z) + 40))
            self._pub[s.id] = C
        if t - self._last_pose_pub >= p.comm_pose_period:
            self._last_pose_pub = t
            for s in self.submaps.all:
                if s.id not in self._pub:
                    continue
                C, old = self._correction(s), self._pub[s.id]
                if math.hypot(C[0] - old[0], C[1] - old[1]) > p.comm_pose_px or \
                        abs(wrap(C[2] - old[2])) > math.radians(p.comm_pose_deg):
                    out.append(("petit", ("pose", s.id), tuple(float(v) for v in C), 16))
                    self._pub[s.id] = C
        return out

    def comm_in(self, it) -> None:
        """Donnée reçue (comm_map.Item) : sous-carte ou correction d'un autre drone."""
        k = (it.origin, it.key[1])
        if it.key[0] == "sub":
            origin, box, z, C = it.data
            r = self.remote.get(k)
            C = r["C"] if r is not None and r.get("C_rev", -1) > it.rev else np.array(C)
            self.remote[k] = dict(origin=np.array(origin), box=tuple(box), q=z, C=np.asarray(C, float), C_rev=it.rev)
            x = self.xreg.get(k)
            if self.p.xreg_per_step and (x is None or not x["ok"]) and k not in self._xq:
                self._xq.append(k)
        elif it.key[0] == "pose":
            r = self.remote.setdefault(k, dict(origin=None, box=None, q=None, C=None, C_rev=-1))
            if it.rev > r["C_rev"]:
                r["C"], r["C_rev"] = np.array(it.data, float), it.rev

    # ------------------------------------------------------------------ décalage par drone (étape 4c.3)
    def _index_offsets(self) -> None:
        """Décalage mesuré de chaque sous-carte recalée : (son repère local -> mon global) ∘ inverse(sa correction).
        Rangé par origine et par sid, pour les sous-cartes du même drone qui ne recouvrent rien chez moi."""
        by = {}
        for k, x in self.xreg.items():
            r = self.remote.get(k)
            if not x["ok"] or r is None or r["C"] is None:
                continue
            off = compose(compose(self._correction(self.submaps.all[x["mine"]]), x["z"]), inverse(r["C"]))
            by.setdefault(k[0], []).append((k[1], off))
        self._xoff = {}
        for o, lst in by.items():
            lst.sort(key=lambda e: e[0])
            self._xoff[o] = ([e[0] for e in lst], [e[1] for e in lst])

    def remote_placement(self, k):
        """(C, poids) d'une sous-carte reçue ; C = son repère local -> mon repère global.
          - recalée sur une des miennes : posée sur elle (elle suit mes propres corrections) ;
          - sinon : sa correction, plus le décalage de ses voisines recalées du même drone (interpolé entre la
            précédente et la suivante ; d'un seul côté, celui de la plus proche ; poids réduit si elle est loin) ;
          - aucune recalée chez ce drone : sa correction seule, poids réduit (`xreg_w_raw`)."""
        p, r = self.p, self.remote[k]
        x = self.xreg.get(k)
        if x is not None and x["ok"]:
            return compose(self._correction(self.submaps.all[x["mine"]]), x["z"]), p.comm_w
        e = self._xoff.get(k[0])
        if e is None:
            return r["C"], p.comm_w * p.xreg_w_raw
        sids, offs = e
        i = int(np.searchsorted(sids, k[1]))
        if i == 0 or i == len(sids):
            j = 0 if i == 0 else len(sids) - 1
            far = abs(sids[j] - k[1]) > p.xreg_far
            return compose(offs[j], r["C"]), p.comm_w * (p.xreg_w_raw if far else 1.0)
        a, b = sids[i - 1], sids[i]
        u = (k[1] - a) / max(b - a, 1)
        oa, ob = offs[i - 1], offs[i]
        off = np.array((oa[0] + u * (ob[0] - oa[0]), oa[1] + u * (ob[1] - oa[1]), oa[2] + u * wrap(ob[2] - oa[2])))
        return compose(off, r["C"]), p.comm_w

    def offset_at(self, origin, pos):
        """Décalage (x, y, cap) du drone `origin` près de pos (son repère global -> le mien) : celui de sa sous-carte
        reçue la plus proche. Sert aux données de l'étage carte qui ne sont pas des sous-cartes (blocs, zones)."""
        if getattr(self, "_oc_n", -1) != len(self.remote):    # centres des sous-cartes reçues, par origine
            self._oc_n, self._oc = len(self.remote), {}
            for k, r in self.remote.items():
                if r["C"] is None or r["box"] is None:
                    continue
                b = r["box"]
                c = _apply(r["C"], (r["origin"] + 0.5 * self.p.res * np.array((b[0] + b[1], b[2] + b[3])))[None])[0]
                self._oc.setdefault(k[0], ([], []))
                self._oc[k[0]][0].append(k)
                self._oc[k[0]][1].append(c)
        e = self._oc.get(origin)
        if e is None:
            return np.zeros(3)
        cs = np.asarray(e[1])
        best = e[0][int(np.argmin((cs[:, 0] - pos[0]) ** 2 + (cs[:, 1] - pos[1]) ** 2))]
        C, _ = self.remote_placement(best)
        return compose(C, inverse(self.remote[best]["C"]))

    def cross_register(self, n_max: int = 1) -> int:
        """Recale au plus `n_max` sous-cartes reçues en attente sur celle des miennes qui les recouvre le plus.
        Comme une fermeture de boucle : recherche par grille autour de la pose donnée par sa correction (et le décalage
        déjà connu de ce drone), puis Gauss-Newton. Mesure z = son repère local dans mon repère local.
        Sans recouvrement, elle reste à recaler : réessayée quand elle ou ma carte a grandi."""
        done, tried, keep = 0, 0, []
        if self._xq:
            self._index_offsets()
        while self._xq and done < n_max and tried < 8 * n_max:
            k = self._xq.pop(0)
            tried += 1
            r = self.remote.get(k)
            if r is None or r["q"] is None or r["C"] is None:
                continue
            x = self.xreg.get(k)
            if x is not None and x["ok"]:
                continue
            if x is not None and len(r["q"]) < 1.3 * x["nq"] and not self._near_new(x):
                keep.append(k)                               # rien de neuf près d'elle depuis l'échec
                continue
            res = self._xreg_one(k, r)
            done += 1
            self.stats["xreg_try"] = self.stats.get("xreg_try", 0) + 1
            if res is None:
                self.xreg[k] = dict(ok=False, nq=len(r["q"]), n_own=len(self.submaps.all), c=self._xc)
                keep.append(k)
                continue
            self.xreg[k] = dict(ok=True, mine=res[0], z=res[1], score=res[2], T0=res[3])
            self.stats["xreg_ok"] = self.stats.get("xreg_ok", 0) + 1
        self._xq += keep
        return done

    def _near_new(self, x) -> bool:
        """Une de mes sous-cartes créées depuis l'échec est-elle près de la sienne ?"""
        if x["c"] is None:
            return False
        for s in self.submaps.all[x["n_own"]:]:
            if getattr(s, "node", None) is None:
                continue
            a = compose(self._correction(s), s.anchor)
            if math.hypot(a[0] - x["c"][0], a[1] - x["c"][1]) < self.p.submap_half:
                return True
        return False

    def _xreg_one(self, k, r, only=None):
        p = self.p
        self._xc = None
        L = self._remote_L(r)
        b = r["box"]
        wall = np.argwhere(L[b[0]:, b[2]:] > p.lo_occ) + np.array((b[0], b[2]))
        if len(wall) < p.xreg_min_pts:
            self.stats["xw_peu_murs"] = self.stats.get("xw_peu_murs", 0) + 1; return None
        pts = r["origin"] + (wall + 0.5) * p.res             # ses murs, dans son repère local
        G0, _ = self.remote_placement(k)                     # son repère local -> mon global, avant recalage
        c = self._xc = _apply(G0, pts.mean(0, keepdims=True))[0]
        sub = pts[:: max(1, len(pts) // 60)]
        best = None
        for s in ([only] if only is not None else self.submaps.all):   # la mienne qui recouvre le plus de ses murs
            if getattr(s, "node", None) is None or s.n_scans < 3:
                continue
            Cm = self._correction(s)
            a = compose(Cm, s.anchor)
            if math.hypot(a[0] - c[0], a[1] - c[1]) > p.submap_half:
                continue
            T = compose(inverse(Cm), G0)
            n = int(_on(s.grid, _apply(T, sub), s.grid.hits > 0).sum())
            if best is None or n > best[0]:
                best = (n, s, T)
        if best is None or best[0] < p.xreg_min_overlap * len(sub):
            self.stats["xw_recouvre"] = self.stats.get("xw_recouvre", 0) + 1; return None
        _, s, T = best
        use = pts[_on(s.grid, _apply(T, pts), np.abs(s.grid.L) > 0.5)]   # ses murs qui tombent sur du connu chez moi
        if len(use) < p.xreg_min_pts:
            self.stats["xw_peu_connu"] = self.stats.get("xw_peu_connu", 0) + 1; return None
        if len(use) > p.xreg_max_pts:
            use = use[np.linspace(0, len(use) - 1, p.xreg_max_pts).astype(int)]
        # sous-carte en cours : champ du cache tel quel (le rafraîchir ici changerait mon propre recalage de scan)
        lv = s.field.get(s.grid) if s.finished else s.field.levels
        if lv is None:
            return None
        res = search(lv, s.field.origin if not s.finished else s.grid.origin, p.res, use, T, p, win_xy=p.xreg_xy,
                     win_th=p.xreg_th)
        if res is None:
            self.stats["xw_echec"] = self.stats.get("xw_echec", 0) + 1; return None
        z, R, score = res
        ev = np.sqrt(np.linalg.eigvalsh(R[:2, :2]))
        self.stats.setdefault("xw_log", []).append((len(use), score, ev[0], ev[1], math.degrees(math.sqrt(R[2, 2]))))
        if score < p.xreg_min_score:
            self.stats["xw_score"] = self.stats.get("xw_score", 0) + 1; return None
        m = _apply(z, use.mean(0, keepdims=True))[0] - _apply(T, use.mean(0, keepdims=True))[0]
        if math.hypot(m[0], m[1]) > p.xreg_gate:              # saut trop grand : motif répété, pas un décalage
            self.stats["xw_saut"] = self.stats.get("xw_saut", 0) + 1; return None
        if ev[1] > p.xreg_max_sig:
            self.stats["xw_ambigu"] = self.stats.get("xw_ambigu", 0) + 1; return None
        return s.id, z, score, T

    # ------------------------------------------------------------------ autres drones dans le graphe (étape 4d)
    def cross_link(self, t: int) -> bool:
        """Au plus un recalage tous les `xd_period` pas : une sous-carte reçue, proche de ma sous-carte de référence
        (récente, son nœud est dans la fenêtre du graphe), recalée sur elle. Le lien donne où devrait être mon nœud
        d'ancrage d'après l'autre drone (son graphe, ancré à son GPS) : facteur de position absolue dans mon graphe.
        Mon graphe moyenne ainsi mon biais GPS avec le sien (README § 10.3)."""
        p = self.p
        if not p.use_graph or t - getattr(self, "_xd_t", -10 ** 9) < p.xd_period or not self.remote:
            return False
        s = self.submaps.reference()
        if s is None or getattr(s, "node", None) is None:
            return False
        self._xd_t = t
        done = self._xd_done.setdefault(s.id, set())
        if len({k[0] for k in done}) >= p.xd_max_links:
            return False
        a = compose(self._correction(s), s.anchor)
        best, bd = None, p.xd_radius ** 2
        for k, r in self.remote.items():                     # la plus proche, d'un drone pas encore lié ici
            if r["q"] is None or r["C"] is None or k in done or any(d[0] == k[0] for d in done):
                continue
            b = r["box"]
            c = _apply(r["C"], (r["origin"] + 0.5 * p.res * np.array((b[0] + b[1], b[2] + b[3])))[None])[0]
            d = (c[0] - a[0]) ** 2 + (c[1] - a[1]) ** 2
            if d < bd:
                best, bd = k, d
        if best is None:
            return False
        done.add(best)
        self.stats["xd_try"] = self.stats.get("xd_try", 0) + 1
        res = self._xreg_one(best, self.remote[best], only=s)
        if res is None:
            return False
        z = res[1]
        tgt = self._link_target(best, z, s.node)
        X = self.graph.nodes[s.node].x
        if math.hypot(tgt[0] - X[0], tgt[1] - X[1]) > p.xd_gate:   # trop loin de ma pose : faux recalage
            self.stats["xd_gate"] = self.stats.get("xd_gate", 0) + 1
            return False
        info = np.diag((1 / p.xd_sig_xy ** 2, 1 / p.xd_sig_xy ** 2, 1 / math.radians(p.xd_sig_deg) ** 2))
        self.graph.priors.append([s.node, tgt, info])
        self._links.append((len(self.graph.priors) - 1, best, z, s.node))
        self.stats["xd_ok"] = self.stats.get("xd_ok", 0) + 1
        return True

    def _link_target(self, k, z, a):
        """Pose globale de mon nœud a d'après l'autre drone : C_r ∘ z⁻¹ ∘ local_a (C_r : sa correction actuelle)."""
        return compose(compose(self.remote[k]["C"], inverse(z)), self.graph.nodes[a].local)

    def _refresh_links(self) -> None:
        """Cibles des liens recalculées avec les corrections les plus récentes des autres drones."""
        for i, k, z, a in self._links:
            if self.remote.get(k, {}).get("C") is not None:
                self.graph.priors[i][1] = self._link_target(k, z, a)

    def _remote_L(self, r):
        b = r["box"]
        q = np.frombuffer(zlib.decompress(r["q"]), np.int8).reshape(b[1] - b[0], b[3] - b[2])
        L = np.zeros((b[1], b[3]), np.float32)             # sous-carte jusqu'à sa boîte (le reste n'est pas lu)
        L[b[0]:, b[2]:] = q.astype(np.float32) * self.p.comm_q
        return L

    def take_dirty(self, split: bool = False):
        """Boîtes changées depuis le dernier appel (la carte sémantique ne regarde que là). `split` : (par mes
        sous-cartes, par des sous-cartes reçues) ; sinon toutes ensemble."""
        own, rem = self.render_dirty, self.render_dirty_remote
        self.render_dirty, self.render_dirty_remote = [], []
        return (own, rem) if split else own + rem

    def _plaque(self, L, origin_s, C, box, w):
        """Ajoute w x (sous-carte L, cases box, déplacée par C) à la somme globale ; renvoie la boîte touchée."""
        p, r, o_g = self.p, self.p.res, self.grid.origin
        bx0, bx1, by0, by1 = box
        c, sn = math.cos(C[2]), math.sin(C[2])
        A = np.array(((c, -sn), (sn, c)))
        # case de la sous-carte (u, v) -> case globale : u_g = A (o_s + r (u + 0,5)) / r + C / r - o_g / r - 0,5
        corners = np.array([(bx0, by0), (bx1, by0), (bx0, by1), (bx1, by1)], float)
        g = (corners + 0.5) @ A.T + (A @ origin_s + C[:2] - o_g) / r - 0.5
        W, H = self._sum.shape
        gx0, gy0 = max(int(math.floor(g[:, 0].min())) - 1, 0), max(int(math.floor(g[:, 1].min())) - 1, 0)
        gx1, gy1 = min(int(math.ceil(g[:, 0].max())) + 2, W), min(int(math.ceil(g[:, 1].max())) + 2, H)
        if gx1 <= gx0 or gy1 <= gy0:
            return None
        # transformation case globale (de la boîte) <- case de la sous-carte (de sa boîte)
        M = np.zeros((2, 3))
        M[:, :2] = A
        M[:, 2] = A @ (origin_s / r + np.array((bx0, by0)) + 0.5) + (C[:2] - o_g) / r - 0.5 - np.array((gx0, gy0))
        P = np.array(((0, 1), (1, 0)))                      # cv2 travaille en (colonne, ligne) = (iy, ix)
        Mc = np.zeros((2, 3))
        Mc[:, :2] = P @ M[:, :2] @ P
        Mc[:, 2] = P @ M[:, 2]
        src = np.ascontiguousarray(L[bx0:bx1, by0:by1])
        self._sum[gx0:gx1, gy0:gy1] += w * cv2.warpAffine(src, Mc, (gy1 - gy0, gx1 - gx0), flags=cv2.INTER_LINEAR,
                                                          borderMode=cv2.BORDER_CONSTANT, borderValue=0.0)
        return (gx0, gx1, gy0, gy1)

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


def _apply(T, pts):
    c, s = math.cos(T[2]), math.sin(T[2])
    return np.stack((T[0] + c * pts[:, 0] - s * pts[:, 1], T[1] + s * pts[:, 0] + c * pts[:, 1]), 1)


def _on(g, q, mask):
    """Pour chaque point q (repère de la grille g) : dans la grille et sur une case de `mask`."""
    u = np.floor((q - g.origin) / g.res).astype(int)
    ok = (u[:, 0] >= 0) & (u[:, 0] < g.shape[0]) & (u[:, 1] >= 0) & (u[:, 1] < g.shape[1])
    ok[ok] = mask[u[ok, 0], u[ok, 1]]
    return ok


def _used_box(L):
    """Boîte (ix0, ix1, iy0, iy1) des cases non nulles d'une sous-carte, ou None."""
    rows = np.flatnonzero(np.abs(L).max(axis=1) > 0)
    if len(rows) == 0:
        return None
    cols = np.flatnonzero(np.abs(L).max(axis=0) > 0)
    return int(rows[0]), int(rows[-1]) + 1, int(cols[0]), int(cols[-1]) + 1
