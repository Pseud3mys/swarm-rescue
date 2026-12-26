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

from collections import OrderedDict
import math
import time
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from .config import Params
from .gridmap import COV_BODY, COV_SCALE, COV_SEM, Grid, _used_box, mask_bodies, mask_rescue
from .isolated import IsolatedFilter
from .posegraph import PoseGraph, compose, inverse, relative, wrap
from .predict import PoseEKF, PX, PY, TH, VX, VY
from .scanmatch import match, scan_points, search
from .schema import Pose
from .submap import SubmapSet
from .tracks import Tracker
from .map_events import MapEvents
from .slam_comm import SlamComm, near_known, _decode_crop

_DILATE_NEW = np.ones((5, 5), np.uint8)     # ±6 px : filtre le bruit de bordure sur les nouvelles cases connues
_DILATE_SHIFT = np.ones((7, 7), np.uint8)   # ±9 px : tolère le décalage GPS entre drones pour les flips mur<->libre
_DILATE_COV = np.ones((3, 3), np.uint8)     # ±6 px (cases 6 px) : tolère le décalage GPS sur cov_cls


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
    comm_ok: bool = True                # radio en marche (False : zone sans radio, ou drone détruit)
    in_return: Optional[bool] = None    # dans la zone de retour (drone.is_inside_return_area, capteur officiel :
                                        # exactement ce que compte le score de santé rendue) ; None : inconnu (bancs)
    wall_s: Optional[float] = None      # temps réel écoulé depuis le début (drone.elapsed_walltime), None : inconnu


class Slam(MapEvents, SlamComm):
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
                                                    int(math.ceil((H + 2 * m) / p.res))), p, alloc_hits=False)
        # carte globale entretenue par morceaux (render_map) : somme non bornée des sous-cartes plaquées, et pour
        # chaque sous-carte ce qui y a été ajouté (correction, version, copie de sa grille si elle bougeait encore)
        self._sum = np.zeros(self.grid.shape, np.float32)
        cshape = (self.grid.shape[0] // COV_SCALE, self.grid.shape[1] // COV_SCALE)
        self.cov_cls = np.zeros(cshape, np.uint8)   # couche couverture 6 px : 0=non vu, 1=lidar, 2=sémantique, 3=corps
        self.cov_t = np.zeros(cshape, np.int32)     # dernier pas vu à portée sémantique / traversé (t+1, 0=jamais)
        self._rend: dict = {}
        # couverture plaquée, par source (sid ou ("r", origine, sid)) : descripteur léger (sans tableaux bruts)
        # + boîte globale touchée. La fusion est par maximum : quand une source bouge, on efface sa vieille boîte (ROI)
        # et on y replaque toutes les sources qui la recoupent (cov_cls ne garde pas de fantôme après une boucle).
        self._cov_src: dict = {}
        self._field_lru: OrderedDict = OrderedDict()  # cache LRU des champs lissés de sous-cartes finies
        self._field_lru_max: int = 8
        # boîtes (ix0, ix1, iy0, iy1) changées, par lecteur (route, sémantique...) : chacun a sa liste, vidée par son
        # take_dirty(who). Avant, une seule liste : le premier lecteur la vidait pour l'autre.
        self._dirty: dict = {}              # lecteur -> ([mes boîtes], [boîtes des sous-cartes reçues])
        # carte dessinée gardée pour le pas : route, sémantique, lecteur de signes et pose au mur la lisent au même pas
        self._render_key = self._render_out = None
        self.remote_rev = 0                 # compteur des données de carte reçues (redessiner après une réception)
        # com (README § 10.3) : sous-cartes reçues des autres drones, crops serrés read-only partagés par référence
        self.remote: dict = {}              # (origine, sid) -> dict(origin, box, q (ndarray read-only), scale, C)
        # 4c.3 : recalage croisé. (origine, sid) -> dict(ok, mine = sid de ma sous-carte, z = repère local de l'autre
        # dans mon repère local) ; file des sous-cartes reçues à recaler ; décalages par origine (triés par sid)
        self.xreg: dict = {}
        self._xq: list = []
        self._xc = None                     # centre (mon global) de la dernière sous-carte essayée
        self.pos_var = p.pos_var_gps        # px² : variance estimée de ma position (monte avec le chemin sans GPS)
        self._links: list = []              # cross_link : (index du facteur, clé de la sous-carte reçue, z, mon nœud)
        self._xd_done: dict = {}            # ma sous-carte -> {clé reçue : pas du dernier essai, ou None si liée}
        self._xoff: dict = {}               # origine -> (sids recalées, décalages (x, y, cap)) ; refait à la demande
        self._pub: dict = {}                # sid -> correction C publiée
        self._pub_ver: dict = {}            # sid -> version de grille publiée (("fin",) : finie, publiée ou écartée)
        self._map_own: list = []            # sous-cartes propres finies gardées dans _sum
        self._loop_submaps: list = []       # sous-cartes propres finies gardées pour fermetures de boucle
        self._fin_unpub: list = []          # sous-cartes propres finies à finaliser dans comm_out
        self._fin_dirty: list = []          # sous-cartes propres finies à replaquer une fois au prochain render_map
        self._graph_rev: int = 0            # incrémenté quand les poses du graphe changent
        self._rend_graph_rev: int = -1
        self._remote_dirty: set = set()     # clés reçues modifiées depuis le dernier render_map
        self._xreg_mines: set = set()       # sids propres référencés par xreg
        self._xreg_rev: int = 0
        self._rend_xreg_rev: int = -1
        self._open_seen: dict = {}          # (bx, by) 12 px -> [t0, set(sids)] pour limiter les faux flips répétés
        self._last_active_pub = -10 ** 9
        self._last_pose_pub = -10 ** 9
        # passages ouverts (portes) : âge des murs de la carte rendue, traversées par les rayons, événements
        self._age = self._crossed = self._reported = None
        self.openings: list = []
        self.wall_seen = None               # pas où chaque case a été vue comme impact du lidar (map_events)
        self.rescue_seen: dict = {}        # point de rescue_pts → somme des directions (point vers drone) d'où il a été vu
        self.rescue_pts: set = set()        # surface du centre de secours vue au lidar (monde, arrondie à 6 px)            # (pas, milieu monde, longueur px)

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
                    | self.tracker.update(f.t, g0, f.lidar, f.angles, f.sem, self._is_wall, f.carrying))
            hide = mask | self.isolated(g0, f.lidar, f.angles, mask, scan=self.tracker._last_scan)
            resc = mask_rescue(f.lidar, f.angles, f.sem)        # centre de secours : gravé comme un mur (comme l'agent
            if resc.any():                                      # swarm : fermé, aucune frontière dedans) ; ses points
                a_ = f.angles[resc] + g0[2]                     # vus : rescue_pts
                u = np.stack((np.cos(a_), np.sin(a_)), 1)
                q = g0[:2] + np.asarray(f.lidar)[resc, None] * u
                for pt, (ux, uy) in zip(map(tuple, (np.round(q / 6.0) * 6.0).tolist()), u.tolist()):
                    self.rescue_pts.add(pt)
                    vx, vy = self.rescue_seen.get(pt, (0.0, 0.0))
                    self.rescue_seen[pt] = (vx - ux, vy - uy)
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
            self._drain_finished(f.t)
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
        if f.gps is not None:
            self.pos_var = p.pos_var_gps
        elif self.traj:
            self.pos_var += p.pos_var_dist * math.hypot(g[0] - self.traj[-1][1], g[1] - self.traj[-1][2])
        if new_submap:
            self.submaps.all[-1].pos_var = self.pos_var
        self.traj.append((f.t, *g))
        if f.lidar is not None and self._last_ins is not None and self._last_ins[0] == f.t:
            if p.global_insert:
                self.grid.insert(g[0], g[1], g[2], f.lidar, f.angles, mask)
            self._cross_walls(f.t, g, f.lidar, f.angles, hide)
            self._see_walls(f.t, g, f.lidar, f.angles, hide)
            tl = self._lap("portes", tl)
        self.timing.append(1e3 * (time.perf_counter() - t0))
        # Pose 100 % monde : la vitesse du filtre (repère local) tournée par T_gl comme la position
        a = float(self.T_gl[2]) if p.use_graph else 0.0
        ca, sa = math.cos(a), math.sin(a)
        vx, vy = float(pose.vx), float(pose.vy)
        return Pose(float(g[0]), float(g[1]), float(g[2]), ca * vx - sa * vy, sa * vx + ca * vy, pose.cov,
                    f.gps is not None)

    def _is_wall(self, pts) -> np.ndarray:
        """Points (global) déjà mur dans la carte assemblée, à une case près."""
        S = self._sum
        W, H = S.shape
        ox, oy = float(self.grid.origin[0]), float(self.grid.origin[1])
        inv_r = 1.0 / self.p.res
        thr = self.p.lo_occ
        n = len(pts)
        out = np.empty(n, bool)
        W1, H1 = W - 1, H - 1
        for i in range(n):
            ux = int(math.floor((float(pts[i, 0]) - ox) * inv_r))
            uy = int(math.floor((float(pts[i, 1]) - oy) * inv_r))
            x0 = 0 if ux <= 0 else (W1 if ux > W1 else ux - 1)
            x1 = 1 if ux < 0 else (W if ux >= W1 else ux + 2)
            y0 = 0 if uy <= 0 else (H1 if uy > H1 else uy - 1)
            y1 = 1 if uy < 0 else (H if uy >= H1 else uy + 2)
            out[i] = bool(S[x0:x1, y0:y1].max() > thr)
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
        # le long d'un couloir, rien ne fixe la position : sans cette part, le recalage se croit précis dans l'axe,
        # retient le filtre contre l'odomètre, et le GPS ne rattrape l'écart que lentement par le graphe
        c, s = math.cos(z[2]), math.sin(z[2])
        q = np.stack((z[0] + c * pts[:, 0] - s * pts[:, 1], z[1] + s * pts[:, 0] + c * pts[:, 1]), 1)
        R = R.copy()
        R[:2, :2] += self._slide_cov(levels[1][..., 0], near_known(ref.grid), ref.grid.origin, q, p.sm_slide_win)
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

    def _get_field(self, s):
        """Champ lissé d'une sous-carte : cache LRU borné pour les sous-cartes finies."""
        if not s.finished:
            return s.field.get(s.grid)
        lru = self._field_lru
        if s.id in lru:
            lru.move_to_end(s.id)
            return s.field.get(s.grid)
        lv = s.field.get(s.grid)
        lru[s.id] = s
        while len(lru) > self._field_lru_max:
            _, old = lru.popitem(last=False)
            old.field.clear()
        return lv

    def _try_loop(self, k: int, pts) -> bool:
        """Recalage du scan du nœud k sur la plus proche des anciennes sous-cartes (repère global)."""
        p, G = self.p, self.graph
        X = G.nodes[k].x
        cands = []
        cut = max(len(self.submaps.all) - p.loop_skip, 0)
        for s in self._loop_submaps:
            if s.id >= cut:
                continue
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
        levels = self._get_field(s)
        res = search(levels, s.grid.origin, p.res, pts, prior, p, win_xy=p.loop_xy, win_th=p.loop_th)
        if res is None:
            return False
        z, R, score = res
        if score < p.loop_min_score:
            return False
        # sans le plancher de R (sm_floor_xy) : à 3 px comme le seuil, il ferait refuser toutes les boucles
        if max(np.linalg.eigvalsh(R[:2, :2])) - p.sm_floor_xy ** 2 > p.loop_max_sig ** 2:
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
        self._off_cache = {}
        self._graph_rev += 1
        self.stats["opt"] += 1

    # ------------------------------------------------------------------ anti-redondance sous-cartes (Étape B)
    def _drain_finished(self, t: int) -> None:
        pf = self.submaps.pending_fin
        if pf:
            todo = list(pf)
            pf.clear()
            for s in todo:
                self._finalize_submap(s, t)

    def _project_patch(self, arr, origin_s, C, box, cell_size: float, target_origin, target_shape,
                       cropped: bool = True, nearest: bool = False):
        """Projette un patch (box) d'une sous-carte dans la grille globale -> (gx0, gx1, gy0, gy1, patch) ou None."""
        if box is None:
            return None
        bx0, bx1, by0, by1 = box
        if bx1 <= bx0 or by1 <= by0:
            return None
        inv_r = 1.0 / cell_size
        ogx, ogy = float(target_origin[0]), float(target_origin[1])
        osx, osy = float(origin_s[0]), float(origin_s[1])
        cx, cy, cth = float(C[0]), float(C[1]), float(C[2])
        W, H = target_shape
        if abs(cth) < 1e-6:
            ox_f = (osx + cx - ogx) * inv_r + bx0
            oy_f = (osy + cy - ogy) * inv_r + by0
            ox_i, oy_i = int(round(ox_f)), int(round(oy_f))
            tol = 1e-3 if nearest else 1e-4
            if abs(ox_f - ox_i) < tol and abs(oy_f - oy_i) < tol:
                gx0, gy0 = max(ox_i, 0), max(oy_i, 0)
                gx1, gy1 = min(ox_i + (bx1 - bx0), W), min(oy_i + (by1 - by0), H)
                if gx1 <= gx0 or gy1 <= gy0:
                    return None
                sx0, sy0 = gx0 - ox_i, gy0 - oy_i
                sx1, sy1 = gx1 - ox_i, gy1 - oy_i
                patch = arr[sx0:sx1, sy0:sy1] if cropped else arr[bx0 + sx0:bx0 + sx1, by0 + sy0:by0 + sy1]
                return gx0, gx1, gy0, gy1, patch
        c, sn = math.cos(cth), math.sin(cth)
        tx0 = (c * osx - sn * osy + cx - ogx) * inv_r - 0.5
        ty0 = (sn * osx + c * osy + cy - ogy) * inv_r - 0.5
        ux0, ux1, uy0, uy1 = bx0 + 0.5, bx1 + 0.5, by0 + 0.5, by1 + 0.5
        gx_a, gx_b = c * ux0 - sn * uy0 + tx0, c * ux1 - sn * uy0 + tx0
        gx_c, gx_d = c * ux0 - sn * uy1 + tx0, c * ux1 - sn * uy1 + tx0
        gy_a, gy_b = sn * ux0 + c * uy0 + ty0, sn * ux1 + c * uy0 + ty0
        gy_c, gy_d = sn * ux0 + c * uy1 + ty0, sn * ux1 + c * uy1 + ty0
        gx0 = max(int(math.floor(min(gx_a, gx_b, gx_c, gx_d))) - 1, 0)
        gy0 = max(int(math.floor(min(gy_a, gy_b, gy_c, gy_d))) - 1, 0)
        gx1 = min(int(math.ceil(max(gx_a, gx_b, gx_c, gx_d))) + 2, W)
        gy1 = min(int(math.ceil(max(gy_a, gy_b, gy_c, gy_d))) + 2, H)
        if gx1 <= gx0 or gy1 <= gy0:
            return None
        mx = c * (osx * inv_r + ux0) - sn * (osy * inv_r + uy0) + (cx - ogx) * inv_r - 0.5 - gx0
        my = sn * (osx * inv_r + ux0) + c * (osy * inv_r + uy0) + (cy - ogy) * inv_r - 0.5 - gy0
        Mc = np.array(((c, sn, my), (-sn, c, mx)), dtype=np.float64)
        src = arr if cropped else np.ascontiguousarray(arr[bx0:bx1, by0:by1])
        flag = cv2.INTER_NEAREST if nearest else cv2.INTER_LINEAR
        if src.dtype == np.int32:
            warped = cv2.warpAffine(src.astype(np.float32), Mc, (gy1 - gy0, gx1 - gx0), flags=flag,
                                    borderMode=cv2.BORDER_CONSTANT, borderValue=0.0).astype(np.int32)
        else:
            warped = cv2.warpAffine(src, Mc, (gy1 - gy0, gx1 - gx0), flags=flag,
                                    borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        return gx0, gx1, gy0, gy1, warped

    def _cov_source_data(self, meta):
        """Retourne (src_c, src_t, cbox, t_stamp, cropped) depuis un descripteur _cov_src, ou None."""
        kind, ref, origin, C, t_stamp = meta
        if kind == "own":
            g = self.submaps.all[ref].grid
            if not g.is_compacted:
                cbox = _used_box(g._cov_cls) if g._cov_cls is not None else None
                if cbox is None:
                    return None
                return g._cov_cls, g._cov_t, cbox, 0, False
            cc = g.cov_crop()
            if cc is None:
                return None
            cbox, src_c = cc
            tc = g.cov_t_crop()
            if tc is None:
                src_t = None
            elif tc[0] == cbox:
                src_t = tc[1]
            else:
                tb0, tb1, tb2, tb3 = tc[0]
                cb0, cb1, cb2, cb3 = cbox
                src_t = np.zeros(src_c.shape, tc[1].dtype)
                ox0, oy0 = max(tb0, cb0), max(tb2, cb2)
                ox1, oy1 = min(tb1, cb1), min(tb3, cb3)
                if ox1 > ox0 and oy1 > oy0:
                    src_t[ox0 - cb0:ox1 - cb0, oy0 - cb2:oy1 - cb2] = \
                        tc[1][ox0 - tb0:ox1 - tb0, oy0 - tb2:oy1 - tb2]
            return src_c, src_t, cbox, 0, True
        r = self.remote.get(ref)
        src_c, cbox = self._remote_cov(r) if r is not None else (None, None)
        if src_c is None:
            return None
        return src_c, None, cbox, t_stamp, True

    def _other_cov_roi(self, skip_key, cgx0, cgx1, cgy0, cgy1):
        """Couverture globale (cov_cls, cov_t) sur la ROI en excluant `skip_key`."""
        cw, ch = cgx1 - cgx0, cgy1 - cgy0
        out_c = np.zeros((cw, ch), np.uint8)
        out_t = np.zeros((cw, ch), np.int32)
        cr = self.p.res * COV_SCALE
        for key, (meta, gb) in self._cov_src.items():
            if key == skip_key or gb is None:
                continue
            if not (gb[0] < cgx1 and cgx0 < gb[1] and gb[2] < cgy1 and cgy0 < gb[3]):
                continue
            data = self._cov_source_data(meta)
            if data is None:
                continue
            src_c, src_t, cbox, t_stamp, cropped = data
            _, _, origin, C, _ = meta
            pc = self._project_patch(src_c, origin, C, cbox, cr, self.grid.origin, self.cov_cls.shape,
                                     cropped=cropped, nearest=True)
            if pc is None:
                continue
            ax0, ax1, ay0, ay1, w_c = pc
            ix0, iy0 = max(ax0, cgx0), max(ay0, cgy0)
            ix1, iy1 = min(ax1, cgx1), min(ay1, cgy1)
            if ix1 <= ix0 or iy1 <= iy0:
                continue
            sub_c = w_c[ix0 - ax0:ix1 - ax0, iy0 - ay0:iy1 - ay0]
            dst_c = out_c[ix0 - cgx0:ix1 - cgx0, iy0 - cgy0:iy1 - cgy0]
            np.maximum(dst_c, sub_c, out=dst_c)
            dst_t = out_t[ix0 - cgx0:ix1 - cgx0, iy0 - cgy0:iy1 - cgy0]
            if src_t is not None:
                pt = self._project_patch(src_t, origin, C, cbox, cr, self.grid.origin, self.cov_cls.shape,
                                         cropped=cropped, nearest=True)
                if pt is not None:
                    bx0, bx1, by0, by1, w_t = pt
                    tx0, ty0 = max(bx0, cgx0), max(by0, cgy0)
                    tx1, ty1 = min(bx1, cgx1), min(by1, cgy1)
                    if tx1 > tx0 and ty1 > ty0:
                        sub_t = w_t[tx0 - bx0:tx1 - bx0, ty0 - by0:ty1 - by0]
                        dt = out_t[tx0 - cgx0:tx1 - cgx0, ty0 - cgy0:ty1 - cgy0]
                        np.maximum(dt, sub_t, out=dt)
            elif t_stamp > 0:
                m = sub_c >= COV_SEM
                if m.any():
                    dst_t[m] = np.maximum(dst_t[m], t_stamp)
        return out_c, out_t

    def _has_novelty(self, s, t: int, record: bool = False) -> bool:
        """Vrai si la sous-carte `s` apporte de la nouveauté par rapport au reste de la carte globale :
        nouvelles cases connues (au-delà de 6 px), flip mur<->libre (porte ouverte, borné sur mur fantôme),
        nouvelle couverture ou rafraîchissement cov_t."""
        p = self.p
        if s.grid.is_compacted:
            lc = s.grid.L_crop()
            if lc is None:
                return False
            box, q, scale = lc
            crop_f32 = _decode_crop(q, scale, box)
        else:
            box = _used_box(s.grid._L)
            if box is None:
                return False
            crop_f32 = s.grid._L[box[0]:box[1], box[2]:box[3]]
        C = self._correction(s)
        proj = self._project_patch(crop_f32, s.grid.origin, C, box, p.res, self.grid.origin, self._sum.shape,
                                   cropped=True, nearest=False)
        if proj is None:
            return False
        gx0, gx1, gy0, gy1, L_g = proj
        old = self._rend.get(s.id)
        if old is not None and old["L"] is not None:
            other_sum = self._sum[gx0:gx1, gy0:gy1].copy()
            oproj = self._project_patch(old["L"], s.grid.origin, old["C"], old["box"], p.res, self.grid.origin,
                                        self._sum.shape, cropped=True, nearest=False)
            if oproj is not None:
                ax0, ax1, ay0, ay1, o_p = oproj
                ix0, iy0 = max(ax0, gx0), max(ay0, gy0)
                ix1, iy1 = min(ax1, gx1), min(ay1, gy1)
                if ix1 > ix0 and iy1 > iy0:
                    other_sum[ix0 - gx0:ix1 - gx0, iy0 - gy0:iy1 - gy0] -= \
                        o_p[ix0 - ax0:ix1 - ax0, iy0 - ay0:iy1 - ay0]
        else:
            other_sum = self._sum[gx0:gx1, gy0:gy1]

        s_known = np.abs(L_g) > 0.5
        if s_known.any():
            o_known = np.abs(other_sum) > 0.5
            new_known = s_known & ~o_known
            n_new = int(new_known.sum())
            if n_new >= 800:
                return True
            if n_new >= 25:
                far_new = new_known & (cv2.dilate(o_known.astype(np.uint8), _DILATE_NEW) == 0)
                if int(far_new.sum()) >= 25:
                    return True
        s_wall = L_g > p.lo_occ
        o_wall = other_sum > p.lo_occ
        open_cand = (L_g < -1.0) & o_wall
        if int(open_cand.sum()) >= 4:
            real_open = open_cand & (cv2.dilate(s_wall.astype(np.uint8), _DILATE_SHIFT) == 0)
            if int(real_open.sum()) >= 4:
                n_cc, lab, st, _ = cv2.connectedComponentsWithStats(real_open.astype(np.uint8), connectivity=8)
                keep_mask = None
                for c in range(1, n_cc):
                    if st[c, cv2.CC_STAT_AREA] >= 4:
                        keep_mask = (lab == c) if keep_mask is None else (keep_mask | (lab == c))
                if keep_mask is not None:
                    ix, iy = np.nonzero(keep_mask)
                    bx = ((gx0 + ix) >> 2).tolist()
                    by = ((gy0 + iy) >> 2).tolist()
                    seen = self._open_seen
                    fresh_n = 0
                    fresh_keys = set()
                    for k in zip(bx, by):
                        ent = seen.get(k)
                        if ent is None or t - ent[0] > 600 or len(ent[1]) < 2 or s.id in ent[1]:
                            fresh_n += 1
                            fresh_keys.add(k)
                    if fresh_n >= 4:
                        if record:
                            for k in fresh_keys:
                                ent = seen.get(k)
                                if ent is None or t - ent[0] > 600:
                                    seen[k] = [t, {s.id}]
                                else:
                                    ent[1].add(s.id)
                        return True
        close_cand = s_wall & (other_sum < -0.5)
        if int(close_cand.sum()) >= 12:
            real_close = close_cand & (cv2.dilate(o_wall.astype(np.uint8), _DILATE_SHIFT) == 0)
            if int(real_close.sum()) >= 12:
                return True

        # Couverture 6 px : nouvelles zones COV_SEM / COV_BODY ou rafraîchissement de cov_t (> 600 pas)
        if s.grid.has_cov:
            if not s.grid.is_compacted:
                cbox = _used_box(s.grid._cov_cls)
                src_c = s.grid._cov_cls[cbox[0]:cbox[1], cbox[2]:cbox[3]] if cbox is not None else None
            else:
                cc = s.grid.cov_crop()
                cbox, src_c = (cc[0], cc[1]) if cc is not None else (None, None)
            if src_c is not None:
                cr = p.res * COV_SCALE
                cproj = self._project_patch(src_c, s.grid.origin, C, cbox, cr, self.grid.origin, self.cov_cls.shape,
                                            cropped=True, nearest=True)
                if cproj is not None:
                    cgx0, cgx1, cgy0, cgy1, c_g = cproj
                    if s.id in self._cov_src:
                        other_c, other_t = self._other_cov_roi(s.id, cgx0, cgx1, cgy0, cgy1)
                    else:
                        other_c = self.cov_cls[cgx0:cgx1, cgy0:cgy1]
                        other_t = self.cov_t[cgx0:cgx1, cgy0:cgy1]
                    new_sem = (c_g >= COV_SEM) & (other_c < COV_SEM)
                    if int(new_sem.sum()) >= 30:
                        if int((new_sem & (cv2.dilate((other_c >= COV_SEM).astype(np.uint8), _DILATE_COV) == 0)).sum()) >= 20:
                            return True
                    new_body = (c_g == COV_BODY) & (other_c < COV_BODY)
                    if int(new_body.sum()) >= 30:
                        if int((new_body & (cv2.dilate((other_c == COV_BODY).astype(np.uint8), _DILATE_COV) == 0)).sum()) >= 20:
                            return True
                    if t > 600 and int(((c_g >= COV_SEM) & (other_c >= COV_SEM) & (other_t < t - 600)).sum()) >= 60:
                        return True
        return False

    def _finalize_submap(self, s, t: int) -> None:
        """Décide à la fermeture si une sous-carte est gardée/publiée, gardée pour boucles seulement, ou écartée."""
        if s.finalized:
            return
        s.finalized = True
        s.grid.compact()
        s.field.clear()
        already_pub = s.id in self._pub
        novel = True if already_pub else self._has_novelty(s, t, record=True)
        if novel or already_pub:
            s.redundant = False
            self._map_own.append(s)
            self._fin_dirty.append(s)
            self._fin_unpub.append(s)
            self.stats["sub_kept"] = self.stats.get("sub_kept", 0) + 1
            if getattr(s, "node", None) is not None:
                s.keep_loop = True
                self._loop_submaps.append(s)
            return
        s.redundant = True
        self._pub_ver[s.id] = ("fin",)
        old = self._rend.pop(s.id, None)
        if old is not None and old["L"] is not None:
            b = self._plaque(old["L"], s.grid.origin, old["C"], old["box"], -1.0, cropped=True)
            if b is not None:
                for o_d, _ in self._dirty.values():
                    o_d.append(b)
            self._render_key = None
        if s.id in self._cov_src:
            self._update_cov([(s.id, None, True)])
            self._render_key = None
        keep_loop = False
        if getattr(s, "node", None) is not None:
            a_s = compose(self._correction(s), s.anchor) if self.p.use_graph else s.anchor
            r2 = (0.5 * self.p.loop_radius) ** 2
            near = False
            for other in self._loop_submaps:
                a_o = compose(self._correction(other), other.anchor) if self.p.use_graph else other.anchor
                if (a_o[0] - a_s[0]) ** 2 + (a_o[1] - a_s[1]) ** 2 < r2:
                    near = True
                    break
            keep_loop = not near
        s.keep_loop = keep_loop
        if keep_loop:
            self._loop_submaps.append(s)
            self.stats["sub_loop_only"] = self.stats.get("sub_loop_only", 0) + 1
        else:
            if s.id not in self._xreg_mines:
                s.grid.clear_data()
            self.stats["sub_skip"] = self.stats.get("sub_skip", 0) + 1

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

    def _same_place(self, a, b) -> bool:
        """Correction assez proche de celle déjà plaquée pour ne pas replaquer la sous-carte : une fraction de case
        ne change rien d'utile et replaquer partout après chaque optimisation fait des pics de calcul (carte, route)."""
        p = self.p
        dx = a[0] - b[0]
        dy = a[1] - b[1]
        rm = p.render_move_px
        if dx * dx + dy * dy >= rm * rm:
            return False
        dth = (a[2] - b[2] + math.pi) % (2.0 * math.pi) - math.pi
        return abs(dth) < math.radians(p.render_turn_deg)

    def render_map(self) -> Grid:
        """Carte globale 3 px : assemblage des sous-cartes, chacune déplacée par la correction de son nœud d'ancrage.

        Incrémental : une sous-carte n'est replaquée que si son contenu ou sa correction a changé, et seulement sur son
        emprise ; son ancienne contribution est retirée. Le coût suit ce qui bouge, pas la taille de la carte.
        take_dirty(who) donne les boîtes de cases changées à chaque lecteur."""
        p = self.p
        t_now = self.traj[-1][0] if self.traj else 0
        self._drain_finished(t_now)
        key = (t_now, len(self.traj), self.remote_rev)
        if self._render_key == key:                          # déjà dessinée à ce pas : rien n'a changé depuis
            return self._render_out
        G = self.graph
        dirty = []
        cov_todo = []                                        # (source, descripteur ou None, a bougé)
        graph_changed = self._rend_graph_rev != self._graph_rev
        if graph_changed:
            own_iter = list(self._map_own) + list(self.submaps.active)
            self._fin_dirty.clear()
            self._rend_graph_rev = self._graph_rev
        else:
            own_iter = list(self._fin_dirty) + list(self.submaps.active)
            self._fin_dirty.clear()
        for s in own_iter:
            if s.redundant:
                continue
            a = getattr(s, "node", None)
            C = compose(G.nodes[a].x, inverse(G.nodes[a].local)) if (p.use_graph and a is not None) else np.zeros(3)
            old = self._rend.get(s.id)
            if old is not None and old["version"] == s.grid.version and self._same_place(old["C"], C):
                if s.finished and old["L"] is not None:
                    old["L"] = None
                continue
            if s.finished:
                lc = s.grid.L_crop()
                crop_f32 = None
                if old is not None:
                    if old["L"] is not None:
                        dirty.append(self._plaque(old["L"], s.grid.origin, old["C"], old["box"], -1.0, cropped=True))
                    elif lc is not None:
                        crop_f32 = _decode_crop(lc[1], lc[2], lc[0])
                        dirty.append(self._plaque(crop_f32, s.grid.origin, old["C"], old["box"], -1.0, cropped=True))
                if lc is None:
                    self._rend.pop(s.id, None)
                    continue
                box, q, scale = lc
                if crop_f32 is None:
                    crop_f32 = _decode_crop(q, scale, box)
                dirty.append(self._plaque(crop_f32, s.grid.origin, C, box, 1.0, cropped=True))
                if s.grid.has_cov:
                    moved = old is not None and not self._same_place(old["C"], C)
                    cov_todo.append((s.id, ("own", s.id, s.grid.origin, C.copy(), 0), moved))
                self._rend[s.id] = dict(version=s.grid.version, C=C.copy(), box=box, L=None)
            else:
                if old is not None:
                    dirty.append(self._plaque(old["L"], s.grid.origin, old["C"], old["box"], -1.0, cropped=True))
                L_act = s.grid._L
                box = _used_box(L_act)
                if box is None:
                    continue
                crop = np.ascontiguousarray(L_act[box[0]:box[1], box[2]:box[3]])
                dirty.append(self._plaque(crop, s.grid.origin, C, box, 1.0, cropped=True))
                if s.grid.has_cov:
                    moved = old is not None and not self._same_place(old["C"], C)
                    cov_todo.append((s.id, ("own", s.id, s.grid.origin, C.copy(), 0), moved))
                self._rend[s.id] = dict(version=s.grid.version, C=C.copy(), box=box, L=crop)
        xreg_changed = self._rend_xreg_rev != self._xreg_rev
        if self.xreg and (xreg_changed or graph_changed):
            self._index_offsets()
            rem_iter = list(self.remote.keys())
        else:
            if xreg_changed:
                self._index_offsets()
            rem_iter = list(self._remote_dirty)
        self._remote_dirty.clear()
        self._rend_xreg_rev = self._xreg_rev
        rdirty = []
        for k in rem_iter:                                   # sous-cartes des autres drones modifiées
            r = self.remote.get(k)
            if r is None or r["q"] is None or r["C"] is None:
                continue
            C, w = self.remote_placement(k)
            old = self._rend.get(("r",) + k)
            if old is not None and old["q"] is r["q"] and old["w"] == w and self._same_place(old["C"], C):
                continue
            same_q = old is not None and old["q"] is r["q"]
            new_crop = None
            if old is not None:                               # retirer ce qui avait été plaqué (sans crop en cache)
                old_crop = _decode_crop(old["q"], old["scale"], old["box"])
                rdirty.append(self._plaque(old_crop, old["origin"], old["C"], old["box"], -old["w"], cropped=True))
                if same_q:
                    new_crop = old_crop
            if w > 0:
                if new_crop is None:
                    new_crop = _decode_crop(r["q"], r.get("scale", 0.1), r["box"])
                rdirty.append(self._plaque(new_crop, r["origin"], C, r["box"], w, cropped=True))
            moved = old is not None and (old["w"] != w or not self._same_place(old["C"], C))
            if w > 0 and r.get("cov_q") is not None:
                t_scan = r.get("scan_t", -1)
                t_stamp = int(t_scan if t_scan is not None and t_scan >= 0 else r.get("C_t", 0)) + 1
                cov_todo.append((("r",) + k, ("rem", k, r["origin"], np.array(C, float), t_stamp), moved))
            else:
                cov_todo.append((("r",) + k, None, True))     # plus plaquée : effacer son empreinte
            self._rend[("r",) + k] = dict(C=np.array(C, float), q=r["q"], scale=r.get("scale", 0.1),
                                          box=r["box"], origin=r["origin"], w=w)
        if cov_todo:
            self._update_cov(cov_todo)
        out = Grid(self.grid.origin, self.grid.shape, p, alloc_hits=False, empty_L=True)
        np.clip(self._sum, p.lo_min, p.lo_max, out=out.L)
        own = [d for d in dirty if d is not None]
        rem = [d for d in rdirty if d is not None]
        self._watch_openings(out.L, t_now, own + rem)                              # portes ouvertes
        iso_d = self.isolated.apply(out.L, self.grid.origin, p.res, p.lo_occ,      # petits groupes en doute
                                    cov_cls=self.cov_cls, cov_t=self.cov_t, t=t_now)
        bod_d = self._hide_bodies(out.L)                                           # blessés et drones suivis
        if iso_d:
            own.extend(d for d in iso_d if d is not None)
        if bod_d:
            own.extend(d for d in bod_d if d is not None)
        if not self._dirty:
            self._dirty["route"] = ([], [])
        for o, r in self._dirty.values():
            o += own
            r += rem
        self._render_key, self._render_out = key, out
        return out

    def take_dirty(self, split: bool = False, who: str = "route"):
        """Boîtes changées depuis le dernier appel du lecteur `who` (la route, la sémantique...). `split` : (par mes
        sous-cartes, par des sous-cartes reçues) ; sinon toutes ensemble. Le premier appel d'un lecteur rend None :
        il n'a rien suivi jusque-là, il doit tout relire."""
        if who not in self._dirty:
            self._dirty[who] = ([], [])
            return (None, None) if split else None
        own, rem = self._dirty[who]
        self._dirty[who] = ([], [])
        return (own, rem) if split else own + rem

    def _update_cov(self, todo) -> None:
        """Couche couverture globale : plaque les sources changées. Une source qui a bougé (correction de boucle,
        poids) ou disparu laisse sa vieille boîte (ROI) : effacée, puis toutes les sources qui la recoupent y sont
        replaquées. Hors boucle (aucune ROI), simple fusion par maximum : rien à refaire."""
        roi = []
        for key, meta, moved in todo:
            old = self._cov_src.get(key)
            if moved and old is not None and old[1] is not None:
                roi.append(old[1])
            if meta is None:
                self._cov_src.pop(key, None)
            else:
                self._cov_src[key] = (meta, None)
        for gx0, gx1, gy0, gy1 in roi:
            self.cov_cls[gx0:gx1, gy0:gy1] = 0
            self.cov_t[gx0:gx1, gy0:gy1] = 0
        redo = {key for key, meta, _ in todo if meta is not None}
        if roi:
            for key, (meta, gb) in self._cov_src.items():
                if gb is not None and any(gb[0] < b[1] and b[0] < gb[1] and gb[2] < b[3] and b[2] < gb[3]
                                          for b in roi):
                    redo.add(key)
        for key in redo:
            meta = self._cov_src[key][0]
            data = self._cov_source_data(meta)
            if data is None:
                gb = None
            else:
                src_c, src_t, cbox, t_stamp, cropped = data
                _, _, origin, C, _ = meta
                gb = self._plaque_cov(src_c, src_t, origin, C, cbox, t_stamp, cropped)
            self._cov_src[key] = (meta, gb)

    def body_visited(self, xy, since_t: int = 0) -> bool:
        """Un corps de drone (moi ou une sous-carte reçue) a traversé la case couverture 6 px qui contient xy.
        since_t > 0 : et cette case a été vue depuis (cov_t est le dernier pas vu à portée sémantique OU traversé,
        pas le pas de la traversée : borne lâche)."""
        r = self.p.res * COV_SCALE
        i = int((float(xy[0]) - float(self.grid.origin[0])) // r)
        j = int((float(xy[1]) - float(self.grid.origin[1])) // r)
        W, H = self.cov_cls.shape
        if not (0 <= i < W and 0 <= j < H) or self.cov_cls[i, j] != COV_BODY:
            return False
        return since_t <= 0 or int(self.cov_t[i, j]) > since_t

    def _plaque_cov(self, cov_cls, cov_t, origin_s, C, cbox, t_stamp: int = 0, cropped: bool = False):
        """Fusionne (par maximum) la couche couverture 6 px d'une sous-carte (classe + dernier pas) dans la globale ;
        renvoie la boîte globale (gx0, gx1, gy0, gy1) touchée, ou None."""
        if cbox is None:
            return None
        bx0, bx1, by0, by1 = cbox
        if bx1 <= bx0 or by1 <= by0:
            return None
        inv_r = 1.0 / (self.p.res * COV_SCALE)
        ogx, ogy = float(self.grid.origin[0]), float(self.grid.origin[1])
        osx, osy = float(origin_s[0]), float(origin_s[1])
        cx, cy, cth = float(C[0]), float(C[1]), float(C[2])
        W, H = self.cov_cls.shape
        if abs(cth) < 1e-6:
            ox_f = (osx + cx - ogx) * inv_r + bx0
            oy_f = (osy + cy - ogy) * inv_r + by0
            ox_i, oy_i = int(round(ox_f)), int(round(oy_f))
            if abs(ox_f - ox_i) < 1e-3 and abs(oy_f - oy_i) < 1e-3:
                gx0, gy0 = max(ox_i, 0), max(oy_i, 0)
                gx1, gy1 = min(ox_i + (bx1 - bx0), W), min(oy_i + (by1 - by0), H)
                if gx1 <= gx0 or gy1 <= gy0:
                    return None
                sx0, sy0 = gx0 - ox_i, gy0 - oy_i
                sx1, sy1 = gx1 - ox_i, gy1 - oy_i
                src_c = cov_cls[sx0:sx1, sy0:sy1] if cropped else cov_cls[bx0 + sx0:bx0 + sx1, by0 + sy0:by0 + sy1]
                dst_c = self.cov_cls[gx0:gx1, gy0:gy1]
                np.maximum(dst_c, src_c, out=dst_c)
                dst_t = self.cov_t[gx0:gx1, gy0:gy1]
                if cov_t is not None:
                    src_t = cov_t[sx0:sx1, sy0:sy1] if cropped else cov_t[bx0 + sx0:bx0 + sx1, by0 + sy0:by0 + sy1]
                    np.maximum(dst_t, src_t, out=dst_t)
                elif t_stamp > 0:
                    m = src_c >= COV_SEM
                    if m.any():
                        dst_t[m] = np.maximum(dst_t[m], t_stamp)
                return (gx0, gx1, gy0, gy1)
        c, sn = math.cos(cth), math.sin(cth)
        tx0 = (c * osx - sn * osy + cx - ogx) * inv_r - 0.5
        ty0 = (sn * osx + c * osy + cy - ogy) * inv_r - 0.5
        ux0, ux1, uy0, uy1 = bx0 + 0.5, bx1 + 0.5, by0 + 0.5, by1 + 0.5
        gx_a, gx_b = c * ux0 - sn * uy0 + tx0, c * ux1 - sn * uy0 + tx0
        gx_c, gx_d = c * ux0 - sn * uy1 + tx0, c * ux1 - sn * uy1 + tx0
        gy_a, gy_b = sn * ux0 + c * uy0 + ty0, sn * ux1 + c * uy0 + ty0
        gy_c, gy_d = sn * ux0 + c * uy1 + ty0, sn * ux1 + c * uy1 + ty0
        gx0 = max(int(math.floor(min(gx_a, gx_b, gx_c, gx_d))) - 1, 0)
        gy0 = max(int(math.floor(min(gy_a, gy_b, gy_c, gy_d))) - 1, 0)
        gx1 = min(int(math.ceil(max(gx_a, gx_b, gx_c, gx_d))) + 2, W)
        gy1 = min(int(math.ceil(max(gy_a, gy_b, gy_c, gy_d))) + 2, H)
        if gx1 <= gx0 or gy1 <= gy0:
            return None
        mx = c * (osx * inv_r + ux0) - sn * (osy * inv_r + uy0) + (cx - ogx) * inv_r - 0.5 - gx0
        my = sn * (osx * inv_r + ux0) + c * (osy * inv_r + uy0) + (cy - ogy) * inv_r - 0.5 - gy0
        Mc = np.array(((c, sn, my), (-sn, c, mx)), dtype=np.float64)
        src_c = cov_cls if cropped else np.ascontiguousarray(cov_cls[bx0:bx1, by0:by1])
        w_cls = cv2.warpAffine(src_c, Mc, (gy1 - gy0, gx1 - gx0), flags=cv2.INTER_NEAREST,
                               borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        dst_c = self.cov_cls[gx0:gx1, gy0:gy1]
        np.maximum(dst_c, w_cls, out=dst_c)
        dst_t = self.cov_t[gx0:gx1, gy0:gy1]
        if cov_t is not None:
            src_t = cov_t if cropped else np.ascontiguousarray(cov_t[bx0:bx1, by0:by1])
            w_t = cv2.warpAffine(src_t.astype(np.float32), Mc, (gy1 - gy0, gx1 - gx0), flags=cv2.INTER_NEAREST,
                                 borderMode=cv2.BORDER_CONSTANT, borderValue=0.0).astype(np.int32)
            np.maximum(dst_t, w_t, out=dst_t)
        elif t_stamp > 0:
            m = w_cls >= COV_SEM
            if m.any():
                dst_t[m] = np.maximum(dst_t[m], t_stamp)
        return (gx0, gx1, gy0, gy1)


    def _plaque(self, L, origin_s, C, box, w, cropped: bool = False):
        """Ajoute w x (sous-carte L, cases box, déplacée par C) à la somme globale ; renvoie la boîte touchée."""
        r = self.p.res
        inv_r = 1.0 / r
        ogx, ogy = float(self.grid.origin[0]), float(self.grid.origin[1])
        osx, osy = float(origin_s[0]), float(origin_s[1])
        cx, cy, cth = float(C[0]), float(C[1]), float(C[2])
        bx0, bx1, by0, by1 = box
        W, H = self._sum.shape
        # chemin rapide exact : rotation nulle et translation entière en cases (sous-cartes locales et GPS)
        if abs(cth) < 1e-6:
            ox_f = (osx + cx - ogx) * inv_r + bx0
            oy_f = (osy + cy - ogy) * inv_r + by0
            ox_i = int(round(ox_f))
            oy_i = int(round(oy_f))
            if abs(ox_f - ox_i) < 1e-4 and abs(oy_f - oy_i) < 1e-4:
                sw, sh = bx1 - bx0, by1 - by0
                gx0 = max(ox_i, 0)
                gy0 = max(oy_i, 0)
                gx1 = min(ox_i + sw, W)
                gy1 = min(oy_i + sh, H)
                if gx1 <= gx0 or gy1 <= gy0:
                    return None
                sx0, sy0 = gx0 - ox_i, gy0 - oy_i
                sx1, sy1 = gx1 - ox_i, gy1 - oy_i
                src_s = L[sx0:sx1, sy0:sy1] if cropped else L[bx0 + sx0:bx0 + sx1, by0 + sy0:by0 + sy1]
                if w == 1.0:
                    self._sum[gx0:gx1, gy0:gy1] += src_s
                elif w == -1.0:
                    self._sum[gx0:gx1, gy0:gy1] -= src_s
                else:
                    self._sum[gx0:gx1, gy0:gy1] += w * src_s
                return (gx0, gx1, gy0, gy1)
        c, sn = math.cos(cth), math.sin(cth)
        # case de la sous-carte (u, v) -> case globale : u_g = A (u + 0.5) + (A origin_s + C - o_g) / r - 0.5
        tx0 = (c * osx - sn * osy + cx - ogx) * inv_r - 0.5
        ty0 = (sn * osx + c * osy + cy - ogy) * inv_r - 0.5
        ux0, ux1, uy0, uy1 = bx0 + 0.5, bx1 + 0.5, by0 + 0.5, by1 + 0.5
        gx_a = c * ux0 - sn * uy0 + tx0
        gx_b = c * ux1 - sn * uy0 + tx0
        gx_c = c * ux0 - sn * uy1 + tx0
        gx_d = c * ux1 - sn * uy1 + tx0
        gy_a = sn * ux0 + c * uy0 + ty0
        gy_b = sn * ux1 + c * uy0 + ty0
        gy_c = sn * ux0 + c * uy1 + ty0
        gy_d = sn * ux1 + c * uy1 + ty0
        gx0 = max(int(math.floor(min(gx_a, gx_b, gx_c, gx_d))) - 1, 0)
        gy0 = max(int(math.floor(min(gy_a, gy_b, gy_c, gy_d))) - 1, 0)
        gx1 = min(int(math.ceil(max(gx_a, gx_b, gx_c, gx_d))) + 2, W)
        gy1 = min(int(math.ceil(max(gy_a, gy_b, gy_c, gy_d))) + 2, H)
        if gx1 <= gx0 or gy1 <= gy0:
            return None
        # cv2 travaille en (colonne, ligne) = (iy, ix) : Mc = P M P
        mx = c * (osx * inv_r + ux0) - sn * (osy * inv_r + uy0) + (cx - ogx) * inv_r - 0.5 - gx0
        my = sn * (osx * inv_r + ux0) + c * (osy * inv_r + uy0) + (cy - ogy) * inv_r - 0.5 - gy0
        Mc = np.array(((c, sn, my), (-sn, c, mx)), dtype=np.float64)
        src = L if cropped else np.ascontiguousarray(L[bx0:bx1, by0:by1])
        warped = cv2.warpAffine(src, Mc, (gy1 - gy0, gx1 - gx0), flags=cv2.INTER_LINEAR,
                                borderMode=cv2.BORDER_CONSTANT, borderValue=0.0)
        if w == 1.0:
            self._sum[gx0:gx1, gy0:gy1] += warped
        elif w == -1.0:
            self._sum[gx0:gx1, gy0:gy1] -= warped
        else:
            self._sum[gx0:gx1, gy0:gy1] += w * warped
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
