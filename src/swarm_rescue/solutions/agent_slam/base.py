"""La base de l'agent : pose et carte (slam.py), route et conduite (motion.py). Ce qui décide où aller se branche dessus.

À chaque pas :
    pose = nav.update(frame)                      # SLAM
    if nav.due(t):  nav.replan(frame.carrying)    # carte 3 px -> grille de route, coût vers partout
                    nav.set_goal(point)           # ou nav.frontiers() pour explorer
    fwd, lat = nav.command(frame)                 # contrôleur prédictif : route, vitesse et sécurité (control.py)
"""
from __future__ import annotations

import math
import os
import time

import numpy as np

from .config import ACC, ACC_CARRY, CARRIER_MATCH_R, DRONE_R, WOUNDED_R, Params
from . import curve
from .carry_side import route_dir
from .control import SAFE, drive
from .pilots import PILOTS, DriveIn, face_motion, lane, push_default
from . import forces, guard
from .gridmap import mask_rescue
from .route import CELL, RoutePlanner
from .tracks import DRONE, WOUNDED
from .slam import Frame, Slam

PLAN_PERIOD = 5

# Les deux modes de conduite ; la couche du dessus choisit (nav.mode), la base ne décide pas.
MODES = {
    "libre": dict(v_cap=None, stop_before_unseen=False, drone_margin=0.0),   # zone connue, sûr d'y être seul
    "decouverte": dict(v_cap=None, stop_before_unseen=True, drone_margin=0.0),   # inconnu, sûr d'être seul
    "prudent": dict(v_cap=6.0, stop_before_unseen=True, drone_margin=12.0),  # inconnu, ou autres drones possibles
}


BEND_END = 60.0          # px du but : plus d'écart de route
MATE_R = 75.0            # px : l'aide choisie est le drone le plus proche de mon blessé, à moins de ça (attente à 70 px)


class Navigator:
    def __init__(self, size_area, params: Params | None = None, controller: str = "ancien"):
        """controller : « ancien » (suivi + filtre, motion.py), « courbe » (curve.py) ou « mpc » (prédictif,
        control.py : le plus rapide, mais 6 à 10 ms/pas contre 0,3)."""
        self.controller = controller
        self.p = params or Params()
        self.slam = Slam(size_area, self.p)
        g = self.slam.grid
        self.planner = RoutePlanner(g.origin, g.shape, self.p.lo_occ)
        self.planner.margin = SAFE - DRONE_R if controller == "mpc" else 2.0
        # « pilotes » : la couche par défaut (évitement, poussée, sécurité) au-dessus d'un pilote de suivi choisi
        # selon la situation (pilots.py) : porteur si un blessé est tenu, sprint si self.fast, rapide sinon.
        self.pilots = {k: c() for k, c in PILOTS.items()}
        self.pilot_force = os.environ.get("SLAM_PILOT") or None   # pilote imposé sans blessé (bancs, vidéos)
        self.fast = False                 # « aller vite » : grands trajets en zone connue (sprint)
        self.pilot = None                 # nom du pilote du dernier pas
        self.pilot_rot = None             # rotation voulue par le pilote (porteur), sinon None
        self.held = False                 # un autre drone m'enlève plus de la moitié de ma marche ce pas (forces.py)
        self.kind = "explore"             # ce que je fais : force avec laquelle je tiens ma route (forces.DRIVE)
        self.bend = np.zeros(2)           # écart de ma route, dû aux murs vus (forces.bend)
        self.mate = False                 # j'ai une aide (pair.py) : le drone près de mon blessé ne me repousse pas
        self.tr_dbg = None                # trace des bouchons du dernier pas (voir _command_pilots), mesure seulement
        self.load_off = 0.0               # rad : blessé tenu par rapport au cap (handling.Hand.off)
        self.load = None                  # pilots.Load du blessé tenu (posé par Hand à la saisie), pour le porteur
        self.carry_side = "devant"        # côté du blessé tenu (Hand, carry_side.py) : devant -> porteur, sinon remorque
        self.carry_flip = 0               # bascule : sens de rotation du cap
        self.pair = False                 # blessé porté à deux (binôme accroché) : profil de vitesse à deux
        self.mode = "libre"
        self.forces = os.environ.get("SLAM_FORCES", "1") != "0"   # drones et murs vus (forces.py) ; 0 : coupé (essais)
        self.file = os.environ.get("SLAM_FILE", "1") != "0"       # file de drones (forces.follow) ; 0 : coupée (essais)
        self.alone = True                 # pas dans un binôme (pair.py) : un porteur et son aide ne font pas la file entre eux
        self.bodies: list = []            # blessés suivis [position, dernier pas] : la route les contourne
        self.traj = self._smoothed = None  # trajectoire courbe (contrôleur « courbe »)
        self.scans = guard.Scans()        # lidar débruité du dernier frein
        self._scanned = (None, None)      # impacts du pas : (pas, _scan)
        self.pose = None
        self.pos = None
        self.goal = None
        self.path = None
        self._exit_path = (-10 ** 9, None)   # sortie d'une zone interdite sans but : (pas du calcul, route)
        self._last_plan = -10 ** 9
        self.time_ms: dict = {}

    def _lap(self, name, t0):
        now = time.perf_counter()
        self.time_ms[name] = self.time_ms.get(name, 0.0) + 1e3 * (now - t0)
        return now

    def update(self, f: Frame):
        t0 = time.perf_counter()
        self.pose = self.slam.step(f)
        if self.pose is not None:
            self.pos = np.array((self.pose.x, self.pose.y))
            self.bodies = [[k.at(f.t), k.t] for k in self.slam.tracker.wounded(f.t)]   # (celui que je porte n'est
                                                                                         # plus une piste : Hand)
        self._lap("slam", t0)
        return self.pose

    def due(self, t) -> bool:
        return self.path is None or t - self._last_plan >= PLAN_PERIOD

    def period_over(self, t) -> bool:
        """Dernier calcul de route vieux de PLAN_PERIOD (due, sans l'urgence d'une route absente)."""
        return t - self._last_plan >= PLAN_PERIOD

    def planned(self, t) -> bool:
        return self._last_plan == t

    def request_replan(self, t, delay: int = 0) -> None:
        """Route (et décision du cerveau) refaites dans `delay` pas ; 0 : au prochain appel de due()."""
        self._last_plan = min(self._last_plan, t - PLAN_PERIOD + delay) if delay else -10 ** 9

    def request_replan_at(self, t_at: int) -> None:
        """Refaites au plus tard au pas `t_at`."""
        self._last_plan = min(self._last_plan, t_at - PLAN_PERIOD)

    def replan(self, t, carrying: bool) -> None:
        t0 = time.perf_counter()
        self._last_plan = t
        grid = self.slam.render_map()
        dirty = self.slam.take_dirty()
        t0 = self._lap("carte", t0)
        self.planner.set_bodies([b[0] for b in self.bodies          # sauf celui qu'on va chercher
                                 if self.goal is None or np.linalg.norm(b[0] - self.goal) > 45.0])
        self.planner.update(grid.L, dirty)
        self.planner.plan(self.pos, carrying)
        self._lap("route", t0)

    def clear_goal(self) -> None:
        self.goal = self.path = None

    def set_goal(self, target, radius: float = 60.0, sight: bool = False) -> bool:
        """Route vers `target`. False : aucune sans mur ni zone interdite ; la route d'avant n'est alors gardée que si elle
        est encore libre."""
        t0 = time.perf_counter()
        path = None
        for _ in range(2):                    # path() : None si un mur ou une zone neuve ferme la route ; un 2e essai
            found = self.planner.nearest_reachable(target, radius, sight=sight)
            path = None if found is None else self.planner.path(found[1])
            if found is None or path is not None:
                break
        if path is not None:
            self.goal = np.asarray(target, float).copy()
            self.path = path
        elif self.path is not None and self.planner.blocked(self.path, self.pos):
            self.clear_goal()
        self._lap("route", t0)
        return path is not None

    def leave_zone(self, t, carrying: bool):
        """Sans but, mais pris dans une zone interdite : route de sortie (planner.exit_path), refaite tous les PLAN_PERIOD
        pas ; None : rien à quitter."""
        if t - self._exit_path[0] >= PLAN_PERIOD:
            path = None
            if self.planner.L is not None and self.planner.near_zone(self.pos):
                if t - self._last_plan >= PLAN_PERIOD:
                    self.replan(t, carrying)
                path = self.planner.exit_path()
            self._exit_path = (t, path)
        return self._exit_path[1]

    def cost_to(self, target, radius: float = 60.0, sight: bool = False):
        found = self.planner.nearest_reachable(target, radius, sight=sight)
        return None if found is None else float(found[0] * CELL)

    def frontiers(self):
        t0 = time.perf_counter()
        out = self.planner.frontiers()
        self._lap("route", t0)
        return out

    def frontier_pieces(self, shadows=(), near=None, size=None, centre=None):
        """Frontières en morceaux, jugées sur l'inconnu derrière (frontiers.py)."""
        from .frontiers import pieces
        t0 = time.perf_counter()
        out = pieces(self.planner, shadows, near=near, size=size, centre=centre)
        self._lap("route", t0)
        return out

    def rotation(self) -> float:
        """Commande de rotation : avant du drone vers le sens de la marche , 0 à l'arrêt."""
        if self.pose is None:
            return 0.0
        if self.controller == "pilotes" and self.pilot_rot is not None:
            return self.pilot_rot
        pose = self.pose
        return face_motion((pose.vx, pose.vy), pose.theta, self.nose)     # Pose : vitesse en repère monde (Slam.step)

    @property
    def nose(self) -> bool:
        """Mon nez doit mener : je vais prendre un blessé (la pince est devant), ou j'en porte un."""
        return self.kind == "blesse" or self.load is not None

    def command(self, f: Frame, want=None, ignore=None):
        """-> (avant, latéral) souhaités, pas encore bornés : c'est le dernier frein (`guard`), à la sortie de l'agent, qui
        retire ce qu'un mur ou un drone refuse, puis borne. `want` : vitesse imposée (approche à vue) ; `ignore` : rayons du
        corps qu'on vise."""
        self.held = False
        fwd, lat = self._command(f, want, ignore)
        return float(fwd), float(lat)

    def guard(self, f: Frame, fwd, lat, rot, taking=None):
        """Dernier frein (guard.py), sur la commande finale du pas, d'où qu'elle vienne. -> (avant, latéral, rotation)
        taking : blessé porté que je suis en train de prendre. La pince demande le contact : il ne freine pas, son
        porteur si."""
        t0 = time.perf_counter()
        r = body = body_vel = free = soft = None
        c, s = math.cos(self.pose.theta), math.sin(self.pose.theta)
        R = np.array(((c, s), (-s, c)))                          # monde -> drone
        vel = R @ np.array((self.pose.vx, self.pose.vy))
        w = 0.0 if f.odom is None or not np.isfinite(f.odom[2]) else float(f.odom[2])
        if f.lidar is not None:
            others, P, hit, body, body_vel = self._scan(f)
            def on(points):
                m = np.zeros(len(hit), bool)
                for q in points:
                    m |= hit & (np.hypot(P[:, 0] - q[0], P[:, 1] - q[1]) < WOUNDED_R + 4.0)
                return m
            tr = self.slam.tracker
            soft = on(tr.carried_now)                            # blessé porté : son porteur est juste derrière
            free = mask_rescue(f.lidar, f.angles, f.sem)         # le centre et un blessé au sol : les toucher ne coûte rien,
            free |= on(q.pos for q in tr.seen(f.t) if q.kind == WOUNDED) & ~soft     # et la route les contourne déjà
            if taking is not None:
                edge = np.hypot(P[:, 0] - taking[0], P[:, 1] - taking[1]) - WOUNDED_R
                mine = hit & (edge < 10.0)
                for (disk, *_), _ in others:                     # un rayon est au corps dont il est le plus près
                    mine &= edge < np.hypot(P[:, 0] - disk[0][0], P[:, 1] - disk[0][1]) - DRONE_R
                free |= mine
            body_vel = body_vel @ R.T
            r = self.scans.step(f.t, f.lidar, f.angles, ~(body | soft | free), vel, w)
        u = guard.guard((fwd, lat, rot), vel, r, f.angles, free, soft, body, body_vel, w, self.load_off if f.carrying else None)
        if self.tr_dbg is not None:
            self.tr_dbg = self.tr_dbg[:3] + (math.hypot(u[0], u[1]),) + self.tr_dbg[4:]
        self._lap("conduite", t0)
        return float(u[0]), float(u[1]), float(u[2])

    def _command(self, f: Frame, want=None, ignore=None):
        t0 = time.perf_counter()
        pose = self.pose
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        vel = np.array((pose.vx, pose.vy))                       # Pose : vitesse en repère monde (Slam.step)
        m = MODES[self.mode]
        if self.controller == "courbe":
            return self._command_curve(f, pose, vel, m, want, ignore, t0)
        if self.controller in ("pilotes", "ancien"):             # « ancien » : le pilote ancien partout, même porté
            return self._command_pilots(f, pose, vel, m, want, ignore, t0)
        hits, radius = np.zeros((0, 2)), np.zeros(0)
        if f.lidar is not None:
            r = np.asarray(f.lidar, float)
            use = np.isfinite(r) & (r < 295.0)
            if ignore is not None:
                use &= ~ignore
            a = f.angles + pose.theta
            hits = self.pos + r[use, None] * np.stack((np.cos(a[use]), np.sin(a[use])), 1)
            radius = np.full(len(r), SAFE)
            for k, d, ang, _ in (f.sem if f.sem is not None else ()):
                if k == 3.0 and d > 0:                          # un autre drone : il bouge, plus de marge
                    da = np.abs((f.angles - ang + math.pi) % (2 * math.pi) - math.pi)
                    radius[da < math.atan2(20.0, d)] = SAFE + m["drone_margin"]
            radius = radius[use]
        seen = None
        if want is None and m["stop_before_unseen"] and self.path is not None and len(self.path) > 1:
            seen = self.planner.seen_ahead(self.path, self.pos)
        if want is None and self.path is None:
            want = np.zeros(2)
        u = drive(self.pos, vel, self.path, hits, f.carrying, m["v_cap"], seen, want, radius)
        self._lap("conduite", t0)
        return float(c * u[0] + s * u[1]), float(-s * u[0] + c * u[1])

    def _command_curve(self, f, pose, vel, m, want, ignore, t0):
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        R = np.array(((c, s), (-s, c)))                          # monde -> drone
        if want is None:
            want = np.zeros(2)
            if self.path is not None:
                if self._smoothed is not self.path:              # lissage refait quand la route change
                    self._smoothed = self.path
                    self.traj = curve.shape(self.path, self.planner.clear, self.planner.origin, CELL)
                vlim = curve.profile(self.traj, f.carrying, m["v_cap"])
                seen = self.planner.seen_ahead(self.traj, self.pos) if m["stop_before_unseen"] and len(self.traj) > 1 else None
                want = curve.follow(self.traj, vlim, self.pos, vel, f.carrying, seen)
        u = R @ curve.command(want, vel, f.carrying)
        if f.lidar is not None:
            u = curve.safety(u, R @ vel, f.lidar, f.angles, ignore, f.carrying)
        self._lap("conduite", t0)
        return float(u[0]), float(u[1])

    def _command_pilots(self, f, pose, vel, m, want, ignore, t0):
        if self.controller == "ancien":
            name = "ancien"
        else:
            if f.carrying:
                name = "porteur" if self.carry_side == "devant" else "remorque"
            else:
                name = self.pilot_force or ("sprint" if self.fast else "rapide")
        if name != self.pilot:
            self.pilots[name].reset()
            self.pilot = name
        pilot = self.pilots[name]
        path = self.path
        if path is None and want is None:
            path = self.leave_zone(f.t, f.carrying)
        seen = None
        if want is None and m["stop_before_unseen"] and self.path is not None and len(self.path) > 1:
            seen = self.planner.seen_ahead(self.path, self.pos)
        on_route = want is None and path is not None and len(path) > 1
        way = None                                               # sens de ma route, sans le raccord vers elle
        if on_route:
            ahead = lane(path)
            way = route_dir(ahead, ahead[0])
        if not on_route or float(np.linalg.norm(path[-1] - self.pos)) < BEND_END:
            self.bend = np.zeros(2)                              # près du but : le but lui-même, pas une route écartée
        s = DriveIn(pos=self.pos - self.bend, real=self.pos, theta=pose.theta, vel=vel, path=path, lidar=f.lidar,
                    angles=f.angles, ignore=ignore, soft=self.slam.tracker.on_wounded, carrying=f.carrying, want=want,
                    v_cap=m["v_cap"], seen=seen, clear=self.planner.clear, origin=self.planner.origin, cell=CELL,
                    load_off=self.load_off, load=self.load if f.carrying else None, t=f.t,
                    carry=self.carry_side, nose=self.nose, flip=self.carry_flip, pair=self.pair and f.carrying)
        v, rot = pilot.want(s)                                   # suivi de trajectoire
        v_pilot, rule = np.array(v, float), ""
        who = None
        if self.forces and self.file and on_route and self.alone:   # file : ma vitesse derrière un drone qui roule comme moi
            v = forces.follow(v, self.pos, ahead, self._scan(f)[0], ACC_CARRY if f.carrying else ACC)
        if self.forces:                                          # couche par défaut : les autres drones et les murs vus
            v, who, shift = self._forces(f, pose, vel, v, ignore, want is None, path, way)
            if on_route and float(np.linalg.norm(path[-1] - self.pos)) >= BEND_END:
                self.bend = forces.bend(self.bend, shift, way)
            rule = "F" if self.held else ""
        u = push_default(v, vel, f.carrying, self.pair and f.carrying)                   # poussée du défaut, pour tous
        # trace des bouchons (lue par perf/slam/bb.py, aucun effet sur la conduite) : vitesse voulue par le pilote,
        # après les forces, commande avant / après le dernier frein (`guard`), règle (F : un drone me retient), drone proche
        self.tr_dbg = (float(np.linalg.norm(v_pilot)), float(np.linalg.norm(v)), min(float(np.linalg.norm(u)), 1.0),
                       min(float(np.linalg.norm(u)), 1.0), rule, who)
        if os.environ.get("PILOT_DBG") and f.t % 10 == 0:
            print("PDBG", f.t, name, self.mode, "pos", np.round(self.pos).astype(int), "vel", np.round(vel, 2),
                  "want", None if want is None else np.round(want, 2), "path", None if self.path is None else
                  (len(self.path), np.round(self.path[-1]).astype(int)), "seen", seen, "v", np.round(v, 2),
                  "u", np.round(u, 2))
        self.pilot_rot = rot if name in ("porteur", "remorque") or want is None else None   # cap du pilote (sinon : marche)
        c, sn = math.cos(pose.theta), math.sin(pose.theta)
        self._lap("conduite", t0)
        return c * u[0] + sn * u[1], -sn * u[0] + c * u[1]               # borné par le dernier frein (guard)

    def _scan(self, f):
        """Ce que le lidar touche ce pas, une fois par pas. -> (drones vus [[disques], vitesse], impacts (monde), rayons à moins
        de 150 px, rayons posés sur un autre drone ou le blessé qu'il porte, vitesse (monde) de ce corps par rayon)."""
        if self._scanned[0] == f.t:
            return self._scanned[1]
        seen = [q for q in self.slam.tracker.tracks if q.kind == DRONE and not q.lost and f.t - q.t <= 3]
        others = [[[(q.at(f.t), DRONE_R)], q.vel] for q in seen]
        for c in self.slam.tracker.carried_now:                  # blessé porté : un disque de son porteur
            if others:
                o = min(others, key=lambda o: float(np.linalg.norm(o[0][0][0] - c)))
                if float(np.linalg.norm(o[0][0][0] - c)) < CARRIER_MATCH_R:
                    o[0].append((np.asarray(c, float), WOUNDED_R))
        P = hit = on_body = body_vel = None
        if f.lidar is not None:
            r = np.asarray(f.lidar, float)
            hit = np.isfinite(r) & (r < 150.0)
            a = f.angles + self.pose.theta
            P = self.pos + np.where(hit, r, 0.0)[:, None] * np.stack((np.cos(a), np.sin(a)), 1)
            on_body, body_vel = np.zeros(len(r), bool), np.zeros((len(r), 2))
            for disks, vo in others:
                for q, rq in disks:
                    on = hit & (np.hypot(P[:, 0] - q[0], P[:, 1] - q[1]) < rq + 6.0)
                    on_body |= on
                    body_vel[on] = vo
        self._scanned = (f.t, (others, P, hit, on_body, body_vel))
        return self._scanned[1]

    def _forces(self, f, pose, vel, v, ignore, on_route: bool, path=None, way=None):
        """path : la route suivie (self.path, ou la sortie d'une zone interdite, leave_zone) ; way : son sens. Forces des
        autres drones et des murs vus (forces.glide). -> (vitesse, drone le plus proche ou None, écart de route
        dû aux murs)."""
        path = self.path if path is None else path
        mine = [(self.pos, DRONE_R)]
        if f.carrying and self.load is not None:
            mine.append((self.load.center(self.pos, pose.theta), WOUNDED_R))
        others, P, hit, on_body, _ = self._scan(f)
        walls = None
        if P is not None:
            if on_route or ignore is None:                       # manœuvre au contact d'un corps : le filtre de sécurité seul
                wall = hit & ~on_body & (np.hypot(*(P - self.pos).T) < 80.0)
                if ignore is not None:                           # rayons sur le blessé visé ou le centre de secours
                    wall &= ~ignore
                if self.slam.tracker.on_wounded is not None:
                    wall &= ~self.slam.tracker.on_wounded
                walls = P[wall]
        near = others
        if self.mate and f.carrying and len(mine) > 1 and others:     # mon aide : elle vient au contact de mon blessé
            i = min(range(len(others)), key=lambda i: float(np.linalg.norm(others[i][0][0][0] - mine[1][0])))
            if float(np.linalg.norm(others[i][0][0][0] - mine[1][0])) < MATE_R:
                near = others[:i] + others[i + 1:]
        if f.carrying:
            left = None
            if path is not None and len(path) > 1:
                left = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
            k = forces.drive("binome" if self.pair else "porteur", left)
        else:
            kind = "repos" if on_route and path is None else self.kind
            if kind == "repos" and self.path is None and path is not None:
                kind = "retour"                                  # sans but, mais il sort d'une zone interdite : il avance
            k = forces.drive(kind)
        v, lost, shift = forces.glide(v, vel, k, mine, near, walls, way, ACC_CARRY if f.carrying else ACC,
                                       pose.theta)
        self.held = lost > 0.5
        who = min((o[0][0][0] for o in others), key=lambda q: float(np.linalg.norm(q - self.pos)), default=None)
        return v, who if self.held else None, shift

    def room(self, p) -> float:
        """Place libre autour de p (distance au mur, px ; grille de route)."""
        ix, iy = self.planner.cell(p)
        c = self.planner.clear
        if 0 <= ix < c.shape[0] and 0 <= iy < c.shape[1]:
            return float(c[ix, iy])
        return 1e3
