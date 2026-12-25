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

from .config import DRONE_R, Params
from . import curve
from .control import SAFE, drive
from .pilots import PILOTS, DriveIn, push_default, secure_default
from .avoid import follow_file, give_way, idle_push
from .route import CELL, RoutePlanner
from .tracks import DRONE
from .slam import Frame, Slam

PLAN_PERIOD = 5

# Les deux modes de conduite ; la couche du dessus choisit (nav.mode), la base ne décide pas.
MODES = {
    "libre": dict(v_cap=None, stop_before_unseen=False, drone_margin=0.0),   # zone connue, sûr d'y être seul
    "decouverte": dict(v_cap=None, stop_before_unseen=True, drone_margin=0.0),   # inconnu, sûr d'être seul
    "prudent": dict(v_cap=6.0, stop_before_unseen=True, drone_margin=12.0),  # inconnu, ou autres drones possibles
}


PARKED_NEAR = 20.0       # px : une piste de drone à moins de ça d'un garé annoncé, c'est lui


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
        self.queued = False               # la règle Q (file) me retient ce pas, derrière un drone qui va dans mon sens
        self.tr_dbg = None                # trace des bouchons du dernier pas (voir _command_pilots), mesure seulement
        self.load_off = 0.0               # rad : blessé tenu par rapport au cap (handling.Hand.off)
        self.load = None                  # pilots.Load du blessé tenu (posé par Hand à la saisie), pour le porteur
        self.carry_side = "devant"        # côté du blessé tenu (Hand, carry_side.py) : devant -> porteur, sinon remorque
        self.carry_flip = 0               # bascule : sens de rotation du cap
        self.pair = False                 # blessé porté à deux (binôme accroché) : profil de vitesse à deux
        self.mode = "libre"
        # Trafic entre drones (avoid.py) : Q « file » (ne pas coller un drone qui va dans mon sens) + glisser à droite
        # (give_way) qui voit aussi les blessés portés par les autres + poussée au repos.
        self.avoid = os.environ.get("SLAM_AVOID", "1") != "0"   # glisser à droite (avoid.give_way) ; SLAM_AVOID=0 : coupé
        self.follow = os.environ.get("SLAM_FILE", "1") != "0"   # Q « file » ; SLAM_FILE=0 : coupée
        self.gw_carried = os.environ.get("SLAM_GW_CARRIED", "1") != "0"   # give_way voit les blessés portés
        self.bodies: list = []            # blessés suivis [position, dernier pas] : la route les contourne
        self.parked: list = []            # drones garés (Body, quand je rentre) : pas des têtes de file (règle Q)
        self.traj = self._smoothed = None  # trajectoire courbe (contrôleur « courbe »)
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
        vx, vy = pose.vx, pose.vy                                # Pose : vitesse en repère monde (Slam.step)
        if math.hypot(vx, vy) < 1.5:
            return 0.0
        err = (math.atan2(vy, vx) - pose.theta + math.pi) % (2 * math.pi) - math.pi
        return float(np.clip(1.5 * err, -0.6, 0.6)) if abs(err) > 0.1 else 0.0

    def command(self, f: Frame, want=None, ignore=None, file: bool = True):
        """-> (avant, latéral), chacun dans [-1, 1] quel que soit le contrôleur (le simulateur refuse au-delà ; le passage
        monde -> drone d'un vecteur du disque unité peut dépasser 1 d'un arrondi). `want` : vitesse imposée (approche à
        vue) ; `ignore` : rayons du corps qu'on vise ; file=False : sans la règle Q (approche de place de parking : elle
        a sa propre répulsion, parking.magnet, et un garé n'est pas une tête de file)."""
        self.queued = False
        fwd, lat = self._command(f, want, ignore, file)
        return float(np.clip(fwd, -1.0, 1.0)), float(np.clip(lat, -1.0, 1.0))

    def _command(self, f: Frame, want=None, ignore=None, file: bool = True):
        t0 = time.perf_counter()
        pose = self.pose
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        vel = np.array((pose.vx, pose.vy))                       # Pose : vitesse en repère monde (Slam.step)
        m = MODES[self.mode]
        if self.controller == "courbe":
            return self._command_curve(f, pose, vel, m, want, ignore, t0)
        if self.controller in ("pilotes", "ancien"):             # « ancien » : le pilote ancien partout, même porté
            return self._command_pilots(f, pose, vel, m, want, ignore, t0, file)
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

    def _command_pilots(self, f, pose, vel, m, want, ignore, t0, file: bool = True):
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
        s = DriveIn(pos=self.pos, theta=pose.theta, vel=vel, path=path, lidar=f.lidar, angles=f.angles,
                    ignore=ignore, soft=self.slam.tracker.on_wounded, carrying=f.carrying, want=want,
                    v_cap=m["v_cap"], seen=seen, clear=self.planner.clear, origin=self.planner.origin, cell=CELL,
                    load_off=self.load_off, load=self.load if f.carrying else None, t=f.t,
                    carry=self.carry_side, flip=self.carry_flip, pair=self.pair and f.carrying)
        v, rot = pilot.want(s)                                   # suivi de trajectoire
        v_pilot, rule = np.array(v, float), ""
        who = None
        if self.avoid or self.follow:                            # couche par défaut : les autres drones
            seen_d = [q for q in self.slam.tracker.tracks if q.kind == DRONE and not q.lost and f.t - q.t <= 3]
            others = [(q.at(f.t), q.vel) for q in seen_d]
            resting = path is None and want is None and not f.carrying
            if resting:                                          # garé / idle : s'écarter doucement si un autre passe
                if others and float(np.linalg.norm(v)) < 0.3:
                    v = idle_push(self.pos, others, self.slam.tracker.carried_now, v)
                    rule = "P" if float(np.linalg.norm(v)) > 0.3 else ""
            elif self.follow and file and others:                # Q « file »
                v, who = follow_file(self.pos, v, [(q.at(f.t), q.vel, q.heading, q.heading_t) for q in seen_d
                                                       if not self._is_parked(q.at(f.t))], f.t)
                rule = "Q" if who is not None and float(np.linalg.norm(v)) < 0.8 * float(np.linalg.norm(v_pilot)) else ""
                self.queued = rule == "Q"
            if others and self.avoid and want is None and path is not None:   # route suivie seulement : pas
                obst = others                                   # pendant une manœuvre fine (saisie, dépose, place de parking)
                if self.gw_carried:                              # blessé porté par un autre : un obstacle qui bouge
                    for c in self.slam.tracker.carried_now:      # avec son porteur (piste de drone la plus proche)
                        c = np.asarray(c, float)
                        if float(np.linalg.norm(c - self.pos)) < 30.0 and f.carrying:
                            continue                             # le mien
                        near = min(others, key=lambda o: float(np.linalg.norm(o[0] - c)))
                        if float(np.linalg.norm(near[0] - c)) < 45.0:
                            obst = obst + [(c, near[1])]
                v0 = v
                v = give_way(self.pos, vel, v, obst, self.room)
                if not rule and float(np.linalg.norm(v - v0)) > 0.3:
                    rule = "G"
        u0 = push_default(v, vel, f.carrying, self.pair and f.carrying)                 # poussée et sécurité du défaut, pour tous
        u = secure_default(u0, vel, pose.theta, f.lidar, f.angles, ignore, f.carrying, self.slam.tracker.on_wounded)
        # trace des bouchons (lue par perf/slam/bb.py, aucun effet sur la conduite) : vitesse voulue par le pilote,
        # après les règles de trafic, commande avant / après le filtre de sécurité, règle, drone suivi (Q)
        self.tr_dbg = (float(np.linalg.norm(v_pilot)), float(np.linalg.norm(v)), float(np.linalg.norm(u0)),
                       float(np.linalg.norm(u)), rule, who)
        if os.environ.get("PILOT_DBG") and f.t % 10 == 0:
            print("PDBG", f.t, name, self.mode, "pos", np.round(self.pos).astype(int), "vel", np.round(vel, 2),
                  "want", None if want is None else np.round(want, 2), "path", None if self.path is None else
                  (len(self.path), np.round(self.path[-1]).astype(int)), "seen", seen, "v", np.round(v, 2),
                  "u0", np.round(u0, 2), "u", np.round(u, 2))
        self.pilot_rot = rot if name in ("porteur", "remorque") or want is None else None   # cap du pilote (sinon : marche)
        c, sn = math.cos(pose.theta), math.sin(pose.theta)
        self._lap("conduite", t0)
        return c * u[0] + sn * u[1], -sn * u[0] + c * u[1]               # borné dans command()

    def _is_parked(self, p) -> bool:
        return any(float(np.linalg.norm(np.asarray(p, float) - g)) < PARKED_NEAR for g in self.parked)

    def room(self, p) -> float:
        """Place libre autour de p (distance au mur, px ; grille de route)."""
        ix, iy = self.planner.cell(p)
        c = self.planner.clear
        if 0 <= ix < c.shape[0] and 0 <= iy < c.shape[1]:
            return float(c[ix, iy])
        return 1e3
