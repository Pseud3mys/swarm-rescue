"""Mémoire du monde du drone : corps mobiles à ne pas graver, fantômes, blessés (saisie, disparition, amers), couverture (world.near).

Méthodes de Brain (brain.py), déplacées telles quelles : elles utilisent l'état du drone (self)."""
from __future__ import annotations
import math
import os
import time
from collections import deque
from dataclasses import replace
from typing import Optional
import numpy as np
from .comms import Gossip, GossipConfig, extract_packets
from . import tasks as tasks_mod
from .network import articulation_points, build_network
from .config import Params
from .controller import PathFollower
from . import fusion
from .estimator import PoseEKF
from .gridmap import FREE_THR, OCC_THR
from .landmarks import LandmarkTracker
from .missions import MissionPlanner
from . import keypoints
from . import traffic
from .pathing import PlanGrid, disc_mask, extra_cost_from_agents, kill_mask
from .perception import ScanIntegrator, dynamic_ray_mask, observe_semantic
from .scanmatch import ScanMatcher
from .schema import Command, Mission, MissionKind, ObjKind, ObjState, Packet, Route, SensorFrame
from .teamplan import TeamPlanner
from .world import WorldModel
from .monitoring import MissionMonitor
from .tracker import DroneTracker
from .geom import _truncate, _closest_on_polyline, _wrap_angle


class WorldMixin:

    # ------------------------------------------------------------------ carte : objets mobiles
    def _contact(self, f) -> bool:
        """Obstacle (mur, drone, blessé) assez près pour me pousser / me faire tourner."""
        if f.lidar is not None and len(f.lidar):
            r = np.asarray(f.lidar, float)
            r = r[np.isfinite(r)]
            if r.size and float(r.min()) < self.p.contact_range:
                return True
        return any(d.kind == "drone" and 0.0 < d.distance < self.p.contact_range for d in f.semantic)

    def _moved_since_scan(self, pose, t) -> bool:
        """Scan à intégrer ? Oui si le drone a bougé (int_move_px) ou tourné (int_turn_deg) depuis le dernier scan
        intégré, ou si celui-ci date de int_max_period pas. Immobile (relais, base), il ne voit rien de neuf ; ses scans
        répétés partagent la même erreur de pose et rendraient la carte surconfiante."""
        if self._last_int is None:
            return True
        p = self.p
        x, y, th, t0 = self._last_int
        return (t - t0 >= p.int_max_period or math.hypot(pose.x - x, pose.y - y) >= p.int_move_px
                or abs((pose.theta - th + math.pi) % (2 * math.pi) - math.pi) >= math.radians(p.int_turn_deg))

    def _bodies(self, t) -> list:
        """Corps mobiles connus à ne pas graver comme murs : autres drones (position annoncée extrapolée, porteurs avec
        leur blessé) et blessés connus. Couvre le lidar au-delà des 200 px du capteur sémantique."""
        out = []
        for a in self.world.others():
            age = t - a.t
            if age > 5 or a.health <= 0:
                continue
            xy = (a.pos[0] + a.vel[0] * age, a.pos[1] + a.vel[1] * age)
            rad = 20.0 + 2.0 * a.pos_sigma + 1.5 * age
            if a.mission.kind == MissionKind.CARRY:
                rad += 25.0                                     # le blessé pend derrière le porteur
            out.append((xy, rad))
        for o in self.world.objects_view(ObjKind.WOUNDED):
            if o.state == ObjState.SEEN:
                out.append((o.pos, 14.0 + 2.0 * o.sigma))
        if self.p.mask_own_carry and self._was_carrying and self._carry_bearing is not None:
            # MON blessé porté : invisible au sémantique (saisi) et absent des corps connus -> ses points lidar (20-37 px)
            # servaient de murs au recalage et à ma carte
            pose = self.ekf.pose()
            a = pose.theta + self._carry_bearing
            out.append(((pose.x + 25.0 * math.cos(a), pose.y + 25.0 * math.sin(a)), 20.0))
        return out

    def _clear_phantoms(self) -> None:
        """Les blessés vus par le lidar avant d'être reconnus (portée 300 px contre 200) ont laissé des impacts dans MA
        couche : on les efface une fois par blessé connu (je ne touche qu'à ma couche, propriétaire unique)."""
        m = self.world.map
        for o in self.world.objects_view(ObjKind.WOUNDED):
            if o.state == ObjState.CARRIED:
                continue
            k = (int(o.pos[0] // 16), int(o.pos[1] // 16))
            if k in self._cleared:
                continue
            self._cleared.add(k)
            r = 13.0 + 1.5 * o.sigma                            # pas plus : un mur peut toucher le blessé
            g = np.arange(-r, r + 1e-6, m.res / 2)
            gx, gy = np.meshgrid(g, g, indexing="ij")
            inside = gx ** 2 + gy ** 2 <= r * r
            ix, iy = m.world_to_cell(np.stack((o.pos[0] + gx[inside], o.pos[1] + gy[inside]), axis=1))
            m.clamp_max(self.me, ix, iy, 0)

    # ------------------------------------------------------------------ blessés fixes comme amers
    def _wounded_landmarks(self, t, f, seen) -> None:
        """Sans GPS : un blessé FIXE (vu longtemps sans bouger, cf. world.motion_class) est un amer comme un coin :
        recalage de l'EKF sur la distance et le relèvement mesurés. Position de référence : celle des AUTRES drones
        s'ils l'ont vu (indépendante), sinon la mienne, figée depuis qu'il est classé fixe (cf. observe_object)."""
        p, w = self.p, self.world
        if f.gps is not None or not seen["wounded_rb"]:
            return
        view = w.objects_view(ObjKind.WOUNDED)
        for key, rng, brg, n in seen["wounded_rb"]:
            if w.motion_class(key) != "fixed" or t - self._wl_last.get(key, -10 ** 9) < p.wounded_lm_gap:
                continue
            o = next((o for o in view if key in o.sources), None)
            if o is None or o.state != ObjState.SEEN or w.wounded_class(o) != "fixed":
                continue
            if o.others_pos is not None:
                ref, cov = o.others_pos, fusion.cov_unpack(o.others_cov)
            else:
                own = w._own.get(key)
                if own is None:
                    continue
                ref, cov = own[0], own[1]
            if self.ekf.update_landmark(ref, rng, brg, sigma_r=p.sem_sigma_r, sigma_b=p.sem_sigma_b / math.sqrt(n),
                                        cov_l=cov):
                self._wl_last[key] = t

    # ------------------------------------------------------------------ blessés imaginaires
    def _wounded_near(self, xy, radius: float) -> bool:
        """Un blessé libre connu est-il encore à moins de `radius` de xy ?"""
        xy = np.asarray(xy, float)
        return any(o.state == ObjState.SEEN and np.linalg.norm(np.array(o.pos) - xy) < radius
                   for o in self.world.objects_view(ObjKind.WOUNDED))

    def _forget_wounded_near(self, xy, radius: float, t: int, seen=None) -> None:
        """Retire les blessés libres connus à moins de `radius` de xy, sauf ceux que je vois en ce moment."""
        xy = np.asarray(xy, float)
        vis = [q for q, _, st in seen["wounded"] if st == ObjState.SEEN] if seen is not None else []
        for o in list(self.world.objects_view(ObjKind.WOUNDED)):
            if o.state != ObjState.SEEN or np.linalg.norm(np.array(o.pos) - xy) >= radius:
                continue
            if any(np.linalg.norm(q - np.array(o.pos)) < 40.0 for q in vis):
                continue
            self.world.mark_gone(o, t)

    def _clear_around_grasp(self, t, gp, seen) -> None:
        """Juste après une saisie : les autres blessés « connus » autour du blessé saisi et que je ne vois pas sont des
        doublons de celui-ci (blessé mobile suivi en plusieurs pistes, positions d'autres drones décalées)."""
        self._forget_wounded_near(gp, self.p.grasp_clear_radius, t, seen)

    def _check_vanished(self, t, pose, f, seen) -> None:
        """Vérification négative : un blessé connu, proche et en vue directe, qui n'est plus là. Tous les rayons lidar
        qui couvrent son disque (incertitudes comprises) vont plus loin que lui, et le capteur sémantique ne voit aucun
        blessé près de sa position : s'il y était, son corps arrêterait au moins un rayon (un drone ou un mur devant
        l'arrête aussi : pas de conclusion). Après quelques constats consécutifs, la piste est retirée (blessé mobile
        parti, blessé imaginaire, déjà pris par un autre)."""
        if f.lidar is None or f.angles is None:
            self._vanish = {}
            return
        p = self.p
        r = np.asarray(f.lidar, float)
        rel = np.asarray(f.angles, float) + pose.theta
        vis = [q for q, _, _ in seen["wounded"]]
        keep = {}
        for o in self.world.objects_view(ObjKind.WOUNDED):
            if o.state != ObjState.SEEN:
                continue
            op = np.array(o.pos)
            to = op - pose.pos
            d = float(np.linalg.norm(to))
            rad = p.wounded_radius + 2.0 * (pose.sigma + o.sigma)
            if d > p.vanish_check_dist or d < rad + 15.0:
                continue
            if any(np.linalg.norm(q - op) < 40.0 for q in vis):
                continue
            dev = (rel - math.atan2(to[1], to[0]) + np.pi) % (2 * np.pi) - np.pi
            rays = np.abs(dev) < math.asin(rad / d) + 0.02
            if rays.sum() < 2 or not (np.isfinite(r[rays]) & (r[rays] > d + rad)).all():
                continue
            k = o.sources[0]
            n = self._vanish.get(k, 0) + 1
            if n >= p.vanish_checks:
                self.world.mark_gone(o, t)
            else:
                keep[k] = n
        self._vanish = keep

    def _cover(self, cells, tt: int) -> None:
        """Couverture sémantique (couche bas niveau, une seule pour tous) : cases vues par le capteur sémantique ->
        world.near (vue au moins une fois) et world.seen_t (dernier pas où elle a été vue). Lue par pathing.frontiers
        (amas suspects), topo.annotate (ancienneté des régions), brain_tasks._search (blessés mobiles)."""
        self._mark_near(None, tt)                     # crée les couches au premier appel
        if cells is None:
            return
        ix, iy = cells
        self.world.near[ix, iy] = True
        self.world.seen_t[ix, iy] = np.maximum(self.world.seen_t[ix, iy], tt)

    def _mark_near(self, xy, tt: int = 0) -> None:
        """Couverture approchée d'un AUTRE drone (sa position annoncée, sa trace) : disque de check_near limité aux
        cases libres connues (pas les murs) ; sans ligne de vue (inconnue), contrairement à la mienne (_cover, lidar).
        Un amas suspect ainsi couvert est réglé (cf. PlanGrid.frontiers)."""
        m = self.world.map
        if self.world.near is None:
            self.world.near = np.zeros((m.W, m.H), bool)
            self.world.seen_t = np.full((m.W, m.H), -1e9, np.float32)
            k = int(self.p.check_near // m.res)
            g = np.arange(-k, k + 1)
            gx, gy = np.meshgrid(g, g, indexing="ij")
            self._disc = (gx * gx + gy * gy) * m.res ** 2 <= self.p.check_near ** 2
        if xy is None:
            return
        k = self._disc.shape[0] // 2
        ix, iy = m.world_to_cell(np.asarray(xy, float))
        cx, cy = int(ix[0]), int(iy[0])
        x0, x1, y0, y1 = max(cx - k, 0), min(cx + k + 1, m.W), max(cy - k, 0), min(cy + k + 1, m.H)
        dk = self._disc[x0 - cx + k:x1 - cx + k, y0 - cy + k:y1 - cy + k]
        if self.p.semantic_cover:
            dk = dk & (m.view()[x0:x1, y0:y1] <= FREE_THR)
        self.world.near[x0:x1, y0:y1] |= dk
        st = self.world.seen_t[x0:x1, y0:y1]
        st[dk] = np.maximum(st[dk], tt)
