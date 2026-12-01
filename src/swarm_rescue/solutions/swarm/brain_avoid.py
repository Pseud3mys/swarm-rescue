"""Évitement : rencontres entre drones (serrer à droite, place si impossible, ralentir), file, routes selon le rôle.

Un contact (mur, boîte ou drone) coûte 1 point de vie, quelle que soit la vitesse (au plus 1 par 30 pas). Un drone
vivant n'est jamais un obstacle à attendre : chacun continue vers sa cible. Mêmes règles partout (base, couloir, sans
radio) :

  1. RENCONTRES (_conflicts) : son chemin restant (route annoncée, sinon sa trace) à sa vitesse NORMALE, et le mien ;
     rencontre s'ils passent à moins du contact réel + marge (prudence). Priorité : porteur > dépose > explorateur /
     suiveur > va-chercher > relais (retour de fin de partie : juste après la dépose), puis le plus près de son
     but, puis l'identifiant.
       - en face, ou un plus prioritaire me rattrape : les DEUX serrent à droite (_right_dir) ; si se croiser est
         impossible (_can_pass, largeur entre les murs de la carte), le moins prioritaire va à une place (_yield_place) ;
       - de côté : le moins prioritaire ralentit pour passer après (_cross_cap) ;
       - drone garé ou immobile sur mon chemin : je le contourne par la droite (_around).
     Pas en route moi-même (garé, arrivé) : ni serrer ni contourner (stationnement : brain_motion._park_spot).
  2. FILE (_keep_distance) : un drone qui veut aller dans MON sens, devant moi sur ma route : je règle ma vitesse sur
     lui (sa vitesse + celle qui permet encore de s'arrêter avant le contact).
  3. ROUTES SELON LE RÔLE : coût de proximité des murs plus long en portant (_grid_params) ; voies des porteurs
     (_lane_cost, désactivé).

Drone suivi par les capteurs sans message (zone sans radio) : sa direction voulue = sa vitesse, sinon sa trace ; un
porteur (son blessé vu collé à lui) est prioritaire ; deux drones sans blessé serrent tous deux à droite. Le freinage
devant les murs et les drones (lidar) est dans le contrôleur (controller.py, _brake_guard).
"""
from __future__ import annotations

import heapq
import math
from dataclasses import replace
from typing import Optional

import cv2
import numpy as np

from . import keypoints
from .gridmap import FREE_THR, OCC_THR
from .schema import MissionKind
from .geom import stop_speed


def _dist_to_polyline(X: np.ndarray, P: np.ndarray) -> np.ndarray:
    """Distance de chaque point de X (N, 2) à la polyligne P (M, 2)."""
    if len(P) == 1:
        return np.linalg.norm(X - P[0], axis=1)
    best = np.full(len(X), np.inf)
    for a, b in zip(P[:-1], P[1:]):
        ab = b - a
        L2 = float(ab @ ab)
        u = np.clip(((X - a) @ ab) / L2, 0.0, 1.0) if L2 > 1e-9 else np.zeros(len(X))
        best = np.minimum(best, np.linalg.norm(X - (a + u[:, None] * ab), axis=1))
    return best


def _point_at(P: np.ndarray, s: float) -> np.ndarray:
    """Point de la polyligne P à l'abscisse curviligne s (dernier point au-delà)."""
    for a, b in zip(P[:-1], P[1:]):
        L = float(np.linalg.norm(b - a))
        if s <= L:
            return a + (b - a) * (s / L if L > 1e-9 else 0.0)
        s -= L
    return P[-1]


def _ahead(P0, P: np.ndarray, length: float) -> np.ndarray:
    """Polyligne partant de P0, suivant P, coupée à `length` px."""
    pts, s = [np.asarray(P0, float)], 0.0
    for q in P:
        q = np.asarray(q, float)
        L = float(np.linalg.norm(q - pts[-1]))
        if s + L >= length:
            pts.append(pts[-1] + (q - pts[-1]) * ((length - s) / max(L, 1e-9)))
            break
        pts.append(q)
        s += L
    return np.array(pts)


def _track_heading(tr) -> Optional[np.ndarray]:
    """Direction voulue d'un drone vu sans message : sa vitesse s'il avance, sinon sa dernière direction de marche
    (sa trace) ; None s'il n'a pas bougé (garé)."""
    v = np.asarray(tr.vel, float)
    if float(np.linalg.norm(v)) > 0.3:
        return v
    old = [q for q in (tr.trail or ()) if float(np.hypot(q[1] - tr.pos[0], q[2] - tr.pos[1])) > 8.0]
    return (np.asarray(tr.pos, float) - np.array(old[-1][1:3], float)) if old else None


def _closing(d, p) -> bool:
    """On se rapproche-t-il vraiment ? d = distances prévues (pas 0, 4, 8, ...). Non si la plus courte distance à venir
    n'est pas nettement plus courte qu'aujourd'hui : on s'éloigne (sens opposés, déjà croisés), ou je suis devant et
    plus rapide dans le même sens, ou un drone loin ne fait que traverser ma route plus tard sans me rejoindre.
    Céder alors ne sert à rien et coûte un arrêt (13 % du temps des drones « rangés » sur la carte 01)."""
    return float(d[1:].min()) < float(d[0]) - p.yield_closing_px


class AvoidMixin:
    # ------------------------------------------------------------------ étage 1 : qui cède
    def _rank_first(self, my_prio, my_eta, other_prio, other_eta, other_id) -> bool:
        """L'autre passe-t-il avant moi ?"""
        if other_prio != my_prio:
            return other_prio > my_prio
        if self.p.yield_eta_tiebreak and abs(my_eta - other_eta) > self.p.yield_eta_margin:
            return other_eta < my_eta                          # le plus près de son but passe d'abord (file à la base)
        return other_id < self.me

    def _my_future(self, t, pose, f, ks) -> np.ndarray:
        """Mes positions prévues aux pas t + k (le long de ma route, à ma vitesse de consigne)."""
        if self.route is None or len(self.route.pts) < 2:
            return np.repeat(pose.pos[None, :], len(ks), axis=0)
        _, seg, _ = self.follower._project(pose.pos)
        P = np.vstack([pose.pos[None, :], self.route.pts[seg + 1:]])
        v = self._speed(f.carrying)
        return np.array([_point_at(P, v * k) for k in ks])

    def _their_path(self, a) -> Optional[np.ndarray]:
        """Chemin restant d'un drone qui annonce son état : sa position puis les points de sa route encore devant lui,
        coupé à yield_sweep_len px. None : pas de route, ou presque arrivé (garé, en attente) : pas de direction de
        marche (contourné par la droite, _around)."""
        pts = [(w.x, w.y) for w in a.route if w.eta >= a.t]
        if not pts:
            return None
        P = _ahead(a.pos, pts, self.p.yield_sweep_len)
        return P if float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum()) > 2 * self.p.robot_radius else None

    def _carrier_path(self, tr, rp) -> Optional[np.ndarray]:
        """Chemin supposé d'un porteur vu sans message : son cap s'il avance (il suit sa voie ; la ligne droite vers le
        centre de secours coupait en diagonale sur la voie d'en face dans un couloir), sinon vers le centre de secours
        (où vont tous les porteurs), coupé à yield_sweep_len px."""
        v = np.asarray(tr.vel, float)
        old = [q for q in (tr.trail or ()) if float(np.hypot(q[1] - tr.pos[0], q[2] - tr.pos[1])) > 8.0]
        if float(np.linalg.norm(v)) > 0.3:
            u, L = v, self.p.yield_sweep_len
        elif old:                                              # arrêté : sa dernière direction de marche (sa trace)
            u, L = np.asarray(tr.pos, float) - np.array(old[-1][1:3], float), self.p.yield_sweep_len
        elif rp is not None and float(np.linalg.norm(np.asarray(rp, float) - tr.pos)) > 2 * self.p.robot_radius:
            u = np.asarray(rp, float) - tr.pos
            L = min(self.p.yield_sweep_len, float(np.linalg.norm(u)))
        else:
            return None
        u = u / float(np.linalg.norm(u))
        return np.array([tr.pos, tr.pos + u * L])

    def _conflicts(self, t, pose, f) -> list:
        """Rencontres prévues avec les autres drones. Réponse de BASE : serrer à droite, les deux, en continuant vers sa
        cible (self._pass ; _right_dir) ; on ne quitte sa route pour une PLACE (liste retournée) que si se croiser est
        impossible. Les trois cas, pour chaque rencontre (prévision : son chemin restant à sa vitesse normale, et le
        mien ; un porteur bloqué par moi reste à laisser passer) :
          - EN FACE (ou un plus prioritaire me rattrape par derrière) : on se croise. Assez de largeur pour s'écarter
            (_can_pass : les deux contre leur mur, l'écart suffit) -> les deux serrent à droite, quels que soient leurs
            rôles (le moins prioritaire ralentit un peu plus). Pas assez (passage à un seul drone, porteur trop large)
            -> le moins prioritaire va attendre à une place (dehors), l'autre passe ;
          - DE CÔTÉ (croisement en angle, carrefour) : le moins prioritaire ralentit juste assez pour passer après lui
            (self._cross_cap), sans quitter sa route ;
          - DEVANT moi dans mon sens : pas ici (_keep_distance : je règle ma vitesse sur lui).
        Dépose (porteurs qui convergent vers le centre de secours) : même règle ; le second ralentit (de côté) ou suit
        (même sens, _keep_distance) ; pas de place. Variante drop_queue_place : à moins de 150 px du centre, le second
        porteur attend son tour à une place.
        Retour : places à rejoindre [(urgence en pas, clé, son chemin, écartement, sa pos, sa vitesse normale)]."""
        p = self.p
        ks = list(range(0, p.yield_horizon + 1, 4))
        mine = self._my_future(t, pose, f, ks)
        my_prio = 5 if f.carrying else self._prio(self.mission.kind)
        my_eta = (float(self.route.eta[-1]) - t) if self.route is not None and len(self.route.eta) else 1e9
        my_dir = self._my_dir(pose)
        if self.route is None or self.follower.remaining(pose.pos) < 30.0:
            # pas en route (arrivé à ma place, garé, à la base) : pas de direction de marche (celle du point visé n'est
            # que du bruit) -> ni serrer à droite, ni contourner (les drones garés côte à côte se contournaient sans
            # fin) ; laisser passer les porteurs à la base : stationnement (park_make_way)
            my_dir = None
        my_v = self._speed(f.carrying)
        rp = self.planner.rescue_point()
        # je porte et je n'avance plus (bloqué par un drone devant moi) : je lui laisse le passage moi aussi, en quittant
        # ma propre route (son couloir = ma route : il veut passer par là)
        blocked = f.carrying and p.carry_unblock and self._carry_blocked(t, pose)
        out, fresh = [], []
        self._pass, self._cross_cap = [], None

        def nominal(P, v):
            return np.array([_point_at(P, v * k) for k in ks])

        def meet(key, ap, their_dir, k_hit, sep, va, sweep, i_lower, both_carry):
            """Une rencontre prévue (k_hit : pas de la rencontre) -> serrer, place ou ralentir."""
            rel = ap - pose.pos
            head_on = my_dir is not None and their_dir is not None and float(my_dir @ their_dir) < -0.5
            from_behind = my_dir is not None and their_dir is not None and float(my_dir @ their_dir) > 0.5 \
                and float(rel @ my_dir) < 0.0
            if p.drop_queue_place and both_carry and rp is not None \
                    and float(np.linalg.norm(pose.pos - np.asarray(rp, float))) < 150.0:
                # file de dépose, variante « place » : deux porteurs près du centre de secours, le moins prioritaire
                # attend son tour à une place (sinon : même règle que partout, le second ralentit ou suit)
                if i_lower:
                    out.append((k_hit, key, sweep, sep, ap, va))
                return
            if head_on or (from_behind and i_lower):
                if self._can_pass(pose, f, my_dir, sep):
                    self._pass.append((k_hit, ap, va, i_lower))  # on se croise : les deux serrent à droite
                elif i_lower:
                    out.append((k_hit, key, sweep, sep, ap, va))  # impossible de se croiser : j'attends dehors
                return
            if not i_lower:
                return
            # de côté : je ralentis pour arriver au croisement après lui (il le dégage en k_hit + sep / va pas). Dont deux
            # porteurs qui convergent vers le centre de secours : ordre de passage = la priorité (radio), le plus près de
            # son but d'abord ; le second ralentit sans aller attendre à une place (drop_queue_place : variante avec place)
            D = my_v * k_hit
            v_cap = D / (k_hit + sep / max(va, 0.5) + p.safety_tau)
            self._cross_cap = v_cap if self._cross_cap is None else min(self._cross_cap, v_cap)

        for a in self.world.others():
            if t - a.t > 3 or a.health <= 0:
                continue
            ap = np.array(a.pos, float)
            fresh.append(ap)
            if float(np.linalg.norm(ap - pose.pos)) > 2 * p.yield_horizon * p.v_cruise:
                continue
            if self.mission.kind == MissionKind.FOLLOW and a.origin == self.mission.peer:
                continue                                       # on ne fuit pas celui qu'on rejoint
            a_carry = a.mission.kind in (MissionKind.CARRY, MissionKind.DROP)
            sep = self._contact_dist(f.carrying or a_carry) + p.lat_margin
            if blocked and my_dir is not None and float(np.linalg.norm(ap - pose.pos)) < 50.0 \
                    and float((ap - pose.pos) @ my_dir) > 0.0:
                out.append((0, a.origin, mine, sep, ap, p.v_carry))
                continue                                       # il me bloque : je dégage ma route pour qu'il passe
            path = self._their_path(a)
            if path is None:
                self._around(pose, my_dir, mine, ap, sep)      # garé : je le contourne par la droite (pas un obstacle à
                continue                                       # attendre ; s'il est moins prioritaire, il se pousse aussi)
            if not self._progressing(a.origin, ap, t, float(np.linalg.norm(ap - pose.pos))):
                continue                                       # bloqué ailleurs : l'attendre ne sert à rien
            va = p.v_carry if a_carry else p.v_cruise
            d = np.linalg.norm(mine - nominal(path, va), axis=1)
            k_hit = self._hit_step(d, ks, sep)
            if k_hit is None or not _closing(d, p):
                continue                                       # il ne passera pas par où je suis
            a_eta = (a.route[-1].eta - t) if a.route else 1e9
            i_lower = self._rank_first(my_prio, my_eta, self._prio(a.mission.kind), a_eta, a.origin)
            seg = path[1] - path[0] if len(path) > 1 else np.zeros(2)
            their_dir = seg / float(np.linalg.norm(seg)) if float(np.linalg.norm(seg)) > 1e-6 else None
            meet(a.origin, ap, their_dir, k_hit, sep, va, path, i_lower, f.carrying and a_carry)
        if f.carrying and (p.anon_carrier_follow or blocked):
            self._anon_carriers(t, pose, f, fresh, mine, blocked, out)
        # ---- drones vus sans message (zone sans radio)
        carried = [pose.pos + (d.distance + 12.0) * np.array((math.cos(pose.theta + d.angle), math.sin(pose.theta + d.angle)))
                   for d in f.semantic if d.kind == "wounded" and getattr(d, "grasped", False)]
        for tr in self.tracker.visible(t):
            if any(float(np.linalg.norm(tr.pos - q)) < 40.0 for q in fresh):
                continue                                       # connu par message : traité plus haut
            key = ("vu", int(round(tr.pos[0] / 50)), int(round(tr.pos[1] / 50)))
            his_carry = any(float(np.linalg.norm(tr.pos - q)) < 40.0 and
                            float(np.linalg.norm(tr.pos - q)) < float(np.linalg.norm(pose.pos - q)) for q in carried)
            sep = self._contact_dist(f.carrying or his_carry) + p.lat_margin
            if his_carry:
                path = self._carrier_path(tr, rp)              # porteur : prioritaire, même lent (bloqué par moi ?)
                if path is None:
                    continue
                seen_long = any(t - q[0] >= p.prio_stuck_steps for q in (tr.trail or ()))
                if seen_long and float(np.linalg.norm(tr.pos - pose.pos)) > p.prio_near \
                        and tr.moved_speed(t, p.prio_stuck_steps) * p.prio_stuck_steps < p.prio_stuck_px:
                    continue                                   # bloqué ailleurs (suivi assez longtemps pour le dire)
                va, sweep = p.v_carry, path
                d = np.linalg.norm(mine - nominal(path, va), axis=1)
                seg = path[1] - path[0]
                their_dir = seg / max(float(np.linalg.norm(seg)), 1e-6)
                i_lower = not f.carrying
            else:
                if tr.moved_speed(t) < p.yield_min_speed:
                    self._around(pose, my_dir, mine, np.array(tr.pos, float), sep)   # immobile : je le contourne
                    continue
                v = np.asarray(tr.vel, float)
                va = float(np.linalg.norm(v))
                sweep = np.array([tr.pos + v * k for k in ks])
                d = np.linalg.norm(mine - sweep, axis=1)
                their_dir = v / va if va > 1e-6 else None
                # sans identité, deux drones sans blessé : chacun se croit le moins prioritaire (les deux serrent à
                # droite et ralentissent un peu)
                i_lower = not f.carrying
            k_hit = self._hit_step(d, ks, sep)
            if k_hit is None or not _closing(d, p):
                continue
            meet(key, np.array(tr.pos, float), their_dir, k_hit, sep, va, sweep, i_lower, f.carrying and his_carry)
        return out

    def _around(self, pose, md, mine, ap, sep) -> None:
        """Drone sans direction (garé, immobile) devant moi sur ma route, à moins de keep_dist : je le contourne par la
        droite en continuant (self._pass), comme un croisement."""
        if md is None:
            return
        gap = float((ap - pose.pos) @ md)
        if 0.0 < gap < self.p.keep_dist and float(_dist_to_polyline(ap[None, :], mine)[0]) < sep:
            self._pass.append((0, ap, 0.0, True))

    def _side_room(self, pose, f, u) -> float:
        """Distance libre (px, du centre) dans la direction u, d'après le lidar (rayons à moins de 25° de u, projetés)."""
        if f.lidar is None or f.angles is None:
            return 300.0
        r = np.asarray(f.lidar, float)
        a = np.asarray(f.angles, float) + pose.theta
        c = np.cos(a) * u[0] + np.sin(a) * u[1]
        m = np.isfinite(r) & (c > math.cos(math.radians(25.0)))
        return float((r[m] * c[m]).min()) if m.any() else 300.0

    def _wall_room(self, xy, u, max_px: float = 150.0) -> float:
        """Distance (px) de xy au premier mur de la carte dans la direction u (pas de 4 px) : les murs seulement, pas les
        autres drones."""
        m = self.world.map
        view = m.view()
        for s in np.arange(4.0, max_px, 4.0):
            ix, iy = m.world_to_cell(np.asarray(xy, float) + s * u)
            if view[int(ix[0]), int(iy[0])] >= OCC_THR:
                return float(s)
        return max_px

    def _can_pass(self, pose, f, md, sep) -> bool:
        """Peut-on se croiser ici ? Largeur entre les murs (carte) de part et d'autre de ma route : les deux drones contre
        leur mur (centre à guard_dist du mur) laissent un écart de largeur - 2 guard_dist, qui doit dépasser `sep`.
        Sur la carte et non au lidar : à l'embouchure d'un couloir, les drones autour comptaient comme des murs, le
        croisement semblait impossible et l'on revenait aux places et aux files."""
        if md is None:
            return True
        right = np.array((md[1], -md[0]))
        width = self._wall_room(pose.pos, right) + self._wall_room(pose.pos, -right) + 2.0 * self.p.map_wall_bias
        return width - 2.0 * self.p.guard_dist >= sep

    def _right_dir(self, pose, f, md, i_lower) -> np.ndarray:
        """Serrer à droite : ma direction de route, plus un écart vers la droite jusqu'à guard_dist + 2 px du mur (le
        freinage du contrôleur ne retient que la vitesse VERS le mur, pas celle qui le longe). Vitesse : celle de la
        route, un peu moins pendant le croisement selon `prudence` (le moins prioritaire ralentit plus)."""
        p = self.p
        right = np.array((md[1], -md[0]))
        room = self._side_room(pose, f, right)
        lat = float(np.clip((room - (p.guard_dist + 2.0)) / 6.0, -0.5, 1.0))
        u = md + lat * right
        n = float(np.linalg.norm(u))
        v = self._speed(f.carrying) * (1.0 - (0.5 if i_lower else 0.25) * p.prudence)
        self._yield_v, self._yield_kind = v, "droite"
        return u / n if n > 1e-6 else md

    def _contact_dist(self, carry: bool) -> float:
        """Distance de contact centre à centre pour se CROISER (deux corps de drone), plus le balancement du blessé si
        l'un porte : le blessé est traîné DERRIÈRE le porteur, dans sa trace (12 px de rayon, comme un drone) ; de côté il
        n'élargit le porteur que de son balancement (carry_swing), pas de sa longueur (avant : 18 px, et un porteur ne
        croisait plus personne sur sa voie dans un couloir de 88 px)."""
        return 2.0 * self.p.robot_radius + 2.0 + (self.p.carry_swing if carry else 0.0)

    def _a_brake(self, carrying: bool) -> float:
        """Décélération disponible (px/pas²) : plus faible en portant (blessé de 100 kg, masse x3)."""
        p = self.p
        return p.brake_use * p.brake_frac * (p.accel_per_cmd_carry if carrying else p.accel_per_cmd)

    def _hit_step(self, d, ks, sep) -> Optional[int]:
        """Premier pas prévu où les deux trajectoires passent à moins de `sep` (contact + marge latérale), marge qui grandit
        avec l'horizon (pred_growth px par pas : la prévision à 40 pas est moins sûre qu'à 4). Deux drones qui se croisent
        sur leurs voies (44 px) ne sont pas en conflit, quelle que soit leur vitesse : la vitesse décide QUAND réagir
        (distance d'arrêt, _keep_distance, _yield_v3), pas SI l'on se croise. None : pas de conflit."""
        lim = sep + self.p.pred_growth * np.asarray(ks, float)
        hit = np.nonzero(d[1:] < lim[1:])[0]
        return ks[int(hit[0]) + 1] if hit.size else None

    def _progressing(self, key, pos, t, dist) -> bool:
        """Ce drone prioritaire avance-t-il (au moins prio_stuck_px px en prio_stuck_steps pas) ? Tout près de moi
        (prio_near), on le considère toujours en route : c'est peut-être moi qui le bloque."""
        p = self.p
        h = self._prio_hist.setdefault(key, [])
        if not h or t - h[-1][0] >= 10:
            h.append((t, np.array(pos, float)))
            del h[:-8]
        if dist < p.prio_near:
            return True
        old = [q for tt, q in h if t - tt >= p.prio_stuck_steps]
        return not old or float(np.linalg.norm(pos - old[-1])) >= p.prio_stuck_px

    def _keep_distance(self, t, pose, f) -> Optional[float]:
        """Deuxième question : quelqu'un devant moi sur ma route ? Je règle ma vitesse sur lui (comme un régulateur de
        distance), quel que soit son rôle : sa vitesse dans mon sens, plus la vitesse à laquelle je peux encore m'arrêter
        avant le contact (réaction safety_tau + freinage : énergie cinétique, plus long en portant).
        Seulement une vraie FILE : un drone qui veut aller dans mon sens (sa direction VOULUE : sa route annoncée, sinon
        sa trace ; pas sa vitesse du moment). Un drone vivant n'est jamais un obstacle à attendre : en face, ou sans
        direction connue (garé), c'est un croisement (serrer à droite, _conflicts). Avant : un drone presque arrêté en
        face était pris pour un obstacle, les deux freinaient jusqu'à 0 et s'attendaient (sortie du couloir sans radio).
        Retour : vitesse maximale, None = personne."""
        p = self.p
        md = self._my_dir(pose)
        if md is None:
            return None
        ks = list(range(0, 21, 4))
        mine = self._my_future(t, pose, f, ks)
        lane = 2 * p.robot_radius + 6.0
        # (position, vitesse, porte-t-il ?, direction voulue) : un porteur devant moi traîne son blessé vers moi
        others = []
        for a in self.world.others():
            if t - a.t <= 3 and a.health > 0:
                path = self._their_path(a)
                w = (path[1] - path[0]) if path is not None and len(path) > 1 else np.asarray(a.vel, float)
                others.append((np.array(a.pos, float), np.array(a.vel, float),
                               a.mission.kind in (MissionKind.CARRY, MissionKind.DROP), w))
        carried = [pose.pos + (d.distance + 12.0) * np.array((math.cos(pose.theta + d.angle), math.sin(pose.theta + d.angle)))
                   for d in f.semantic if d.kind == "wounded" and getattr(d, "grasped", False)]
        for tr in self.tracker.visible(t):
            if any(float(np.linalg.norm(tr.pos - q[0])) < 40.0 for q in others):
                continue
            others.append((np.array(tr.pos, float), np.array(tr.vel, float),
                           any(float(np.linalg.norm(tr.pos - q)) < 40.0 for q in carried), _track_heading(tr)))
        cap = None
        for q, v, his_carry, w in others:
            rel = q - pose.pos
            gap = float(rel @ md)
            if gap <= 0.0 or gap > p.keep_dist:
                continue                                       # derrière moi, ou loin
            nw = float(np.linalg.norm(w)) if w is not None else 0.0
            if nw < 1e-6 or float(md @ w) < 0.3 * nw:
                continue                                       # pas dans mon sens (en face, de côté, garé) : pas une file
            if float(_dist_to_polyline(q[None, :], mine)[0]) > lane:
                continue                                       # pas sur ma route
            room = gap - self._contact_dist(False) - (p.carry_tail if his_carry else 0.0)
            s = max(0.0, float(v @ md)) + stop_speed(room, p.safety_tau, self._a_brake(f.carrying))
            cap = s if cap is None else min(cap, s)
        return cap

    def _carry_blocked(self, t, pose) -> bool:
        """Je n'ai presque pas bougé (< 15 px) depuis carry_unblock_steps pas (positions gardées tous les 10 pas)."""
        old = [q for tt, q in self._hist if t - tt >= self.p.carry_unblock_steps]
        return bool(old) and float(np.linalg.norm(pose.pos - old[-1])) < 15.0

    def _anon_carriers(self, t, pose, f, fresh, mine, blocked, out) -> None:
        """Je porte, drones vus sans message. Un autre PORTEUR (son blessé vu collé à lui, plus près de lui que de moi)
        tout près et plus près que moi du centre de secours : je ralentis et le suis (carry_follow_speed) ; les deux
        voient la même chose, un seul suit (sinon les deux porteurs, qui ne cèdent jamais, roulaient collés).
        Bloqué (carry_unblock) par un drone vu devant moi : je dégage ma route comme avec la radio."""
        p = self.p
        rp = self.planner.rescue_point()
        md = self._my_dir(pose)
        grasped = [pose.pos + (d.distance + 12.0) * np.array((math.cos(pose.theta + d.angle), math.sin(pose.theta + d.angle)))
                   for d in f.semantic if d.kind == "wounded" and getattr(d, "grasped", False)]
        for tr in self.tracker.visible(t):
            if any(float(np.linalg.norm(tr.pos - q)) < 40.0 for q in fresh):
                continue                                       # connu par message : traité plus haut
            dist = float(np.linalg.norm(tr.pos - pose.pos))
            if dist > 60.0:
                continue
            if blocked and md is not None and dist < 50.0 and float((tr.pos - pose.pos) @ md) > 0.0:
                key = ("vu", int(round(tr.pos[0] / 50)), int(round(tr.pos[1] / 50)))
                out.append((0, key, mine, self._contact_dist(True) + p.lat_margin, np.array(tr.pos, float), p.v_carry))
                continue
            if not p.anon_carrier_follow or rp is None:
                continue
            his = any(float(np.linalg.norm(tr.pos - q)) < 40.0
                      and float(np.linalg.norm(tr.pos - q)) < float(np.linalg.norm(pose.pos - q)) for q in grasped)
            if his and float(np.linalg.norm(tr.pos - rp)) < float(np.linalg.norm(pose.pos - rp)):
                self._carry_follow_until = t + 5

    # ------------------------------------------------------------------ étage 2 : où se ranger
    def _yield_place(self, t, pose, sweeps, clear, other_pos, radius) -> Optional[np.ndarray]:
        """Chemin (points monde) vers la meilleure place hors des chemins `sweeps` de tous ceux à qui je cède (à `clear`
        px de leurs polylignes), sur la carte locale (rayon `radius`). Pas de place dans un passage étroit, ni collée à un
        autre drone (sinon tous ceux qui cèdent prenaient la même place libre et se tassaient). Coût = longueur +
        traversée de leurs chemins (x3) + rapprochement de celui qui arrive."""
        p, m = self.p, self.world.map
        kr = int(radius // m.res)
        ix, iy = m.world_to_cell(pose.pos)
        cx, cy = int(ix[0]), int(iy[0])
        x0, x1, y0, y1 = max(cx - kr, 0), min(cx + kr + 1, m.W), max(cy - kr, 0), min(cy + kr + 1, m.H)
        view = m.view()[x0:x1, y0:y1]
        occ = view >= OCC_THR
        wall = np.minimum(cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 3), 1e3) * m.res   # px au mur
        gx, gy = np.meshgrid(np.arange(x0, x1), np.arange(y0, y1), indexing="ij")
        xy = m.cell_to_world(gx.ravel(), gy.ravel())
        in_sweep = np.zeros(len(xy), bool)
        for sw in sweeps:
            in_sweep |= _dist_to_polyline(xy, sw) < clear
        in_sweep = in_sweep.reshape(view.shape)
        trav = (view <= FREE_THR) & (wall >= p.robot_radius + 2.0)
        km = getattr(self.world, "kill_mask", None)
        if km is not None and km.shape == (m.W, m.H):
            trav &= ~km[x0:x1, y0:y1]                          # jamais se ranger (ni passer) dans une zone rouge
        nar = self._narrow_mask(t)[x0:x1, y0:y1]
        narrow = (nar == keypoints.ONE) | (nar == keypoints.TWO)
        crowd = np.zeros(len(xy), bool)                        # places prises : à côté d'un autre drone
        for q in self._drone_positions(t):
            crowd |= np.linalg.norm(xy - q, axis=1) < 2 * p.robot_radius + 10.0
        # pas de place là où les autres passent : chemins de TOUS les drones en mouvement (pas seulement celui à qui je
        # cède), voies de circulation, embouchures des passages (un porteur attendait son tour devant le couloir, sur
        # le chemin de tous)
        for path in self._busy_paths(t):
            crowd |= _dist_to_polyline(xy, path) < 2 * p.robot_radius + 4.0
        crowd = crowd.reshape(view.shape)
        lane = getattr(self.world, "lane_now", None)
        if lane is not None and lane.shape == (m.W, m.H):
            crowd |= lane[x0:x1, y0:y1]
        for c in getattr(self.world, "chokes", None) or ():
            for e in c.entrances:
                crowd |= (np.linalg.norm(xy - np.asarray(e, float), axis=1) < p.mouth_px).reshape(view.shape)
        place = trav & ~in_sweep & ~narrow & ~crowd & (wall >= p.robot_radius + 6.0)
        d_other = np.linalg.norm(xy - other_pos, axis=1).reshape(view.shape)
        d_now = float(np.linalg.norm(pose.pos - other_pos))
        s = (cx - x0, cy - y0)
        if not trav[s]:                                        # je suis collé au mur : départ sur la case libre voisine
            ok = np.argwhere(trav)
            if not len(ok):
                return None
            s = tuple(ok[int(np.argmin(((ok - np.array(s)) ** 2).sum(1)))])
        dist = np.full(view.shape, np.inf)
        pred = {}
        dist[s] = 0.0
        heap = [(0.0, s)]
        while heap:                                            # Dijkstra sur la fenêtre (8 voisins)
            c, (i, j) = heapq.heappop(heap)
            if c > dist[i, j]:
                continue
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    a, b = i + di, j + dj
                    if (di or dj) and 0 <= a < view.shape[0] and 0 <= b < view.shape[1] and trav[a, b]:
                        nc = c + m.res * (1.414 if di and dj else 1.0) * (3.0 if in_sweep[a, b] else 1.0)
                        if nc < dist[a, b]:
                            dist[a, b], pred[(a, b)] = nc, (i, j)
                            heapq.heappush(heap, (nc, (a, b)))
        score = np.where(place & np.isfinite(dist), dist + 2.0 * np.maximum(d_now - d_other, 0.0), np.inf)
        if not np.isfinite(score).any():
            return None
        c = tuple(np.unravel_index(int(np.argmin(score)), score.shape))
        cells = [c]
        while cells[-1] != s:
            cells.append(pred[cells[-1]])
        cells.reverse()
        cc = np.array(cells)
        return m.cell_to_world(cc[:, 0] + x0, cc[:, 1] + y0)

    def _busy_paths(self, t) -> list:
        """Chemins restants des autres drones en mouvement près de moi (routes annoncées ; drones vus : leur vitesse)."""
        p = self.p
        out = []
        for a in self.world.others():
            if t - a.t > 3 or a.health <= 0 or float(np.linalg.norm(np.asarray(a.vel, float))) < p.yield_min_speed:
                continue
            P = self._their_path(a)
            if P is not None:
                out.append(P)
        for tr in self.tracker.visible(t):
            v = np.asarray(tr.vel, float)
            if float(np.linalg.norm(v)) >= p.yield_min_speed:
                out.append(np.array([tr.pos, tr.pos + v * 30.0]))
        return out

    def _drone_positions(self, t) -> list:
        """Positions des autres drones connues maintenant : messages récents et drones vus."""
        out = [np.array(a.pos, float) for a in self.world.others() if t - a.t <= 3 and a.health > 0]
        out += [np.array(tr.pos, float) for tr in self.tracker.visible(t)
                if not any(float(np.linalg.norm(tr.pos - q)) < 40.0 for q in out)]
        return out

    def _pass_dir(self, pose, f) -> Optional[np.ndarray]:
        """Croisement en cours (self._pass, rempli par _conflicts) : direction pour serrer à droite ; None sinon."""
        if not self._pass:
            return None
        md = self._my_dir(pose)
        if md is None:
            return None
        return self._right_dir(pose, f, md, any(c[3] for c in self._pass))

    def _yield_v3(self, t, pose, f) -> Optional[np.ndarray]:
        """Réponse aux rencontres (_conflicts) : serrer à droite (cas de base, _pass_dir), ou, si se croiser est
        impossible, direction vers ma place / vecteur nul = attendre à ma place ; None = rien à faire. J'y reste tant que je suis
        sur le chemin de quelqu'un de prioritaire (fin 3 pas après le conflit ; pas de limite de temps : face à un porteur
        lent, je revenais dans son passage avant qu'il soit passé). Pas de place à portée : je cherche deux
        fois plus loin ; sinon j'avance devant lui le long de son chemin, au moins à sa vitesse (couloir long et étroit).
        Je m'y rends au moins aussi vite que lui. Remplit self._yield_kind (boîte noire) et self._yield_v (vitesse)."""
        p = self.p
        self._yield_kind = "esquive"
        st = self._yv3
        confl = self._conflicts(t, pose, f)
        if confl:
            k_hit, key, sweep, clear, ap, va = min(confl, key=lambda c: c[0])
            sweeps = [c[2] for c in confl]
            v_go = min(p.v_cruise, max(p.yield_speed_v3, va + 0.5))
            if st is None or st["key"] != key or t - st["t_plan"] >= 10:
                pend = self._yv3_pending
                if st is not None or pend is None or pend["key"] != key or t - pend["t_plan"] >= 5:
                    path = self._yield_place(t, pose, sweeps, clear + p.robot_radius, ap, p.yield_search)
                    if path is None:
                        path = self._yield_place(t, pose, sweeps, clear + p.robot_radius, ap, 2 * p.yield_search)
                    L = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()) if path is not None and len(path) > 1 else 0.0
                    t_need = (L / v_go if path is not None else float("inf")) + 2.0 * p.safety_tau
                    pend = self._yv3_pending = dict(key=key, path=path, t_plan=t, t_need=t_need)
                if st is None and k_hit > pend["t_need"]:
                    # pas encore : il me faut t_need pas pour rejoindre ma place, la collision est prévue dans k_hit pas.
                    # Je pars au dernier moment utile (sinon on se rangeait pour un drone encore à 180 px)
                    return self._pass_dir(pose, f)
                st = self._yv3 = dict(key=key, path=pend["path"], t_plan=pend["t_plan"], until=t + p.yield_hold,
                                      ap=np.array(ap, float), sweep=sweep, va=va)
            else:
                st["until"] = max(st["until"], t + p.yield_hold // 2)
            if st is not None:
                st["clear"] = 0
        elif st is not None:
            st["clear"] = st.get("clear", 0) + 1
            if st["clear"] >= 3:
                # plus sur le chemin de personne depuis 3 pas : je reprends ma route tout de suite (tenir encore 10 à 20
                # pas, c'était 21 à 31 % de l'attente, après le passage de l'autre)
                st = self._yv3 = None
        if st is None:
            return self._pass_dir(pose, f)                     # croisement possible : serrer à droite (ou rien)
        self._yield_v = min(p.v_cruise, max(p.yield_speed_v3, st["va"] + 0.5))   # au moins aussi vite que lui
        path = st["path"]
        if path is None:                                       # aucune place : devant lui, le long de son chemin
            sw = st["sweep"]
            if len(sw) >= 2:
                k = int(np.argmin(np.linalg.norm(sw - pose.pos, axis=1)))
                k = min(k, len(sw) - 2)
                u = sw[k + 1] - sw[k]
                n = float(np.linalg.norm(u))
                if n > 1e-6:
                    self._yield_kind = "recul"
                    return u / n
            self._yield_kind = "arrêt"
            return np.zeros(2)
        dd = np.linalg.norm(path - pose.pos, axis=1)
        if float(np.linalg.norm(path[-1] - pose.pos)) < 8.0:
            self._yield_kind = "rangé"                         # à ma place : j'attends qu'il soit passé
            return np.zeros(2)
        i = int(np.argmin(dd))
        j = i
        while j < len(path) - 1 and float(np.linalg.norm(path[j] - pose.pos)) < 18.0:
            j += 1
        to = path[j] - pose.pos
        n = float(np.linalg.norm(to))
        return to / n if n > 1e-6 else np.zeros(2)

    # ------------------------------------------------------------------ étage 3 : routes selon le rôle
    def _grid_params(self, carrying: bool):
        """Paramètres de planification : coût de proximité des murs plus long en portant (le blessé suit derrière)."""
        p = self.p
        if not carrying or p.wall_cost_cells_carry == p.wall_cost_cells:
            return p
        if self._gp_carry is None:
            self._gp_carry = replace(p, wall_cost_cells=p.wall_cost_cells_carry)
        return self._gp_carry

    def _lane_cost(self, t) -> Optional[np.ndarray]:
        """Voies des porteurs : surcoût lane_cost dans les passages étroits (classes un / deux) à moins de lane_px des
        routes annoncées des porteurs (lane_horizon pas). Pour les drones sans blessé : le double flux se sépare là où
        un autre chemin existe."""
        p, m = self.p, self.world.map
        routes = []
        for a in self.world.others():
            if t - a.t > 10 or a.mission.kind not in (MissionKind.CARRY, MissionKind.DROP):
                continue
            P = [a.pos] + [(w.x, w.y) for w in a.route if t <= w.eta <= t + p.lane_horizon]
            if len(P) >= 2:
                routes.append(np.array(P, float))
        if not routes:
            return None
        nar = self._narrow_mask(t)
        img = np.zeros(nar.shape, np.uint8)
        th = 2 * int(p.lane_px // m.res) + 1
        for P in routes:
            ix, iy = m.world_to_cell(P)
            cv2.polylines(img, [np.stack([iy, ix], axis=1).astype(np.int32)], False, 1, thickness=th)
        lane = (img > 0) & ((nar == keypoints.ONE) | (nar == keypoints.TWO))
        if not lane.any():
            return None
        return lane.astype(np.float32) * p.lane_cost
