"""Asservissement : (pose, vitesse, route, lidar) -> commandes.

Le drone est une masse commandée en FORCE avec très peu de frottement et une rotation très lente :
  - on pilote en vitesse (holonome : avant + latéral), jamais en tournant sur place ;
  - on respecte la distance de freinage : v <= sqrt(2 * a_frein * distance_libre) vers la fin de route,
    dans les virages et devant les obstacles vus au lidar ;
  - le cap est simplement maintenu (rotation ~ 0).
"""
from __future__ import annotations

import math
from typing import Optional

import numpy as np

from .geom import stop_speed

from .config import Params
from .schema import Command, Pose, Route


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class PathFollower:
    def __init__(self, params: Params):
        self.p = params
        self.route: Optional[Route] = None
        self.seg = 0
        self.last_cmd_mag = 0.0
        self._pc = None          # dernière projection : (clé, résultat) ; appelée ~8 fois par pas, même position
        self._rc = None          # dernier « reste de route » : (clé, valeur)

    def set_route(self, route: Optional[Route]) -> None:
        self.route = route
        self.seg = 0
        self._pc = self._rc = None

    # ---------------------------------------------------------------------------
    def remaining(self, pos) -> float:
        """Longueur de route restante à partir de la projection de `pos`."""
        if self.route is None or len(self.route) == 0:
            return 0.0
        key = (id(self.route), float(pos[0]), float(pos[1]), self.seg)
        if self._rc is not None and self._rc[0] == key:
            self._project(pos)                     # même effet de bord sur self.seg que sans cache
            return self._rc[1]
        P = self.route.pts
        proj, seg, _ = self._project(pos)
        if seg + 1 >= len(P):
            return float(np.linalg.norm(P[-1] - pos))
        rest = np.linalg.norm(np.diff(P[seg + 1:], axis=0), axis=1).sum() if seg + 2 <= len(P) - 1 else 0.0
        val = float(np.linalg.norm(P[seg + 1] - proj) + rest)
        self._rc = (key, val)
        return val

    def _project(self, pos):
        # cache exact : même route, même position, même segment de départ -> même résultat (et même self.seg)
        key = (id(self.route), float(pos[0]), float(pos[1]), self.seg)
        if self._pc is not None and self._pc[0] == key:
            r = self._pc[1]
            self.seg = r[1]
            return r
        r = self._project_raw(pos)
        self._pc = (key, r)
        return r

    def _project_raw(self, pos):
        P = self.route.pts
        if len(P) == 1:
            return P[0], 0, 0.0
        lo, hi = self.seg, min(self.seg + 8, len(P) - 1)
        best = (1e18, None, lo, 0.0)
        for i in range(lo, hi):
            a, b = P[i], P[i + 1]
            ab = b - a
            L2 = float(ab @ ab)
            s = 0.0 if L2 < 1e-9 else float(np.clip((pos - a) @ ab / L2, 0.0, 1.0))
            q = a + s * ab
            d = float(np.linalg.norm(pos - q))
            if d < best[0]:
                best = (d, q, i, s)
        self.seg = best[2]
        return best[1], best[2], best[0]

    def _carrot(self, proj, seg, dist_ahead):
        P = self.route.pts
        pt, left = proj, dist_ahead
        for i in range(seg, len(P) - 1):
            nxt = P[i + 1]
            d = float(np.linalg.norm(nxt - pt))
            if d >= left:
                return pt + (nxt - pt) * (left / max(d, 1e-9))
            left -= d
            pt = nxt
        return P[-1]

    # ---------------------------------------------------------------------------
    def command(self, pose: Pose, v_est: np.ndarray, ranges: Optional[np.ndarray], angles: Optional[np.ndarray],
                theta_ref: float, v_cruise: float, grasp: int = 0, hold: bool = False,
                override_dir: Optional[np.ndarray] = None, override_speed: float = 0.0,
                end_stop: bool = True, repulse: bool = True, accel: Optional[float] = None,
                tow_axis: Optional[float] = None) -> Command:
        """`accel` : accélération obtenue pour une commande de 1 (plus faible en portant un blessé)."""
        p = self.p
        accel = p.accel_per_cmd if accel is None else accel
        a_b = p.brake_frac * accel
        pos = pose.pos
        v_des = np.zeros(2)
        u = None

        if override_dir is not None:                                   # approche finale à vue, esquive, dégagement
            u, vt = override_dir, override_speed
            if repulse and ranges is not None and float(np.linalg.norm(u)) > 1e-6:
                vt = min(vt, self._clearance_cap(pose, ranges, angles, u, a_b))   # même freinage que sur la route
            v_des = u * vt
        elif self.route is not None and len(self.route) > 0 and not hold:
            proj, seg, off = self._project(pos)
            P = self.route.pts
            s_rem = self.remaining(pos)
            vt = v_cruise
            if end_stop:
                vt = min(vt, math.sqrt(2 * a_b * max(s_rem - 6.0, 0.0)))
            # virages à venir
            s_acc = float(np.linalg.norm(P[min(seg + 1, len(P) - 1)] - proj))
            for i in range(seg + 1, min(seg + 6, len(P) - 1)):
                d1, d2 = P[i] - P[i - 1], P[i + 1] - P[i]
                n1, n2 = np.linalg.norm(d1), np.linalg.norm(d2)
                if n1 > 1e-6 and n2 > 1e-6:
                    ang = math.acos(float(np.clip(d1 @ d2 / (n1 * n2), -1, 1)))
                    vc = v_cruise * (1.0 - ang / math.pi) ** 2
                    vt = min(vt, math.sqrt(vc * vc + 2 * a_b * s_acc))
                s_acc += float(n2)
                if s_acc > 400:
                    break
            # point visé : à la distance parcourue en lookahead_time pas à la vitesse PRÉVUE (virages, fin de route ; pas
            # la vitesse mesurée, pas de rétroaction), entre lookahead_min et lookahead : loin en ligne droite (pas
            # d'oscillation, la boucle de vitesse a du retard), près dans les virages où l'on ralentit (on garde sa voie au
            # lieu de couper vers l'intérieur, sur la voie d'en face dans un virage à gauche)
            look = min(p.lookahead, max(p.lookahead_min, vt * p.lookahead_time))
            carrot = self._carrot(proj, seg, look)
            to = carrot - pos
            nrm = float(np.linalg.norm(to))
            if nrm > 1e-6:
                u = to / nrm
            # distance libre devant (lidar)
            if ranges is not None and u is not None:
                vt = min(vt, self._clearance_cap(pose, ranges, angles, u, a_b))
            v_des = (u * vt) if u is not None else np.zeros(2)

        # freinage vers les obstacles proches (coupé quand on veut justement toucher la cible)
        if repulse and ranges is not None and angles is not None:
            v_des = self._brake_guard(pose, ranges, angles, v_des, a_b)

        # rejoindre v_des en vel_time_const pas + compenser le frottement (v_next = drag * v + a)
        a_des = (v_des - v_est) / p.vel_time_const + (1.0 - p.drag) * v_est
        cmd_w = a_des / accel
        n = float(np.linalg.norm(cmd_w))
        if n > 1.0:
            cmd_w /= n
        self.last_cmd_mag = min(n, 1.0)
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        fwd = c * cmd_w[0] + s * cmd_w[1]
        lat = -s * cmd_w[0] + c * cmd_w[1]
        if tow_axis is not None:
            # porteur : on se déplace surtout dans l'axe du blessé (devant ou derrière soi), peu de côté, comme un
            # véhicule qui tracte ; un écart plus grand que tow_lat_ratio (~60°) attend que la rotation rattrape. Le cap
            # estimé est moins précis que la position : ce rapport tolère une erreur de cap modérée
            e = np.array((math.cos(tow_axis), math.sin(tow_axis)))
            cb = np.array((fwd, lat))
            par = float(cb @ e)
            perp = cb - par * e
            lim = p.tow_lat_ratio * abs(par) + 0.05
            npp = float(np.linalg.norm(perp))
            if npp > lim:
                cb = par * e + perp * (lim / npp)
            fwd, lat = float(cb[0]), float(cb[1])
        err = _wrap(theta_ref - pose.theta)
        rot = float(np.clip(err * p.rot_gain, -1.0, 1.0)) if abs(err) > 0.03 else 0.0
        return Command(float(fwd), float(lat), rot, grasp)

    def _clearance_cap(self, pose, ranges, angles, u, a_b) -> float:
        p = self.p
        rel = np.asarray(angles) + pose.theta - math.atan2(u[1], u[0])
        rel = (rel + np.pi) % (2 * np.pi) - np.pi
        ok = (np.abs(rel) < math.radians(40)) & np.isfinite(ranges)
        if not ok.any():
            return 99.0
        along = ranges[ok] * np.cos(rel[ok])
        # largeur du corridor : on ne s'inquiète que des rayons qui passent dans la largeur du drone
        lateral = np.abs(ranges[ok] * np.sin(rel[ok]))
        blocking = lateral < 14.0     # largeur balayée (corps 12 px + 2), comme _brake_guard : à 18, les murs d'un couloir de 39 px freinaient sans cesse
        if not blocking.any():
            return 99.0
        clear = float(along[blocking].min()) - p.wall_margin
        return math.sqrt(2 * a_b * max(clear, 0.0))

    def _brake_guard(self, pose, ranges, angles, v, a_b: float) -> np.ndarray:
        """Contrainte de freinage vers chaque obstacle vu au lidar (mur, autre drone) à moins de brake_look px : la
        vitesse qui s'en APPROCHE est limitée à ce qui permet encore de s'arrêter à guard_dist px (retard de la boucle de
        vitesse ctl_lag, puis freinage v² / 2a : un porteur, trois fois plus lourd, freine trois fois plus long). Un drone
        qui longe un mur n'est pas poussé (il ne s'en approche pas : il garde sa voie) ; un drone qui fonce vers un
        obstacle freine à temps, selon la distance. Déjà plus près que guard_dist : léger recul (guard_push).
        Remplace la répulsion (poussée dans toutes les directions jusqu'à 28 px, qui recentrait tout le monde dans les
        couloirs) et le garde-fou à seuil fixe. Un contact coûte un point de vie, même lentement.
        Glisser : si la contrainte enlève presque toute la vitesse voulue (je vise un mur : coin, point visé mal placé,
        erreur de position ou de cap), la même vitesse est réorientée LE LONG de l'obstacle, du côté le plus proche de la
        direction voulue, puis contrainte à nouveau (au lieu de rester figé contre le mur : porteurs bloqués 50 à 130 pas
        dans les coins). Tout est lu au lidar, dans le repère du drone : robuste à une erreur de position.
        Murs de côté : un point hors de la bande que le corps va balayer (à plus de SWEEP px de l'axe de la marche) ne
        limite que la vitesse DE CÔTÉ vers lui, pas la marche (avant : les rayons obliques voyaient « s'approcher » du mur
        d'un couloir qu'on longe : 0,6 px/pas). Passage étroit (obstacles des deux côtés à ma hauteur) : la distance de
        garde se réduit à la marge réelle (corps + la moitié du jeu), sinon 20 px de chaque côté dans 39 px de large."""
        p = self.p
        r = np.asarray(ranges, float)
        near = np.isfinite(r) & (r < p.brake_look)
        rays = [(np.array((math.cos(a), math.sin(a))), float(ri)) for a, ri in zip(np.asarray(angles)[near] + pose.theta, r[near])]

        BODY, SWEEP = 12.0, 14.0                       # px : demi-côté du corps, demi-largeur balayée (corps + 2)
        v0 = np.asarray(v, float)
        s0 = float(np.linalg.norm(v0))
        u = v0 / s0 if s0 > 0.3 else None              # sens de marche voulu
        side = None if u is None else np.array((-u[1], u[0]))
        guard = p.guard_dist
        if u is not None:
            # obstacles à ma hauteur de chaque côté : largeur réelle du passage
            lr = [min((abs(ri * float(n @ side)) for n, ri in rays
                       if abs(ri * float(n @ u)) < BODY and float(n @ side) * k > 0.0), default=None) for k in (1.0, -1.0)]
            if lr[0] is not None and lr[1] is not None:
                half = 0.5 * (lr[0] + lr[1])
                guard = min(guard, max(BODY + 1.0, BODY + 0.5 * (half - BODY)))
        # un côté n'est un mur « longé » que si ses points hors de la bande forment une droite parallèle à la marche
        # (à 20° près, résidu < 4 px, bruit du lidar compris) ; un mur en biais ou des obstacles épars restent freinés
        # comme avant
        parallel = set()
        if u is not None:
            pts = [(ri * float(n @ u), ri * float(n @ side)) for n, ri in rays]
            for k in (1.0, -1.0):
                S = np.array([q for q in pts if q[1] * k >= SWEEP], float)
                if len(S) >= 5 and np.ptp(S[:, 0]) >= 20.0:
                    slope, off = np.polyfit(S[:, 0], S[:, 1], 1)
                    if abs(slope) < 0.36 and float(np.sqrt(np.mean((S[:, 1] - slope * S[:, 0] - off) ** 2))) < 4.0:
                        parallel.add(k)
        limits = []                                    # (direction, distance restante)
        for n, ri in rays:
            lat = 0.0 if u is None else ri * float(n @ side)
            if abs(lat) >= SWEEP and (1.0 if lat > 0.0 else -1.0) in parallel:
                limits.append((side if lat > 0.0 else -side, abs(lat) - guard))
            else:
                limits.append((n, ri - guard))

        def constrain(v):
            for n, room in limits:
                allowed = stop_speed(room, p.ctl_lag, a_b * p.brake_use) if room > 0.0 else -p.guard_push * (-room) / guard
                toward = float(v @ n)
                if toward > allowed:
                    v = v - (toward - allowed) * n
            return v

        v = constrain(v0)
        if s0 > 0.5 and float(np.linalg.norm(v)) < p.slide_frac * s0 and rays:
            # normale moyenne des obstacles proches (pondérée par la proximité) ; tangente du côté de la vitesse voulue
            w = [(max(p.brake_look - ri, 0.0), n) for n, ri in rays]
            nm = sum(k * n for k, n in w)
            nn = float(np.linalg.norm(nm))
            if nn > 1e-6:
                nm = nm / nn
                tg = np.array((-nm[1], nm[0]))
                if float(tg @ v0) < 0.0:
                    tg = -tg
                v = constrain(tg * s0)
        return v
