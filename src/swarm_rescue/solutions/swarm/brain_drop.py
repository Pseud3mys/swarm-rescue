"""Places de dépose : plusieurs porteurs déposent en même temps, chacun à sa place le long des
faces ACCESSIBLES du centre de secours.

Faces accessibles : là où le capteur sémantique voit le centre (points de surface). Une face cachée derrière un mur collé
n'est jamais vue, donc jamais de place derrière (la carte lidar, elle, confond le mur collé avec le bord du centre).
Places : à drop_off px de la surface vue SUR le rayon qui l'a vue (libre de mur par construction ; un simple critère de
distance plaçait des places derrière les murs collés), les plus dégagées d'abord, écartées de drop_gap. Réservation par
radio : la cible annoncée de ma mission CARRY est ma place ; deux porteurs sur la même : le plus près la garde. Plus de
place libre : j'attends à distance (drop_wait px) qu'une se libère.
"""
from __future__ import annotations

import math
from typing import Optional

import numpy as np

from .schema import MissionKind


class DropMixin:
    def _drop_observe(self, pose, f) -> None:
        """Points de surface du centre de secours vus par le capteur sémantique (un par case de 8 px)."""
        if pose.sigma >= self.p.max_pose_sigma_for_mapping:
            return
        for d in f.semantic:
            if d.kind != "rescue" or not np.isfinite(d.distance):
                continue
            a = pose.theta + d.angle
            u = np.array((math.cos(a), math.sin(a)))
            q = pose.pos + d.distance * u
            self._rc_pts.setdefault((int(q[0] // 8), int(q[1] // 8)), (float(q[0]), float(q[1])))
            if d.distance >= self.p.drop_off:           # le point du rayon à drop_off de la surface : place possible
                c = q - self.p.drop_off * u
                self._rc_cand.setdefault((int(c[0] // 8), int(c[1] // 8)), (float(c[0]), float(c[1])))

    def _drop_slots_update(self, t, grid) -> None:
        """Complète la liste des places (elles ne bougent plus une fois choisies : les réservations restent stables)."""
        p = self.p
        if not self._rc_cand or (self._slots_t is not None and t - self._slots_t < 25):
            return
        self._slots_t = t
        C = np.array(list(self._rc_cand.values()), float)
        S = np.array(list(self._rc_pts.values()), float)
        m = grid.m
        cx, cy = m.world_to_cell(C)
        dist = np.sqrt(((C[:, None, :] - S[None, :, :]) ** 2).sum(-1)).min(axis=1)
        ok = np.nonzero(grid.trav[cx, cy] & grid.free[cx, cy] & (dist >= p.drop_off - 8.0))[0]
        clear = np.minimum(grid.wall_d[cx, cy] * m.res, 40.0)
        for i in sorted(ok, key=lambda k: (-clear[k], cx[k], cy[k])):
            if all(np.linalg.norm(C[i] - s) >= p.drop_gap for s in self._slots) and self._slot_open(C[i], S, grid):
                self._slots.append(np.array(C[i], float))

    def _slot_open(self, c, S, grid) -> bool:
        """La bande place -> face est-elle libre sur la largeur du drone et du blessé (drop_half) ? Le rayon qui a vu la
        surface a une largeur nulle : il passe à 5 px du bout d'un mur (carte 01, place (43, 132) : porteur bloqué 1 579
        pas). Les cases de mur à moins de 12 px d'un point de surface vu sont le bord du centre lui-même."""
        p, m = self.p, grid.m
        s = S[int(np.argmin(((S - c) ** 2).sum(1)))]
        L = float(np.linalg.norm(s - c))
        if L < 1e-6:
            return False
        u = (s - c) / L
        ix, iy = np.nonzero(grid.closed)
        Q = m.cell_to_world(ix, iy)
        rel = Q - c
        al, la = rel @ u, np.abs(rel @ np.array((-u[1], u[0])))
        Q = Q[(al > -p.robot_radius) & (al < L + 4.0) & (la < p.drop_half)]
        return not len(Q) or bool((np.sqrt(((Q[:, None] - S[None]) ** 2).sum(-1)).min(axis=1) < 12.0).all())

    def _drop_watch(self, t, pose) -> None:
        """Près de ma place depuis drop_give_up pas sans sauvetage : elle ne marche pas. TOUJOURS déclenché :
          - une autre place jamais ratée existe : j'en change ;
          - sinon (une seule connue, ou toutes ratées) : j'oublie ce que j'ai retenu du centre (surface, places, échecs) et
            je repars de ce que le capteur voit maintenant, en fonçant à vue en attendant. Un point de surface retenu avec
            une mauvaise pose restait pour toujours (M02 : face mémorisée 27 px trop près, porteur bloqué 3 500 pas)."""
        if self._slot is None or math.dist(pose.pos, self._slot) > 60.0:
            return
        self._slot_n += 1
        if self._slot_n > self.p.drop_give_up:
            k = min(range(len(self._slots)), key=lambda i: math.dist(self._slots[i], self._slot))
            self._slot_bad[k] = t
            if all(i in self._slot_bad for i in range(len(self._slots))):
                self._rc_pts, self._rc_cand, self._slots, self._slots_t, self._slot_bad = {}, {}, [], None, {}
                self.n_drop_reset = getattr(self, "n_drop_reset", 0) + 1
            self._slot, self._slot_n = None, 0
            self._plan_reason = self._plan_reason or "carry-change"

    def _drop_taken(self, t, slot, my_dist) -> bool:
        """Un autre porteur annonce cette place, et il passe avant moi (plus près d'elle, puis plus petit identifiant)."""
        for a in self.world.others():
            if t - a.t > self.p.lease or a.health <= 0 or a.mission.kind != MissionKind.CARRY or a.mission.target is None:
                continue
            if math.dist(a.mission.target, slot) > 0.6 * self.p.drop_gap:
                continue
            his = math.dist(a.pos, slot)
            if his < my_dist - 15.0 or (abs(his - my_dist) <= 15.0 and a.origin < self.me):
                return True
        return False

    def _drop_slot(self, t, pose, grid) -> Optional[np.ndarray]:
        """Ma place : je la garde tant que personne ne passe avant moi ; sinon la libre la moins chère. None : aucune."""
        self._drop_slots_update(t, grid)
        if self._slot is not None and not self._drop_taken(t, self._slot, math.dist(pose.pos, self._slot)) \
                and math.isfinite(grid.cost_to(self._slot)):
            return self._slot
        # jamais ratée d'abord, puis l'échec le plus ancien ; à égalité la moins chère
        free = [(self._slot_bad.get(k, -1), grid.cost_to(s), k) for k, s in enumerate(self._slots)
                if not self._drop_taken(t, s, math.dist(pose.pos, s))]
        free = [x for x in free if math.isfinite(x[1])]
        new = self._slots[min(free)[2]] if free else None
        if new is None or self._slot is None or math.dist(new, self._slot) > 1.0:
            self._slot_n = 0
        self._slot = new
        return self._slot

    def _drop_face(self) -> Optional[np.ndarray]:
        """Point de surface du centre le plus proche de ma place : le blessé fonce dessus."""
        if self._slot is None or not self._rc_pts:
            return None
        S = np.array(list(self._rc_pts.values()), float)
        return S[int(np.argmin(((S - self._slot) ** 2).sum(1)))]
