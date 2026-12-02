"""Blessés sur ma route : les contourner (coût de chemin, pas un mur), sinon en écarter un du passage puis continuer.

Les blessés sont retirés de la carte des murs : sans coût, la route passait à travers et un explorateur qui ne prend pas le
blessé (coût d'opportunité) butait dessus (F02 : arrêts de 60 à 190 pas au contact).
  1. _wounded_cost : surcoût autour des blessés libres connus, pour TRACER les routes (pas pour l'enchère des tâches).
  2. _shift_check : explorateur arrivé devant un blessé immobile, et aucun chemin ne passe avec la taille du drone :
     sous-mission DROP (le prendre, le poser hors du passage, tout près). Je garde ma zone (tâche annoncée) pendant ce
     temps, et je la reprends après. Ce blessé m'est interdit drop_self_ban pas : jamais « déposer puis ramener à la base ».
"""
from __future__ import annotations

import math
from dataclasses import replace
from typing import Optional

import cv2
import numpy as np

from .geom import _closest_on_polyline
from .pathing import PlanGrid
from .schema import Mission, MissionKind, ObjKind, ObjState


class ShiftMixin:

    def _free_wounded(self) -> list:
        return [o for o in self.world.objects_view(ObjKind.WOUNDED) if o.state == ObjState.SEEN]

    def _wounded_cost(self, skip=None) -> Optional[np.ndarray]:
        """Surcoût par case : wounded_cost au contact (drone + blessé), puis décroît jusqu'à wounded_avoid px. `skip` :
        blessé que je vais chercher (son disque n'a pas à m'écarter)."""
        p, m = self.p, self.world.map
        obs = [np.asarray(o.pos, float) for o in self._free_wounded()
               if skip is None or math.dist(o.pos, skip) > 40.0]
        if p.wounded_cost <= 0.0 or not obs:
            return None
        r0, r1 = p.robot_radius + p.wounded_radius, p.wounded_avoid
        out = np.zeros((m.W, m.H), np.float32)
        k = int(r1 / m.res) + 2
        for q in obs:
            cx, cy = (int(v[0]) for v in m.world_to_cell(q))
            x0, x1, y0, y1 = max(cx - k, 0), min(cx + k + 1, m.W), max(cy - k, 0), min(cy + k + 1, m.H)
            gx, gy = np.meshgrid(np.arange(x0, x1), np.arange(y0, y1), indexing="ij")
            P = m.cell_to_world(gx, gy)
            d = np.hypot(P[..., 0] - q[0], P[..., 1] - q[1])
            out[x0:x1, y0:y1] = np.maximum(out[x0:x1, y0:y1], p.wounded_cost * np.clip((r1 - d) / (r1 - r0), 0.0, 1.0))
        return out

    def _ahead(self, pose, length: float) -> Optional[np.ndarray]:
        """Ma route, de ma position à `length` px devant."""
        if self.route is None or len(self.route.pts) < 2:
            return None
        proj, seg, _ = self.follower._project(pose.pos)
        out, left = [np.asarray(proj, float)], length
        for q in self.route.pts[seg + 1:]:
            q = np.asarray(q, float)
            d = float(np.linalg.norm(q - out[-1]))
            if d >= left:
                out.append(out[-1] + (q - out[-1]) * (left / max(d, 1e-6)))
                break
            out.append(q)
            left -= d
        return np.array(out) if len(out) >= 2 else None

    def _shift_check(self, t, pose, f) -> None:
        p = self.p
        sh = self._shift
        if sh is not None:
            if self.mission.kind != MissionKind.DROP:                 # abandonné (zone prise par un autre, blessé parti)
                self._shift = None
            elif f.carrying and t - self._carry_since > p.shift_max:  # trop long : je le pose ici
                self.mission = replace(self.mission, dest=(float(pose.x), float(pose.y)))
            elif not f.carrying and t - sh["t0"] > p.shift_max:       # saisie ratée : je renonce, je reprends ma zone
                self._shift_ban.append((np.asarray(self.mission.target, float), t + p.drop_self_ban))
                self._shift, self.mission, self._plan_reason = None, Mission(MissionKind.IDLE), "stuck"
            return
        if not p.wounded_shift or f.carrying or self._homing or self._probe is not None \
                or self.mission.kind != MissionKind.EXPLORE or self.mission.target is None:
            return
        A = self._ahead(pose, 120.0)
        if A is None:
            return
        r0 = p.robot_radius + p.wounded_radius
        self._shift_ban = [(q, e) for q, e in self._shift_ban if e > t]
        near = [o for o in self._free_wounded() if math.dist(o.pos, pose.pos) < 75.0
                and _closest_on_polyline(A, np.asarray(o.pos, float))[1] < r0 - 2.0
                and all(math.dist(q, o.pos) > 40.0 for q, _ in self._shift_ban)
                and self.world.wounded_class(o) != "moving"]
        if not near:
            return
        o = min(near, key=lambda o: math.dist(o.pos, pose.pos))
        w0 = np.asarray(o.pos, float)
        for a in self.world.others():                                 # quelqu'un vient le prendre bientôt : j'attends
            if t - a.t <= p.lease and a.mission.kind in (MissionKind.GOTO_WOUNDED, MissionKind.DROP) \
                    and a.mission.target is not None and math.dist(a.mission.target, w0) < 50.0 \
                    and a.route and a.route[-1].eta - t < p.shift_wait:
                return
        # un chemin passe-t-il avec la taille du drone ? (blessés = disques durs de contact, murs gonflés normalement)
        g = PlanGrid(self.world, p, pose.pos)
        for b in self._free_wounded():
            cx, cy = (int(v[0]) for v in g.m.world_to_cell(b.pos))
            k = int(r0 / g.m.res) + 2
            x0, x1, y0, y1 = max(cx - k, 0), min(cx + k + 1, g.W), max(cy - k, 0), min(cy + k + 1, g.H)
            gx, gy = np.meshgrid(np.arange(x0, x1), np.arange(y0, y1), indexing="ij")
            P = g.m.cell_to_world(gx, gy)
            g.trav[x0:x1, y0:y1] &= np.hypot(P[..., 0] - b.pos[0], P[..., 1] - b.pos[1]) > r0
        sx, sy = g.start
        g.trav[max(sx - 1, 0):sx + 2, max(sy - 1, 0):sy + 2] = True   # je suis peut-être déjà au contact
        g.solve()
        tgt = np.asarray(self.mission.target, float)
        cur = self.follower.remaining(pose.pos)
        r = g.route_to(tgt, t, self._speed(False))
        if r is not None and math.dist(r.pts[-1], tgt) < 60.0 and r.length < cur + p.shift_detour:
            self.route = r                                            # ça passe : je contourne
            self.follower.set_route(r)
            self._shift_ban.append((w0, t + 40))                      # pas de nouveau calcul à chaque contrôle
            return
        dest = self._shift_dest(w0, A, t)
        if dest is None:
            self._shift_ban.append((w0, t + 100))
            return
        self._shift = {"t0": t, "target": self.mission.target, "task": self._task}
        self.mission = Mission(MissionKind.DROP, (float(w0[0]), float(w0[1])), t, -1, (float(dest[0]), float(dest[1])))
        self.mission_src = "shift"
        self._plan_reason = "stuck"
        self.n_shifts += 1

    def _shift_dest(self, w0, A, t) -> Optional[np.ndarray]:
        """Où le poser : le plus près possible, par du connu, hors de ma route, des passages et des voies, loin des autres
        blessés, avec la place autour (contourné ensuite par tout le monde)."""
        p, world = self.p, self.world
        g = PlanGrid(world, self._grid_params(True), w0, known_only=True)
        g.solve()
        R = np.array(self.route.pts, float)
        near = g._dist * g.m.res                       # coût de chemin pondéré (px) depuis le blessé
        others = [np.asarray(o.pos, float) for o in self._free_wounded() if math.dist(o.pos, w0) > 20.0]
        nar = self._narrow[1] if self._narrow is not None else None
        # une place vaut si un drone passe encore une fois le blessé posé là : le disque de contact ne doit pas couper
        # ma position de ma cible (grille ordinaire, inconnu compris). Indépendant du classement des passages (le bout d'un
        # couloir pas encore vu en entier n'est pas classé étroit : le blessé y était reposé en travers)
        go = PlanGrid(world, p, w0)
        a0, a1 = go.cell(A[0]), go.cell(np.asarray(self.mission.target, float))
        r0 = p.robot_radius + p.wounded_radius + 20.0          # le blessé traîne ~25 px derrière le point où je le lâche

        def passes(q) -> bool:
            tr = go.trav.copy()
            cx, cy = go.cell(q)
            k = int(r0 / go.m.res) + 2
            x0, x1, y0, y1 = max(cx - k, 0), min(cx + k + 1, go.W), max(cy - k, 0), min(cy + k + 1, go.H)
            gx, gy = np.meshgrid(np.arange(x0, x1), np.arange(y0, y1), indexing="ij")
            P = go.m.cell_to_world(gx, gy)
            tr[x0:x1, y0:y1] &= np.hypot(P[..., 0] - q[0], P[..., 1] - q[1]) > r0
            _, lab = cv2.connectedComponents(tr.astype(np.uint8), connectivity=4)
            near = [set(lab[max(c[0] - 2, 0):c[0] + 3, max(c[1] - 2, 0):c[1] + 3].ravel().tolist()) - {0} for c in (a0, a1)]
            return bool(near[0] & near[1])

        # environs entièrement connus : au bord de l'inconnu on ne sait pas s'il reste la place de passer
        unk = cv2.dilate(g.unknown.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13))) > 0
        for lane_ok in (False, True):
            ok = np.isfinite(near) & (near > 40.0) & (near < p.shift_far) & g.free & ~unk & (g.wall_d * g.m.res >= 24.0)
            if nar is not None and nar.shape == ok.shape:
                ok &= nar == 0
            lm = world.lane_mask
            if not lane_ok and lm is not None and lm.shape == ok.shape:
                ok &= ~lm
            ix, iy = np.nonzero(ok)
            if not len(ix):
                continue
            P = g.m.cell_to_world(ix, iy)
            tried = []
            for k in np.argsort(near[ix, iy], kind="stable"):
                q = P[k]
                if any(np.linalg.norm(q - x) < 24.0 for x in tried) or _closest_on_polyline(R, q)[1] <= 60.0                         or any(np.linalg.norm(q - o) <= 50.0 for o in others):
                    continue
                if passes(q):
                    return q
                tried.append(q)
                if len(tried) >= 40:
                    break
        return None
