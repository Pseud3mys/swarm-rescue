"""Partie sans affichage ni rendu, pour aller plus vite qu'une vraie : `swarm_bench.py --rapide` (docs/BANC_RAPIDE.md).

Rien de l'agent n'est réécrit : ce sont les vrais SlamDrone, Body, cerveau, main, radio. Deux choses changent :
  - `Boucle` remplace la fenêtre du simulateur (GuiSR) : mêmes phases, dans le même ordre, sans dessin ;
  - `Rayons` remplace le calcul des rayons du lidar et du sémantique (RayCompute) : au lieu de redessiner toute la carte
    à chaque pas, le décor est dessiné une fois et les corps qui bougent sont cherchés à part, avec leur vrai dessin.
Une troisième, sur l'agent, qui se coupe (--sans-repos) : un drone garé, sans but, refait sa route et sa décision à la
cadence normale (tous les 5 pas) et non à chaque pas. C'est ce qui coûte le plus cher par drone dans une partie.
"""
from __future__ import annotations

import math

import cv2
import numpy as np


class Rayons:
    """Remplace RayCompute (même interface : add, remove, uid_provider, update_sensors)."""

    def __init__(self, pg, movers):
        """pg : Playground ; movers : entités qui bougent (drones et blessés), effacées du décor."""
        self.pg, self.real, self.movers = pg, pg.ray_compute, movers
        self.sensors = list(self.real._sensors)
        self.shape = {m.uid: self._shape(m) for m in movers}  # uid -> (pixels opaques du dessin, échelle, rayon)
        self._draw()

    # ------------------------------------------------------------------ ce que le Playground attend d'un RayCompute
    @property
    def uid_provider(self):
        return self.real.uid_provider

    def add(self, sensor) -> None:
        if sensor not in self.sensors:
            self.sensors.append(sensor)

    def remove(self, sensor) -> None:
        if sensor in self.sensors:
            self.sensors.remove(sensor)

    @staticmethod
    def _shape(m) -> tuple:
        """Les capteurs voient tout pixel non transparent du dessin d'un corps (EmbodiedEntity)."""
        sp = m.get_sprite()
        on = np.asarray(sp.texture.image)[..., 3] != 0
        h, w = on.shape
        y, x = np.nonzero(on)
        k = float(np.atleast_1d(sp.scale)[0])
        r = k * float(np.hypot(np.abs(x + 0.5 - w / 2) + 0.5, np.abs(y + 0.5 - h / 2) + 0.5).max())
        return on, k, r

    # ------------------------------------------------------------------ décor
    def _statics(self) -> tuple:
        return tuple(e.uid for e in self.pg.elements if e not in self._mov)

    def _draw(self) -> None:
        """Dessin unique du décor : uid par pixel (0 : libre) et distance de chaque pixel libre au décor."""
        self._mov = set(self.movers)
        v = self.real.uid_provider
        v.render_uids()
        im = v.read_uid_image().astype(np.int64)
        ids = im[..., 0] + 256 * im[..., 1] + 65536 * im[..., 2]
        for m in self.movers:
            on = ids == m.uid
            ids[on] = 0                                       # corps effacé : ce qu'il cachait est du sol libre
        self.ids = ids
        self.dist = cv2.distanceTransform((ids == 0).astype(np.uint8), cv2.DIST_L2, 5).astype(np.float32)
        self.known = self._statics()

    # ------------------------------------------------------------------ rayons
    def update_sensors(self) -> None:
        if self._statics() != self.known:                     # un mur ou une caisse a disparu
            self._draw()
        live = [s for s in self.sensors if getattr(s, "due", True)]
        if not live:
            return
        view = self.pg.uid_view.sprites
        bodies = [(m.uid, *m.position, m.angle) for m in self.movers if not m.removed and m in view]
        C = np.array([b[1:3] for b in bodies], float).reshape(-1, 2)
        far = np.array([self.shape[b[0]][2] for b in bodies])
        res = [s.resolution for s in live]
        P = np.repeat(np.array([(s.position[0], s.position[1]) for s in live], float), res, axis=0)
        R = np.repeat(np.array([s.max_range for s in live], float), res)
        a = np.concatenate([np.linspace(s.angle - s.fov / 2, s.angle + s.fov / 2, s.resolution) for s in live])
        U = np.stack((np.cos(a), np.sin(a)), 1)
        d, uid = self._walls(P, U, R)
        i0 = 0
        for s, n in zip(live, res):
            k = slice(i0, i0 + n)
            i0 += n
            hide = {s.anchor.uid, *s.invisible_ids}
            near = np.nonzero(np.hypot(*(C - P[k.start]).T) < s.max_range + far)[0]
            self._bodies(P[k.start], U[k], d[k], uid[k], [bodies[b] for b in near if bodies[b][0] not in hide])
            h = np.zeros((n, 10))
            h[:, 0:2] = h[:, 2:4] = P[k] + d[k, None] * U[k]
            h[:, 6:8] = P[k]
            h[:, 8], h[:, 9] = uid[k], d[k]
            s.update_hitpoints(h)

    def _walls(self, P, U, R):
        """Distance au décor le long de chaque rayon (portée si rien) : on avance de la distance libre, 1 px au moins."""
        H, W = self.ids.shape
        d = np.zeros(len(P))
        uid = np.zeros(len(P), np.int64)
        go = np.arange(len(P))
        ox, oy = W / 2.0, H / 2.0
        while len(go):
            x = np.clip((P[go, 0] + d[go] * U[go, 0] + ox).astype(np.int32), 0, W - 1)
            y = np.clip((P[go, 1] + d[go] * U[go, 1] + oy).astype(np.int32), 0, H - 1)
            free = self.dist[y, x]
            hit = free < 0.5
            if hit.any():
                uid[go[hit]] = self.ids[y[hit], x[hit]]
            d[go] += np.where(hit, 0.0, np.maximum(free - 1.5, 1.0))
            keep = ~hit & (d[go] < R[go])
            go = go[keep]
        d = np.where(uid == 0, R, d)
        return d, uid

    def _bodies(self, p, U, d, uid, bodies) -> None:
        """Corps qui bougent devant le décor : d et uid corrigés sur place. Chaque rayon qui passe à portée d'un corps est
        suivi pixel par pixel dans le dessin du corps, tourné de son angle."""
        for u, x, y, ang in bodies:
            on, k, r = self.shape[u]
            cx, cy = x - p[0], y - p[1]
            n2 = cx * cx + cy * cy
            along = U[:, 0] * cx + U[:, 1] * cy
            i = np.nonzero((n2 - along * along < r * r) & (along > -r) & (along - r < d))[0]
            if not len(i):
                continue
            t = np.maximum(along[i, None] + np.arange(-math.ceil(r), math.ceil(r) + 1), 0.0)
            qx, qy = t * U[i, 0:1] - cx, t * U[i, 1:2] - cy
            c, s = math.cos(ang), math.sin(ang)
            h, w = on.shape
            col = np.floor((c * qx + s * qy) / k + w / 2).astype(np.int32)
            row = np.floor(h / 2 - (-s * qx + c * qy) / k).astype(np.int32)
            inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)
            hit = inside & on[np.clip(row, 0, h - 1), np.clip(col, 0, w - 1)]
            j = hit.argmax(1)
            t = t[np.arange(len(i)), j]
            ok = hit.any(1) & (t < d[i])
            d[i[ok]], uid[i[ok]] = t[ok], u


def rest(drones) -> None:
    """Drone garé sans but : route et décision tous les PLAN_PERIOD pas (Navigator.due les demande à chaque pas)."""
    from swarm_rescue.solutions.agent_slam.missions import IDLE, RETURN

    def patch(b):
        nav, due = b.nav, b.nav.due
        nav.due = lambda t: nav.period_over(t) if nav.goal is None and b.parked and b.kind in (IDLE, RETURN) else due(t)

    for d in drones:
        make = d._make_brain

        def made(make=make):
            b = make()
            patch(b)
            return b
        d._make_brain = made


class Boucle:
    """La boucle de GuiSR.on_update (gui_sr.py) sans fenêtre : messages, commandes, pas de simulation, sauvés."""

    def __init__(self, the_map, limit, repos=True):
        self.m, self.pg, self.drones, self.limit = the_map, the_map.playground, the_map.drones, limit
        self._rescued_number = self.rescued_number = 0
        self._full_rescue_timestep = 0
        self._terminate = False
        movers = [d.base for d in self.drones] + list(the_map._wounded_persons)
        self.pg._ray_compute = Rayons(self.pg, movers)
        if repos:
            rest(self.drones)

    def run(self) -> None:
        m, pg, drones = self.m, self.pg, self.drones
        pg.step(all_commands={}, all_messages={})
        t = 1
        while not self._terminate:
            t += 1
            m.explored_map.update_drones(drones)
            messages, commands = {}, {}
            for d in drones:
                with d.participant_code():
                    msg = d.define_message_for_all()
                messages[d] = {d.communicator: (None, msg)}
            for d in drones:
                commands[d] = {}
                if d.removed or d.is_dead:
                    continue
                d.elapsed_timestep = t
                with d.participant_code():
                    commands[d] = d.control()
            pg.step(all_commands=commands, all_messages=messages)
            new = sum(d.reward for d in drones)
            if new:
                self._rescued_number += new
                self.rescued_number = int(self._rescued_number)
            if self.rescued_number == len(m._wounded_persons) and not self._full_rescue_timestep:
                self._full_rescue_timestep = t
            if self.limit is not None and t > self.limit:
                self._terminate = True
