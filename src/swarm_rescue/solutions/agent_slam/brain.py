"""Mission minimale d'un drone seul, branchée sur la base (base.py) et les manœuvres (handling.py) : explorer, prendre
le blessé suivi le moins cher, le porter au centre de secours, rentrer. Les blessés viennent des pistes (tracks.py).
Pas de com, pas de zones. Sert à faire voler la base ; ce n'est pas la mission finale (le cerveau viendra du modèle).
"""
from __future__ import annotations

import math

import numpy as np

from .base import Navigator
from .config import Params
from .handling import Hand
from .slam import Frame
from .tracks import WOUNDED
from .wallmap import LecteurCarte
from .semantic import SemanticMap
from .tracks import DRONE
from .zones import Zones

SEM_EVERY = 40
import os
RESCUE_SOLID = os.environ.get("RESCUE_SOLID", "0") == "1"     # surface du centre de secours = obstacle de route
# (essai : le drone ne sortait plus de la zone de départ, plus de frontières ; coupé, à revoir)

BUSY = ("approche", "saisie", "tenu", "porte", "depose", "pose", "aligne", "pousse")


class Brain:
    def __init__(self, size_area, t_limit=None, params: Params | None = None, side="devant", turn="arrivee"):
        self.nav = Navigator(size_area, params)
        self.p, self.slam = self.nav.p, self.nav.slam
        self.hand = Hand(self.nav, side, turn)
        self.t_limit = t_limit
        self.home = None
        self.rescue = None            # centre de secours vu (moyenne des points vus)
        self.kind = "idle"
        self.blacklist: list = []     # (point, jusqu'au pas)
        self._progress = (0, None)    # (pas, position) : détection de blocage
        self.events: list = []        # (pas, quoi, détail) : journal de mission
        self.plan_drop = None         # (piste, position) -> (point, mur) pour poser au lieu de livrer ; None : livrer
        self.reader = LecteurCarte()  # noms des blessés collés vus (track.msg)
        self.read_walls = False       # lecteur actif (coût : ~3 scans virtuels par lecture)
        self.posed_at: list = []      # où on a posé des blessés exprès
        self.sem = SemanticMap(self.p)                       # carte sémantique (passages, régions), tous les SEM_EVERY pas
        self.zones = Zones(self.sem)                         # zones sans radio / GPS, épaves, soupçons (zones.py)
        self.sem_ms: list = []

    @property
    def goal(self):
        return self.nav.goal

    @property
    def time_ms(self):
        return self.nav.time_ms

    @property
    def wounded(self):
        """Blessés à prendre : pistes de blessés ni tenues ni sauvées (perdues de vue comprises)."""
        return [q for q in self.slam.tracker.tracks
                if q.kind == WOUNDED and not any(getattr(q, k, False) for k in ("held", "saved", "posed"))
                and not any(np.linalg.norm(q.pos - p) < 35.0 for p in self.posed_at)]

    # ------------------------------------------------------------------ un pas
    def step(self, f: Frame):
        """-> (avant, latéral, rotation, pince)"""
        pose = self.nav.update(f)
        if pose is None:
            return 0.0, 0.0, 0.0, 0
        pos = self.nav.pos
        if self.home is None:
            self.home = pos.copy()
        self._see_rescue(f, pose, pos)
        self._watch_zones(f, pos)
        if self.read_walls and f.t % 5 == 0:              # blessés collés : lire leur nom dans la carte
            self.reader.step(self.slam.tracker.tracks, f.t, self.slam.render_map(), self.p.lo_occ, pos)
        h = self.hand
        if f.carrying and h.state not in BUSY:             # blessé en main sans saisie de Hand (départ, reprise)
            h.track, h.state = None, "tenu"
        if h.state == "tenu":
            if h.track is not None:
                h.track.held = True
            self.events.append((f.t, "saisi", np.round(pos).astype(int).tolist()))
            drop = self.plan_drop(h.track, pos) if self.plan_drop is not None and not h.no_post else None
            if drop is not None:                           # poser ailleurs (relais, message au mur)
                h.drop_at(*drop)
                self.kind = "pose"
            else:
                h.deliver(self.rescue if self.rescue is not None else self.home)
                self.kind = "rescue"
        if h.state in ("porte", "depose") and self.rescue is not None and h.mode == "secours" \
                and np.linalg.norm(h.target - self.rescue) > 30.0:
            h.target = self.rescue.copy()                  # centre vu en route : on le vise
        if h.state in BUSY:
            out = h.step(f)
            if h.state == "fini" and h.track is not None and h.mode == "pose":
                h.track.posed = True                       # posé exprès : on ne le reprend pas (piste ou place,
                self.posed_at.append(h.track.pos.copy())   # si le suivi refait une piste)
                self.events.append((f.t, "posé", np.round(h.track.pos).astype(int).tolist()))
            if h.state == "fini" and h.track is not None and h.mode == "secours":
                h.track.saved = True
                self.events.append((f.t, "dépose", np.round(pos).astype(int).tolist()))
            elif h.state == "echec":
                self.events.append((f.t, "échec", h.log[-2:]))
                if h.track is not None:
                    h.track.held = False
                    self.blacklist.append((h.track.pos.copy(), f.t + 300))
            if h.state in BUSY:
                return out
            self.nav.clear_goal()
        self._stuck(f.t, pos)
        if self.nav.due(f.t):
            self.nav.replan(f.t, f.carrying)
            if self._decide(f, pos):
                return h.step(f)
        fwd, lat = self.nav.command(f)
        return fwd, lat, self.nav.rotation(), int(f.carrying)

    def _watch_zones(self, f: Frame, pos) -> None:
        """Zones (zones.py) chaque pas ; sémantique tous les SEM_EVERY pas ; zones interdites -> route."""
        z = self.zones
        z.step(f.t, pos, f.comm_ok, f.gps is not None,
               [q for q in self.slam.tracker.tracks if q.kind == DRONE])
        if f.t % SEM_EVERY == 0:
            import time
            t0 = time.perf_counter()
            G = self.slam.render_map()
            self.sem.update(G.L, G.origin, f.t)
            self.sem_ms.append(1e3 * (time.perf_counter() - t0))
        self.nav.planner.set_zones([(x, y, r) for x, y, r, conf in z.discs if conf]
                                   + [(s[0] + 50.0 * s[2], s[1] + 50.0 * s[3], 75.0) for s in z.suspects.values()]
                                   + ([(x, y, 5.0) for x, y in self.slam.rescue_pts] if RESCUE_SOLID else []))

    def _see_rescue(self, f: Frame, pose, pos) -> None:
        pts = [pos + d * np.array((math.cos(pose.theta + a), math.sin(pose.theta + a)))
               for k, d, a, g in (f.sem if f.sem is not None else ()) if k == 2.0 and d > 0]
        if pts:
            q = np.mean(pts, 0)
            self.rescue = q if self.rescue is None else 0.9 * self.rescue + 0.1 * q

    # ------------------------------------------------------------------ mission
    def _stuck(self, t, pos) -> None:
        t0, p0 = self._progress
        if p0 is None or np.linalg.norm(pos - p0) > 15.0:
            self._progress = (t, pos.copy())
        elif t - t0 > 60:
            if self.goal is not None:
                self.blacklist.append((self.goal.copy(), t + 200))
            self.nav.clear_goal()
            self._progress = (t, pos.copy())

    def _banned(self, q, t) -> bool:
        return any(u > t and np.linalg.norm(q - b) < 40.0 for b, u in self.blacklist)

    def _set(self, kind, target, radius=60.0) -> bool:
        if not self.nav.set_goal(target, radius):
            return False
        self.kind = kind
        return True

    def _decide(self, f: Frame, pos) -> bool:
        """True : une manœuvre de blessé commence (Hand pilote dès ce pas)."""
        t = f.t
        late = self.t_limit is not None and t > 0.85 * self.t_limit
        if not late and not f.carrying:
            cands = []
            for q in self.wounded:
                w = q.at(t)
                if self._banned(w, t):
                    continue
                cost = self.nav.cost_to(w)
                if cost is not None:
                    cands.append((cost, q))
            if cands:
                q = min(cands, key=lambda c: c[0])[1]
                self.hand.take(q, toward=self.rescue if self.rescue is not None else self.home)
                self.kind = "wounded"
                self.events.append((t, "vise", np.round(q.at(t)).astype(int).tolist()))
                return True
            fronts = [e for e in self.nav.frontiers() if not self._banned(e[1], t)]
            if fronts:
                best = fronts[0]
                if self.kind == "explore" and self.goal is not None:
                    near = [e for e in fronts if np.linalg.norm(e[1] - self.goal) < 40.0]
                    if near and near[0][0] < 1.3 * best[0] + 10.0:
                        best = near[0]
                if self._set("explore", best[1]):
                    return False
        if not self._set("home", self.home, 120.0):
            self.kind = "idle"
            self.nav.clear_goal()
        return False
