"""Socle commun des cerveaux (AUDIT_UNIFICATION_AGENT_SLAM.md, étape 7) : ce que tout cerveau branché sur `Body` partage.

  - `BrainBase` : l'interface vue par `Body` : `decide`, `on_item` (canal radio du cerveau), `suspend` (une sécurité de
    bas niveau, le témoin d'une zone mortelle, prend le drone : ma tâche est rendue aux autres), `on_hand_event`
    (la main a fini, échoué ou abandonné : tâche rendue tout de suite) ;
  - `EndOfGameBudget` : UNE estimation de fin de partie, la même pour « rentrer maintenant » (`must_go_home`) et « ai-je
    le temps d'aller là et revenir » (`fits_time`) : pas restants = limite de pas (toujours) et, si demandé, temps réel
    restant / secondes par pas (moyenne glissante) ;
  - `StartSpread` : départ (tache d'huile en attendant son tour).
"""
from __future__ import annotations

import math
import os

import numpy as np

from ..tracks import DRONE

V_EST = 4.0             # px/pas : avance supposée
HOME_MARGIN = 1.5       # fin de partie : temps de trajet estimé x ça + HOME_ADD pas
HOME_ADD = 150
HOME_QUEUE = 250        # pas en plus pour « rentrer maintenant » (must_go_home seulement) : en fin de partie tout l'essaim
                        # rentre à la fois, en file par la même entrée, et la file avance à ~0,5 px/pas (F01 g11 du
                        # 18/12 : 3 drones encore dehors au pas 7200, partis 500 à 750 pas avant, coincés en file Q)
WALL_WARMUP = 15        # pas avant de croire la moyenne des secondes par pas
WALL_ALPHA = 0.05       # moyenne glissante (anti-pic : un pas lent isolé ne déclenche pas le retour)
WALL_RESERVE = 1.5      # s gardées en réserve sur la limite de temps réel

START_SYNC = 4          # pas : départ ; d'ici là chacun entend les autres (radio) et fait sa carte
START_GAP = 0           # pas entre deux départs (un par un : 3 ; coupé pour l'instant, tous partent ensemble)
START_SPREAD = 15       # pas de tache d'huile avant le premier départ
SPREAD_D = 80.0         # px : tache d'huile, je m'écarte des drones voisins d'au plus ça en attendant mon tour
SPREAD_EVERY = 5        # pas : l'écart est recalculé aussi souvent (il continue tant que je ne suis pas parti)
SPREAD_ROOM = 30.0      # px de place au mur au moins là où je m'écarte


class EndOfGameBudget:
    """Pas restants et coût d'un trajet, partagés par toutes les décisions de fin de partie.

    use_walltime : tenir compte aussi du temps réel (Frame.wall_s, limite de la carte). Désactivé par défaut (bancs en
    parallèle : le temps réel n'y veut rien dire) ; SLAM_WALLTIME=1 l'active."""

    def __init__(self, t_limit=None, wall_limit=None, use_walltime: bool | None = None):
        self.t_limit = t_limit
        self.wall_limit = wall_limit
        if use_walltime is None:
            use_walltime = os.environ.get("SLAM_WALLTIME", "") not in ("", "0")
        self.use_walltime = bool(use_walltime)
        self._s_step = None             # secondes par pas (moyenne glissante)
        self._last = None               # (pas, temps réel) du dernier relevé

    def observe(self, t, wall_s) -> None:
        """Un relevé (pas, temps réel écoulé) ; appelé à chaque pas par Body."""
        if wall_s is None:
            return
        if self._last is not None and t > self._last[0]:
            ds = (wall_s - self._last[1]) / (t - self._last[0])
            if t >= WALL_WARMUP and ds >= 0.0:
                self._s_step = ds if self._s_step is None else (1 - WALL_ALPHA) * self._s_step + WALL_ALPHA * ds
        self._last = (t, wall_s)

    def remaining_steps(self, t) -> float:
        rem = float("inf") if self.t_limit is None else float(self.t_limit - t)
        if self.use_walltime and self.wall_limit is not None and self._last is not None and self._s_step:
            wall_rem = self.wall_limit - WALL_RESERVE - self._last[1]
            rem = min(rem, wall_rem / max(self._s_step, 1e-6))
        return rem

    @property
    def active(self) -> bool:
        return self.t_limit is not None or (self.use_walltime and self.wall_limit is not None)

    @staticmethod
    def est_dist(d_eucl, nav_cost=None) -> float:
        """Distance de route estimée : la route si connue (bornée : une route folle ne vaut pas plus de
        max(2,2 d, d + 350)), sinon 1,4 x la distance à vol d'oiseau."""
        if nav_cost is None:
            return 1.4 * float(d_eucl)
        return min(float(nav_cost), max(2.2 * d_eucl, d_eucl + 350.0))

    @staticmethod
    def steps_for(d) -> float:
        return HOME_MARGIN * float(d) / V_EST + HOME_ADD

    def must_go_home(self, body, t) -> bool:
        """Plus que le temps de rentrer : True."""
        if not self.active or body.home is None:
            return False
        pos = body.nav.pos
        if pos is None:
            return False
        d = float(np.hypot(pos[0] - body.home[0], pos[1] - body.home[1]))
        c = body.nav.cost_to(body.home)
        d_back = self.est_dist(d, c) if c is not None else max(2.0 * d, 600.0)    # pas de route : prudence
        return self.steps_for(d_back) + HOME_QUEUE > self.remaining_steps(t)

    def fits_time(self, body, t, pos, pt, cost) -> bool:
        """Assez de pas pour aller jusqu'à `pt` (coût de route `cost`) puis rentrer."""
        if not self.active or body.home is None:
            return True
        d_go = self.est_dist(float(np.hypot(pt[0] - pos[0], pt[1] - pos[1])), cost)
        d_back = self.est_dist(float(np.hypot(pt[0] - body.home[0], pt[1] - body.home[1])))
        return self.steps_for(d_go + d_back) <= self.remaining_steps(t)


class BrainBase:
    """Ce que Body appelle. Un cerveau n'écrit pas dans Body en privé : il passe par ses méthodes publiques."""
    name = "base"

    def decide(self, body, f, pos) -> bool:          # True : une manœuvre de blessé commence ce pas
        return False

    def on_item(self, body, it) -> None:              # donnée radio du canal du cerveau
        pass

    def suspend(self, body, t, reason) -> None:
        """Une sécurité de bas niveau prend le drone (témoin d'une zone mortelle) : ma tâche est rendue aux autres."""

    def on_hand_event(self, body, t, kind, data=None) -> None:
        """La main a fini / échoué / abandonné : "saved", "posed", "failed", "cut" (approche coupée)."""


class StartSpread:
    """Départ en ordre : True tant que ce n'est pas mon tour. D'ici START_SYNC, chacun entend les autres ; mon tour
    vient au rang de mon identifiant parmi eux, START_GAP pas après le précédent. En attendant : tache d'huile, je
    m'écarte des drones voisins (lidar + sémantique), loin des murs."""

    def __init__(self):
        self.slot = None                # pas de mon départ
        self._spread = -10 ** 9         # pas de mon dernier écart

    def __call__(self, body, t, pos) -> bool:
        if self.slot is None:
            if t < START_SYNC:
                return True
            ids = sorted({body.me} | set(body.world.drones) | set(body.net.neighbors(t)))
            self.slot = START_SYNC + START_SPREAD + ids.index(body.me) * START_GAP
        if t >= self.slot:
            return False
        if t - self._spread >= SPREAD_EVERY:
            self._spread = t
            others = [np.asarray(q.at(t), float) for q in body.slam.tracker.tracks
                      if q.kind == DRONE and not q.lost and np.linalg.norm(q.at(t) - pos) < 3 * SPREAD_D]
            if others:
                def gap(p):
                    return min(float(np.linalg.norm(p - o)) for o in others)
                best, bg = None, gap(pos) + 10.0
                for a in np.linspace(0.0, 2 * math.pi, 12, endpoint=False):
                    for rr in (0.5 * SPREAD_D, SPREAD_D):
                        p = pos + rr * np.array((math.cos(a), math.sin(a)))
                        if body.nav.room(p) >= SPREAD_ROOM and gap(p) > bg:
                            best, bg = p, gap(p)
                if best is not None:
                    body.set_mission("depart", best, radius=15.0)
        nxt = min(self.slot, self._spread + SPREAD_EVERY)
        body.request_replan_at(nxt)                      # je redécide : écart suivant, ou mon tour
        return True
