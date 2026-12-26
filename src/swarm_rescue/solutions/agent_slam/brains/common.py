"""Socle commun des cerveaux (AUDIT_UNIFICATION_AGENT_SLAM.md, étape 7) : ce que tout cerveau branché sur `Body` partage.

  - `BrainBase` : l'interface vue par `Body` : `decide`, `on_item` (canal radio du cerveau), `suspend` (une sécurité de
    bas niveau, le témoin d'une zone mortelle, prend le drone : ma tâche est rendue aux autres), `on_hand_event`
    (la main a fini, échoué ou abandonné : tâche rendue tout de suite) ;
  - `EndOfGameBudget` : UNE estimation de fin de partie, la même pour « rentrer maintenant » (`must_go_home`) et « ai-je
    le temps d'aller là et revenir » (`fits_time`) : pas restants = limite de pas (toujours) et, si demandé, temps réel
    restant / secondes par pas (moyenne glissante). Voir docs/fin_de_partie.md ;
  - `StartSpread` : départ (tache d'huile en attendant son tour).
"""
from __future__ import annotations

import math
import os

import numpy as np

from ..tracks import DRONE

# Durée d'un trajet, mesurée sur 222 retours et 264 portages enregistrés (docs/fin_de_partie.md).
V_FREE = 3.0            # px/pas sur la route, à vide : prudent, le retour est une garantie (médiane 3,8 ; libre 5 à 6)
V_CARRY = 1.9           # px/pas, blessé en main : la médiane, un blessé vaut plus (2,5 points ou plus) qu'un retour (2) ;
                        # l'approche et la saisie tiennent dans go / V_FREE (250 sauvetages : 15 pas de moins, médiane)
ENTER = 40              # pas : des derniers 100 px à la zone de retour, seul (médiane 28)
QUEUE = 25              # pas : passage de chaque autre drone encore dehors, l'entrée se prend un par un
DETOUR = 1.4            # route / vol d'oiseau, au moins (à défaut de route connue)
WALL_WARMUP = 15        # pas avant de croire la moyenne des secondes par pas
WALL_ALPHA = 0.05       # moyenne glissante (anti-pic : un pas lent isolé ne déclenche pas le retour)
WALL_RESERVE = 1.5      # s gardées en réserve sur la limite de temps réel
WALL_SLACK = 1.2        # les pas à venir peuvent coûter ça x la moyenne (95 % des cas mesurés sur 250 à 500 pas)

START_SYNC = 4          # pas : départ ; d'ici là chacun entend les autres (radio) et fait sa carte
START_GAP = 0           # pas entre deux départs (un par un : 3 ; coupé pour l'instant, tous partent ensemble)
START_SPREAD = 15       # pas de tache d'huile avant le premier départ
SPREAD_D = 80.0         # px : tache d'huile, je m'écarte des drones voisins d'au plus ça en attendant mon tour
SPREAD_EVERY = 5        # pas : l'écart est recalculé aussi souvent (il continue tant que je ne suis pas parti)
SPREAD_ROOM = 30.0      # px de place au mur au moins là où je m'écarte


class EndOfGameBudget:
    """Pas restants et durée d'un trajet, partagés par toutes les décisions de fin de partie.

    Durée d'un retour = route / vitesse + entrée dans la zone + passage des drones encore dehors (ils entrent un par
    un, donc le dernier attend tous les autres). Seul `must_go_home`, refait à chaque décision avec la vraie route,
    garantit le retour ; `fits_time` évite de partir pour rien.

    use_walltime : tenir compte aussi du temps réel (Frame.wall_s, limite de la carte). None : non (bancs en parallèle :
    le temps réel n'y veut rien dire). La soumission (MyDroneEval) le demande. SLAM_WALLTIME=0 / 1, s'il est donné,
    l'emporte sur les deux."""

    def __init__(self, t_limit=None, wall_limit=None, use_walltime: bool | None = None):
        self.t_limit = t_limit
        self.wall_limit = wall_limit
        env = os.environ.get("SLAM_WALLTIME", "")
        self.use_walltime = bool(use_walltime) if env == "" else env != "0"
        self._s_step = None             # secondes par pas (moyenne glissante)
        self._last = None               # (pas, temps réel) du dernier relevé
        self._route = None              # (coût, position) de ma dernière route connue vers la maison
        self._now = (None, 0.0, 0)      # (pas, ma route vers la maison, drones encore dehors) : une fois par pas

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
            rem = min(rem, wall_rem / max(WALL_SLACK * self._s_step, 1e-6))
        return rem

    @property
    def active(self) -> bool:
        return self.t_limit is not None or (self.use_walltime and self.wall_limit is not None)

    def home_dist(self, body) -> float:
        """Longueur de ma route vers la maison. Route perdue un moment : la dernière connue, plus le chemin fait
        depuis ; jamais connue : vol d'oiseau x 2."""
        pos = np.asarray(body.nav.pos, float)
        c = body.nav.cost_to(body.home)
        if c is not None:
            self._route = (float(c), pos.copy())
            return float(c)
        if self._route is not None:
            return self._route[0] + DETOUR * float(np.hypot(*(pos - self._route[1])))
        return 2.0 * float(np.hypot(*(pos - np.asarray(body.home, float)[:2])))

    def _state(self, body, t) -> tuple:
        """(ma route vers la maison, autres drones encore dehors), calculés une fois par pas."""
        if self._now[0] != t:
            self._now = (t, self.home_dist(body), body.drones_outside(t))
        return self._now[1:]

    @staticmethod
    def back_steps(d, n_out) -> float:
        """Pas pour rentrer à vide de `d` px de route quand `n_out` autres drones sont encore dehors."""
        return d / V_FREE + ENTER + QUEUE * n_out

    def must_go_home(self, body, t) -> bool:
        """Plus que le temps de rentrer : True."""
        if not self.active or body.home is None or body.nav.pos is None:
            return False
        rem = self.remaining_steps(t)
        if rem == float("inf"):
            return False
        return self.back_steps(*self._state(body, t)) > rem

    def fits_time(self, body, t, pos, pt, cost, carry: bool = False) -> bool:
        """Assez de pas pour aller jusqu'à `pt` (coût de route `cost`) puis rentrer ; carry : y saisir un blessé et le
        rapporter (faisable même quand `must_go_home` dit de rentrer : sans la file, et un blessé vaut plus qu'un
        retour). Le chemin de `pt` à la maison n'est pas calculé : vol d'oiseau x le détour de ma propre route, borné
        par l'inégalité triangulaire (via ma position)."""
        if not self.active or body.home is None:
            return True
        rem = self.remaining_steps(t)
        if rem == float("inf"):
            return True
        home = np.asarray(body.home, float)[:2]
        d_me, d_pt = float(np.hypot(*(np.asarray(pos, float)[:2] - home))), float(np.hypot(*(np.asarray(pt, float)[:2] - home)))
        go, (mine, n_out) = float(cost), self._state(body, t)
        back = d_pt * max(DETOUR, mine / d_me if d_me > 50.0 else DETOUR)
        back = max(d_pt, abs(mine - go), min(back, mine + go))
        if carry:                                            # les autres seront rentrés avant : pas de file à prévoir
            need = max(back / V_CARRY, self.back_steps(back, 0))
        else:
            need = self.back_steps(back, n_out)
        return go / V_FREE + need <= rem


class BrainBase:
    """Ce que Body appelle. Un cerveau n'écrit pas dans Body en privé : il passe par ses méthodes publiques."""
    name = "base"

    def decide(self, body, f, pos) -> bool:          # True : une manœuvre de blessé commence ce pas
        return False

    def on_item(self, body, it) -> None:              # donnée radio du canal du cerveau
        pass

    def work_left(self, body, t) -> bool:             # il reste à explorer ou un blessé à prendre, pour quelqu'un
        return False

    def task_for_me(self, body, t) -> bool:           # la même question, pour moi : ai-je une tâche à prendre ?
        return False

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
