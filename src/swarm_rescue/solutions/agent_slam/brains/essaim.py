"""Cerveau d'essaim (PLAN_CERVEAU.md, étape 5) : exploration répartie, blessés au moins cher, retour en fin de partie.
Suite d'essai.py (protocole de réservation, frontières fermées, attente à la base), avec ce qui vient de swarm/ :

- tasks.claims : réservations d'un autre valables un bail (LEASE) ; un blessé en route garde sa réservation plus
  longtemps (WLEASE : un drone hors de portée radio n'est pas mort).
- tasks.mine : LA règle commune, la même pour tous, sans planificateur : une cible réservée par un autre n'est prise
  que si je suis nettement moins cher (MARGIN) ; si je la tiens déjà, il me faut seulement être le moins cher (à égalité,
  le plus petit identifiant). Appliquée aussi à la réception (le perdant repart au pas même : _resolve_conflicts).
- brain_tasks._tasks_assign : coût d'une cible = trajet - valeur de ce qu'on y verra (Frontier.behind) + écart si un
  autre vise près ; je garde ma cible (hystérésis) tant qu'elle n'est pas nettement battue ; un blessé passe avant
  l'exploration (le moins cher le prend, `_bid` : coût restant annoncé, qui baisse en avançant).
- brain._replan_reason : cible atteinte qui reste frontière = fermée (comme planner.ban) ; fin de partie (_time_to_go_home).
Blessé : seulement « libre » ou « perdu » ; l'approche se fait par la route, puis
body.hand.take à moins de TAKE_R px, comme solo.py.
"""
from __future__ import annotations

import numpy as np

from ..base import PLAN_PERIOD

LEASE = 300             # pas : une cible annoncée vaut ça
WLEASE = 450            # pas : une enchère de blessé vaut ça
NEAR = 50.0             # px : à moins de ça d'une cible annoncée = la même
WNEAR = 45.0            # px : deux blessés à moins de ça = le même
MARGIN = 150.0          # coût : de combien je dois être moins cher pour prendre la cible d'un autre
WMARGIN = 60.0          # idem pour un blessé
SPREAD = 250.0          # px : en deçà, une frontière proche d'une cible annoncée coûte plus...
SPREAD_COST = 150.0     # ... jusqu'à autant
VAL = 0.12              # px de coût gagnés par case d'inconnu profond derrière (Frontier.behind, au plus ~960)
VAL_MAX = 90.0
V_EST = 4.0             # px/pas : avance supposée
KEEP = 1.3              # je garde ma cible (frontière à moins de KEEP_R de l'ancienne) si son score reste sous
KEEP_R = 80.0           # KEEP x le meilleur + KEEP_ADD
KEEP_ADD = 40.0
REFRESH = 25            # pas entre deux annonces identiques
QUIET = 60              # pas sans aucune cible annoncée avant de dire l'essaim fini
REACHED = 35.0          # px : cible atteinte qui reste une frontière : fermée pour tous
CLOSED_R = 45.0
W_WAIT = 2              # pas : un blessé nouveau pour moi, j'annonce mon offre et j'attends les autres avant d'y aller
TAKE_R = 150.0          # px de route : en deçà, et rien entre lui et moi (mur, drone), je saisis le blessé
HOME_MARGIN = 1.5       # fin de partie : temps de retour estimé x ça + HOME_ADD pas
HOME_ADD = 150


class EssaimBrain:
    name = "essaim"

    def __init__(self):
        self.claims: dict = {}          # origine -> (pas, x, y, coût, fermés) ; x None : pas de cible
        self.wclaims: dict = {}         # origine -> (pas, x, y, coût) ; x None : pas de blessé visé
        self.closed: list = []
        self.target = None              # frontière visée
        self.wtarget = None             # blessé visé (position)
        self._wpend = None              # (position, pas) : blessé annoncé, j'attends les offres des autres (W_WAIT)
        self._pub = {"c": (None, -10 ** 9), "w": (None, -10 ** 9)}
        self._last_active = 0
        self._cost = 0.0
        self._wcost = 0.0
        self._homing = False
        self.state = "explore"

    # ------------------------------------------------------------------ canal du cerveau
    def on_item(self, body, it) -> None:
        if it.key == ("cerveau", "blesse"):
            self.wclaims[it.origin] = it.data
            t0, x, y, oc = it.data
            if x is not None and self.wtarget is not None and body.kind == "wounded" \
                    and np.hypot(self.wtarget[0] - x, self.wtarget[1] - y) < WNEAR:
                t = body._sensed if body._sensed is not None else t0
                if not self._w_mine(body, self._wcost - V_EST * (t - self._pub["w"][1]), self.wtarget, True,
                                    [(it.origin, it.data)], t):
                    body.nav.clear_goal()
            return
        if it.key != ("cerveau", "cible"):
            return
        self.claims[it.origin] = it.data
        tc, x, y, oc, _ = it.data
        if x is None or self.target is None or body.kind != "explore" or np.hypot(self.target[0] - x,
                                                                                    self.target[1] - y) >= NEAR:
            return
        t = body._sensed if body._sensed is not None else tc
        mine, _ = self._free_for_me(body, t, self._cost - V_EST * (t - self._pub["c"][1]), self.target,
                                    [(it.origin, it.data)])
        if not mine:
            body.nav.clear_goal()                            # le perdant repart tout de suite

    def _announce(self, body, k, t, target, cost, closed=None) -> None:
        val = (None if target is None else (int(round(target[0])), int(round(target[1]))),
               len(self.closed) if k == "c" else 0)
        if val == self._pub[k][0] and t - self._pub[k][1] < REFRESH:
            return
        if k == "c":
            cl = tuple((float(x), float(y)) for x, y in self.closed)
            data = (t, None, None, 0.0, cl) if target is None else (t, float(target[0]), float(target[1]), float(cost), cl)
            body.net.publish("etat", ("cerveau", "cible"), data, 24 + 8 * len(cl))
        else:
            data = (t, None, None, 0.0) if target is None else (t, float(target[0]), float(target[1]), float(cost))
            body.net.publish("etat", ("cerveau", "blesse"), data, 24)
        self._pub[k] = (val, t)

    # ------------------------------------------------------------------ règle commune (tasks.mine)
    def _free_for_me(self, body, t, cost, pt, others) -> tuple:
        """(à moi ?, surcoût d'écart) pour une frontière."""
        extra = 0.0
        for o, (tc, x, y, oc, _) in others:
            d = float(np.hypot(pt[0] - x, pt[1] - y))
            if d < NEAR:
                rest = max(oc - V_EST * (t - tc), 0.0)
                if cost < rest - MARGIN or (abs(cost - rest) <= MARGIN and body.me < o):
                    continue
                return False, 0.0
            if d < SPREAD:
                extra += SPREAD_COST * (1.0 - d / SPREAD)
        return True, extra

    def _w_mine(self, body, cost, pos, holding, others, t) -> bool:
        """Règle commune pour un blessé : le moins cher le prend ; celui qui le tient déjà le garde à coût égal."""
        for o, (tc, x, y, oc) in others:
            if np.hypot(pos[0] - x, pos[1] - y) >= WNEAR:
                continue
            rest = max(oc - V_EST * (t - tc), 0.0)
            if holding:
                if (cost, body.me) < (rest, o):
                    continue
            elif cost < rest - WMARGIN:
                continue
            return False
        return True

    # ------------------------------------------------------------------ fin de partie
    def _late(self, body, t) -> bool:
        if body.t_limit is None:
            return False
        c = body.nav.cost_to(body.home) if body.home is not None else None
        c = 600.0 if c is None else c
        return t + HOME_MARGIN * c / V_EST + HOME_ADD > body.t_limit

    # ------------------------------------------------------------------ blessés
    def _wounded(self, body, t, f) -> bool:
        """True : une saisie commence. Sinon, False et body.kind == "wounded" si je vais vers un blessé."""
        others = [(o, c) for o, c in self.wclaims.items() if c[1] is not None and t - c[0] < WLEASE]
        holding = self.wtarget is not None and body.kind == "wounded"
        best = None
        for w in body.world.wounded(body.slam.tracker.tracks):
            if w.state not in ("libre", "perdu") or body.banned(w.pos, t):
                continue
            if w.mine is not None and getattr(w.mine, "held", False):
                continue
            cost = body.nav.cost_to(w.pos)
            if cost is None:
                continue
            mine_now = holding and np.hypot(*(self.wtarget - w.pos)) < WNEAR
            if not self._w_mine(body, cost, w.pos, mine_now, others, t):
                continue
            if best is None or cost < best[0]:
                best = (cost, w)
        if best is None:
            self.wtarget, self._wpend = None, None
            self._announce(body, "w", t, None, 0.0)
            return False
        cost, w = best
        self._announce(body, "w", t, w.pos, cost)
        if not (holding and np.hypot(*(self.wtarget - w.pos)) < WNEAR):     # nouveau pour moi : attente des offres
            p = self._wpend
            if p is None or np.hypot(*(p[0] - w.pos)) >= WNEAR:
                self._wpend = (w.pos.copy(), t)
                body.nav._last_plan = t - PLAN_PERIOD + W_WAIT             # je redécide dans W_WAIT pas
                return False                                                # (je continue ce que je faisais)
            if t - p[1] < W_WAIT:
                return False
        self._wpend = None
        self.wtarget, self._wcost = w.pos.copy(), cost
        self.target = None
        if w.mine is not None and cost < TAKE_R and body.line_clear(w.pos, t):   # approche tout droit : voie libre
            body.hand.take(w.mine, toward=body.rescue if body.rescue is not None else body.home)
            body.kind = "wounded"
            body.events.append((t, "vise", np.round(w.pos).astype(int).tolist()))
            self.state = "wounded"                           # approche et saisie (Hand) ; « porte » une fois tenu
            return True
        if body.set_mission("wounded", w.pos):
            self.state = "wounded"
            self._last_active = t
            return False
        body.blacklist.append((w.pos.copy(), t + 200))      # route introuvable : on laisse
        self.wtarget = None
        return False

    # ------------------------------------------------------------------ décision
    def decide(self, body, f, pos) -> bool:
        t = f.t
        nav = body.nav
        if not f.carrying and (self._homing or self._late(body, t)):
            self._homing = True                              # fin de partie : rentrer, et plus rien d'autre
            self._announce(body, "c", t, None, 0.0)
            self._announce(body, "w", t, None, 0.0)
            self.state = "fini"
            if not body.go_home():
                body.kind = "idle"
                nav.clear_goal()
            return False
        if not f.carrying and self._wounded(body, t, f):
            return True
        if self.wtarget is not None and body.kind == "wounded":
            return False
        if body.kind == "explore" and body.goal is not None and (
                np.linalg.norm(pos - body.goal) < REACHED
                or (nav.path is not None and len(nav.path) and np.linalg.norm(pos - nav.path[-1]) < 20.0)):
            self.closed.append(body.goal.copy())             # là, et toujours frontière : fermée
            nav.clear_goal()
        others = [(o, c) for o, c in self.claims.items() if c[1] is not None and t - c[0] < LEASE]
        closed = self.closed + [np.array(q) for c in self.claims.values() for q in c[4]]
        cands = []
        for fr in body.frontiers():
            cost, pt = fr.cost, fr.point
            if body.banned(pt, t) or any(np.hypot(pt[0] - q[0], pt[1] - q[1]) < CLOSED_R for q in closed):
                continue
            mine, extra = self._free_for_me(body, t, cost, pt, others)
            if mine:
                cands.append((cost + extra - min(VAL * fr.behind, VAL_MAX), cost, pt))
        cands.sort(key=lambda c: c[0])
        if cands and self.target is not None and body.kind == "explore":
            near = [c for c in cands if np.linalg.norm(c[2] - self.target) < KEEP_R]
            if near and near[0][0] < KEEP * max(cands[0][0], 0.0) + KEEP_ADD:
                cands.insert(0, near[0])
        for c in cands[:3]:                                  # quelques essais si la route échoue
            if body.set_mission("explore", c[2]):
                self.target = c[2].copy()
                self.state = "explore"
                self._last_active = t
                self._cost = c[1]
                self._announce(body, "c", t, self.target, c[1])
                return False
        self.target = None
        self._announce(body, "c", t, None, 0.0)
        if others or self.wclaims and any(c[1] is not None and t - c[0] < WLEASE for c in self.wclaims.values()):
            self._last_active = t
        self.state = "attente" if (t - self._last_active < QUIET or t < 100) else "fini"
        if not body.go_home():                               # rien pour moi : à la base, où les cartes se joignent
            body.kind = "idle"
            nav.clear_goal()
        return False
