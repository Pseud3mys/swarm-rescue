"""Cerveau de test : exploration en essaim simple (PLAN_CERVEAU.md, étape 1b). Pas de blessés.

- Chaque drone annonce sa cible sur le canal du cerveau (flux « etat », clé ("cerveau", "cible")) : pas, point, coût
  depuis lui. Annonce refaite quand la cible change, et tous les REFRESH pas.
- Une frontière à moins de NEAR px d'une cible annoncée par un autre (depuis moins de LEASE pas) est à lui, sauf si je
  suis nettement moins cher que ce qui lui reste (MARGIN) ; à égalité, le plus petit identifiant la garde.
- Les frontières proches d'une cible annoncée coûtent un peu plus : les drones s'écartent.
- Une frontière atteinte (ou le bout de sa route) qui reste une frontière est un reste qu'on ne voit pas : fermée,
  et la liste des points fermés part avec l'annonce, pour que les autres n'y aillent pas.
- Je garde ma cible tant qu'elle reste presque aussi bonne que la meilleure.
- Sans frontière pour moi : je vais attendre à la base (les cartes s'y rejoignent) ; si personne n'annonce plus de
  cible depuis QUIET pas et que ma carte n'a plus de frontière, l'essaim a fini (état « fini », à la base).
"""
from __future__ import annotations

import numpy as np

LEASE = 300             # pas : une cible annoncée vaut ça
NEAR = 50.0             # px : morceau de frontière (60 px, frontiers.py) à moins de ça d'une cible annoncée = le même
MARGIN = 150.0          # coût : de combien je dois être moins cher pour prendre la cible d'un autre
SPREAD = 250.0          # px : en deçà, une frontière proche d'une cible annoncée coûte plus...
SPREAD_COST = 150.0     # ... jusqu'à autant
V_EST = 4.0             # px/pas : avance supposée d'un autre vers sa cible
KEEP = 1.3              # je garde ma cible (une frontière à moins de KEEP_R de l'ancienne : elle bouge en se
KEEP_R = 80.0           # dévoilant) si son coût reste sous KEEP x le meilleur + KEEP_ADD
KEEP_ADD = 40.0
REFRESH = 25            # pas entre deux annonces de la même cible
QUIET = 60              # pas sans aucune cible annoncée avant de dire l'essaim fini
REACHED = 35.0          # px : cible atteinte (ou bout de sa route) qui reste une frontière : fermée pour tous
CLOSED_R = 45.0         # px : frontière à moins de ça d'un point fermé : ignorée


class EssaiBrain:
    name = "essai"

    def __init__(self):
        self.claims: dict = {}          # origine -> (pas, x, y, coût, fermés) ; x None : pas de cible
        self.closed: list = []          # points fermés par moi (atteints, restés frontière)
        self.target = None
        self._pub = (None, -10 ** 9)    # (valeur annoncée, pas)
        self._last_active = 0           # dernier pas où quelqu'un (moi compris) avait une cible
        self._cost = 0.0                # coût annoncé de ma cible
        self.state = "explore"

    # ------------------------------------------------------------------ canal du cerveau
    def on_item(self, body, it) -> None:
        if it.key != ("cerveau", "cible"):
            return
        tc, x, y, oc, cl = it.data
        fr = body.slam                                       # positions reçues : son repère -> le mien (Slam.to_mine)
        if x is not None:
            x, y = (float(v) for v in fr.to_mine(it.origin, (x, y)))
        self.claims[it.origin] = (tc, x, y, oc, tuple(tuple(fr.to_mine(it.origin, q)) for q in cl))
        # Tous décident au même pas : deux drones prennent souvent la même cible avant d'avoir reçu l'annonce de
        # l'autre. Le perdant (règle commune de _free_for_me) repart tout de suite, pas à sa décision suivante.
        if x is None or self.target is None or body.kind != "explore" or np.hypot(self.target[0] - x,
                                                                                    self.target[1] - y) >= NEAR:
            return
        t = body._sensed if body._sensed is not None else tc
        mine, _ = self._free_for_me(body, t, self._cost - V_EST * (t - self._pub[1]), self.target,
                                    [(it.origin, self.claims[it.origin])])
        if not mine:
            body.nav.clear_goal()                            # décision au pas même (body.act : route due)

    def _announce(self, body, t, target, cost) -> None:
        val = (None if target is None else (int(round(target[0])), int(round(target[1]))), len(self.closed))
        if val == self._pub[0] and t - self._pub[1] < REFRESH:
            return
        closed = tuple((float(x), float(y)) for x, y in self.closed)
        data = (t, None, None, 0.0, closed) if target is None else \
            (t, float(target[0]), float(target[1]), float(cost), closed)
        body.net.publish("etat", ("cerveau", "cible"), data, 24 + 8 * len(closed))
        self._pub = (val, t)

    # ------------------------------------------------------------------ décision
    def _free_for_me(self, body, t, cost, pt, others) -> tuple:
        """(à moi ?, surcoût d'écart)."""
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

    def decide(self, body, f, pos) -> bool:
        t = f.t
        nav = body.nav
        if body.kind == "explore" and body.goal is not None and (
                np.linalg.norm(pos - body.goal) < REACHED
                or (nav.path is not None and len(nav.path) and np.linalg.norm(pos - nav.path[-1]) < 20.0)):
            self.closed.append(body.goal.copy())             # là, et toujours frontière : on ne la verra pas mieux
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
                cands.append((cost + extra, cost, pt))
        cands.sort(key=lambda c: c[0])
        if cands and self.target is not None and body.kind == "explore":
            near = [c for c in cands if np.linalg.norm(c[2] - self.target) < KEEP_R]   # ma frontière, qui a bougé
            if near and near[0][0] < KEEP * cands[0][0] + KEEP_ADD:
                cands.insert(0, near[0])
        for c in cands[:3]:                                  # quelques essais si la route échoue
            if body.set_mission("explore", c[2]):
                self.target = c[2].copy()
                self.state = "explore"
                self._last_active = t
                self._cost = c[1]
                self._announce(body, t, self.target, c[1])
                return False
        self.target = None
        self._announce(body, t, None, 0.0)
        if others:
            self._last_active = t
        # Plus rien pour moi : j'attends à la base, pas sur place. Sur place, un drone hors de portée de tous ne
        # recevait plus rien, gardait une carte incomplète et repartait vers des frontières déjà vues par d'autres.
        # À la base l'essaim se retrouve et les cartes se rejoignent.
        self.state = "attente" if (t - self._last_active < QUIET or t < 100) else "fini"
        if not body.go_home():                               # toujours vers la base (body.go_home)
            body.kind = "idle"
            nav.clear_goal()
        return False
