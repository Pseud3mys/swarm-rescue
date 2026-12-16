"""Cerveau « enchère » : attribution des missions par enchère à consensus (esprit CBAA), à part d'essaim.py dont il
reprend tout le reste (départ un par un, fin de partie, retour, approche et saisie d'un blessé, frontières fermées).

Pourquoi (PLAN_CERVEAU.md, étape 5, « à revoir ») : essaim compare des points qui glissent, des coûts extrapolés, et
règle les conflits par paires avec des règles empilées : les cibles changent sans cesse.

Ici :
  - tâche = un morceau de frontière (identifiant stable : sa case de PIECE px sur la grille, Frontier.key) ou un blessé
    (sa position ; le même à moins de WNEAR) ;
  - offre = mon VRAI coût (route recalculée à chaque décision, pas extrapolé) : trajet − valeur de l'inconnu derrière ;
    un blessé passe avant toute frontière (W_PRIO) ; la tâche que je tiens a un rabais HOLD (pas de changement pour un
    gain minime) ;
  - chaque drone publie sa tâche et son offre (« cerveau », « offre ») ; une offre vaut LEASE pas (durée de vie de
    l'Item dans net.py : périmée, elle est purgée et ne ressuscite jamais à une reconnexion) ;
  - frontières fermées : partagées à part (world.py, (« closed », gx, gy)), rouvertes par une ouverture plus récente
    (world.closed_points) ;
  - même règle chez tous : une tâche va à l'offre la plus basse (égalité : plus petit identifiant) ; je prends la
    meilleure tâche que personne ne me bat ; battu sur la mienne, je redécide au pas suivant ;
  - je n'agis sur une NOUVELLE tâche qu'après l'avoir annoncée et tenue ACT_WAIT pas sans être battu (les offres des
    autres arrivent avant que je bouge : plus de ruée ni de demi-tour) ;
  - groupes séparés : chacun converge chez lui ; à la reconnexion, la même règle règle les doublons ;
  - « je le prends » : quand ma saisie part, mon offre sur ce blessé devient LOCK (bat tout) et n'expire pas en LEASE
    pas : seule ma prochaine offre la remplace (après la dépose, ou si la saisie échoue). Un réseau coupé pendant ma
    saisie garde ainsi « pris » au lieu de reprendre le blessé 60 pas plus tard. Sans nouvelle de moi (mort ?) : elle
    tombe après LOCK_T pas.
"""
from __future__ import annotations

import numpy as np

from ..frontiers import piece_key
from .common import BrainBase, EndOfGameBudget, StartSpread

NEAR = 50.0             # px : deux frontières annoncées à moins de ça = la même
WNEAR = 45.0            # px : deux blessés à moins de ça = le même
VAL = 0.12              # px de coût gagnés par case d'inconnu profond derrière (Frontier.behind, au plus ~960)
VAL_MAX = 90.0
QUIET = 60              # pas sans aucune offre active avant de dire l'essaim fini
REACHED = 35.0          # px : cible atteinte qui reste une frontière : fermée pour tous
CLOSED_R = 45.0
START_CALM = 30         # pas après mon départ sans règles de tas (E, F) : on sort de la base, ce n'est pas un bouchon
TAKE_R = 150.0          # px de route : en deçà, et rien entre lui et moi (mur, drone), je saisis le blessé

LEASE = 60              # pas : une offre de frontière non renouvelée vaut ça (republiée tous les ~5-10 pas)
WLEASE = 250            # pas : une offre de blessé vaut plus longtemps (drone en route hors de portée radio)
HOLD = 100.0            # coût : rabais de la tâche que je tiens
SAME_R = 120.0          # px : ma frontière tenue, retrouvée à moins de ça (elle recule devant moi dans un couloir)
W_PRIO = 900.0          # coût (px) : un blessé proche passe avant l'explo, sans arracher un explorateur à 1300 px
ACT_WAIT = 2            # pas : tenir une nouvelle tâche, annoncée, avant d'y aller
REFRESH = 10            # pas entre deux annonces identiques
LOCK = -1e9             # offre « je le prends » (saisie lancée) : bat toute offre
LOCK_T = 300            # pas : durée d'une offre « je le prends » sans autre nouvelle de son auteur
POCKET_MAX = 180        # cases 6 px : petite poche fermée d'inconnu profond (coin / alcôve)
POCKET_DIST = 280.0     # px : poche proche de moi -> finie avant de repartir ailleurs
POCKET_BONUS = 150.0    # px : bonus de coût pour ne pas laisser de petits bouts oubliés derrière soi


class EnchereBrain(BrainBase):
    name = "enchere"

    def __init__(self):
        self.state = "depart"
        self.closed: list = []          # mes frontières fermées encore valables (vue, débogage)
        self._last_active = 0
        self.start = StartSpread()
        self.budget = None              # EndOfGameBudget (Body.budget), pris au premier decide
        self.bids: dict = {}            # origine -> (pas, sorte, clé, x, y, offre)
        self.task = None                # (sorte, clé, position, offre sans rabais) : ma tâche
        self._pend = None               # (tâche, pas) : nouvelle tâche annoncée, pas encore suivie
        self._pubd = (None, -10 ** 9)
        self._my_score = 0.0            # mon offre annoncée (tâche en cours ou nouvelle)
        self._at_goal = None            # (point, nb de décisions de suite à < REACHED) : évite de fermer au passage

    # ------------------------------------------------------------------ canal du cerveau
    def on_item(self, body, it) -> None:
        if it.key != ("cerveau", "offre"):
            return
        kind, key, x, y, score = it.data
        t = it.t
        fr = body.slam                                       # positions reçues : son repère -> le mien (Slam.to_mine)
        if kind is not None:
            x, y = fr.to_mine(it.origin, (x, y))
            key = (piece_key(body.nav.planner, (x, y)) if kind == "f"     # clé : recalculée sur MA grille
                   else (int(round(x / WNEAR)), int(round(y / WNEAR))))
        self.bids[it.origin] = (t, kind, key, x, y, score)
        mine = self._pend[0] if self._pend is not None else self.task
        if mine is None or kind is None:
            return
        if self._same(mine, (kind, key, np.array((x, y)))) and (score, it.origin) < (self._my_score, body.me):
            body.request_replan()                            # battu sur ma tâche : je redécide au prochain pas

    # ------------------------------------------------------------------ sécurités et main (BrainBase)
    def release(self, body, t) -> None:
        """Ma tâche rendue aux autres tout de suite (offre vide, publiée sans attendre REFRESH)."""
        self.task, self._pend = None, None
        self._my_score = 0.0
        self._pubd = (("force",), -10 ** 9)
        self._publish(body, t, None, 0.0)

    def suspend(self, body, t, reason) -> None:
        self.release(body, t)
        self.state = reason

    def on_hand_event(self, body, t, kind, data=None) -> None:
        """Saisie finie, ratée ou coupée : le LOCK « je le prends » tombe au même pas (sinon il bloquait le blessé
        jusqu'à ma prochaine décision, ou LOCK_T pas si je restais hors radio)."""
        if kind in ("saved", "posed", "failed", "cut"):
            self.release(body, t)
            body.request_replan()

    @staticmethod
    def lease_for(kind, score) -> int:
        """Durée de vie d'une offre (pas) : « je le prends » LOCK_T, blessé WLEASE, frontière ou rien LEASE."""
        if kind is not None and score <= LOCK / 2:
            return LOCK_T
        return WLEASE if kind == "w" else LEASE

    def _publish(self, body, t, task, score) -> None:
        val = None if task is None else (task[0], task[1], round(score))
        if val == self._pubd[0] and t - self._pubd[1] < REFRESH:
            return
        data = ((None, None, 0.0, 0.0, 0.0) if task is None
                else (task[0], task[1], float(task[2][0]), float(task[2][1]), float(score)))
        kind = None if task is None else task[0]
        body.net.publish("etat", ("cerveau", "offre"), data, t=t, ttl=self.lease_for(kind, score))
        self._pubd = (val, t)

    def _close(self, body, t, pt) -> None:
        """Frontière atteinte et restée frontière : fermée, chez moi et chez tous (world.add_closed)."""
        if not any(np.linalg.norm(q - pt) < 20.0 for q in body.world.own_closed()):
            body.world.add_closed(t, pt)
        self.closed = body.world.own_closed()

    # ------------------------------------------------------------------ tâches et offres
    @staticmethod
    def _same(a, b) -> bool:
        if a[0] != b[0]:
            return False
        d = float(np.hypot(*(np.asarray(a[2]) - np.asarray(b[2]))))
        return d < WNEAR if a[0] == "w" else (a[1] == b[1] or d < NEAR)

    def _held(self, task) -> bool:
        if self.task is None or task[0] != self.task[0]:
            return False
        if task[0] == "w":
            return self._same(task, self.task)
        return task[1] == self.task[1] or float(np.hypot(*(task[2] - self.task[2]))) < SAME_R

    def _fits_time(self, body, t, pos, pt, cost) -> bool:
        """Assez de pas restants pour aller jusqu'à `pt` et revenir en zone de retour (EndOfGameBudget)."""
        return self.budget is None or self.budget.fits_time(body, t, pos, pt, cost)

    def _tasks(self, body, t) -> list:
        """[(tâche, offre, extra)] : blessés libres / perdus, puis morceaux de frontière ouverts."""
        out = []
        pos = body.nav.pos
        for w in body.world.wounded(body.slam.tracker.tracks):
            if w.state not in ("libre", "perdu") or body.banned(w.pos, t):
                continue
            if w.mine is not None and getattr(w.mine, "held", False):
                continue
            cost = body.nav.cost_to(w.pos, radius=40.0, sight=True)
            if cost is not None and (pos is None or self._fits_time(body, t, pos, w.pos, cost)):
                key = (int(round(w.pos[0] / WNEAR)), int(round(w.pos[1] / WNEAR)))
                out.append((("w", key, np.array(w.pos, float)), cost - W_PRIO, w))
        closed = body.world.closed_points()                  # miennes et reçues, moins celles rouvertes depuis
        for fr in body.frontiers():
            pt = fr.point
            if body.banned(pt, t) or any(np.hypot(pt[0] - q[0], pt[1] - q[1]) < CLOSED_R for q in closed):
                continue
            if pos is not None and not self._fits_time(body, t, pos, pt, fr.cost):
                continue
            bonus = min(VAL * fr.behind, VAL_MAX)
            if 0 < fr.pocket <= POCKET_MAX and fr.cost < POCKET_DIST:
                bonus += POCKET_BONUS
            out.append((("f", tuple(int(k) for k in fr.key), np.array(pt, float)), fr.cost - bonus, None))
        return out

    def _beaten(self, body, t, task, score) -> bool:
        """Une offre fraîche d'un autre sur la même tâche est meilleure que la mienne (égalité : identifiant)."""
        for o, b in self.bids.items():
            if b[1] is None:
                continue
            ttl = self.lease_for(b[1], b[5])
            if t - b[0] >= ttl:
                continue
            if self._same(task, (b[1], b[2], np.array((b[3], b[4])))) and (b[5], o) < (score, body.me):
                return True
        return False

    # ------------------------------------------------------------------ décision
    def decide(self, body, f, pos) -> bool:
        t = f.t
        nav = body.nav
        self.budget = getattr(body, "budget", None)
        slot = self.start.slot
        nav.calm = slot is None or t < slot + START_CALM     # départ : pas de E / F (pas de tas)
        self.closed = body.world.own_closed()                # vue (débogage, vidéo) : mes fermées encore valables
        if not f.carrying and self.start(body, t, pos):
            self.state = "depart"
            return False
        if not f.carrying and self.budget is not None and self.budget.must_go_home(body, t):
            self.task, self._pend = None, None
            self._publish(body, t, None, 0.0)
            self.state = "fini"
            if not body.go_home():
                body.kind = "idle"
                nav.clear_goal()
            return False
        if f.carrying:
            return False
        at_exp = (body.kind == "explore" and body.goal is not None and (
            np.linalg.norm(pos - body.goal) < REACHED
            or (nav.path is not None and len(nav.path) and np.linalg.norm(pos - nav.path[-1]) < 20.0
                and np.linalg.norm(nav.path[-1] - body.goal) < 40.0)))
        if at_exp:
            prev = self._at_goal
            n_at = (prev[1] + 1) if (prev is not None and np.linalg.norm(prev[0] - body.goal) < 25.0) else 1
            self._at_goal = (body.goal.copy(), n_at)
            if n_at >= 2:                                    # sur place 2 décisions de suite et toujours frontière : fermée
                self._close(body, t, body.goal.copy())
                self._at_goal = None
                nav.clear_goal()
                self.task = None
        else:
            self._at_goal = None
        best = None
        for task, score, w in self._tasks(body, t):
            if self._held(task):
                score -= HOLD
            if best is None or score < best[1]:
                if not self._beaten(body, t, task, score):
                    best = (task, score, w)
        if best is None:
            self.task, self._pend = None, None
            self._publish(body, t, None, 0.0)
            if any(b[1] is not None and t - b[0] < LEASE for b in self.bids.values()):
                self._last_active = t
            if (t - self._last_active < QUIET or t < 100) and f.comm_ok:     # pas de mission pour moi : juste idle (s'écarte si besoin)
                self.state = "idle"
                body.kind = "idle"
                nav.clear_goal()
                return False
            self.state = "fini"                              # essaim fini : rentrer en zone de retour (points santé)
            if not body.go_home():
                body.kind = "idle"
                nav.clear_goal()
            return False
        task, score, w = best
        self._my_score = score
        self._publish(body, t, task, score)
        self._last_active = t
        if not self._held(task):                             # nouvelle tâche : annoncée, suivie après ACT_WAIT pas
            p = self._pend
            if p is None or not self._same(p[0], task):
                self._pend = (task, t)
                body.request_replan_at(t + ACT_WAIT)
                return False
            if t - p[1] < ACT_WAIT:
                return False
        self._pend = None
        self.task = task
        return self._act(body, t, task, w)

    def _act(self, body, t, task, w) -> bool:
        if task[0] == "f":
            if body.set_mission("explore", task[2]):
                self.state = "explore"
            else:
                body.blacklist.append((task[2].copy(), t + 200))
                self.task = None
            return False
        cost = body.nav.cost_to(task[2], radius=40.0, sight=True)
        if (w.mine is not None and not w.mine.lost and cost is not None and cost < TAKE_R
                and body.take_ok(w.mine.at(t), t)):
            body.hand.take(w.mine, toward=body.rescue if body.rescue is not None else body.home)
            self._my_score = LOCK
            self._publish(body, t, task, LOCK)                # « je le prends » : n'expire pas comme une offre
            body.kind = "wounded"
            body.events.append((t, "vise", np.round(w.mine.at(t)).astype(int).tolist()))
            self.state = "wounded"
            return True
        if body.set_mission("wounded", task[2], radius=40.0, sight=True):
            self.state = "wounded"
            return False
        body.blacklist.append((task[2].copy(), t + 200))
        self.task = None
        return False
