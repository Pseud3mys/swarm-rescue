"""Socle d'enchères (docs/AUDIT_UNIFICATION_AGENT_SLAM.md, étape 7) : toute la stratégie d'un cerveau passe par des
TÂCHES mises aux enchères ; l'agent (body.py) ne fait qu'exécuter (route, évitement, saisie, dépose).

Une tâche est un tuple `(sorte, clé, position)` :
  - à vide (`generate_tasks`) : "f" explorer un morceau de frontière, "w" aller chercher un blessé, "a" aider un porteur
    (pair.py), ou toute sorte qu'un cerveau ajoute ;
  - blessé en main (`carry_tasks`, à la saisie) : "d" le livrer au centre de secours, "p" le poser à un point
    (relais). Deux missions distinctes : le cerveau choisit, l'agent exécute (`execute_carry`).

Règle commune (esprit CBAA) : chaque drone publie sa tâche et son offre (coût, plus bas = meilleur) sur le canal
(« cerveau », « offre ») ; une offre vit `lease_for` pas (durée de vie de l'Item, net.py : périmée, elle ne ressuscite
jamais) ; une tâche va à l'offre la plus basse (égalité : plus petit identifiant) ; je prends ma meilleure tâche que
personne ne me bat, la tâche que je tiens a un rabais HOLD ; une NOUVELLE tâche n'est suivie qu'après ACT_WAIT pas
annoncée sans être battue ; « je le prends » (LOCK) bat tout et dure LOCK_T pas.

Un cerveau dérivé fournit :
    generate_tasks(body, t) -> [(tâche, offre, extra)]     tâches à vide et leurs offres
    execute_task(body, t, tâche, extra) -> bool            la lancer (True : la main part ce pas)
    carry_tasks(body, t) -> [(tâche, offre, extra)]        blessé en main (défaut : livrer)
    is_same_task(a, b), is_held(tâche), rekey_remote(body, sorte, xy), lease_for(sorte, offre)
et appelle dans son decide : `auction(body, t)` (meilleure tâche non battue), puis `commit(body, t, choix)` (annonce,
attente ACT_WAIT ; True : y aller), ou `offer_nothing(body, t)`.
"""
from __future__ import annotations

import numpy as np

from .common import BrainBase


HELP = "a"                  # sorte de tâche : aider un porteur (pair.py) ; clé : son numéro


class AuctionBase(BrainBase):
    name = "auction"
    KEY = ("cerveau", "offre")
    NEXT = ("cerveau", "ensuite")   # la tâche que je prendrai après la mienne : réservée à son offre, elle se bat pareil
    LEASE = 60              # pas : durée de vie d'une offre
    HOLD = 100.0            # coût : rabais de la tâche que je tiens
    ACT_WAIT = 2            # pas : tenir une nouvelle tâche, annoncée, avant d'y aller
    REFRESH = 10            # pas entre deux annonces identiques
    LOCK = -1e9             # offre « je le prends » : bat toute offre
    LOCK_T = 300            # pas : durée d'une offre « je le prends » sans autre nouvelle de son auteur
    WORK_GAP = 20           # pas : une tâche vient d'être rendue, la suivante n'est peut-être pas encore annoncée (2 REFRESH)

    def __init__(self):
        self.state = "idle"             # ce que fait le cerveau (vue, débogage)
        self.bids: dict = {}            # origine -> (pas, sorte, clé, x, y, offre)
        self.nexts: dict = {}           # origine -> pareil, sa tâche d'après
        self.task = None                # (sorte, clé, position) : ma tâche
        self.carry = None               # tâche de portage en cours ("d" livrer, "p" poser)
        self._pend = None               # (tâche, pas) : nouvelle tâche annoncée, pas encore suivie
        self._pubd = (None, -10 ** 9)
        self._next_pub = (None, -10 ** 9)
        self._my_score = 0.0            # mon offre annoncée (tâche en cours ou nouvelle)
        self._last_active = 0
        self._work_t = -10 ** 9         # dernière offre reçue pour une vraie tâche (pas) : work_left

    # ------------------------------------------------------------------ à fournir par le cerveau
    def generate_tasks(self, body, t) -> list:
        return []

    def execute_task(self, body, t, task, extra) -> bool:
        return False

    def carry_tasks(self, body, t) -> list:
        """Blessé en main : par défaut, le livrer au centre de secours (ou à la maison tant qu'il n'est pas vu)."""
        at = body.rescue if body.rescue is not None else body.home
        return [(("d", "secours", None if at is None else np.asarray(at, float)), 0.0, None)]

    def execute_carry(self, body, t, task, extra) -> None:
        if task[0] == "p":
            body.drop_at(task[2], mur=bool(extra))
        else:
            body.deliver()

    def is_same_task(self, a, b) -> bool:
        return a[0] == b[0] and a[1] == b[1]

    def is_held(self, task) -> bool:
        return self.task is not None and self.is_same_task(task, self.task)

    def rekey_remote(self, body, kind, xy):
        """Clé d'une tâche reçue, recalculée chez moi (position déjà dans mon repère)."""
        return None

    def lease_for(self, kind, score) -> int:
        if kind is not None and score <= self.LOCK / 2:
            return self.LOCK_T
        return self.LEASE

    # ------------------------------------------------------------------ canal radio
    def on_item(self, body, it) -> None:
        if it.key not in (self.KEY, self.NEXT):
            return
        kind, key, x, y, score = it.data
        if kind is not None:                                 # positions reçues : son repère -> le mien
            x, y = body.slam.to_mine(it.origin, (x, y))
            if kind != HELP:                                 # la clé d'une aide est le numéro du porteur
                key = self.rekey_remote(body, kind, (x, y))
                self._work_t = max(self._work_t, it.t)
        if it.key == self.NEXT:
            self.nexts[it.origin] = (it.t, kind, key, x, y, score)
            return
        self.bids[it.origin] = (it.t, kind, key, x, y, score)
        mine = self._pend[0] if self._pend is not None else self.task
        if mine is None or kind is None:
            return
        if self.is_same_task(mine, (kind, key, np.array((x, y)))) and (score, it.origin) < (self._my_score, body.me):
            body.request_replan()                            # battu sur ma tâche : je redécide au prochain pas

    def _publish(self, body, t, task, score) -> None:
        val = None if task is None else (task[0], task[1], round(score))
        if val == self._pubd[0] and t - self._pubd[1] < self.REFRESH:
            return
        data = ((None, None, 0.0, 0.0, 0.0) if task is None
                else (task[0], task[1], float(task[2][0]), float(task[2][1]), float(score)))
        kind = None if task is None else task[0]
        body.net.publish("etat", self.KEY, data, t=t, ttl=self.lease_for(kind, score))
        self._pubd = (val, t)

    def reserve(self, body, t, task, score) -> None:
        """La tâche que je prendrai après la mienne (None : aucune), annoncée comme une offre."""
        val = None if task is None else (task[0], task[1], round(score))
        if val == self._next_pub[0] and (val is None or t - self._next_pub[1] < self.REFRESH):
            return
        data = ((None, None, 0.0, 0.0, 0.0) if task is None
                else (task[0], task[1], float(task[2][0]), float(task[2][1]), float(score)))
        body.net.publish("etat", self.NEXT, data, t=t, ttl=self.LEASE)
        self._next_pub = (val, t)

    # ------------------------------------------------------------------ sécurités et main (BrainBase)
    def release(self, body, t) -> None:
        """Ma tâche rendue aux autres tout de suite (offre vide, publiée sans attendre REFRESH)."""
        self.task, self._pend = None, None
        self._my_score = 0.0
        self._pubd = (("force",), -10 ** 9)
        self._publish(body, t, None, 0.0)
        self.reserve(body, t, None, 0.0)

    def suspend(self, body, t, reason) -> None:
        self.release(body, t)
        self.state = reason

    def on_hand_event(self, body, t, kind, data=None) -> None:
        """Saisi (ou pose au mur sans poste) : je choisis le portage. Saisie finie, ratée ou coupée : le LOCK
        « je le prends » tombe au même pas (sinon il bloquait le blessé jusqu'à ma prochaine décision)."""
        if kind in ("grasped", "no_post"):
            if kind == "grasped":
                self.release(body, t)                        # il n'est plus au sol (Absent « taken ») : rien à réserver
            self.choose_carry(body, t)
        elif kind in ("saved", "posed", "failed", "cut", "handed"):
            self.carry = None
            self.release(body, t)
            body.request_replan()

    def choose_carry(self, body, t) -> None:
        opts = [o for o in self.carry_tasks(body, t) if not (body.hand.no_post and o[0][0] == "p")]
        if not opts:
            return                                           # pas d'ordre : l'agent livre
        task, _, extra = min(opts, key=lambda o: o[1])
        self.carry = task
        self.execute_carry(body, t, task, extra)

    # ------------------------------------------------------------------ enchère
    def bid_live(self, body, o, b, t) -> bool:
        """L'offre b de `o` compte encore : dans sa durée de vie, et son auteur n'est pas perdu depuis (fleet.py)."""
        if b[1] is None or t - b[0] >= self.lease_for(b[1], b[5]):
            return False
        lost = body.zones.fleet.lost_at(o, t)
        return lost is None or b[0] > lost

    def beaten(self, body, t, task, score) -> bool:
        """Une offre fraîche d'un autre sur la même tâche, pour maintenant ou pour après, est meilleure que la mienne
        (égalité : identifiant)."""
        for o, b in (*self.bids.items(), *self.nexts.items()):
            if not self.bid_live(body, o, b, t):
                continue
            if self.is_same_task(task, (b[1], b[2], np.array((b[3], b[4])))) and (b[5], o) < (score, body.me):
                return True
        return False

    def auction(self, body, t):
        """-> (tâche, offre, extra) : ma meilleure tâche (rabais HOLD sur la mienne) que personne ne me bat ; None."""
        best, br = None, 0.0
        for task, score, extra in self.generate_tasks(body, t):
            held = self.is_held(task)
            if held:
                score -= self.HOLD
            r = self.rank(task, score, held)
            if best is None or r < br:
                if not self.beaten(body, t, task, score):
                    best, br = (task, score, extra), r
        return best

    def rank(self, task, score, held) -> float:
        """Ordre de mes tâches entre elles (l'offre, elle, départage les drones sur une même tâche)."""
        return score

    def offer_nothing(self, body, t) -> None:
        self.task, self._pend = None, None
        self._publish(body, t, None, 0.0)

    def active_bids(self, body, t) -> bool:
        """Une offre d'un autre compte encore (la même règle que `beaten`) : l'essaim travaille encore. Aider un porteur
        n'en est pas une : c'est finir ce qui est déjà en main."""
        return any(b[1] != HELP and self.bid_live(body, o, b, t) for o, b in self.bids.items())

    def work_left(self, body, t) -> bool:
        """Il reste à explorer ou un blessé à prendre : moi ou un autre a une tâche, ou vient d'en rendre une. Un drone
        sans tâche n'est pas la même chose : il a seulement perdu ses enchères pour l'instant."""
        return ((self.task is not None and self.task[0] != HELP) or self._pend is not None or self.active_bids(body, t)
                or t - self._work_t < self.WORK_GAP)

    def commit(self, body, t, best) -> bool:
        """Annonce ma meilleure tâche ; une nouvelle n'est suivie qu'après ACT_WAIT pas sans être battue.
        -> True : c'est ma tâche, y aller maintenant (self.task posé)."""
        task, score, _ = best
        self._my_score = score
        self._publish(body, t, task, score)
        self._last_active = t
        if not self.is_held(task):
            p = self._pend
            if p is None or not self.is_same_task(p[0], task):
                self._pend = (task, t)
                body.request_replan_at(t + self.ACT_WAIT)
                return False
            if t - p[1] < self.ACT_WAIT:
                return False
        self._pend = None
        self.task = task
        return True

    def lock(self, body, t, task) -> None:
        """« Je le prends » : mon offre bat tout et ne vit que LOCK_T pas (pas LEASE)."""
        self._my_score = self.LOCK
        self._publish(body, t, task, self.LOCK)

    # ------------------------------------------------------------------ aider un porteur (tâche "a")
    def help_bids(self, body, t) -> dict:
        return {o: b[5] for o, b in self.bids.items() if b[1] == HELP and b[2] == body.me and self.bid_live(body, o, b, t)}

    def end_help(self, body, t) -> None:
        if self.task is not None and self.task[0] == HELP:
            self.release(body, t)

    def help_tasks(self, body, t) -> list:
        """Tâches d'aide. Une nouvelle seulement s'il n'y a plus rien à explorer ni à prendre pour personne (Alexandre,
        26/12) ; accrochée : la mienne, que personne ne peut me prendre."""
        P = getattr(body, "pair", None)
        if P is None or (not P.attached and self.work_left(body, t)):
            return []
        return [((HELP, o, w), self.LOCK if P.attached else cost, None) for o, w, cost in P.tasks(t)]
