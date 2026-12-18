"""Cerveau « enchère » : le cerveau de base, posé sur le socle d'enchères (auction.py), qui fait l'enchère à consensus
(esprit CBAA), le canal radio, le LOCK « je le prends » et le choix du portage.

Ce cerveau fournit seulement ses tâches et ses offres :
  - tâche = un morceau de frontière ("f", identifiant stable : sa case de PIECE px sur la grille, Frontier.key) ou un
    blessé ("w", sa position ; le même à moins de WNEAR) ;
  - offre = mon VRAI coût (route recalculée à chaque décision, pas extrapolé) : trajet − valeur de l'inconnu derrière ;
    un blessé passe avant toute frontière (W_PRIO) ;
  - frontières fermées : partagées à part (world.py, (« closed », gx, gy)), rouvertes par une ouverture plus récente
    (world.closed_points) ;
  - blessé en main : toujours livré au centre de secours (portage par défaut du socle) ; un cerveau plus fin pourra
    proposer des poses en relais (tâche "p") ;
  - autour : départ en ordre (StartSpread), fin de partie (EndOfGameBudget), retour en zone de retour quand l'essaim
    n'a plus d'offre (QUIET pas).

Hors tâche, le cerveau n'a que deux missions (missions.py) : IDLE (rester sur place) et RETURN (rentrer et se garer).
« Essaim fini » et « fin de partie » ne sont pas des missions : ce sont deux raisons, décidées ici, d'entrer en RETURN.
Sans tâche, un drone qui avançait ne s'arrête pas à la première enchère perdue (LOST_N décisions de suite), et un
drone en RETURN ne repasse jamais en IDLE (seule sortie : une tâche).
"""
from __future__ import annotations

import numpy as np

from ..frontiers import piece_key
from ..missions import IDLE, RETURN
from .. import wfusion as wf
from ..tracks import MOBILE
from .auction import AuctionBase
from .common import StartSpread

NEAR = 50.0             # px : deux frontières annoncées à moins de ça = la même
WNEAR = 45.0            # px : deux blessés à moins de ça = le même
VAL = 0.12              # px de coût gagnés par case d'inconnu profond derrière (Frontier.behind, au plus ~960)
VAL_MAX = 90.0
QUIET = 60              # pas sans aucune offre active avant de dire l'essaim fini
LOST_N = 2              # décisions de suite sans tâche avant de s'arrêter (IDLE) : je finis d'abord ma route en cours
REACHED = 35.0          # px : cible atteinte qui reste une frontière : fermée pour tous
CLOSED_R = 45.0
START_CALM = 30         # pas après mon départ sans règles de tas (E, F) : on sort de la base, ce n'est pas un bouchon
TAKE_R = 150.0          # px de route : en deçà, et rien entre lui et moi (mur, drone), je saisis le blessé

LEASE = 60              # pas : une offre de frontière non renouvelée vaut ça (republiée tous les ~5-10 pas)
WLEASE = 250            # pas : une offre de blessé vaut plus longtemps (drone en route hors de portée radio)
HOLD = 100.0            # coût : rabais de la tâche que je tiens
SAME_R = 120.0          # px : ma frontière tenue, retrouvée à moins de ça (elle recule devant moi dans un couloir)
W_PRIO = 900.0          # coût (px) : un blessé proche passe avant l'explo, sans arracher un explorateur à 1300 px
STALE_FROM = 150        # pas depuis la dernière vue : au-delà, la place d'un blessé MOBILE (~1 px/pas) est une rumeur...
STALE_TO = 500          # ... et à partir de là il n'a plus de priorité sur l'exploration (on le cherche si rien de mieux)
ACT_WAIT = 2            # pas : tenir une nouvelle tâche, annoncée, avant d'y aller
REFRESH = 10            # pas entre deux annonces identiques
LOCK = -1e9             # offre « je le prends » (saisie lancée) : bat toute offre
LOCK_T = 300            # pas : durée d'une offre « je le prends » sans autre nouvelle de son auteur
POCKET_MAX = 180        # cases 6 px : petite poche fermée d'inconnu profond (coin / alcôve)
POCKET_DIST = 280.0     # px : poche proche de moi -> finie avant de repartir ailleurs
POCKET_BONUS = 150.0    # px : bonus de coût pour ne pas laisser de petits bouts oubliés derrière soi


class EnchereBrain(AuctionBase):
    name = "enchere"
    LEASE, HOLD, ACT_WAIT, REFRESH, LOCK, LOCK_T = LEASE, HOLD, ACT_WAIT, REFRESH, LOCK, LOCK_T

    def __init__(self):
        super().__init__()
        self.state = "depart"
        self.closed: list = []          # mes frontières fermées encore valables (vue, débogage)
        self.start = StartSpread()
        self.budget = None              # EndOfGameBudget (Body.budget), pris au premier decide
        self._lost = 0                  # décisions de suite sans tâche (enchère perdue)
        self._at_goal = None            # (point, nb de décisions de suite à < REACHED) : évite de fermer au passage

    # ------------------------------------------------------------------ tâches (crochets du socle)
    def rekey_remote(self, body, kind, xy):
        return (piece_key(body.nav.planner, xy) if kind == "f"          # clé : recalculée sur MA grille
                else (int(round(xy[0] / WNEAR)), int(round(xy[1] / WNEAR))))

    def lease_for(self, kind, score) -> int:
        """Durée de vie d'une offre (pas) : « je le prends » LOCK_T, blessé WLEASE, frontière ou rien LEASE."""
        if kind is not None and score <= LOCK / 2:
            return LOCK_T
        return WLEASE if kind == "w" else LEASE

    def is_same_task(self, a, b) -> bool:
        if a[0] != b[0]:
            return False
        d = float(np.hypot(*(np.asarray(a[2]) - np.asarray(b[2]))))
        return d < WNEAR if a[0] == "w" else (a[1] == b[1] or d < NEAR)

    def is_held(self, task) -> bool:
        if self.task is None or task[0] != self.task[0]:
            return False
        if task[0] == "w":
            return self.is_same_task(task, self.task)
        return task[1] == self.task[1] or float(np.hypot(*(task[2] - self.task[2]))) < SAME_R

    def _close(self, body, t, pt) -> None:
        """Frontière atteinte et restée frontière : fermée, chez moi et chez tous (world.add_closed)."""
        if not any(np.linalg.norm(q - pt) < 20.0 for q in body.world.own_closed()):
            body.world.add_closed(t, pt)
        self.closed = body.world.own_closed()

    def _fits_time(self, body, t, pos, pt, cost) -> bool:
        """Assez de pas restants pour aller jusqu'à `pt` et revenir en zone de retour (EndOfGameBudget)."""
        return self.budget is None or self.budget.fits_time(body, t, pos, pt, cost)

    @staticmethod
    def priority(w, t) -> float:
        """Priorité d'un blessé sur l'exploration (coût retiré à l'offre). Un blessé mobile perdu de vue depuis longtemps
        n'est plus où on l'a vu : la visée est un aller-retour dans un couloir (où passent les porteurs) pour rien ; sa
        priorité décroît de W_PRIO (vu à l'instant) à 0 (STALE_TO pas). Fixe : sa place ne change pas."""
        if w.cat != MOBILE or wf.V2:     # v2 : un mobile garde sa priorité (sa place vue vide l'efface : body._ghosts)
            return W_PRIO
        k = (t - w.t - STALE_FROM) / (STALE_TO - STALE_FROM)
        return W_PRIO * (1.0 - min(max(k, 0.0), 1.0))

    def generate_tasks(self, body, t) -> list:
        """[(tâche, offre, extra)] : blessés libres / perdus, puis morceaux de frontière ouverts."""
        out = []
        pos = body.nav.pos
        for w in body.world.wounded(body.slam.tracker.tracks, t):     # au sol (Present non annulés), relais compris
            if body.banned(w.pos, t):
                continue
            cost = body.nav.cost_to(w.pos, radius=40.0, sight=True)
            if cost is not None and (pos is None or self._fits_time(body, t, pos, w.pos, cost)):
                key = (int(round(w.pos[0] / WNEAR)), int(round(w.pos[1] / WNEAR)))
                out.append((("w", key, np.array(w.pos, float)), cost - self.priority(w, t), w))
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
            self.offer_nothing(body, t)
            self._return(body)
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
        best = self.auction(body, t)
        if best is None:
            self.offer_nothing(body, t)
            if self.active_bids(t):
                self._last_active = t
            self._lost += 1
            swarm_done = not ((t - self._last_active < QUIET or t < 100) and f.comm_ok)
            if swarm_done or body.kind == RETURN:            # RETURN : décidé, on n'en sort que par une tâche
                self._return(body)
            elif self._lost < LOST_N and body.kind == "explore" and body.goal is not None:
                pass                                         # enchère perdue une fois : je finis ma route, pas d'arrêt
            else:
                self.state = IDLE
                body.go_idle()
            return False
        self._lost = 0
        if not self.commit(body, t, best):
            return False
        task, _, w = best
        return self.execute_task(body, t, task, w)

    def _return(self, body) -> None:
        """Mission RETURN (rentrer et se garer) ; sans zone de retour connue : IDLE."""
        self.state = RETURN
        if not body.go_home():
            self.state = IDLE
            body.go_idle()

    def execute_task(self, body, t, task, w) -> bool:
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
            body.take(w.mine)
            self.lock(body, t, task)                          # « je le prends » : n'expire pas comme une offre
            body.events.append((t, "vise", np.round(w.mine.at(t)).astype(int).tolist()))
            self.state = "wounded"
            return True
        if body.set_mission("wounded", task[2], radius=40.0, sight=True):
            self.state = "wounded"
            return False
        body.blacklist.append((task[2].copy(), t + 200))
        self.task = None
        return False
