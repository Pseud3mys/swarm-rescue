"""Cerveau « enchère » : le cerveau de base, posé sur le socle d'enchères (auction.py), qui fait l'enchère à consensus
(esprit CBAA), le canal radio, le LOCK « je le prends » et le choix du portage.

Ce cerveau fournit seulement ses tâches et ses offres :
  - tâche = un morceau de frontière ("f", identifiant stable : sa case de PIECE px sur la grille, Frontier.key) ou un
    blessé ("w", sa position ; le même à moins de WNEAR), ou un porteur à aider ("a", son numéro ; pair.py) ;
  - offre = mon VRAI coût (route recalculée à chaque décision, pas extrapolé) : trajet − valeur de l'inconnu derrière ;
    un blessé passe avant toute frontière (W_PRIO) ;
  - goût de direction (`taste`), seulement quand je suis en zone sans radio : chaque drone préfère un peu les frontières
    d'un côté, fixé par son identifiant. Sans radio, deux drones avec la même carte faisaient le même choix, donc le
    même tour ; avec la radio, l'enchère les sépare déjà. Une frontière de mon côté compte jusqu'à TASTE (20 %) plus
    proche, à l'opposé autant plus loin, TASTE_MAX px au plus : il départage des frontières de coût voisin, il n'en
    fait pas choisir une mauvaise ;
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

import math
import os

import numpy as np

from ..finish import to_finish
from ..frontiers import piece_key
from ..missions import IDLE, RETURN
from ..tracks import MOBILE
from .auction import HELP, AuctionBase
from .common import StartSpread

NEAR = 50.0             # px : deux frontières annoncées à moins de ça = la même
WNEAR = 45.0            # px : deux blessés à moins de ça = le même
VAL = 0.12              # px de coût gagnés par case d'inconnu profond derrière (Frontier.behind, au plus ~960)
VAL_MAX = 90.0
QUIET = 60              # pas sans aucune offre active avant de dire l'essaim fini
LOST_N = 2              # décisions de suite sans tâche avant de s'arrêter (IDLE) : je finis d'abord ma route en cours
REACHED = 35.0          # px : cible atteinte qui reste une frontière : fermée pour tous
CLOSED_R = 45.0
TAKE_R = 150.0          # px de route : en deçà, et rien entre lui et moi (mur, drone), je saisis le blessé

LEASE = 60              # pas : une offre de frontière non renouvelée vaut ça (republiée tous les ~5-10 pas)
WLEASE = 250            # pas : une offre de blessé vaut plus longtemps (drone en route hors de portée radio)
HOLD = 100.0            # coût : rabais de la tâche que je tiens
HELP_LEASE = 25         # pas : une offre d'aide non renouvelée (radio perdue) libère le porteur
HELP_LEAVE = 800.0      # coût (px) : une aide quitte son porteur pour une tâche moins chère que ça (un peu de coût : pas
                        # pour un reste à l'autre bout de la carte)
SAME_R = 120.0          # px : ma frontière tenue, retrouvée à moins de ça (elle recule devant moi dans un couloir)
W_PRIO = 900.0          # coût (px) : un blessé proche passe avant l'explo, sans arracher un explorateur à 1300 px
ACT_WAIT = 2            # pas : tenir une nouvelle tâche, annoncée, avant d'y aller
REFRESH = 10            # pas entre deux annonces identiques
LOCK = -1e9             # offre « je le prends » (saisie lancée) : bat toute offre
LOCK_T = 300            # pas : durée d'une offre « je le prends » sans autre nouvelle de son auteur
POCKET_MAX = 180        # cases 6 px : petite poche fermée d'inconnu profond (coin / alcôve)
POCKET_DIST = 280.0     # px : poche proche de moi -> finie avant de repartir ailleurs
POCKET_BONUS = 150.0    # px : bonus de coût pour ne pas laisser de petits bouts oubliés derrière soi
TASTE = float(os.environ.get("SLAM_TASTE", "0.2"))   # goût de direction : part du trajet, au plus (0 : coupé)
TASTE_MAX = 500.0 * TASTE   # px de coût : et jamais plus que ça
FINISH = os.environ.get("SLAM_FINISH", "0") != "0"   # finir sa zone avant de prendre un blessé (finish.py) ; coupé
FIRST = 1e5             # rang : ce qui reste de ma zone passe avant mes autres tâches
GOLDEN = math.pi * (3.0 - math.sqrt(5.0))   # rad : angle d'or, des directions bien réparties quel que soit le nombre


def taste(me, pos, pt, cost) -> float:
    """Goût du drone `me` pour une frontière `pt`, à `cost` px de route de `pos` : px de coût retirés (< 0 : ajoutés)."""
    dx, dy = float(pt[0]) - float(pos[0]), float(pt[1]) - float(pos[1])
    d = math.hypot(dx, dy)
    if d < 1.0:
        return 0.0
    a = GOLDEN * int(me)
    return min(TASTE * cost, TASTE_MAX) * (dx * math.cos(a) + dy * math.sin(a)) / d


class EnchereBrain(AuctionBase):
    name = "enchere"
    LEASE, HOLD, ACT_WAIT, REFRESH, LOCK, LOCK_T = LEASE, HOLD, ACT_WAIT, REFRESH, LOCK, LOCK_T

    def __init__(self):
        super().__init__()
        self.state = "depart"
        self.closed: list = []          # mes frontières fermées encore valables (vue, débogage)
        self.start = StartSpread()
        self.budget = None              # EndOfGameBudget (Body.budget), pris au premier decide
        self._late = False              # l'heure de rentrer (EndOfGameBudget.must_go_home)
        self._busy = False              # j'aide un porteur : pas de zone à finir
        self._tasks: list = []          # mes tâches et leurs offres à cette décision
        self._no_radio = False          # ce pas, je suis en zone sans radio : le goût de direction joue
        self.zone = None                # la zone que je finis avant le reste (finish.Zone), ou None
        self._zone_keys: set = set()    # ses frontières (clés) et ses blessés mobiles (clés) : FIRST
        self._lost = 0                  # décisions de suite sans tâche (enchère perdue)
        self._at_goal = None            # (point, nb de décisions de suite à < REACHED) : évite de fermer au passage

    # ------------------------------------------------------------------ tâches (crochets du socle)
    def rekey_remote(self, body, kind, xy):
        return (piece_key(body.nav.planner, xy) if kind == "f"          # clé : recalculée sur MA grille
                else (int(round(xy[0] / WNEAR)), int(round(xy[1] / WNEAR))))

    def lease_for(self, kind, score) -> int:
        """Durée de vie d'une offre (pas) : « je le prends » LOCK_T, blessé WLEASE, frontière ou rien LEASE."""
        if kind == HELP:
            return HELP_LEASE
        if kind is not None and score <= LOCK / 2:
            return LOCK_T
        return WLEASE if kind == "w" else LEASE

    def is_same_task(self, a, b) -> bool:
        if a[0] != b[0]:
            return False
        if a[0] == HELP:
            return a[1] == b[1]
        d = float(np.hypot(*(np.asarray(a[2]) - np.asarray(b[2]))))
        return d < WNEAR if a[0] == "w" else (a[1] == b[1] or d < NEAR)

    def is_held(self, task) -> bool:
        if self.task is None or task[0] != self.task[0]:
            return False
        if task[0] != "f":
            return self.is_same_task(task, self.task)
        return task[1] == self.task[1] or float(np.hypot(*(task[2] - self.task[2]))) < SAME_R

    def rank(self, task, score, held) -> float:
        """Ce qui reste de la zone que je finis vient d'abord (un blessé mobile qui y est, avant) ; aider vient après toute
        autre tâche ; déjà en train d'aider : HELP_LEAVE."""
        if task[0] == HELP:
            return HELP_LEAVE if held else 1e9 + score
        return score - (FIRST if (task[0], task[1]) in self._zone_keys else 0.0) * (2 if task[0] == "w" else 1)

    def _close(self, body, t, pt) -> None:
        """Frontière atteinte et restée frontière : fermée, chez moi et chez tous (world.add_closed)."""
        if not any(np.linalg.norm(q - pt) < 20.0 for q in body.world.own_closed()):
            body.world.add_closed(t, pt)
        self.closed = body.world.own_closed()

    def _fits_time(self, body, t, pos, pt, cost, carry=False) -> bool:
        """Assez de pas restants pour aller jusqu'à `pt` et revenir en zone de retour, blessé en main si `carry`
        (EndOfGameBudget)."""
        return self.budget is None or self.budget.fits_time(body, t, pos, pt, cost, carry)

    @staticmethod
    def priority(w, t) -> float:
        """Priorité d'un blessé sur l'exploration (coût retiré à l'offre) : la même pour tous. Un mobile garde sa
        priorité même perdu de vue : sa place vue vide (en ligne de vue) l'efface (body._ghosts) ; l'ancienne baisse
        jusqu'à 0 en 500 pas faisait que personne ne le cherchait plus (F01 g11)."""
        return W_PRIO

    def _open_frontiers(self, body, t, pos) -> list:
        closed = body.world.closed_points()                  # miennes et reçues, moins celles rouvertes depuis
        return [fr for fr in body.frontiers()
                if not body.banned(fr.point, t)
                and not any(np.hypot(fr.point[0] - q[0], fr.point[1] - q[1]) < CLOSED_R for q in closed)
                and (pos is None or self._fits_time(body, t, pos, fr.point, fr.cost))]

    def _zone_to_finish(self, body, t, pos, frs, hurt):
        """La zone que je finis avant de prendre un blessé (finish.py) ; None aussi s'il ne resterait plus le temps de
        le ramener après."""
        if not FINISH or pos is None or not frs:
            return None
        others = [(b[3], b[4]) for o, b in self.bids.items() if b[1] == "f" and self.bid_live(body, o, b, t)]
        taken = [("w", None, np.array((b[3], b[4]))) for o, b in (*self.bids.items(), *self.nexts.items())
                 if b[1] == "w" and self.bid_live(body, o, b, t)]
        left = [w.pos for w, _ in sorted(hurt, key=lambda h: h[1])
                if not any(self.is_same_task(("w", None, w.pos), q) for q in taken)]
        z = to_finish(body.sem, pos, frs, others, left[1:], HOLD if self.zone is not None else 0.0)
        if z is None or not all(self._fits_time(body, t, pos, w.pos, c + z.finish, carry=True) for w, c in hurt):
            return None
        return z

    def generate_tasks(self, body, t) -> list:
        """[(tâche, offre, extra)] : porteurs à aider, blessés libres / perdus, puis morceaux de frontière ouverts."""
        out = self.help_tasks(body, t)
        pos = body.nav.pos
        hurt = []                                            # (blessé, coût du trajet)
        for w in body.world.wounded(body.slam.tracker.tracks, t):     # au sol (Present non annulés), relais compris
            if body.banned(w.pos, t):
                continue
            cost = body.nav.cost_to(w.pos, radius=40.0, sight=True)
            if cost is not None and (pos is None or self._fits_time(body, t, pos, w.pos, cost, carry=True)):
                hurt.append((w, cost))
        frs = [] if self._late else self._open_frontiers(body, t, pos)       # l'heure de rentrer : plus que les blessés
        z = self.zone = self._zone_to_finish(body, t, pos, frs, hurt) if not self._busy else None
        self._zone_keys = set()
        for w, cost in hurt:
            key = (int(round(w.pos[0] / WNEAR)), int(round(w.pos[1] / WNEAR)))
            if z is not None:
                if w.cat == MOBILE and body.sem.gid_at(w.pos) in z.regions:
                    self._zone_keys.add(("w", key))          # il ne sera plus là : pris tout de suite
                else:
                    cost += z.finish                         # je le prends en sortant : un autre plus vite là passe devant
            out.append((("w", key, np.array(w.pos, float)), cost - self.priority(w, t), w))
        for i, fr in enumerate(frs):
            pt, key = fr.point, tuple(int(k) for k in fr.key)
            bonus = min(VAL * fr.behind, VAL_MAX)
            if not FINISH and 0 < fr.pocket <= POCKET_MAX and fr.cost < POCKET_DIST:
                bonus += POCKET_BONUS
            if self._no_radio and pos is not None:
                bonus += taste(body.me, pos, pt, fr.cost)
            if z is not None and i in z.todo:
                self._zone_keys.add(("f", key))
            out.append((("f", key, np.array(pt, float)), fr.cost - bonus, None))
        self._tasks = out
        return out

    def _reserve_next(self, body, t, best) -> None:
        """Je finis ma zone : le blessé que je prendrai en sortant est annoncé, avec son vrai délai."""
        if self.zone is None or best is None or best[0][0] != "f":
            self.reserve(body, t, None, 0.0)
            return
        left = [(s, task) for task, s, _ in self._tasks if task[0] == "w" and not self.beaten(body, t, task, s)]
        s, task = min(left, key=lambda o: o[0], default=(0.0, None))
        self.reserve(body, t, task, s)

    # ------------------------------------------------------------------ décision
    def decide(self, body, f, pos) -> bool:
        t = f.t
        nav = body.nav
        self._no_radio = not f.comm_ok
        self.budget = getattr(body, "budget", None)
        self.closed = body.world.own_closed()                # vue (débogage, vidéo) : mes fermées encore valables
        if not f.carrying and self.start(body, t, pos):
            self.state = "depart"
            return False
        P = getattr(body, "pair", None)
        helping = P is not None and P.helping is not None    # aide, accrochée ou pas : mes autres tâches comptent encore
        if f.carrying and not helping:
            return False
        self._late = self.budget is not None and self.budget.must_go_home(body, t)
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
        self._busy = helping
        best = self.auction(body, t)
        self._reserve_next(body, t, best)
        if helping:
            self._helping(body, t, P, best)
            return False
        if best is not None and best[0][0] == HELP:
            if P.named(t, best[0][1]):                       # le porteur m'a choisie : c'est ma tâche
                self.task, self._pend, self._lost = best[0], None, 0
                self._bid_help(body, t, best)
                self.state = "aide"
                P.start(t, best[0][1])
                return False
            self.task, self._pend = None, None               # je m'offre ; en attendant, repos comme sans tâche
            self._bid_help(body, t, best)
        if best is None or best[0][0] == HELP:
            if best is None:
                self.offer_nothing(body, t)
            if self.active_bids(body, t):
                self._last_active = t
            self._lost += 1
            swarm_done = not ((t - self._last_active < QUIET or t < 100) and f.comm_ok)
            if swarm_done or self._late or body.kind == RETURN:     # RETURN : décidé, on n'en sort que par une tâche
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

    def _bid_help(self, body, t, best) -> None:
        self._my_score = best[1]
        self._publish(body, t, best[0], best[1])

    def _helping(self, body, t, P, best) -> None:
        """J'aide un porteur : je continue tant que c'est ma meilleure tâche ; LOST_N décisions de suite du contraire
        (mieux à faire, une autre mieux placée, plus le temps) et je le quitte."""
        if best is not None and best[0][0] == HELP and best[0][1] == P.helping:
            self.task, self._lost = best[0], 0
            self._bid_help(body, t, best)
            return
        self._lost += 1
        if self._lost >= LOST_N:
            P.stop_helping(t, "perdue" if best is None or best[0][0] == HELP else "autre mission")

    def _return(self, body) -> None:
        """Mission RETURN (rentrer et se garer) ; sans zone de retour connue : IDLE."""
        self.state = RETURN
        if not body.go_home():
            self.state = IDLE
            body.go_idle()

    def execute_task(self, body, t, task, w) -> bool:
        if task[0] == "f":
            if body.set_mission("explore", task[2], sight=True):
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
