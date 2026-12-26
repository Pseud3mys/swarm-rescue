"""Manœuvres de blessé, appelées par le cerveau (PLAN_NUIT.md, étape 1) : saisir, porter, déposer au centre de secours,
poser à un point. Pas de choix de mission ici : le cerveau dit quoi, `Hand` dit comment.

`Hand` est le seul maître de la saisie et de la dépose (docs/AUDIT_UNIFICATION_AGENT_SLAM.md, étape 7) : un seul délai
par phase, la surveillance de l'approche (voie fermée, sans progrès, pris par un autre), le choix de la face de dépose
et ses blocages. Ce qui se passe remonte en événements `(sorte, donnée)` rendus par `step` :
    "grasped"      (où il était)        saisi : le cerveau choisit livrer (deliver) ou poser (drop_at) ;
    "no_post"      None                 pose au mur sans poste trouvé : le cerveau rechoisit ;
    "cut"          raison               approche abandonnée (je reviens à ma route ; pas de reprise NO_TAKE pas) ;
    "failed"       (position, raison)   approche ou portage raté ; position None si le blessé est tombé en route
                                        (chute en portant : il est remis au sol, rien à mettre de côté) ;
    "saved"        position             livré au centre ;
    "posed"        position             posé exprès (relais, mur) ;
    "drop_blocked" face                 face de dépose bloquée : une autre est choisie (pour le journal).

Faits du simulateur qui décident de tout :
  - la pince saisit un blessé en contact, à sa place du moment (liaison pivot à ~19 px devant le drone, centre du
    blessé à ~28 px dans l'axe où le drone le regardait) : on le saisit de face, il est donc DEVANT ;
  - le blessé est sauvé dès que SON corps touche le centre de secours (porté ou poussé) ;
  - le drone se déplace dans tous les sens et voit à 360° : son cap ne sert qu'à placer le blessé.
Portage : le cap est choisi pour que le blessé soit sur la route devant (« devant ») ou sur la route faite
(« derriere », comme une remorque, pilote `remorque`). Derrière, il faut un demi-tour pour qu'il arrive le premier : à
l'arrivée (« arrivee ») ou dès la dernière ligne droite (« route »). « auto » (carry_side.py) : à la saisie, le côté
qui ne demande pas de rotation ; derrière, bascule vers devant EN MARCHE au premier tronçon assez large, droit et sans
monde, au plus tard à FLIP_LATE px de la fin ; un décoincement change de côté (le blessé passe de l'autre côté du drone).
Côté par défaut : config.CARRY_SIDE (SLAM_CARRY_SIDE).

Utilisation (à chaque pas, après nav.update et nav.replan) :
    hand.take(track, t)       -> saisir ce blessé (piste de tracks.py)
    hand.deliver(point)       -> le porter au centre de secours (point : le centre vu ; la face est choisie ici)
    hand.drop_at(point)       -> le poser là (relais, message)
    (fwd, lat, rot, grasp), events = hand.step(frame, rescue, neigh)
    hand.state : idle, approche, saisie, tenu, porte, depose, recul, pose, fini, echec
"""
from __future__ import annotations

import math

import numpy as np

from . import carry_side
from .config import CARRY_SIDE, FLIP_AT, FLIP_RELAX
from .handling_wall import WallDrop
from .motion import BODY
from .pilots import Load
from .route import CELL
from .tracks import DRONE, WOUNDED

LEVER = 20.0            # px : centre du drone -> centre du blessé tenu (27,7 au mieux ; mesuré 12 à 28 : la liaison pivote)
DEEP = 35.0             # px : dépose au centre, on vise au-delà de la surface vue
STAND = 50.0            # px : point d'attente devant le blessé avant la saisie
GRASP_AT = 42.0         # px : pince fermée à cette distance du centre du blessé
GRASP_ALIGN = float(__import__("os").environ.get("SLAM_GRASP_ALIGN", "0.2"))   # rad : pince fermée seulement nez face au blessé (la liaison se fige dans le repère du drone à
                        # la saisie : prise de biais = blessé sur un coin, chaîne de travers tout le portage ; Alexandre,
                        # 19/12 : « le prendre sur un bord plat du drone »)
HOLD_OFF = 40.0         # px : pas aligné, on reste à ça du centre du blessé (contact ~30 px + portée de la pince 5)
SLIDE = 1.6             # px/pas : vitesse finale de la saisie (ne pas le pousser)
TAKE_MAX = 160          # pas de saisie au plus (dès qu'on est à STAND)
APPROACH_MAX = 200      # pas d'approche au plus (900 avant : trop pour un blessé à 150 px de route)
DELIVER_NEAR = 80.0     # px : blessé à moins de ça du centre : on le pousse dedans à vue
DEPOSE_STALL = 60       # pas : dépose sans 3 px de progrès vers le point de poussée -> face bloquée : recul, autre face
BACK_N = 18             # pas de recul après une face de dépose bloquée (le blessé décroché du coin de mur)
TURN_ARRIVE = 110.0     # px de route restante : demi-tour « arrivee »
STRAIGHT = 0.35         # rad : virage cumulé sous lequel la fin de route est une ligne droite
SIDE_AT = 170.0         # px : à cette distance du blessé, on choisit le côté de saisie
SIDE_OK = 0.8           # cos : on saisit dès qu'on est à ~37° du côté choisi
DETOUR = 90.0           # px de route en plus au plus pour saisir du bon côté
SIDE_MAX = 120          # pas : au-delà, le côté choisi est abandonné
# surveillance de l'approche (venue de body.py)
CUT_N = 5               # pas de suite voie fermée avant d'abandonner l'approche tout droit
PROG_T, PROG_D = 15, 8.0    # approche / saisie abandonnée si je ne me suis pas rapproché de PROG_D px en PROG_T pas
GRASP_NEAR = 55.0       # px : en saisie, déjà au contact (GRASP_AT + 10) : pas d'abandon sans progrès
TAKEN_R = 40.0          # px : un blessé vu porté par un autre à moins de ça du mien : il est pris, j'abandonne
NO_TAKE = 30            # pas sans nouvelle approche tout droit après un abandon (pas de va-et-vient)
LINE_DRONE = 26.0       # px : un drone à moins de ça du segment moi -> blessé le coupe (deux demi-largeurs)
# dépose au centre de secours (venue de body.py)
STAND_R = 45.0          # px : place d'arrivée d'une dépose à moins de ça du point de face visé, et le voyant
DROP_NEAR = 120.0       # px : points de surface du centre gardés autour de son centre (_drop_point)
DROP_STALL = 80         # pas à portée de la place de dépose sans voir le centre -> place mise de côté
DROP_BAN = 400          # pas : une face (ou une place) de dépose bloquée est mise de côté autant
DROP_PURGE = 18.0       # px : points de surface effacés autour d'une face bloquée contre laquelle on a poussé
                        # (faux points : un drone, un blessé devant le centre, vus au lidar dans sa direction)
DROP_RETRY = 3          # faces bloquées de suite sans autre face : tout est réautorisé
SAVE_PT_R = 50.0        # px : lâché à moins de ça d'un point de surface du centre : livré...
SAVE_SEEN_R = 45.0      # ... sauf si un blessé libre nouveau est vu à moins de ça de la charge (tombé devant)
# Décoincement du porteur (repris de solutions/swarm, brain_motion._start_recovery) : en portant sur la route (pas à
# la dépose, qui a sa propre règle), si ma route restante n'a pas raccourci de UNSTICK_D px depuis UNSTICK_T pas
# (UNSTICK_JAM pas avec un drone à moins de UNSTICK_FREE px : les forces d'abord ; retenu par un drone, un pas sur deux compte ;
# _progress, lu aussi par le binôme : pair.STALL_T), le pilote est coupé UNSTICK_N pas : je m'éloigne de l'obstacle le plus proche (lidar), dévié de ±40°, en tournant
# d'au plus ±UNSTICK_TURN (sens alterné à chaque essai : un blessé calé contre un mur se décroche d'un côté ou de
# l'autre), puis route refaite depuis la nouvelle position.
UNSTICK_T = 60          # pas sans progrès
UNSTICK_JAM = 150       # pas sans progrès, un autre drone tout près (l'aide, elle, est partie à pair.STALL_T). Avant, un
                        # voisin annulait toute manœuvre : F03 g7, porteur contre un mur 4 300 pas, son aide à 45 px
UNSTICK_D = 10.0        # px de route
NEW_ROUTE = 60.0        # px : route restante plus longue que la meilleure de plus que ça : autre route, compte refait
UNSTICK_N = 30          # pas de manœuvre
UNSTICK_V = 1.5         # px/pas
UNSTICK_TURN = 60.0     # deg
UNSTICK_FREE = 70.0     # px : un autre drone plus près que ça : bouchon (UNSTICK_JAM)
# côté « auto » (carry_side.py)
FLIP_LATE = 150.0       # px de route restante : bascule forcée (même étroit ou avec du monde)
FLIP_EVERY = 5          # pas entre deux examens du tronçon de bascule
FLIP_MAX = 70           # pas : bascule pas finie -> le pilote porteur finit (tourner d'abord, comme avant)
DROP_HYST = (1.15, 50.0)  # « auto » : changer de place de dépose seulement si l'ancienne coûte plus que 1,15 x la
                          # nouvelle + 50 px de route (_keep_drop)
DROP_HYST_T = 80          # pas après le début du portage où cette retenue joue (après : la carte vue en route décide ;
                          # retenue sur tout le portage mesurée plus lente, MapCouloir01 graine 4 : 914 pas contre 542)
# Deux drones sur le même blessé : saisi au même pas, chacun le tire vers son but (F01 g2, sans radio, 6 955 pas). Le blessé
# tenu m'est invisible, mais l'autre drone est de l'autre côté de ma charge, et il y reste depuis ma saisie. Règle sans
# radio, la même pour les deux : celui qui voit l'autre du côté TWIN_KEEP garde, l'autre ouvre et recule (« cede »).
TWIN_R = (36.0, 62.0)   # px entre les deux drones (mesuré 45 à 54)
TWIN_A = 0.6            # rad : l'autre vu dans la direction de ma charge, à ça près
TWIN_T = 10             # pas depuis la saisie, sans un seul pas où l'autre n'y est pas (TWIN_GAP pas manqués permis). Dans 9
                        # parties, personne d'autre n'y reste 6 pas, sauf après un relais (l'ancien porteur) : pas jugé
TWIN_GAP = 3
TWIN_KEEP = math.pi / 4   # rad (monde) : loin des axes, où sont les couloirs : les deux caps estimés donnent le même choix
CEDE_N = 25             # pas de recul après avoir ouvert

CARRIED = ("tenu", "porte", "depose", "recul", "pose", "aligne", "pousse", "ecart", "cede")   # états où le blessé est en main
BUSY = ("approche", "saisie", "tenu", "porte", "depose", "recul", "pose", "aligne", "pousse", "ecart", "cede")
DROP_AT = 20.0           # px : arrivé à la place de dépose (nav.set_goal y va à 15 px près) : on pose, même si la carte dit
                         # le passage étroit
ASIDE_N = 35            # pas : porteur qui a lâché pour son aide (binôme, pair.py) : il s'écarte de la route


def sem_bearing(sem, rel0, n, carried: bool = False):
    """Relèvement (rad, repère du drone) du blessé visé, lu sur les rayons sémantiques du pas : ceux du blessé
    (porté ou pas selon `carried`) à moins d'un radian de `rel0` (relèvement attendu) et pas plus loin que n + 20 px ;
    moyenne des rayons de sa face la plus proche (distance minimale + 6 px). La piste (tracks.py) lisse et traîne de
    10 à 20° au contact (banc pair_bench, 19/12) : pour fermer la pince nez face à lui, le rayon du pas. None sinon."""
    if sem is None or len(sem) == 0:
        return None
    S = np.asarray(sem, float)
    k = (S[:, 0] == WOUNDED) & ((S[:, 3] > 0.5) == carried) & (S[:, 1] < n + 20.0)
    k &= np.abs((S[:, 2] - rel0 + math.pi) % (2 * math.pi) - math.pi) < 1.0
    if not k.any():
        return None
    S = S[k]
    near = S[S[:, 1] <= S[:, 1].min() + 6.0, 2]
    return float(math.atan2(np.sin(near).mean(), np.cos(near).mean()))


def sem_drone(sem, rel0, max_d=90.0, cone=0.6):
    """Drone vu aux rayons sémantiques du pas près du relèvement `rel0` (rad, repère du drone), à moins de `max_d` px :
    (distance de sa face la plus proche, relèvement moyen de ces rayons) ; None sinon. En portage à deux, le blessé
    tenu est invisible à mes capteurs : les rayons passent et touchent le porteur. Mesure directe de la chaîne (les
    positions des deux drones viennent de deux SLAM différents : 5 à 12 px d'écart, banc coude 20/12)."""
    if sem is None or len(sem) == 0:
        return None
    S = np.asarray(sem, float)
    k = (S[:, 0] == DRONE) & (S[:, 1] < max_d)
    k &= np.abs((S[:, 2] - rel0 + math.pi) % (2 * math.pi) - math.pi) < cone
    if not k.any():
        return None
    S = S[k]
    near = S[S[:, 1] <= S[:, 1].min() + 6.0]
    return float(np.median(near[:, 1])), float(math.atan2(np.sin(near[:, 2]).mean(), np.cos(near[:, 2]).mean()))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Hand(WallDrop):
    def __init__(self, nav, side: str | None = None, turn: str = "arrivee"):
        self.nav = nav
        side = side or CARRY_SIDE
        self.mur = False                # pose collée à un mur (handling_wall.py)
        self.no_post = False            # pose au mur demandée, aucun poste trouvé : le cerveau reprend la main
        self._wall_reset()
        self.side, self.turn = side, turn
        self.state = "idle"
        self.track = None
        self.target = None              # centre (surface vue) ou point de pose
        self.mode = None                # "secours" | "pose"
        self.t0 = 0
        self.flipped = False            # derrière : demi-tour fait
        self.carry = None               # « auto » : côté du moment (devant, derriere, bascule) ; None : à choisir
        self._flip = (0, 0)             # « auto » : (pas du début de la bascule, sens de rotation)
        self.n_flip = 0                 # bascules (mesure)
        self._side_t = 0                # pas depuis lequel la route doit être refaite avant de choisir le côté
        self._flip_seen = 0             # dernier examen du tronçon de bascule
        self.pair_hold = False          # binôme (pair.py) : une aide vient ou tient par l'arrière -> rester en remorque
        self.handoff = None             # binôme : pas où j'ai lâché pour l'aide (état « ecart »)
        self._aside = np.zeros(2)
        self._handed = False
        self.log: list = []             # (pas, état) : journal des changements
        self._t = 0
        self.pick = False               # choisir le côté de saisie d'après la route qui suit (mesuré plus lent :
                                        # +20 à 45 pas d'approche, rien de gagné au portage ; MapBlesse01 1942 -> 2119)
        self.toward = None              # où le blessé sera porté (choix du côté de saisie)
        self._side_u = None
        self._ray = None                # (pas, relèvement dans le monde) du blessé, lu aux rayons pendant la saisie
        self.off = 0.0                  # rad : angle du blessé tenu par rapport au cap, mesuré à la saisie
        self.stand = None               # place d'arrivée d'une dépose (body._drop_point), None : la cible
        self._has_rescue = False        # True si target est bien le centre de secours (pas la maison)
        self.center = None              # centre de secours vu (Body.rescue) : direction de poussée de la dépose
        self._deep = None
        self._dprog = None              # (distance au point de poussée, pas) : progrès de la dépose
        self.events: list = []          # (sorte, donnée) de ce pas, rendus par step()
        self._back_u = None             # direction du recul (« recul »)
        self.rescue = None              # centre de secours vu (Body.rescue), donné à chaque step
        self._neigh: dict = {}          # balises des voisins (zones.neigh) : places de dépose déjà prises
        # surveillance de l'approche
        self._cut = 0                   # pas de suite où la voie vers mon blessé est fermée
        self._prog = None               # (meilleure distance au blessé, pas, heure de l'approche) : progrès
        self._gone = False              # ma piste annulée par un Absent (forget) : pris par un autre, ou plus là
        self._pre_take = None           # où était le blessé visé au dernier pas d'approche (Absent « taken »)
        self._no_take = -1              # pas avant lequel aucune approche tout droit ne repart (take_ok)
        # dépose
        self._bad_drops: list = []      # (face ou place, jusqu'au pas) : mises de côté
        self._drop_wait = None          # (pas, place) : attente devant la face de dépose sans la voir
        self._drop_fails = 0            # faces bloquées pour ce blessé
        # décoincement en portant (UNSTICK_*)
        self._uprog = None              # (route restante la plus courte, pas) : dernier progrès de UNSTICK_D px
        self.stall = 0                  # pas sans progrès sur la route du portage (_progress ; 0 hors route)
        self._twin = None               # (pas de la saisie, dernier pas où un autre drone est de l'autre côté du blessé)
        self._unstick = None            # manœuvre en cours : dict(end, dir, theta)
        self.n_unstick = 0              # essais (sens alterné ; mesure)

    # ------------------------------------------------------------------ ordres du cerveau
    def take(self, track, t=None, toward=None) -> None:
        """`toward` : où on le portera ensuite. La saisie se fait du côté qui le met dans l'axe de cette route."""
        if t is not None:
            self._t = t
        self.track, self.state, self.t0 = track, "approche", self._t
        self._cut, self._prog, self._gone = 0, None, False
        self.toward = None if toward is None or not self.pick else np.asarray(toward, float)
        self._side_u = None             # direction (blessé -> drone) de la saisie choisie
        self.off = 0.0
        self.no_post = False
        self._set("approche")

    def deliver(self, point, is_rescue: bool = True) -> None:
        """Le porter au centre de secours (`point` : le centre vu ; la face et la place sont choisies ici,
        _drop_point), ou à `point` seulement (is_rescue=False : la maison, tant que le centre n'est pas vu)."""
        self.target, self.mode, self.flipped = np.asarray(point, float), "secours", False
        self.carry, self._side_t, self.nav.carry_side = None, self._t, "devant"
        self.pair_hold, self.handoff = False, None
        self._uprog = self._unstick = None
        self.stand = None
        self._has_rescue = bool(is_rescue)
        self._drop_wait = None
        if self._has_rescue and self.rescue is not None:
            self.target, self.stand = self._drop_point()
            self.center = self.rescue
        self._set("porte")

    def forget(self, gone) -> None:
        """Pistes retirées du suivi par un Absent (Body._on_absent) : si c'est le blessé que j'approche, l'approche
        sera coupée au prochain pas (pris par un autre, ou plus là)."""
        if self.state in ("approche", "saisie") and self.track is not None and any(q is self.track for q in gone):
            self._gone = True

    def take_ok(self, target, t) -> bool:
        """Approche tout droit permise : pas juste après un abandon, et voie libre."""
        return t >= self._no_take and self.line_clear(target, t)

    def line_clear(self, target, t) -> bool:
        """Rien entre moi et `target` : ni mur connu (grille de route) ni drone suivi (lidar + sémantique) sur le
        segment. L'approche finale d'un blessé (tout droit) ne part que la voie libre."""
        pos, q = self.nav.pos, np.asarray(target, float)
        d = q - pos
        L = float(np.linalg.norm(d))
        if L < 1e-6:
            return True
        u = d / L
        pl = self.nav.planner
        for s_ in np.arange(0.0, max(L - 15.0, 0.0), 3.0):              # le blessé lui-même n'est pas un mur
            ix, iy = pl.cell(pos + u * s_)
            if 0 <= ix < pl.occ.shape[0] and 0 <= iy < pl.occ.shape[1] and pl._mocc[ix, iy]:
                return False
        for tr in self.nav.slam.tracker.tracks:
            if tr.kind != DRONE or tr.lost or t - tr.t > 3:
                continue
            e = np.asarray(tr.at(t), float) - pos
            a = float(e @ u)
            if 0.0 < a < L and abs(float(e[0] * u[1] - e[1] * u[0])) < LINE_DRONE:
                return False
        return True

    def drop_at(self, point, mur: bool = False) -> None:
        """Poser en `point` ; mur=True : collé au poste de mur le plus proche du point (message, handling_wall.py)."""
        self.target, self.mode, self.flipped = np.asarray(point, float), "pose", False
        self.carry, self._side_t, self.nav.carry_side = None, self._t, "devant"
        self._uprog = self._unstick = None
        self.mur = mur
        self.no_post = False
        self._wall_reset()
        self._set("porte")

    def _set(self, s) -> None:
        if s != self.state or not self.log:
            self.log.append((self._t, s))
        self.state = s
        self.t0 = self._t

    # ------------------------------------------------------------------ où est le blessé
    def load(self):
        """Position du blessé tenu (levier dans l'axe du cap)."""
        th = self.nav.pose.theta + self.off
        return self.nav.pos + LEVER * np.array((math.cos(th), math.sin(th)))

    def _follow(self, f) -> None:
        """Piste du blessé tenu : à la place de la charge (le sémantique ne le voit plus). Elle n'est plus dans le
        suivi (tracker.tracks) : porté, un blessé n'est nulle part au sol (world.py, Present / Absent) ; je la garde
        ici et la remets au sol à la pose (_let_go). Sans piste (prise hors de la main), celle qui est sous la
        charge, retirée du suivi."""
        tr = self.nav.slam.tracker
        ld = self.load()
        q = self.track
        if q is None:
            near = [(float(np.linalg.norm(o.at(f.t) - ld)), i) for i, o in enumerate(tr.tracks) if o.kind == 1]
            d, i = min(near, default=(1e9, -1))
            if d <= 45.0:
                q = tr.tracks.pop(i)
            self.track = q
        elif q in tr.tracks:
            tr.tracks.remove(q)
        if q is None:
            return
        q.pos, q.vel, q.t, q.empty, q.lost = ld.copy(), np.zeros(2), f.t, 0, False
        if len(q.path) and np.linalg.norm(q.path[-1] - ld) > 12.0:
            q.path.append(ld.copy())

    def _let_go(self, saved: bool) -> None:
        """Lâché : sauvé -> la piste n'existe plus (déjà hors du suivi depuis la saisie) ; sinon elle est remise au
        sol là où on l'a laissé, vue maintenant (Present plus récent que l'Absent de la saisie) : posée exprès
        (« pose ») -> tag "relais" (ou "mur") ; tombée en route -> sans tag. Sans piste : une neuve, confirmée."""
        tr = self.nav.slam.tracker
        self.nav.load = None
        q = self.track
        if q is not None and q in tr.tracks:
            tr.tracks.remove(q)
        if saved:
            return
        ld = self.load().copy()
        if q is None:
            q = tr._new(1, ld, self._t)
            tr.tracks.remove(q)
            q.n = 5                                        # tracks.KEEP_N : confirmée (je la portais)
            self.track = q
        q.pos, q.vel = ld, np.zeros(2)                     # immobile à nouveau, classe à refaire là
        q.home, q.cat, q.since = q.pos.copy(), "?", self._t     # (q.n gardé : piste confirmée, pas effacée)
        q.t, q.t_sem, q.empty, q.lost = self._t, self._t, 0, False
        q.tag = ("mur" if self.mur else "relais") if self.state == "pose" else None
        q.__dict__.pop("votes", None)
        q.__dict__.pop("msg", None)
        q.__dict__.pop("read_fail", None)
        tr.tracks.append(q)

    def _wounded_at(self, t):
        q = self.track
        if q is None:
            return None
        return q.at(t)

    # ------------------------------------------------------------------ un pas
    def step(self, f, rescue=None, neigh=None):
        """-> ((avant, latéral, rotation, pince), événements de ce pas). Appelé après nav.update ; replanifie la route
        si besoin. `rescue` : centre de secours vu (ou None) ; `neigh` : balises des voisins (zones.neigh)."""
        self._t = f.t
        self.rescue = rescue
        if neigh is not None:
            self._neigh = neigh
        self.events = []
        before = self.state
        cmd = self._step(f)
        if self.state in ("fini", "echec") and before not in ("fini", "echec"):
            self._ended(before)
        ev, self.events = self.events, []
        return cmd, ev

    def _ended(self, before=None) -> None:
        """Main libre : le cerveau le sait au même pas (il rend sa tâche). Échec en portant (chute) : position None,
        le blessé est remis au sol à côté de moi et reste à prendre, pour moi aussi (pas de mise de côté)."""
        if self._handed:                                   # binôme : l'aide a fini le portage
            self._handed = False
            self.events.append(("handed", self.nav.pos.copy()))
            return
        if self.state == "echec":
            dropped = before in CARRIED
            pos = None if (self.track is None or dropped) else self.track.pos.copy()
            self.events.append(("failed", (pos, self.log[-2:])))
        elif self.mode == "secours":
            self.events.append(("saved", self.nav.pos.copy()))
        else:
            self.events.append(("posed", None if self.track is None else self.track.pos.copy()))

    def _grasped(self, f) -> None:
        """Saisi : piste hors du suivi (porté, il n'est nulle part au sol), côté de la charge mesuré, et le cerveau
        prévenu (« grasped » : il choisit livrer ou poser)."""
        self._set("tenu")
        self.off = 0.0
        self.nav.load = None
        w = self._wounded_at(f.t)                          # où il est vraiment par rapport au cap (le sémantique
        if w is not None:                                  # ne le verra plus)
            d = w - self.nav.pos
            a = math.atan2(d[1], d[0])
            if self._ray is not None and f.t - self._ray[0] <= 2:      # la mesure qui a fermé la pince : la piste traîne au
                a = self._ray[1]                                       # contact (0,8 rad d'erreur, F03 graine 2 : le blessé
            self.off = float(np.clip(_wrap(a - self.nav.pose.theta), -0.8, 0.8))   # arrivait de travers contre le centre)
            self.nav.load = Load(float(np.linalg.norm(d)), self.off, self.nav.pose.theta)
        at = self._pre_take if self._pre_take is not None else self.load()
        self._pre_take = None
        self._drop_fails = 0
        self._drop_wait = None
        self._twin = (f.t, f.t)
        self.events.append(("grasped", np.array(at, float)))

    def _twin_step(self, f) -> bool:
        """Un autre drone tient-il aussi mon blessé (TWIN_*) ? -> True : c'est à moi de céder, j'ouvre ce pas."""
        if self._twin is None or self.pair_hold:           # déjà jugé, ou l'autre est mon aide
            return False
        t, pos = f.t, self.nav.pos
        t0, seen = self._twin
        a0 = self.nav.pose.theta + self.off
        for q in self.nav.slam.tracker.tracks:
            if q.kind != DRONE or q.lost or t - q.t > 3:
                continue
            d = np.asarray(q.at(t), float) - pos
            a = math.atan2(d[1], d[0])
            if TWIN_R[0] < float(np.linalg.norm(d)) < TWIN_R[1] and abs(_wrap(a - a0)) < TWIN_A:
                break
        else:
            if t - seen > TWIN_GAP:
                self._twin = None                          # personne de l'autre côté : je le tiens seul
            return False
        self._twin = (t0, t)
        if t - t0 < TWIN_T or math.cos(a - TWIN_KEEP) > 0.0:
            return False
        self._twin = None
        self._aside = -d / max(float(np.linalg.norm(d)), 1e-6) * 2.0
        self.log.append((t, "deux sur le même blessé"))
        self._set("cede")
        return True

    def hand_off(self, t) -> None:
        """Binôme (pair.py) : je porte devant en remorque, mon aide tient par l'arrière ; près de la fin je lâche et je
        m'écarte de la route (côté le plus libre), l'aide finit la dépose. Le blessé n'est ni « sauvé » ni remis au
        sol par moi : événement « handed » à la fin de l'écart."""
        nav = self.nav
        self.handoff = t
        self._set("ecart")
        m = carry_side.route_dir(nav.path, nav.pos)
        if m is None:
            self._aside = np.zeros(2)
            return
        n = np.array((-m[1], m[0]))
        pl = nav.planner
        if carry_side.lateral_free(nav.pos, -n, pl.clear, pl.origin, CELL) > carry_side.lateral_free(
                nav.pos, n, pl.clear, pl.origin, CELL):
            n = -n
        self._aside = n * 2.5 + m * 1.0

    def _step(self, f):
        nav = self.nav
        s = self.state
        if s == "ecart":                                   # binôme : lâché pour l'aide, je m'écarte
            if self._t - self.handoff >= ASIDE_N:
                self._handed = True
                self._let_go(saved=True)                   # l'aide le porte : rien à remettre au sol
                self._set("fini")
                return 0.0, 0.0, 0.0, 0
            fwd, lat = nav.command(f, want=self._aside)
            return fwd, lat, 0.0, 0
        if s == "cede":                                    # un autre le tient aussi : je le lui laisse
            if self._t - self.t0 >= CEDE_N:
                self._handed = True
                self._let_go(saved=True)
                self._no_take = self._t + NO_TAKE
                self._set("fini")
                return 0.0, 0.0, 0.0, 0
            fwd, lat = nav.command(f, want=self._aside)
            return fwd, lat, 0.0, 0
        if f.carrying and s not in BUSY:                   # blessé en main sans saisie de ma part (départ, reprise)
            self.track, self._pre_take = None, None
            self._grasped(f)
            self._twin = None                              # relais : celui d'en face vient de me le laisser
            fwd, lat = nav.command(f, want=np.zeros(2))
            return fwd, lat, 0.0, 1
        if s in ("idle", "fini", "echec"):
            fwd, lat = nav.command(f, want=np.zeros(2))
            return fwd, lat, 0.0, int(f.carrying)
        if f.carrying and s in ("approche", "saisie"):
            self._grasped(f)
            s = self.state
        if s in ("approche", "saisie") and self._supervise(f):     # approche abandonnée : la route reprend
            return 0.0, 0.0, 0.0, 0
        if s == "porte" and self.mode == "secours" and self.rescue is not None:
            self._watch_drop(f)
        else:
            self._drop_wait = None
        if s in ("tenu", "porte", "depose", "recul", "aligne", "pousse") and f.carrying:
            self._follow(f)
            if self._twin_step(f):
                return 0.0, 0.0, 0.0, 0
        if s == "recul":
            if not f.carrying:
                self._set("porte")
                s = "porte"
            elif self._t - self.t0 >= BACK_N:
                self._set("porte")
                return self._carry(f)
            else:
                fwd, lat = nav.command(f, want=self._back_u * 1.5)
                return fwd, lat, 0.0, 1
        if s in ("aligne", "pousse"):
            return self._wall_step(f)
        if s == "tenu":
            fwd, lat = nav.command(f, want=np.zeros(2))
            return fwd, lat, 0.0, 1
        if s == "approche":
            return self._approach(f)
        if s == "saisie":
            return self._grasp(f)
        if s in ("porte", "depose"):
            if not f.carrying:                             # lâché : sauvé (au centre) ou tombé en route
                at_end = self._saved_at_release(f)
                self._set("fini" if at_end else "echec")
                self._let_go(saved=at_end)
                fwd, lat = nav.command(f, want=np.zeros(2))
                return fwd, lat, 0.0, 0
            return self._carry(f)
        if s == "pose":
            return self._leave(f)
        return 0.0, 0.0, 0.0, 0

    def _saved_at_release(self, f) -> bool:
        """Lâché en portant vers le centre de secours : livré ? À portée du centre (de la cible comme avant, ou d'un
        point de sa surface vu) ET aucun blessé libre nouveau vu tout près de la charge (il serait tombé devant).
        « Nouveau » : un blessé déjà suivi là avant (un blessé muré dans le centre, MapFinal_2025_26_02) ne compte
        pas. Un faux « livré » ne coûte qu'un blessé revu plus tard ; un faux « raté » remettrait au sol une piste
        fantôme : dans le doute, livré."""
        if self.mode != "secours" or not self._has_rescue:
            return False
        ld = self.load()
        save_r = 65.0 if self.stand is not None else 90.0
        near = float(np.linalg.norm(ld - self.target)) < save_r
        pts = self.nav.slam.rescue_pts
        if not near and pts:
            P = np.asarray(list(pts), float)
            near = float(np.min(np.linalg.norm(P - ld, axis=1))) < SAVE_PT_R
        return near and not self._fell_near(f, ld)

    def _fell_near(self, f, ld) -> bool:
        if f.sem is None:
            return False
        th = self.nav.pose.theta
        old = [q.at(f.t) for q in self.nav.slam.tracker.tracks
               if q.kind == WOUNDED and q is not self.track and q.born < f.t - 2]
        for k, d, a, g in f.sem:
            if k != 1.0 or g or d <= 0:
                continue
            p = self.nav.pos + d * np.array((math.cos(th + a), math.sin(th + a)))
            if float(np.linalg.norm(p - ld)) < SAVE_SEEN_R and not any(float(np.linalg.norm(o - p)) < 20.0 for o in old):
                self.log.append((f.t, "lâché devant le centre"))
                return True
        return False

    def _supervise(self, f) -> bool:
        """Approche tout droit / saisie : abandonnée si la voie se ferme (CUT_N pas), si je n'avance plus (PROG_T),
        s'il est pris (Absent reçu, vu porté par un autre, perdu de vue). -> True : abandonnée ce pas."""
        q = self.track
        w = q.at(f.t)
        self._pre_take = np.array(w, float)
        tr = self.nav.slam.tracker
        lost_tr = q.lost and f.t - q.t > 15
        taken = (q not in tr.tracks or self._gone or lost_tr
                 or any(np.linalg.norm(c - w) < TAKEN_R for c in tr.carried_now))
        self._gone = False
        self._cut = self._cut + 1 if self.state == "approche" and not self.line_clear(w, f.t) else 0
        d = float(np.linalg.norm(w - self.nav.pos))
        if self._prog is None or self._prog[2] != self.t0 or d < self._prog[0] - PROG_D:
            self._prog = (d, f.t, self.t0)                 # nouvelle approche, ou progrès
        stalled = f.t - self._prog[1] > PROG_T and not (self.state == "saisie" and d < GRASP_NEAR)   # au contact :
                                                                                               # la pince se ferme
        if not (taken or self._cut >= CUT_N or stalled):
            return False
        why = "perdu de vue" if lost_tr else "pris par un autre" if taken else "sans progrès" if stalled else "voie fermée"
        self.events.append(("cut", why))
        self.track, self._cut, self._prog = None, 0, None
        self._set("idle")
        self._no_take = f.t + NO_TAKE                      # on revient à la route, pas de reprise tout de suite
        return True

    # ------------------------------------------------------------------ saisir
    def _approach(self, f):
        nav = self.nav
        w = self._wounded_at(f.t)
        if w is None or self._t - self.t0 > APPROACH_MAX:
            self._set("echec")
            return 0.0, 0.0, 0.0, 0
        d = w - nav.pos
        n = float(np.linalg.norm(d))
        if self._side_u is None and self.toward is not None and n < SIDE_AT:
            self._choose_side(f, w, -d / max(n, 1e-6))
        here = -d / max(n, 1e-6)
        if self._side_u is not None and self._t - self._side_t > SIDE_MAX:     # le tour ne se fait pas : tant pis
            self._side_u = None
            self.toward = None
            self.log.append((self._t, "cote abandonne"))
        if n < STAND + 12.0 and (self._side_u is None or float(here @ self._side_u) > SIDE_OK):
            self._set("saisie")
            return self._grasp(f)
        if n < STAND + 30.0 and self._side_u is not None:   # tout près : on tourne autour de lui à vue
            a0 = math.atan2(here[1], here[0])
            da = _wrap(math.atan2(self._side_u[1], self._side_u[0]) - a0)
            a = a0 + float(np.clip(da, -0.6, 0.6))
            nxt = w + STAND * np.array((math.cos(a), math.sin(a)))
            v = nxt - nav.pos
            want = v / max(float(np.linalg.norm(v)), 1e-6) * min(2.5, 0.15 * float(np.linalg.norm(v)) + 1.0)
            fwd, lat = nav.command(f, want=want, ignore=self._on_target(f))
            return fwd, lat, self._face(w), 0
        if nav.due(f.t):
            nav.replan(f.t, False)
            u = self._side_u if self._side_u is not None else here
            if not nav.set_goal(w + u * STAND, 25.0):
                self._side_u = None
                if not nav.set_goal(w + here * STAND, 40.0):
                    nav.set_goal(w, 60.0)
        fwd, lat = nav.command(f, ignore=self._on_target(f))
        return fwd, lat, self._face(w), 0

    def _choose_side(self, f, w, here) -> None:
        """Côté de saisie : à l'opposé du départ de la route qui le portera, pour qu'il soit devant dès la saisie.
        Au plus 90° de détour autour de lui (de biais sinon) ; côté d'arrivée si rien n'est libre."""
        nav = self.nav
        nav.replan(f.t, True)
        found = nav.planner.nearest_reachable(self.toward, 90.0)
        self._side_u, self._side_t = here, self._t
        if found is None:
            return
        P = nav.planner.path(found[1])
        if P is None or len(P) < 2:
            return
        i = int(np.argmin(np.linalg.norm(P - w, axis=1)))
        far = np.flatnonzero(np.linalg.norm(P[i:] - w, axis=1) > 70.0)
        q = P[i + far[0]] if len(far) else P[-1]
        v = q - w
        if np.linalg.norm(v) < 1e-6:
            return
        want = -v / np.linalg.norm(v)                       # drone derrière lui, la route devant
        if self.side == "derriere":                         # remorque : le drone devant lui sur la route
            want = -want
        a0, a1 = math.atan2(here[1], here[0]), math.atan2(want[1], want[0])
        da = _wrap(a1 - a0)
        da = float(np.clip(da, -math.pi / 2, math.pi / 2))
        nav.replan(f.t, False)                              # coûts d'approche (sans charge)
        base = nav.planner.nearest_reachable(w + here * STAND, 25.0)
        if base is None:
            return
        for k in (1.0, 0.5):                                # de moins en moins de détour
            a = a0 + k * da
            u = np.array((math.cos(a), math.sin(a)))
            hit = nav.planner.nearest_reachable(w + u * STAND, 12.0)
            if hit is not None and (hit[0] - base[0]) * 6.0 < DETOUR:
                self._side_u, self._side_t = u, self._t
                self.log.append((self._t, f"cote {math.degrees(a - a0):+.0f}"))
                return

    def _grasp(self, f):
        nav = self.nav
        w = self._wounded_at(f.t)
        if w is None or self._t - self.t0 > TAKE_MAX:
            self._set("echec")
            return 0.0, 0.0, 0.0, 0
        q = self.track
        d = w - nav.pos
        n = float(np.linalg.norm(d))
        if n > STAND + 40.0:                               # il s'est éloigné : nouvelle approche
            self._set("approche")
            return self._approach(f)
        rel = _wrap(math.atan2(d[1], d[0]) - nav.pose.theta)
        sb = sem_bearing(f.sem, rel, n) if n < STAND + 20.0 else None
        if sb is not None:                                 # tout près : le relèvement vu ce pas, pas la piste
            rel = sb
            a = nav.pose.theta + rel
            self._ray = (f.t, a)
            d = n * np.array((math.cos(a), math.sin(a)))
        err = abs(rel)
        aligned = err < GRASP_ALIGN
        aim = n - (GRASP_AT - 12.0)                        # on vise le contact, pas le centre
        if aligned:
            sp = min(SLIDE + 0.08 * max(aim, 0.0), 3.0)
        else:                                              # nez pas encore face au blessé : on tourne à distance
            sp = float(np.clip(0.1 * (n - HOLD_OFF), -0.6, 3.0))
        v_body = getattr(q, "vel", np.zeros(2))
        want = d / max(n, 1e-6) * sp + v_body             # un blessé mobile : on suit sa vitesse
        fwd, lat = nav.command(f, want=want, ignore=self._on_target(f))
        return fwd, lat, self._turn_to(nav.pose.theta + rel), int(n < GRASP_AT + 10.0 and aligned)

    def _on_target(self, f):
        """Rayons sur le blessé visé : le filtre de sécurité ne doit pas le fuir (mais garde les murs derrière)."""
        tr = self.nav.slam.tracker
        if self.track is None or f.lidar is None:
            return None
        w = self.track.at(f.t)
        th = self.nav.pose.theta
        a = f.angles + th
        r = np.asarray(f.lidar, float)
        P = self.nav.pos + np.where(np.isfinite(r), r, 1e4)[:, None] * np.stack((np.cos(a), np.sin(a)), 1)
        near = np.linalg.norm(P - w, axis=1)
        m = (near < 18.0) & ~self.nav.slam._is_wall(P)
        if tr.on_wounded is not None:                      # rayons posés sur un blessé suivi : le mien seulement
            m |= tr.on_wounded & (near < 30.0)             # (les autres blessés restent des obstacles)
        for c in tr.carried_now:                           # un blessé porté par un autre reste un obstacle
            m &= np.linalg.norm(P - c, axis=1) >= 25.0     # (le filtre glisse dessus, à droite)
        return m

    def _face(self, w) -> float:
        d = w - self.nav.pos
        return self._turn_to(math.atan2(d[1], d[0]))

    def _turn_to(self, heading, gain=2.0) -> float:
        err = _wrap(heading - self.nav.pose.theta)
        return float(np.clip(gain * err, -1.0, 1.0)) if abs(err) > 0.04 else 0.0

    # ------------------------------------------------------------------ porter
    def _route_left(self):
        p = self.nav.path
        if p is None or len(p) < 2:
            return 0.0, 0.0
        seg = np.diff(np.vstack((self.nav.pos, p[1:])), axis=0)
        L = np.linalg.norm(seg, axis=1)
        h = np.arctan2(seg[:, 1], seg[:, 0])
        turn = float(np.abs(_wrap(np.diff(h))).sum()) if len(h) > 1 else 0.0
        return float(L.sum()), turn

    def _ahead(self, dist):
        """Point de la route à `dist` px devant (ou la cible)."""
        p = self.nav.path
        if p is None or len(p) < 2:
            return self.target
        P = np.vstack((self.nav.pos, p[1:]))
        seg = np.diff(P, axis=0)
        L = np.linalg.norm(seg, axis=1)
        s = np.concatenate(([0.0], np.cumsum(L)))
        if dist >= s[-1]:
            return P[-1]
        return np.array((np.interp(dist, s, P[:, 0]), np.interp(dist, s, P[:, 1])))

    def _progress(self, t) -> int:
        """Pas depuis que la route restante a raccourci de UNSTICK_D px. La distance de route, pas la position : un porteur
        qui avance et recule sur place ne progresse pas. Retenu par un autre drone (forces.py), un pas sur deux compte."""
        nav = self.nav
        left = self._route_left()[0]
        if self._uprog is None or nav.path is None or not self._uprog[0] - UNSTICK_D < left < self._uprog[0] + NEW_ROUTE:
            self._uprog = (left, t)
        elif getattr(nav, "held", False) and t % 2:        # même règle que Body._stuck
            self._uprog = (self._uprog[0], self._uprog[1] + 1)
        return t - self._uprog[1]

    def _unstick_step(self, f):
        """Décoincement du porteur sur la route (UNSTICK_*). -> commande (avant, latéral, rotation, pince) pendant la
        manœuvre, sinon None (le pilote garde la main)."""
        nav = self.nav
        t, pos = f.t, nav.pos
        U = self._unstick
        if U is not None:
            if t < U["end"]:
                fwd, lat = nav.command(f, want=U["dir"] * UNSTICK_V)
                rot = self._turn_to(U["theta"]) if U["theta"] is not None else 0.0
                return fwd, lat, rot, 1
            self._unstick = None                           # fini : route refaite d'ici, progrès remis à zéro
            self._uprog = None
            nav.request_replan(t)
            return None
        self.stall = self._progress(t)
        if self.stall < UNSTICK_T:
            return None
        if self.stall < UNSTICK_JAM and any(q.kind == DRONE and not q.lost and t - q.t <= 3
                                            and float(np.linalg.norm(q.pos - pos)) < UNSTICK_FREE
                                            for q in nav.slam.tracker.tracks):
            return None                                    # un autre drone tout près : le trafic a encore la main
        self.n_unstick += 1
        sgn = 1.0 if self.n_unstick % 2 else -1.0
        theta = nav.pose.theta
        away = -np.array((math.cos(theta), math.sin(theta)))
        if f.lidar is not None:                            # loin de l'impact le plus proche
            r = np.where(np.isfinite(f.lidar), np.asarray(f.lidar, float), np.inf)
            i = int(np.argmin(r))
            if math.isfinite(r[i]):
                a = theta + float(f.angles[i])
                away = -np.array((math.cos(a), math.sin(a)))
        dev = math.radians(40.0) * sgn
        c, s_ = math.cos(dev), math.sin(dev)
        d = np.array((c * away[0] - s_ * away[1], s_ * away[0] + c * away[1]))
        turn = math.radians(UNSTICK_TURN)
        if self.side == "auto":                            # le blessé passe de l'autre côté du drone (devant <->
            turn = math.pi - 0.05                          # derrière) ; le côté est rechoisi sur la route refaite
            self.carry, self._side_t = None, t + UNSTICK_N
        self._unstick = dict(end=t + UNSTICK_N, dir=d, theta=_wrap(theta + turn * sgn))
        self.log.append((t, "décoincement"))
        self.events.append(("unstick", pos.copy()))
        return self._unstick_step(f)

    def _carry(self, f):
        nav = self.nav
        self.stall = 0                                     # refait par _unstick_step sur la route
        tgt = self.target
        ld = self.load()
        to_tgt = float(np.linalg.norm(tgt - ld))
        if self.mode == "pose" and self.mur:
            self._wall_look(f)
            if self.state == "aligne":
                return self._wall_step(f)
            if to_tgt < 30.0 and self._looks >= 3:         # arrivé, cherché, rien : le cerveau décide (il le garde)
                self.mur = False
                self.no_post = True
                self.log.append((f.t, "pas de poste"))
                self._set("tenu")
                self.events.append(("no_post", None))
                fwd, lat = nav.command(f, want=np.zeros(2))
                return fwd, lat, 0.0, 1
        near = to_tgt < DELIVER_NEAR and (self.mode != "secours" or self.state == "depose"
                                          or self._rescue_ahead(f, tgt) and self._drop_open(tgt))   # à vue, et le passage libre
        if self.mode == "pose" and to_tgt < 8.0:
            self._set("pose")
            return self._leave(f)
        if self.side == "auto" and self.carry is None and nav._last_plan < self._side_t:
            nav.request_replan(f.t)                        # côté choisi sur la route du portage, pas celle d'avant
        if nav.due(f.t) and not near:
            nav.replan(f.t, True)
            if not (self.stand is not None and self.mode == "secours" and nav.set_goal(self.stand, 15.0)):
                nav.set_goal(tgt, 90.0)
        left, turn = self._route_left()
        if self.side == "auto":
            front = self._carry_side(f, left) or near
        else:
            front = self.side == "devant" or self.flipped or near
            if not front:                                  # derrière : quand faire le demi-tour ?
                if self.turn == "arrivee":
                    front = left < TURN_ARRIVE
                else:                                      # « route » : dernière ligne droite (assez longue)
                    front = left < 300.0 and turn < STRAIGHT
                if front:
                    self.flipped = True
                    self.log.append((f.t, "demi-tour"))
            nav.carry_side = "devant" if front else "derriere"
        if near:
            nav.carry_side = "devant"
        if near and self.state == "depose" and self.mode == "secours":     # dépose qui n'avance plus (arrivée en biais,
            dd = float(np.linalg.norm(self._deep - ld))                    # coincée contre un mur du centre) : on re-vise
            if self._dprog is None or dd < self._dprog[0] - 3.0:
                self._dprog = (dd, self._t)
            elif self._t - self._dprog[1] > DEPOSE_STALL:      # face bloquée (coin de mur, faux point de surface) :
                self.log.append((f.t, "dépose bloquée"))      # on recule et on choisit une autre face
                self._dprog = None
                u = self._deep - nav.pos
                self._ban_face(tgt.copy(), self.stand, purge=True)
                self._back_u = -u / max(float(np.linalg.norm(u)), 1e-6)
                self._set("recul")
                nav.clear_goal()
                fwd, lat = nav.command(f, want=self._back_u * 1.5)
                return fwd, lat, 0.0, 1
        if near:                                           # à vue : le blessé droit sur la cible
            if self.state != "depose":
                self._set("depose")
                self._dprog = None
                u = tgt - nav.pos
                u = u / max(float(np.linalg.norm(u)), 1e-6)
                if self.mode == "secours" and self.center is not None:   # vers l'intérieur du centre, pas seulement
                    v = self.center - tgt                                  # dans l'axe d'arrivée (en biais : on glissait
                    nv = float(np.linalg.norm(v))                          # derrière un mur de son bord)
                    if nv > 10.0:
                        u = u + v / nv
                        u = u / max(float(np.linalg.norm(u)), 1e-6)
                self._deep = tgt + DEEP * u                # fixé une fois : pas de toupie
            if self.mode == "secours":                     # la cible est la surface vue : on pousse au-delà
                d = self._deep - nav.pos
                n = float(np.linalg.norm(d))
                want = d / max(n, 1e-6) * min(2.2, max(1.2, 0.05 * n))
            else:
                d = tgt - ld
                n = float(np.linalg.norm(d))
                want = d / max(n, 1e-6) * min(2.2, 0.08 * n + 0.8) * min(1.0, n / 20.0)
            fwd, lat = nav.command(f, want=want, ignore=self._on_rescue(f))
            return fwd, lat, self._turn_to(math.atan2(d[1], d[0]) - self.off), 1
        u = self._unstick_step(f)
        if u is not None:
            return u
        nav.load_off = self.off
        fwd, lat = nav.command(f, ignore=self._on_rescue(f))
        if nav.pilot in ("porteur", "remorque") and getattr(nav, "pilot_rot", None) is not None:   # il tient le cap
            return fwd, lat, nav.pilot_rot, 1
        a = self._ahead(LEVER + 10.0)
        if a is None:
            return fwd, lat, 0.0, 1
        d = a - nav.pos
        head = math.atan2(d[1], d[0]) - self.off          # le blessé (pas le nez) sur la route
        if not front:
            head += math.pi
        return fwd, lat, self._turn_to(head, 1.5), 1

    def _carry_side(self, f, left) -> bool:
        """« auto » (carry_side.py) : côté du blessé ce pas. -> True : devant (pilote porteur). À la saisie (et après un
        décoincement) : le côté sans rotation ; derrière : bascule en marche au premier tronçon qui la permet (largeur,
        ligne droite, personne autour), forcée à FLIP_LATE px de la fin ; bascule trop longue : le porteur finit."""
        nav = self.nav
        path, pos, th = nav.path, nav.pos, nav.pose.theta
        off = nav.load.pivot_off if nav.load is not None else self.off
        if self.carry is None:
            if path is None or len(path) < 2 or nav._last_plan < self._side_t:
                nav.carry_side = "devant"
                return True                                # pas encore de route du portage : rien ne bouge
            self.carry = carry_side.side_at_grasp(th, off, path, pos)
            self._flip_seen = f.t
            self.log.append((f.t, "côté " + self.carry))
        if self.pair_hold:                                 # binôme : le côté libre du blessé doit être derrière
            if self.carry == "bascule":
                self.carry = "derriere"
                self.log.append((f.t, "bascule annulée (aide)"))
            elif self.carry == "devant" and f.t - self._flip_seen >= FLIP_EVERY:
                self._flip_seen = f.t
                pl = nav.planner
                ok, _, why = carry_side.flip_place(path, pos, pl.clear, pl.origin, CELL, ())
                if ok:
                    self.carry = "derriere"
                    self.log.append((f.t, "retour derrière (aide)"))
            nav.carry_side, nav.carry_flip = self.carry, 0
            return self.carry == "devant"
        if self.carry == "derriere" and f.t - self._flip_seen >= FLIP_EVERY:
            self._flip_seen = f.t
            if left < FLIP_LATE:
                ok, sgn, why = True, self._free_turn(path, pos), "tard"
            elif FLIP_AT and left > FLIP_AT:
                ok, sgn, why = False, 0, "loin"
            else:
                drones = [q.at(f.t) for q in nav.slam.tracker.tracks
                          if q.kind == DRONE and not q.lost and f.t - q.t <= 3]
                pl = nav.planner
                ok, sgn, why = carry_side.flip_place(path, pos, pl.clear, pl.origin, CELL, drones)
                if not ok and why != "monde" and left < FLIP_RELAX:   # bientôt la fin : tronçon court, virage permis
                    ok, sgn, why = carry_side.flip_place(path, pos, pl.clear, pl.origin, CELL, drones, length=60.0,
                                                         straight=1.2)
                    why = "fin " + why
            if ok:
                self.carry, self._flip = "bascule", (f.t, sgn)
                self.n_flip += 1
                self.log.append((f.t, f"bascule {why} {left:.0f}"))
        if self.carry == "bascule":
            if carry_side.front_reached(th, off, path, pos) or f.t - self._flip[0] > FLIP_MAX:
                self.carry = "devant"
                self.log.append((f.t, "devant"))
        nav.carry_side, nav.carry_flip = self.carry, self._flip[1]
        return self.carry == "devant"

    def _free_turn(self, path, pos) -> int:
        """Sens de rotation de la bascule : le blessé passe du côté le plus libre."""
        u = carry_side.route_dir(path, pos)
        if u is None:
            return 0
        pl = self.nav.planner
        n = np.array((-u[1], u[0]))
        left = carry_side.lateral_free(pos, n, pl.clear, pl.origin, CELL)
        right = carry_side.lateral_free(pos, -n, pl.clear, pl.origin, CELL)
        return -1 if left >= right else 1

    # ------------------------------------------------------------------ face de dépose
    def _watch_drop(self, f) -> None:
        """En portant vers le centre : la face et la place de dépose revues tous les 10 pas (la moins chère, vue) ;
        arrivé à la place sans voir le centre DROP_STALL pas (un mur entre, que la carte ignore) : place mise de côté."""
        pos = self.nav.pos
        if self.stand is not None and float(np.linalg.norm(pos - self.stand)) < STAND_R:
            if self._drop_wait is None or float(np.linalg.norm(self._drop_wait[1] - self.stand)) > 30.0:
                self._drop_wait = (f.t, self.stand.copy())
            elif f.t - self._drop_wait[0] > DROP_STALL:
                self._drop_wait = None
                self._ban_face(None, self.stand, purge=False)
        else:
            self._drop_wait = None
        if not self._has_rescue or f.t % 10 == 0:
            self._has_rescue = True
            prev = (self.target, self.stand)
            self.target, self.stand = self._drop_point()   # la face du centre vue, la moins chère (pas son dos)
            if self.side == "auto" and self._t - self._side_t < DROP_HYST_T:
                self._keep_drop(prev)
            self.center = self.rescue

    def _keep_drop(self, prev) -> None:
        """« auto » : la place de dépose ne saute pas d'une face à l'autre pour presque rien. En marche dès la saisie
        (pas de demi-tour sur place), un saut juste après la saisie part 30 à 60 px du mauvais côté puis revient
        (MapCouloir01 graine 1 : +300 pas). Pendant les DROP_HYST_T premiers pas du portage, on garde l'ancienne place si elle n'est pas bannie et si la nouvelle ne
        coûte pas nettement moins (DROP_HYST, coût de route depuis le drone en px, sans la pénalité de foule)."""
        (pt, ps), st = prev, self.stand
        if ps is None or st is None or float(np.linalg.norm(np.asarray(st) - ps)) < 40.0:
            return
        if any(math.hypot(ps[0] - b[0], ps[1] - b[1]) < 45.0 for b, _ in self._bad_drops):
            return
        pl = self.nav.planner
        c_old, c_new = (pl._costs(*(np.array([v]) for v in pl.cell(p)))[0] for p in (ps, st))
        if np.isfinite(c_old) and c_old < DROP_HYST[0] * c_new + DROP_HYST[1]:
            self.target, self.stand = pt, ps

    def _ban_face(self, face, stand, purge: bool) -> None:
        """Une seule règle pour une dépose bloquée : la face (contre laquelle on a poussé, DEPOSE_STALL) et/ou la
        place (atteinte sans voir le centre, DROP_STALL) mises de côté DROP_BAN pas, puis une autre face. Si on a
        poussé contre (purge) : les points de surface autour sont effacés (souvent faux : vus sur un drone ou un
        blessé devant le centre ; ils reviennent s'ils sont vrais). Après DROP_RETRY échecs sans autre face, tout est
        réautorisé (plutôt que rester bloqué)."""
        t = self._t
        self._drop_fails += 1
        where = face if face is not None else stand
        self.events.append(("drop_blocked", None if where is None else np.asarray(where, float).copy()))
        for p in (face, stand):
            if p is not None:
                self._bad_drops.append((np.asarray(p, float).copy(), t + DROP_BAN))
        pts = self.nav.slam.rescue_pts
        if purge and face is not None:
            gone = [q for q in pts if math.hypot(q[0] - face[0], q[1] - face[1]) < DROP_PURGE]
            if len(gone) < len(pts):                        # jamais tout : il faut une surface pour viser
                pts.difference_update(gone)
        if self.rescue is None:
            return
        tgt, st = self._drop_point()
        if st is None and self._drop_fails >= DROP_RETRY:   # plus aucune face : on réessaie tout
            self._bad_drops = []
            tgt, st = self._drop_point()
        self.target, self.stand, self.center = tgt, st, self.rescue
        self.nav.request_replan(t)

    def _drop_point(self):
        """Où rendre un blessé : (point de face, place d'arrivée) dynamique.
        Parmi les points de la surface du centre vus au lidar (Slam.rescue_pts), choisit la place libre la moins chère
        d'où l'on voit la face sans mur entre, en pénalisant les places où un autre drone est déjà plus près que moi
        (capteurs locaux + balises radio) : plusieurs porteurs se répartissent le long du centre au lieu de faire la queue."""
        rescue = self.rescue
        pts = self.nav.slam.rescue_pts
        if not pts:
            return rescue.copy(), None
        P = np.asarray(list(pts), float)
        P = P[np.linalg.norm(P - rescue, axis=1) < DROP_NEAR]
        if len(P) == 0:
            return rescue.copy(), None
        pl = self.nav.planner
        me = self.nav.pos
        t_now = self._t
        self._bad_drops = [(b, u) for b, u in self._bad_drops if u > t_now]
        bad = [b for b, _ in self._bad_drops]
        # la foule : les drones qui vont ou sont en dépose (porteurs, ou en mouvement). Un drone garé / arrêté sans blessé
        # n'en fait pas partie : il s'écarte devant la route annoncée (routes.py) ; le compter écartait les porteurs des
        # faces proches du centre, là où sont les places de parking (MapDepose01).
        near_c = DROP_NEAR + 80.0
        carry = {}
        for o, (tl, p, v, _, c, *_) in self._neigh.items():
            if t_now - tl <= 10 and math.hypot(p[0] - rescue[0], p[1] - rescue[1]) < near_c:
                carry[o] = (np.asarray(p, float), bool(c) or float(np.linalg.norm(v)) > 0.5)
        crowd = [p for p, active in carry.values() if active]
        for tr in self.nav.slam.tracker.tracks:
            if tr.kind != DRONE or tr.lost or t_now - tr.t > 5 or float(np.linalg.norm(tr.vel)) <= 0.5:
                continue
            p = np.asarray(tr.at(t_now), float)
            if math.hypot(p[0] - rescue[0], p[1] - rescue[1]) < near_c \
                    and not any(math.hypot(p[0] - c[0], p[1] - c[1]) < 25.0 for c in crowd):
                crowd.append(p)
        crowd_arr = np.asarray(crowd, float) if crowd else None
        best = None
        k = int(STAND_R / CELL) + 1
        buckets = {}
        for pt in P:                                      # déduplique par case 24 px SANS décaler le vrai point lidar
            bk = (int(round(pt[0] / 24.0)), int(round(pt[1] / 24.0)))
            if bk not in buckets:
                buckets[bk] = pt
        for q in buckets.values():
            ix, iy = pl.cell(q)
            X, Y = np.mgrid[max(ix - k, 0):min(ix + k + 1, pl.occ.shape[0]),
                            max(iy - k, 0):min(iy + k + 1, pl.occ.shape[1])]
            C = pl.center(X, Y)
            near = ~pl.occ[X, Y] & (np.linalg.norm(C - q, axis=-1) < STAND_R) & self._seen_side(C, q)
            ok = near & (pl.clear[X, Y] >= BODY + 2.0)
            if not ok.any():
                ok = near
                if not ok.any():
                    continue
            X, Y, C = X[ok], Y[ok], C[ok]
            D = pl._costs(X, Y)
            if crowd_arr is not None:
                d_me = np.linalg.norm(C - me, axis=1)
                d_cr = np.linalg.norm(C[:, None, :] - crowd_arr[None, :, :], axis=2)
                busy = ((d_cr < 55.0) & (d_cr < d_me[:, None] - 5.0)).sum(axis=1)
                D = D + busy * 35.0               # +210 px en cases 6 px par drone déjà plus près de cette place
            for j in np.argsort(D)[:12]:
                if not np.isfinite(D[j]) or (best is not None and D[j] >= best[0]):
                    break
                if bad and any(math.hypot(C[j][0] - b[0], C[j][1] - b[1]) < 45.0
                               or math.hypot(q[0] - b[0], q[1] - b[1]) < 30.0 for b in bad):
                    continue
                if self._sees(C[j], q):
                    best = (float(D[j]), q, C[j])
                    break
        return (rescue.copy(), None) if best is None else (best[1], best[2])

    def _drop_open(self, tgt) -> bool:
        """La dépose (tout droit vers le centre, hors de la route) peut commencer : le blessé et moi passons d'ici à la
        face sans toucher un mur, ou je suis arrivé à la place choisie. Sinon la route vers cette place continue : partir
        dès 80 px faisait buter le blessé sur un bout de mur (MapDepose01 graine 1). Sans place connue, il n'y a pas de
        route à finir : on pose."""
        if self.stand is None or float(np.linalg.norm(self.nav.pos - self.stand)) < DROP_AT:
            return True
        return self._swath_free(self.nav.pos, np.asarray(tgt, float))

    def _swath_free(self, a, q) -> bool:
        """Bande de la largeur d'un drone (plus large qu'un blessé) de `a` à la face `q` : aucun mur de la carte."""
        d = np.asarray(q, float)[:2] - np.asarray(a, float)[:2]
        L = float(np.linalg.norm(d))
        if L < BODY:
            return True
        u = d / L
        n = np.array((-u[1], u[0]))
        s = np.arange(0.0, L - 5.0, 3.0)
        w = np.linspace(-BODY, BODY, 7)
        Q = (np.asarray(a, float)[:2] + s[:, None, None] * u + w[None, :, None] * n).reshape(-1, 2)
        return bool(self._seen_side(np.asarray(a, float), q)) and not self._hits_wall(Q)

    def _sees(self, a, q) -> bool:
        """Aucun mur de la carte entre a et q (q sur la surface du centre, qui ne compte pas : on s'arrête 5 px avant)."""
        d = q - a
        L = float(np.linalg.norm(d))
        if L < 10.0:
            return True
        return not self._hits_wall(a + np.arange(0.0, L - 5.0, 3.0)[:, None] * d / L)

    def _seen_side(self, A, q):
        """Les points A (..., 2) sont-ils du côté d'où le lidar a vu le point de surface `q` ? Un vrai mur collé au centre (à
        une case, F01) se confond avec sa surface sur la carte, mais le lidar n'a jamais vu cette face à travers lui."""
        v = self.nav.slam.rescue_seen.get((float(q[0]), float(q[1])))
        return np.ones(A.shape[:-1], bool) if v is None else (A - q[:2]) @ np.asarray(v) > 0.0

    def _hits_wall(self, Q) -> bool:
        """Un des points Q (n, 2) est-il sur un mur de la carte ? La surface du centre est gravée comme un mur, parfois sur
        plusieurs cases d'épaisseur (vue de loin, position qui bouge) : à moins de 1,5 case d'un de ses points, ce n'en est
        pas un (un vrai mur si près : _seen_side). Sinon aucune place devant le centre ne le voyait, et la place choisie était derrière (F02 graine 1)."""
        pl = self.nav.planner
        c = np.floor((Q - pl.origin) / CELL).astype(int)
        ok = np.all((c >= 0) & (c < np.array(pl._mocc.shape)), axis=1)
        hit = Q[ok][pl._mocc[c[ok, 0], c[ok, 1]]]
        if not len(hit):
            return False
        P = np.asarray(list(self.nav.slam.rescue_pts), float)
        if not len(P):
            return True
        return bool((np.linalg.norm(hit[:, None] - P[None, :, :2], axis=2).min(axis=1) >= 1.5 * CELL).any())

    def _rescue_ahead(self, f, tgt) -> bool:
        """Le centre de secours vu (sémantique, qui ne traverse pas les murs) dans la direction de la cible, à peu près à
        sa distance : rien entre lui et moi."""
        if f.sem is None:
            return False
        d = tgt - self.nav.pos
        n = float(np.linalg.norm(d))
        b = math.atan2(d[1], d[0]) - self.nav.pose.theta
        return any(k == 2.0 and 0 < r < n + 40.0 and abs(_wrap(ang - b)) < math.radians(25.0) for k, r, ang, _ in f.sem)

    def _on_rescue(self, f):
        if f.sem is None or f.lidar is None:
            return None
        r = np.asarray(f.lidar, float)
        m = np.zeros(len(f.angles), bool)
        max_d = 120.0 if self.state == "depose" else 70.0
        for k, d, ang, _ in f.sem:
            if k == 2.0 and 0 < d < max_d:
                da = np.abs((f.angles - ang + math.pi) % (2 * math.pi) - math.pi)
                m |= (da < math.radians(7.0)) & (r > d - 25.0) & (r < d + 45.0)
        return m

    # ------------------------------------------------------------------ poser
    def _leave(self, f):
        """Pose : freiner, ouvrir, reculer de 25 px dans l'axe."""
        nav = self.nav
        k = self._t - self.t0
        th = nav.pose.theta
        back = -np.array((math.cos(th), math.sin(th)))
        if k == 3:
            self._let_go(saved=False)                      # posé : sa piste reste là, à revoir
        if k < 6:
            fwd, lat = nav.command(f, want=np.zeros(2))
            return fwd, lat, 0.0, 1 if k < 3 else 0
        if k < 20:
            fwd, lat = nav.command(f, want=back * 1.8)
            return fwd, lat, 0.0, 0
        self._set("fini")
        return 0.0, 0.0, 0.0, 0
