"""Portage à deux (binôme) : une aide au repos (IDLE ou RETURN) saisit par l'arrière le blessé d'un porteur proche, en
mouvement, et pousse ; près de la fin, le porteur (devant) lâche et s'écarte, l'aide finit la dépose. Option
`config.PAIR` (variable SLAM_PAIR, active par défaut, SLAM_PAIR=0 la coupe). Plan : conception/portage_deux_drones_plan_2026-12-18.md (§ 8),
banc : perf/portage2/pair_bench.py (mêmes lois).

Règles (choix d'Alexandre, 19/12) :
  - le côté libre du blessé doit être derrière : le porteur porte en REMORQUE tant qu'il a une aide (Hand.pair_hold :
    pas de bascule vers devant ; s'il porte déjà devant, il retourne le blessé derrière dès que la place le permet) ;
  - l'aide préférée est celle déjà DERRIÈRE le porteur (la file des drones qui rentrent) ; une aide devant s'écarte de
    la route, laisse passer la chaîne et revient par derrière ;
  - aider est une MISSION DE L'ENCHÈRE comme explorer ou prendre un blessé (tâche "a", brains/auction.py ; Alexandre,
    26/12) : ce fichier dit quels porteurs je peux aider et à quel coût (`tasks`), le cerveau choisit, et continue de
    choisir pendant que j'aide, même accrochée (HELP_LEAVE : un peu de coût pour quitter). Radio directe avec le porteur
    (balise entendue, < RADIO px), jamais en zone sans radio ; elle s'arrête si la radio tombe ;
  - un seul propriétaire du blessé, le PORTEUR, jusqu'à ce qu'il annonce ne plus le tenir (clé retirée, None). Lui seul
    décide du relais, et ne lâche que si une aide vient de dire « je tiens ». L'aide qui tient ne livre qu'après cette
    annonce ; sans porteur entendu, ou s'il ne la reconnaît pas, elle OUVRE la pince (jamais deux drones qui livrent le
    même blessé : M02 g11 24/12, bloqués du pas 1343 à la fin) ;
  - pas de « trop tard » : l'aide peut accrocher jusqu'à HANDOFF (Alexandre, 24/12 : elle va plus vite que le porteur),
    et celle qui tient est l'aide du porteur, choisie ou pas ;
  - une nouvelle aide part si elle VAUT plus que les PV qu'elle risque (`worth`, Alexandre, 26/12) : chance que ce porteur
    finisse la partie (seul le dernier blessé compte pour la vitesse) x pas gagnés à deux - RISK. Pas d'autre condition :
    ceux qui explorent ou vont chercher un blessé loin font baisser la chance, deux porteurs ex aequo la partagent ;
  - pas d'accroche quand le blessé est REPLIÉ contre le porteur (`folded`) : la chaîne ferait 38 px au lieu de 54, les
    deux drones se touchent et vont moins vite qu'un seul ;
  - tant que personne n'a accroché, la mission est REMISE EN JEU (Alexandre, 25/12) : l'offre est mon coût (`_cost` :
    chemin jusqu'à l'arrière du blessé, plus ON_WAY par drone dessus) et le porteur garde la plus basse. Un drone au repos
    entre l'aide et le porteur est plus près : la mission devient la sienne. Pas d'offre si j'arriverais après le relais ;
  - le porteur qui n'avance plus (Hand.stall, STALL_T pas) renvoie son aide et n'en reprend pas avant d'avoir avancé :
    la chaîne le retenait contre un mur (F03 g7) et son aide, toujours là, empêchait tout décoincement ;
  - virages : l'aide reste accrochée et suit la trace du porteur (Alexandre, 20/12).

Radio (flux « etat », relayé mais de courte durée de vie) :
  - porteur, clé ("binome",) : (t, x, y, vx, vy, wx, wy, reste, cx, cy, aide choisie, route courte) ; repère du porteur ;
  - aide,    clé ("aide",)   : (t, porteur, état) ; état 0 approche, 1 glisse, 2 tient, 3 détachée.
"""
from __future__ import annotations

import math

import numpy as np

from .carry_side import route_dir
from .handling import sem_bearing, sem_drone
from .config import ACC, DRAG
from .missions import IDLE, RETURN
from .pilots import push_default, secure_default
from .route import CELL
from .routes import route_points
from .tracks import DRONE

RADIO = 250.0             # px : balise du porteur entendue directement et plus près que ça
TTL = 4                   # pas : durée de vie d'une annonce (relais inutiles)
FRESH = 3                 # pas : annonce encore valable
PICK_KEEP = 12            # pas : l'aide choisie reste choisie tant qu'elle a parlé depuis moins que ça ; et l'aide qui
                          # tient sans que le porteur la reconnaisse attend autant avant d'ouvrir
JOIN = 100                # pas : entre l'arrivée derrière le blessé et l'accroche (glisser, aligner)
V_SOLO, V_PAIR = 2.7, 3.6 # px/pas : porteur seul, à deux (42 parties du 26/12, au même endroit de la carte)
RISK = 17.0               # pas : ce que coûte une aide en PV (0,47 PV par blessé aidé, 1 PV = 36 pas ; 32 parties du 26/12)
LAST_T = 150.0            # pas : écart d'arrivée en deçà duquel on ne sait pas qui sera le dernier (100 à 200 : pareil)
FOLDED = (20.0, 15.0)     # px porteur -> centre du blessé : en deçà, pas d'accroche ; en deçà, accrochée, elle lâche
HANDOFF = 110.0           # px de route restante : le porteur (devant) lâche, l'aide finit
WAIT = 70.0               # px : point d'attente derrière le blessé, sur le chemin qu'il a fait
CONTACT = 27.0            # px : aide -> centre du blessé, accrochée
SLIDE = 1.5               # px/pas : vitesse relative finale vers le blessé
V_JOIN = 7.0              # px/pas : vitesse relative maximale pour rejoindre
TURN_DET = 2.0            # rad sur DET_LEN px devant le porteur : l'aide lâche (demi-tour seulement ; les
                          # virages se passent accrochée, sur la trace du porteur : Alexandre, 20/12)
DET_LEN = 120.0
TURN_OK = 0.35            # rad sur OK_LEN px et chaîne alignée (moi -> blessé -> porteur) : (r)accrocher ; court,
OK_LEN = 80.0             # la prise dure ~40 px, les virages se passent accrochée (zig : jamais 200 px droits)
SLIDE_MAX = 120           # pas de glissement sans saisie : on recommence
ASIDE_N = 35              # pas d'écart du porteur après avoir lâché
LOST = 15                 # pas sans nouvelle du partenaire : fin du binôme
GRASP_ALIGN = 0.2         # rad : pince fermée seulement nez face au blessé (handling.GRASP_ALIGN) ...
AXIS_TOL = 8.0            # px : ... et dans l'axe de la route derrière lui (chaîne droite, pas de prise sur un coin)
AXIS_K = 0.03             # en main : retour latéral vers l'axe de la chaîne (par px d'écart du levier)
WALL_R = 32.0             # px (centre du drone) : en main, mur plus près que ça -> écart doux ...
WALL_K = 0.6              # ... de cette force (commande) au plus ...
WALL_CONE = 0.8           # ... hors de ce cône (rad) autour de ma face de prise
FOLD = 0.5                # rad entre ma face de prise et la direction du porteur ...
LINK_C = 28.0             # px : porteur -> centre du blessé (levier du porteur), sur sa trace
CURVE = 0.15              # rad entre la trace (à ma place) et la direction du porteur : chaîne en virage
FOLD_CURVE = 0.9          # rad : en virage, pliée au-delà (plus permissif qu'en ligne)
PATH_K = 0.08             # en virage : retour vers ma place sur la trace (par px) ...
PATH_MAX = 0.6            # ... borné
FOLD_D = 38.0             # px : porteur plus près que ça de moi, même dans l'axe : chaîne tassée en V (pliée)
FOLD_N = 4                # ... autant de pas de suite : chaîne pliée, je lâche et je reviens derrière
DRONE_EDGE = 13.0         # px : face du drone vue aux rayons -> son centre
TENSE = (42.0, 52.0)      # px porteur -> moi : poussée nulle en deçà du premier, pleine au-delà du second
BACK_K = 0.6              # en deçà du premier : recul vers lui (commande, pleine 10 px plus près)
FAR = 90.0                # px : aide plus loin que ça de sa place derrière le blessé (ou sans vue) : par la route
RADIO_OFFER = 200.0       # px : offre seulement à un porteur plus près que ça (marge sur la portée radio, 250)
V_HELP = 4.0              # px/pas : aide à vide
V_CARRY = 2.5             # px/pas : porteur (médiane mesurée 2,3 en 3 parties)
ON_WAY = 150.0            # pas : ce que coûte un drone sur mon chemin (F03 25/12 : quelqu'un entre les deux, 0 accrochée sur
                          # 9 en 150 pas, contre 18 sur 42) ...
AHEAD = 60.0              # ... et devoir laisser passer la chaîne quand je suis devant
NOBODY = -1               # « aide choisie » de l'annonce : le porteur n'en veut pas (il n'avance pas)
STALL_T = 100             # pas sans progrès du porteur (handling.Hand.stall) : il renvoie son aide ...
STALL_FREE = 60.0         # ... jusqu'à avoir gagné ça de route (px) ...
STALL_KEEP = 300          # ... ou ce temps (pas)
REACH_W = 26.0            # px : un drone à moins de ça de mon chemin est dessus (deux demi-drones) ...
REACH_C = 38.0            # ... le porteur : ça (son blessé tourne avec lui) ...
REACH_END = 15.0          # ... sauf aux deux bouts (px de chemin) : celui qui est à côté de moi n'est pas devant moi
SAME_D = 40.0             # px : un drone vu et un drone entendu à moins de ça : le même (poses sans GPS, 16 px d'écart)
REACH_AT = 60.0           # px : plus près que ça du blessé, j'y suis : le chemin n'est plus jugé
ASIDE_CLEAR = 48.0        # px : aide devant la chaîne, sa place d'attente au moins à ça de la route ...
ASIDE_WALL = 20.0         # ... et des murs
FOLLOW_D = 90.0           # px : porteur qui pousse encore, l'aide le suit à ça derrière lui, sur sa trace
ON_ROUTE = 80.0           # px : aide devant le porteur à moins de ça de sa route : la chaîne passera par elle (sinon,
                          # elle attendait à l'écart d'une route qui s'éloignait, jusqu'à perdre la radio : F02 g3 20/12)
PASS = "normal"           # help_step : ce pas, la conduite normale du drone (brain, écarts) ; je reste l'aide


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def turn_ahead(path, p, length):
    """Virage (rad, plus grand écart de direction au premier tronçon, pas de 40 px) de la route sur `length` px."""
    if path is None or len(path) < 2:
        return 0.0
    P = np.asarray(path, float)
    i = int(np.argmin(np.linalg.norm(P - np.asarray(p, float), axis=1)))
    P = np.vstack((np.asarray(p, float), P[i + 1:])) if i + 1 < len(P) else P[i:]
    seg = np.diff(P, axis=0)
    n = np.linalg.norm(seg, axis=1)
    seg, n = seg[n > 1e-6], n[n > 1e-6]
    if len(seg) < 2:
        return 0.0
    s = np.concatenate(([0.0], np.cumsum(n)))
    P2 = np.vstack((P[0], P[0] + np.cumsum(seg, axis=0)))
    a = np.arange(0.0, min(length, s[-1]) + 0.1, 40.0)
    Q = np.stack((np.interp(a, s, P2[:, 0]), np.interp(a, s, P2[:, 1])), 1)
    d = np.diff(Q, axis=0)
    d = d[np.linalg.norm(d, axis=1) > 1e-6]
    if len(d) < 2:
        return 0.0
    h = np.arctan2(d[:, 1], d[:, 0])
    return float(np.abs(_wrap(h - h[0])).max())


def behind(crumbs, W, back, dist):
    """Point à `dist` px derrière le blessé sur le chemin qu'il a fait (miettes), sinon sur la droite porteur -> blessé."""
    acc, prev = 0.0, np.asarray(W, float)
    for q in reversed(crumbs[:-1]):
        d = float(np.linalg.norm(q - prev))
        if acc + d >= dist:
            return prev + (q - prev) * ((dist - acc) / max(d, 1e-9))
        acc, prev = acc + d, q
    return prev + back * (dist - acc)


def _seg_dist(P, q) -> float:
    """Distance de q à la ligne brisée P."""
    A, B = P[:-1], P[1:]
    AB = B - A
    L2 = np.maximum((AB ** 2).sum(1), 1e-9)
    u = np.clip(((q - A) * AB).sum(1) / L2, 0.0, 1.0)
    return float(np.sqrt((((A + AB * u[:, None]) - q) ** 2).sum(1).min()))


def _onward(path, C, m) -> np.ndarray:
    """Route annoncée du porteur (courte), prolongée tout droit de 200 px : juste après son dernier point, la chaîne
    passera encore."""
    if path is None or len(path) < 2:
        return np.asarray([C, C + m * 200.0], float)
    P = np.asarray(path, float)
    e = P[-1] - P[-2]
    return np.vstack((P, P[-1] + e / (float(np.linalg.norm(e)) + 1e-9) * 200.0))


def _on_way(P, q, w) -> bool:
    """q est-il sur la ligne brisée P : à moins de w px d'elle, ailleurs qu'à ses deux bouts (REACH_END px) ?"""
    A, AB = P[:-1], np.diff(P, axis=0)
    L = np.linalg.norm(AB, axis=1)
    u = np.clip(((q - A) * AB).sum(1) / np.maximum(L ** 2, 1e-9), 0.0, 1.0)
    d = np.linalg.norm(A + AB * u[:, None] - q, axis=1)
    i = int(np.argmin(d))
    s = float(L[:i].sum() + u[i] * L[i])
    return bool(d[i] < w and REACH_END < s < float(L.sum()) - REACH_END)


def _free(pl, q, need) -> bool:
    """Case de q connue, libre, à `need` px au moins d'un mur (grille de route)."""
    c = np.floor((np.asarray(q, float) - pl.origin) / CELL).astype(int)
    if not (0 <= c[0] < pl.clear.shape[0] and 0 <= c[1] < pl.clear.shape[1]):
        return False
    return bool(pl.known[c[0], c[1]]) and float(pl.clear[c[0], c[1]]) >= need


def off_route(path, H, clear=50.0):
    """Vitesse pour s'écarter de la route si on est à moins de `clear` px d'elle ; None sinon."""
    if path is None or len(path) < 2:
        return None
    P = np.asarray(path, float)
    d = np.linalg.norm(P - np.asarray(H, float), axis=1)
    i = int(np.argmin(d))
    if d[i] >= clear:
        return None
    away = np.asarray(H, float) - P[i]
    n = float(np.linalg.norm(away))
    if n < 1e-6:
        t = P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]
        away = np.array((-t[1], t[0]))
        n = float(np.linalg.norm(away)) + 1e-9
    return away / n * 3.0


def to_body(u, theta):
    c, s = math.cos(theta), math.sin(theta)
    return c * u[0] + s * u[1], -s * u[0] + c * u[1]


def thrust(v_des, vel, theta, acc=ACC):
    u = (np.asarray(v_des, float) - DRAG * np.asarray(vel, float)) / acc
    n = float(np.linalg.norm(u))
    return to_body(u / n if n > 1.0 else u, theta)


class Pair:
    """Le binôme, des deux côtés : `carrier_step` (porteur) et `help_step` (aide)."""

    def __init__(self, body):
        self.body = body
        self.carriers: dict = {}        # porteur -> (t, pos, vel, W, reste, cible, aide choisie, route) dans MON repère
        self.offers: dict = {}          # aide -> (t, porteur, état)
        self.partner = None             # porteur : l'aide choisie
        self.helping = None             # aide : le porteur aidé
        self.state = None               # aide : approche, glisse, tient, detache
        self.crumbs: list = []
        self.ccrumbs: list = []         # aide : trace du porteur
        self._t_slide = 0
        self._w_last = None
        self.h_off = 0.0                # aide : angle de prise (blessé / nez) figé à la saisie
        self._rel_sem, self._rel_sem_t = None, -10 ** 9   # aide : dernier relèvement du blessé vu aux rayons
        self.log: list = []             # (pas, événement) : mesure
        self.n_join = 0
        self.n_fold = 0
        self._aside, self._aside_t = None, -10 ** 9
        self._goal, self._goal_t = np.zeros(2), -1
        self._stalled = None            # porteur : (route restante, pas) du dernier blocage, tant que je refuse les aides
        self._fold_n = 0
        self.t_join = None
        self.announced = False          # porteur : mon état est publié (à retirer dès que je ne tiens plus)
        self._ignored_n = 0             # aide : pas de suite où je tiens sans que le porteur me reconnaisse

    # ------------------------------------------------------------------ radio
    def heard_carrier(self, it) -> None:
        if it.data is None:
            self.carriers.pop(it.origin, None)
            return
        t, x, y, vx, vy, wx, wy, left, cx, cy, partner, pts = it.data
        old = self.carriers.get(it.origin)
        if partner == self.body.me and self.helping is None and (old is None or old["partner"] != partner):
            self.body.request_replan()                         # il me choisit : le cerveau décide à ce pas
        to = self.body.slam.to_mine
        self.carriers[it.origin] = dict(
            t=int(t), pos=to(it.origin, (x, y)), vel=np.array((vx, vy)), w=to(it.origin, (wx, wy)), left=float(left),
            target=None if cx is None else to(it.origin, (cx, cy)), partner=partner,
            path=[to(it.origin, p) for p in pts])

    def heard_helper(self, it) -> None:
        if it.data is None:
            self.offers.pop(it.origin, None)
            return
        self.offers[it.origin] = it.data

    # ------------------------------------------------------------------ porteur
    def carrier_step(self, f) -> None:
        """Porteur (main en portage vers le centre) : choisir l'aide, publier mon état, régler la main et le profil."""
        b, h, nav, t = self.body, self.body.hand, self.body.nav, f.t
        if not (f.carrying and h.state in ("porte", "depose") and h.mode == "secours" and nav.pose is not None):
            if self.partner is not None or h.pair_hold:
                self._carrier_end()
            self._stalled = None
            if not f.carrying:                                 # posé ou tombé ; si je tiens encore (autre manœuvre) :
                self._released(t)                              # silence, l'aide ouvre
            return
        left = h._route_left()[0] if nav.path is not None else 1e9
        offers = {o: v for o, v in self.offers.items() if t - int(v[0]) <= PICK_KEEP and v[1] == b.me}
        bids = b.brain.help_bids(b, t)                         # mission « m'aider » : les offres à l'enchère
        if self.partner is not None and self.partner not in offers and self.partner not in bids:
            self.log.append((t, f"aide {self.partner} perdue"))
            self.partner = None
        alone = self._alone(t, h, left)
        held_by = [o for o, v in offers.items() if int(v[2]) == 2 and t - int(v[0]) <= FRESH and not alone]
        if not held_by and bids and left > HANDOFF and f.comm_ok and not alone:     # pas accrochée : la moins chère (celle
            o = min(bids, key=lambda o: (bids[o], o))                                # qui est en route a le rabais HOLD)
            if o != self.partner:
                self.partner = o
                self.log.append((t, f"aide {o} choisie"))
        if held_by and self.partner not in held_by:            # elle tient : c'est mon aide, choisie ou pas
            self.partner = min(held_by)
            self.log.append((t, f"aide {self.partner} accrochée"))
        holding = bool(held_by)
        nav.pair = holding
        h.pair_hold = self.partner is not None and left > HANDOFF
        if holding and left < HANDOFF and h.handoff is None:
            h.hand_off(t)                                      # je lâche (devant) et je le dis : l'aide finit
            self.log.append((t, "lâché pour l'aide"))
            self._carrier_end()
            self._released(t)
            return
        pose = nav.pose
        w = nav.load.center(nav.pos, pose.theta) if nav.load is not None else h.load()
        tgt = h.target
        pts = route_points(nav.path, nav.pos)[:10]
        b.net.publish("etat", ("binome",), (t, float(nav.pos[0]), float(nav.pos[1]), float(pose.vx), float(pose.vy),
                                            float(w[0]), float(w[1]), float(left),
                                            None if tgt is None else float(tgt[0]), None if tgt is None else float(tgt[1]),
                                            NOBODY if alone else self.partner, tuple((float(p[0]), float(p[1])) for p in pts)),
                      t=t, ttl=TTL)
        self.announced = True

    def _alone(self, t, h, left) -> bool:
        """Je n'avance plus : je renvoie mon aide (elle ouvre) et je n'en prends pas avant d'avoir avancé. Pas à
        l'arrivée : à HANDOFF, le relais décide."""
        if h.stall > STALL_T and left > HANDOFF:
            if self._stalled is None:
                self.log.append((t, "n'avance plus, sans aide"))
                if self.partner is not None:
                    self.body.events.append((t, "aide renvoyée", self.partner))
            self._stalled = (left, t)
            if self.partner is not None:
                self._carrier_end()
        elif self._stalled is not None and (left < self._stalled[0] - STALL_FREE or t - self._stalled[1] > STALL_KEEP):
            self._stalled = None
        return self._stalled is not None

    def _released(self, t) -> None:
        """Je ne tiens plus le blessé : mon annonce est retirée. L'aide qui tient en devient propriétaire, les autres
        ne m'attendent pas jusqu'à LOST."""
        if self.announced:
            self.body.net.publish("etat", ("binome",), None, t=t, ttl=TTL)
            self.announced = False

    def _carrier_end(self) -> None:
        h = self.body.hand
        self.partner = None
        h.pair_hold = False
        self.body.nav.pair = False

    # ------------------------------------------------------------------ aide : offre
    @property
    def attached(self) -> bool:
        return self.helping is not None and self.state in ("tient", "detache")

    def _direct(self, origin, t, pos) -> bool:
        bc = self.body.net.beacons.get(origin)
        c = self.carriers.get(origin)
        return (bc is not None and t - bc.t <= FRESH and c is not None and t - c["t"] <= FRESH
                and float(np.linalg.norm(c["pos"] - pos)) < RADIO)

    @staticmethod
    def folded(c, limit) -> bool:
        """Le blessé est replié contre le porteur (annonce `c`). La liaison est fixe sur le blessé, qui garde son
        orientation : pris d'un côté puis tiré de l'autre, son centre passe entre la liaison et le porteur."""
        return float(np.linalg.norm(c["w"] - c["pos"])) < limit

    def worth(self, t, o, cost, others=()) -> float:
        """Pas gagnés sur la fin de la partie en aidant `o` (j'y suis dans `cost` pas), moins les PV risqués (RISK).
        `others` : [(drone, pas d'ici l'arrivée, probabilité)] des blessés pas encore pris (AuctionBase.arrivals)."""
        def eta(c):
            return c["left"] / V_SOLO - (t - c["t"])
        mine, p = eta(self.carriers[o]), 1.0
        rivals = [(eta(c), 1.0) for q, c in self.carriers.items() if q != o]       # hors radio : sa dernière annonce
        rivals += [(e, pr) for q, e, pr in others if q not in self.carriers]
        for e, pr in rivals:
            if e > 0.0:
                p *= 1.0 - pr / (1.0 + math.exp(min((mine - e) / LAST_T, 50.0)))
        both = max(0.0, self.carriers[o]["left"] - HANDOFF - (cost + JOIN) * V_SOLO)     # px faits à deux
        return p * both * (1.0 / V_SOLO - 1.0 / V_PAIR) - RISK

    def tasks(self, t, others=()) -> list:
        """[(porteur, place du blessé, coût en px, ce que ça vaut en pas)] : ceux qui valent une aide, pour l'enchère du
        cerveau (tâche "a"). En train d'aider : le mien seulement, sans refaire le calcul (sinon une estimation qui bouge
        la ferait hésiter). Le porteur garde l'offre la plus basse, tant que personne n'a accroché."""
        b, pos = self.body, self.body.nav.pos
        if self.helping is not None:
            c = self.carriers.get(self.helping)
            if c is None:
                return []
            near = float(np.linalg.norm(c["w"] - pos))
            cost = self._cost(t, pos, self.helping)             # le même calcul que pour s'offrir : sinon mon offre tombait en
            if cost is None and (self.attached or near < REACH_AT or c["left"] < HANDOFF):   # partant, et le porteur
                cost = near / V_HELP                            # hésitait entre deux aides (M02 g1)
            return [] if cost is None else [(self.helping, c["w"], cost * V_HELP, 0.0)]
        if b.hand.state not in ("idle", "fini", "echec"):
            return []
        out = []
        for o, c in self.carriers.items():
            if (not self._direct(o, t, pos)
                    or float(np.linalg.norm(c["pos"] - pos)) > RADIO_OFFER):
                continue
            if c["partner"] == NOBODY or any(v[1] == o and int(v[2]) == 2 and t - int(v[0]) <= PICK_KEEP
                                             for v in self.offers.values()):
                continue                                        # il n'en veut pas, ou une autre a accroché
            cost = self._cost(t, pos, o)
            w = c["w"]                                          # l'aide finit au centre, comme un portage : même durée
            worth = -1.0 if cost is None else self.worth(t, o, cost, others)
            if worth > 0.0 and (b.budget is None or b.budget.fits_time(
                    b, t, pos, w, float(np.linalg.norm(w - pos)), carry=True)):
                out.append((o, w, cost * V_HELP, worth))
        return out

    def named(self, t, o) -> bool:
        """Le porteur `o` m'a choisie."""
        c = self.carriers.get(o)
        return c is not None and t - c["t"] <= FRESH and c["partner"] == self.body.me

    def start(self, t, o) -> None:
        self.helping, self.state = o, "approche"
        self.crumbs, self._w_last, self.ccrumbs = [], None, []
        self.log.append((t, f"aide le porteur {o}"))
        self.body.events.append((t, "aide", int(o)))

    def may_leave(self, f) -> bool:
        """À une décision du cerveau près : pas accrochée juste avant le relais (le porteur va lâcher)."""
        c = self.carriers.get(self.helping)
        return (self.body.nav.period_over(f.t)
                and not (f.carrying and c is not None and c["left"] < HANDOFF + 60.0))

    # ------------------------------------------------------------------ aide : conduite
    def _others(self, t, C, carrier) -> list:
        """Positions des autres drones que le porteur `carrier` (en C) : vus, et entendus (balise directe) s'ils ne sont pas vus."""
        b = self.body
        P = [np.asarray(q.at(t), float) for q in b.slam.tracker.tracks
             if q.kind == DRONE and not q.lost and t - q.t <= FRESH]
        n_seen = len(P)
        for o, n in b.zones.neigh.items():
            if (o != carrier and t - n[0] <= FRESH
                    and all(float(np.linalg.norm(n[1] - q)) > SAME_D for q in P[:n_seen])):
                P.append(np.asarray(n[1], float))
        if P:                                                   # le porteur lui-même : le plus proche de sa place
            i = int(np.argmin([float(np.linalg.norm(q - C)) for q in P]))
            if float(np.linalg.norm(P[i] - C)) < SAME_D:
                P.pop(i)
        return P

    def _cost(self, t, H, o):
        """Pas pour arriver derrière le blessé du porteur `o` ; None : pas de chemin, ou trop long pour y être avant le
        relais (le porteur finirait seul de toute façon)."""
        r = self._reach(t, H, o)
        if r is None:
            return None
        L, n, ahead = r
        cost = L / V_HELP + ON_WAY * n + (AHEAD if ahead else 0.0)
        return cost if cost < (self.carriers[o]["left"] - HANDOFF) / V_CARRY else None

    def _reach(self, t, H, o):
        """Mon chemin jusqu'à l'arrière du blessé du porteur `o` : (longueur en px, drones dessus, je suis devant). Le
        porteur compte s'il est dessus. None : pas de chemin (devant la chaîne : pas de place pour la laisser passer)."""
        n = 0
        c = self.carriers[o]
        C, W, path = c["pos"], c["w"], c["path"]
        back = W - C
        back = back / (float(np.linalg.norm(back)) + 1e-9)
        m = route_dir(path, C)
        if m is None:
            m = -back
        ahead = float((H - C) @ m) > -20.0 and (path is None or len(path) < 2
                                                or _seg_dist(np.asarray(path, float), H) < ON_ROUTE)
        if ahead:                                               # j'attends à l'écart qu'elle passe : rien entre nous
            if self._aside_place(H, C, m, path) is None:
                return None
            Q = np.asarray([H, C], float)
        else:
            P = W - m * WAIT
            if self._sight(H, P):
                Q = np.asarray([H, P], float)
            else:
                pl = self.body.nav.planner
                pl.plan(H, False)
                hit = pl.nearest_reachable(P, 40.0)
                way = None if hit is None else pl.path(hit[1])
                if way is None:                                 # pas de route, ou un mur / une zone neuve la ferme
                    return None
                Q = np.vstack((H, np.asarray(way, float)))
            n += _on_way(Q, C, REACH_C)
        n += sum(_on_way(Q, q, REACH_W) for q in self._others(t, C, o))
        return float(np.linalg.norm(np.diff(Q, axis=0), axis=1).sum()), n, ahead

    def _sight(self, a, b) -> bool:
        """Segment a -> b libre (grille de route, 10 px des murs)."""
        pl = self.body.nav.planner
        n = max(2, int(float(np.linalg.norm(b - a)) / 12.0))
        return all(_free(pl, a + (b - a) * (i / n), 10.0) for i in range(1, n))

    def _aside_place(self, H, C, m, path):
        """Aide devant la chaîne : une place hors de sa route (à ASIDE_CLEAR px au moins de la route, dégagée des murs,
        connue), la plus proche, plutôt pas plus loin devant ; None : pas de place."""
        pl = self.body.nav.planner
        P = _onward(path, C, m)
        best, bc = None, 1e9
        for r in (0.0, 40.0, 60.0, 80.0, 110.0, 140.0):
            for k in range(16 if r else 1):
                a = 2 * math.pi * k / 16
                Q = H + r * np.array((math.cos(a), math.sin(a)))
                if _seg_dist(P, Q) < ASIDE_CLEAR or not _free(pl, Q, ASIDE_WALL):
                    continue
                if r and not all(_free(pl, H + (Q - H) * x, 12.0) for x in (0.25, 0.5, 0.75)):
                    continue
                cost = r + 0.5 * max(0.0, float((Q - C) @ m))
                if cost < bc:
                    best, bc = Q, cost
        return best

    def _aside_step(self, f, H, C, m, path, t):
        """J'y vais et j'y attends que la chaîne passe."""
        nav = self.body.nav
        P = _onward(path, C, m)
        if self._aside is None or t - self._aside_t >= 10 or _seg_dist(P, self._aside) < ASIDE_CLEAR:
            self._aside, self._aside_t = self._aside_place(H, C, m, path), t
        Q = self._aside
        if Q is None:                                       # pas de place : conduite normale (comme avant)
            return PASS
        e = Q - H
        n = float(np.linalg.norm(e))
        want = e / max(n, 1e-6) * min(3.0, 0.15 * n) if n > 4.0 else np.zeros(2)
        fwd, lat = nav.command(f, want=want)
        return fwd, lat, 0.0, 0

    @staticmethod
    def _wall_push(f, th, ahead) -> np.ndarray:
        """En main, pas de filtre de sécurité (il freinerait la poussée) : un écart doux des murs proches (rayons à
        moins de WALL_R px), hors du cône de la chaîne devant ma face de prise (blessé, porteur). MapPortage01 : l'aide
        longeait le mur du couloir à 31 px du centre, un pv perdu tous les 30 pas."""
        if f.lidar is None:
            return np.zeros(2)
        r = np.asarray(f.lidar, float)
        a = np.asarray(f.angles, float) + th
        k = np.isfinite(r) & (r < WALL_R) & (np.abs((a - ahead + math.pi) % (2 * math.pi) - math.pi) > WALL_CONE)
        if not k.any():
            return np.zeros(2)
        w = (WALL_R - r[k]) / WALL_R
        return -WALL_K * np.array((float((w * np.cos(a[k])).sum()), float((w * np.sin(a[k])).sum()))) / max(1, int(k.sum())) * 3.0

    def _road(self, P, t) -> None:
        """Route vers P, refaite à chaque période (le cerveau vient peut-être de la calculer ce pas) ou si P a bougé."""
        nav = self.body.nav
        if nav.due(t) or nav.planned(t) or self._goal_t < 0 or float(np.linalg.norm(P - self._goal)) > 40.0:
            if not nav.planned(t):
                nav.replan(t, False)
            nav.set_goal(P, 40.0)
            self._goal, self._goal_t = P.copy(), t

    def _say(self, t, code) -> None:
        self.body.net.publish("etat", ("aide",), (t, self.helping, code), t=t, ttl=TTL)

    def stop_helping(self, t, why) -> None:
        self.log.append((t, f"fin d'aide ({why})"))
        self.body.events.append((t, "fin aide", why))
        self.body.net.publish("etat", ("aide",), None, t=t, ttl=TTL)
        self.helping, self.state = None, None
        self._ignored_n = 0
        self.body.brain.end_help(self.body, t)
        self.body.nav.request_replan(t)

    def _quit(self, t, why, held):
        """Fin de l'aide alors que le porteur tient encore : si je tiens aussi, j'ouvre (le blessé est à lui)."""
        self.stop_helping(t, why)
        return (0.0, 0.0, 0.0, 0) if held else None

    def help_step(self, f):
        """-> (avant, latéral, rotation, pince) ; None : je ne suis plus aide (la main et le cerveau reprennent)."""
        b, nav, t = self.body, self.body.nav, f.t
        pose = nav.pose
        H, th = nav.pos, pose.theta
        vel = np.array((pose.vx, pose.vy))
        held = bool(f.carrying)
        if b.kind not in (IDLE, RETURN) and not held:          # le cerveau m'a donné une vraie tâche : elle passe avant
            self.stop_helping(t, "tâche")
            return None
        c = self.carriers.get(self.helping)
        if c is None:                                          # annonce retirée : le porteur ne le tient plus
            self.stop_helping(t, "relais à la fin" if held else "porteur a fini")
            return None                                        # en main : il est à moi, la main reprend (livrer)
        if not f.comm_ok or t - c["t"] > (FRESH if held else LOST):
            return self._quit(t, "radio", held)
        named = c["partner"] == b.me
        self._ignored_n = self._ignored_n + 1 if held and not named else 0
        if self._ignored_n > PICK_KEEP or (not held and not named and c["partner"] is not None):
            return self._quit(t, "pas choisie", held)
        W = c["w"]
        seen = [np.asarray(q, float) for q in b.slam.tracker.carried_now]   # le blessé vu porté (mon repère) : plus
        if seen:                                                            # juste que l'estimation du porteur
            q = min(seen, key=lambda q: float(np.linalg.norm(q - W)))
            if float(np.linalg.norm(q - W)) < 40.0:
                W = q
        C, vw, path = c["pos"], c["vel"], c["path"]
        back = W - C
        back = back / (float(np.linalg.norm(back)) + 1e-9)
        m = route_dir(path, C)
        if m is None:
            m = -back
        if not self.crumbs or float(np.linalg.norm(self.crumbs[-1] - W)) > 4.0:
            self.crumbs.append(np.asarray(W, float).copy())
            del self.crumbs[:-60]
        if not self.ccrumbs or float(np.linalg.norm(self.ccrumbs[-1] - c["pos"])) > 4.0:
            self.ccrumbs.append(np.asarray(c["pos"], float).copy())   # trace du porteur (pose SLAM, ~3 px) : la
            del self.ccrumbs[:-80]                                  # chaîne la suit, virages compris
        rot = float(np.clip(1.5 * _wrap(math.atan2(W[1] - H[1], W[0] - H[0]) - th), -1, 1))
        front = float(back @ m) > 0.0                          # le porteur porte devant : il retourne le blessé
        dC = C - H
        rd = m                                                 # direction de la chaîne : la trace du blessé (à la
        if len(self.crumbs) >= 4:                              # sortie d'un virage, la route au porteur n'est plus
            q = W - behind(self.crumbs, W, back, 30.0)          # la sienne), sinon la route au porteur
            if float(np.linalg.norm(q)) > 10.0:
                rd = q / float(np.linalg.norm(q))
        straight = (not self.folded(c, FOLDED[0]) and turn_ahead(path, C, OK_LEN) < TURN_OK
                    and abs(float(dC @ rd)) / (float(np.linalg.norm(dC)) + 1e-9) > math.cos(0.35))
        ahead_chain = (not held and float((H - C) @ m) > -20.0           # devant le porteur, et sur sa route (elle
                       and (path is None or len(path) < 2                # passera par moi) ; à côté d'une route qui
                            or _seg_dist(np.asarray(path, float), H) < ON_ROUTE))   # s'éloigne : je viens derrière
        if not held and c["left"] < HANDOFF:                    # le porteur dépose seul : conduite normale
            self._say(t, 0)
            return PASS
        if not held and (front or ahead_chain):                 # devant la chaîne (ou porteur qui pousse encore) :
            if self.state in ("glisse",):                       # je m'écarte de sa route, j'attends qu'elle passe,
                self.state = "approche"                         # puis je reviens derrière (Alexandre, 19/12 : la
            self._say(t, 0)                                     # conduite normale m'envoyait devant lui dans le
            if ahead_chain:                                     # couloir, ou le bloquait à l'entrée)
                return self._aside_step(f, H, C, m, path, t)
            # porteur qui pousse encore (il va basculer), moi pas sur sa route : je le suis à distance sur sa trace,
            # sans attendre sur place (F02 g3 20/12 : l'aide attendait, le porteur s'éloignait, radio perdue)
            P = behind(self.ccrumbs, C, -m, FOLLOW_D)
            self._road(P, t)
            fwd, lat = nav.command(f)
            return fwd, lat, nav.rotation(), 0
        if self.state == "detache" and not held and straight:
            self.state = "approche"
        grasp = 0
        if held and self.state != "tient":
            self.state = "tient"
            self._fold_n = 0
            # angle de prise (≈ 0 : face avant) : le dernier relèvement vu aux rayons sémantiques en glissant (W, estimé
            # par le porteur, est à ~10 px près : 30° d'erreur au contact, banc 19/12) ; sinon 0 (pince fermée alignée)
            self.h_off = self._rel_sem if self._rel_sem is not None and t - self._rel_sem_t <= 3 else 0.0
            self.n_join += 1
            if self.t_join is None:
                self.t_join = t
            b.events.append((t, "accroche", int(self.helping)))
        if self.state == "tient" and turn_ahead(path, C, DET_LEN) > TURN_DET and c["left"] > HANDOFF + 60.0:
            self.state = "detache"                             # virage serré devant : lâcher (le porteur tient)
            self._say(t, 3)
            fwd, lat = thrust(vw - back * 0.5, vel, th)
            return fwd, lat, rot, 0
        if self.state == "tient":
            # En main, je ne vois plus le blessé (la pince le rend invisible aux capteurs) et W, estimé par le porteur,
            # est à ~10 px près. Mais la liaison le tient sur ma face de prise : il est à CONTACT px dans la direction
            # cap + h_off. La chaîne est droite quand le porteur est dans cette même direction.
            Cn = C + vw                                         # le porteur ce pas (annonce d'un pas de retard)
            dC = Cn - H
            a_c = math.atan2(dC[1], dC[0])
            bend = _wrap(a_c - (th + self.h_off))               # angle de la chaîne en moi
            dist = float(np.linalg.norm(dC))
            sd = sem_drone(f.sem, _wrap(a_c - th))             # le porteur vu aux rayons (le blessé tenu ne les
            self._sd = None                                     # arrête pas) : distance et direction vraies de la
            if sd is not None:                                  # chaîne ; sinon les deux SLAM (5 à 12 px d'écart)
                dist, a_c = sd[0] + DRONE_EDGE, th + sd[1]
                dC = dist * np.array((math.cos(a_c), math.sin(a_c)))
                bend = _wrap(a_c - (th + self.h_off))
                self._sd = round(sd[0], 1)
            k = dC / (float(np.linalg.norm(dC)) + 1e-9)
            # Virage : la chaîne suit la trace du porteur. Ma place est sur cette trace, CONTACT px derrière le point
            # où passe le blessé ; ma face de prise tournée le long de la trace. En ligne droite : loi d'axe ci-dessous.
            curve = False
            if len(self.ccrumbs) >= 4:
                Wt = behind(self.ccrumbs, Cn, -k, LINK_C)
                Pt = behind(self.ccrumbs, Cn, -k, LINK_C + CONTACT)
                g = Wt - Pt
                g = g / (float(np.linalg.norm(g)) + 1e-9)
                curve = abs(_wrap(math.atan2(g[1], g[0]) - a_c)) > CURVE
            if curve:
                bend = _wrap(math.atan2(g[1], g[0]) - (th + self.h_off))
            fold = FOLD_CURVE if curve else FOLD
            if ((abs(bend) > fold or dist < FOLD_D - (6.0 if curve else 0.0) or self.folded(c, FOLDED[1]))
                    and c["left"] > HANDOFF + 60.0):
                self._fold_n += 1
            else:
                self._fold_n = 0
            if self._fold_n >= FOLD_N:
                self.state = "detache"                         # chaîne pliée : lâcher, revenir derrière, raccrocher
                self.n_fold += 1
                b.events.append((t, "chaîne pliée", int(self.helping)))
                self._say(t, 3)
                fwd, lat = thrust(vw - back * 0.5, vel, th)
                return fwd, lat, 0.0, 0
            self._say(t, 2)
            tense = float(np.clip((dist - TENSE[0] + (8.0 if curve else 0.0)) / (TENSE[1] - TENSE[0]), -1.0, 1.0))
            back_off = k * min(tense, 0.0) * BACK_K             # chaîne tassée (le porteur freine) : je recule, sinon
            tense = max(tense, 0.0)                             # mon élan la plie en V (F02 g7 20/12 : 4 pliées)
            if curve:
                e = Pt - H
                corr = PATH_K * e
                nc = float(np.linalg.norm(corr))
                if nc > PATH_MAX:
                    corr = corr * PATH_MAX / nc
                u = g * max(math.cos(bend), 0.0) ** 2 * tense + back_off + corr + self._wall_push(f, th, th + self.h_off)
                nu = float(np.linalg.norm(u))
                if nu > 1.0:
                    u = u / nu
                fwd, lat = to_body(u, th)
                rot = float(np.clip(2.0 * bend, -1.0, 1.0))
                self.dbg = ("virage", self._sd, round(math.degrees(bend)), round(dist), np.round(u, 2).tolist(), round(rot, 2))
                return fwd, lat, rot, 1
            lever = np.array((math.cos(th + self.h_off), math.sin(th + self.h_off)))
            cb = math.cos(bend)
            side = lever - cb * k                               # écart de mon levier à l'axe, en travers
            # Pousser moins que le porteur ne tire : chaîne tendue (porteur à ~2 x CONTACT de moi). Trop poussée, elle
            # se tasse en V (porteur et aide côte à côte, contacts : MapPortage01 g11, 13 pv perdus).
            u = k * max(cb, 0.0) ** 2 * tense - AXIS_K * CONTACT * side   # dans l'axe (moins si de biais) et me
            u = u + back_off + self._wall_push(f, th, th + self.h_off)   # redresser la chaîne, loin des murs
            nu = float(np.linalg.norm(u))
            if nu > 1.0:
                u = u / nu
            fwd, lat = to_body(u, th)
            # Pousser une charge accrochée par le nez est instable (caddie poussé par une corde) : je garde ma face
            # de prise tournée vers le porteur, la poussée passe par la liaison.
            rot = float(np.clip(2.0 * bend, -1.0, 1.0))
            self.dbg = (self._sd, round(math.degrees(th)), round(math.degrees(self.h_off)), round(math.degrees(bend)),
                        round(dist), np.round(u, 2).tolist(), round(rot, 2))
            return fwd, lat, rot, 1
        if self.state in ("approche", "detache"):
            P = behind(self.crumbs, W, back, WAIT if self.state == "approche" else WAIT + 20.0)
            e = P - H
            if float(np.linalg.norm(e)) > FAR or not self._sight(H, P):   # loin ou derrière un mur : par la route
                self._road(P, t)                                     # (tout droit : coincée contre les murs, F02 g7)
                self._say(t, 0 if self.state == "approche" else 3)
                fwd, lat = nav.command(f)
                return fwd, lat, nav.rotation(), 0
            v_des = vw + e * 0.15
            dv = v_des - vw
            n = float(np.linalg.norm(dv))
            if n > V_JOIN:
                v_des = vw + dv * V_JOIN / n
            if (self.state == "approche" and float(np.linalg.norm(e)) < 15.0
                    and float(np.linalg.norm(vel - vw)) < 1.5 and straight):
                self.state, self._t_slide = "glisse", t
            self._say(t, 0 if self.state == "approche" else 3)
            u = push_default(v_des, vel, False)
            u = secure_default(u, vel, th, f.lidar, f.angles, None, False)
            fwd, lat = to_body(u, th)
            return fwd, lat, rot, 0
        # glisse : contact en douceur par l'arrière, dans l'axe de la route derrière le blessé, nez face à lui
        ax = -m                                              # derrière le blessé, sur la route qu'il vient de faire
        if len(self.crumbs) >= 4:                            # (sa trace : à la sortie d'un virage, la route au porteur
            q = behind(self.crumbs, W, back, CONTACT) - W    # n'est plus celle du blessé)
            if float(np.linalg.norm(q)) > 10.0:
                ax = q / float(np.linalg.norm(q))
        P = W + ax * CONTACT
        e = P - H
        n = float(np.linalg.norm(e))
        dW = W - H
        rel = _wrap(math.atan2(dW[1], dW[0]) - th)
        sb = sem_bearing(f.sem, rel, float(np.linalg.norm(dW)), carried=True)   # le rayon du pas (handling)
        if sb is not None:
            rel = sb
            rot = float(np.clip(1.5 * rel, -1, 1))
            self._rel_sem, self._rel_sem_t = rel, t
        err = abs(rel)
        off_axis = abs(float((H - W) @ np.array((-ax[1], ax[0]))))
        ok = err < GRASP_ALIGN and off_axis < AXIS_TOL and not self.folded(c, FOLDED[0])
        if ok:
            v_des = vw + e / (n + 1e-9) * min(SLIDE + 0.08 * n, 3.0)
        else:                                                # pas aligné : se placer dans l'axe à distance, sans toucher
            Q = W + ax * (CONTACT + 14.0)
            v_des = vw + (Q - H) * 0.15
        grasp = int(float(np.linalg.norm(dW)) < 45.0 and ok)
        if t - self._t_slide > SLIDE_MAX:
            self.state = "approche"
        self._say(t, 1)
        fwd, lat = thrust(v_des, vel, th)
        return fwd, lat, rot, grasp

