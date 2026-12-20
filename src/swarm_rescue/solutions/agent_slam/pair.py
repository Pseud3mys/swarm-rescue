"""Portage à deux (binôme) : une aide au repos (IDLE ou RETURN) saisit par l'arrière le blessé d'un porteur proche, en
mouvement, et pousse ; près de la fin, le porteur (devant) lâche et s'écarte, l'aide finit la dépose. Option
`config.PAIR` (variable SLAM_PAIR, active par défaut, SLAM_PAIR=0 la coupe). Plan : conception/portage_deux_drones_plan_2026-12-18.md (§ 8),
banc : perf/portage2/pair_bench.py (mêmes lois).

Règles (choix d'Alexandre, 19/12) :
  - le côté libre du blessé doit être derrière : le porteur porte en REMORQUE tant qu'il a une aide (Hand.pair_hold :
    pas de bascule vers devant ; s'il porte déjà devant, il retourne le blessé derrière dès que la place le permet) ;
  - l'aide préférée est celle déjà DERRIÈRE le porteur (la file des drones qui rentrent) ; une aide devant s'écarte de
    la route, laisse passer la chaîne et revient par derrière ;
  - mission de basse priorité : seulement un drone IDLE ou RETURN, main libre, radio directe avec le porteur
    (balise entendue, < RADIO px), jamais en zone sans radio ; elle s'arrête si la radio tombe ;
  - jamais les deux ne lâchent : l'aide ne lâche (demi-tour, chaîne pliée) que si le porteur tient encore ; à la fin
    le porteur lâche et l'aide finit avec la main normale (le porteur lâche aussi si l'aide qui tenait vient de se
    retirer : jamais deux drones sur le même blessé) ;
  - virages : l'aide reste accrochée et suit la trace du porteur (Alexandre, 20/12).

Radio (flux « etat », relayé mais de courte durée de vie) :
  - porteur, clé ("binome",) : (t, x, y, vx, vy, wx, wy, reste, cx, cy, aide choisie, route courte) ; repère du porteur ;
  - aide,    clé ("aide",)   : (t, porteur, derrière 0/1, eta, état) ; état 0 approche, 1 glisse, 2 tient, 3 détachée.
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

RADIO = 250.0             # px : balise du porteur entendue directement et plus près que ça
TTL = 4                   # pas : durée de vie d'une annonce (relais inutiles)
FRESH = 3                 # pas : annonce encore valable
OFFER_EVERY = 4
PICK_KEEP = 12            # pas : l'aide choisie reste choisie tant qu'elle a parlé depuis moins que ça
MIN_LEFT = 300.0          # px de route restante au porteur : en deçà, pas de nouvelle aide
HANDOFF = 110.0           # px de route restante : le porteur (devant) lâche, l'aide finit
LATE = HANDOFF + 150.0    # px : l'aide n'accroche plus en deçà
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
QUEUE_W = 40.0            # px : un autre porteur à moins de ça de la ligne moi -> mon porteur, et plus près ...
QUEUE_N = 25              # ... autant de pas de suite : je suis derrière une autre chaîne, j'arrête d'aider celle-là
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
        self.offers: dict = {}          # aide -> (t, porteur, derrière, eta, état)
        self.partner = None             # porteur : l'aide choisie
        self.helping = None             # aide : le porteur aidé
        self.state = None               # aide : approche, glisse, tient, detache
        self.crumbs: list = []
        self.ccrumbs: list = []         # aide : trace du porteur
        self._t_slide = 0
        self._w_last = None
        self.h_off = 0.0                # aide : angle de prise (blessé / nez) figé à la saisie
        self._rel_sem, self._rel_sem_t = None, -10 ** 9   # aide : dernier relèvement du blessé vu aux rayons
        self._offer_t = -10 ** 9
        self.log: list = []             # (pas, événement) : mesure
        self.n_join = 0
        self.n_fold = 0
        self._aside, self._aside_t = None, -10 ** 9
        self._goal, self._goal_t = np.zeros(2), -1
        self._queue_n = 0               # aide : pas de suite derrière une autre chaîne (file de couloir)
        self._fold_n = 0
        self.t_join = None
        self._hold_t, self._hold_who = -10 ** 9, None   # porteur : dernier pas où mon aide tenait, et elle
        self._pub = False               # porteur : mon état est publié (à retirer en fin de portage)
        self._last_left = 1e9           # aide : dernière route restante entendue du porteur

    # ------------------------------------------------------------------ radio
    def heard_carrier(self, it) -> None:
        if it.data is None:
            self.carriers.pop(it.origin, None)
            return
        t, x, y, vx, vy, wx, wy, left, cx, cy, partner, pts = it.data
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
                self._carrier_end(t)
            if self._pub:                                      # fin de portage (posé, lâché) : je le dis, l'aide
                b.net.publish("etat", ("binome",), None, t=t, ttl=TTL)   # ne m'attend pas jusqu'à LOST
                self._pub = False
            return
        left = h._route_left()[0] if nav.path is not None else 1e9
        offers = {o: v for o, v in self.offers.items() if t - int(v[0]) <= PICK_KEEP and v[1] == b.me}
        if self.partner is not None and self.partner not in offers:
            self.log.append((t, f"aide {self.partner} perdue"))
            self.partner = None
        if self.partner is None and offers and left > MIN_LEFT and f.comm_ok:
            self.partner = min(offers, key=lambda o: (not offers[o][2], offers[o][3]))
            self.log.append((t, f"aide {self.partner} choisie"))
        holding = self.partner is not None and int(offers[self.partner][4]) == 2
        if holding:
            self._hold_t, self._hold_who = t, self.partner
        gone = (self._hold_who is not None and self._hold_who not in self.offers
                and t - self._hold_t <= PICK_KEEP)              # elle tenait, puis s'est retirée (relais vu par elle)
        if self.partner is not None and not holding and left < LATE:   # elle n'accrochera plus : je redeviens seul
            self.log.append((t, f"aide {self.partner} trop tard"))      # assez tôt pour basculer le blessé devant
            self._carrier_end(t)                                          # avant le centre (pas devant lui)
        nav.pair = holding
        h.pair_hold = self.partner is not None and left > HANDOFF
        if (holding or gone) and left < HANDOFF and h.handoff is None:
            # (ou elle tenait il y a peu : à la fin, elle peut se retirer un pas avant que je ne voie HANDOFF ; sans
            # lâcher, nous tenions tous deux le même blessé devant le centre, 1800 pas : F02 g7 20/12)
            h.hand_off(t)                                      # je lâche (devant), l'aide finit
            self.log.append((t, "lâché pour l'aide"))
        pose = nav.pose
        w = nav.load.center(nav.pos, pose.theta) if nav.load is not None else h.load()
        tgt = h.target
        pts = route_points(nav.path, nav.pos)[:10]
        b.net.publish("etat", ("binome",), (t, float(nav.pos[0]), float(nav.pos[1]), float(pose.vx), float(pose.vy),
                                            float(w[0]), float(w[1]), float(left),
                                            None if tgt is None else float(tgt[0]), None if tgt is None else float(tgt[1]),
                                            self.partner, tuple((float(p[0]), float(p[1])) for p in pts)),
                      t=t, ttl=TTL)
        self._pub = True

    def _carrier_end(self, t) -> None:
        h = self.body.hand
        self.partner = None
        self._hold_who = None
        h.pair_hold = False
        self.body.nav.pair = False

    # ------------------------------------------------------------------ aide : offre
    def eligible(self, f) -> bool:
        b = self.body
        return (b.kind in (IDLE, RETURN) and not f.carrying and b.hand.state in ("idle", "fini", "echec")
                and f.comm_ok and b.nav.pose is not None and bool(self.carriers))

    def _direct(self, origin, t, pos) -> bool:
        bc = self.body.net.beacons.get(origin)
        c = self.carriers.get(origin)
        return (bc is not None and t - bc.t <= FRESH and c is not None and t - c["t"] <= FRESH
                and float(np.linalg.norm(c["pos"] - pos)) < RADIO)

    def offer(self, f) -> None:
        """Drone au repos : une offre au porteur le plus proche entendu en direct (derrière lui ou pas, eta)."""
        b, t, pos = self.body, f.t, self.body.nav.pos
        if t - self._offer_t < OFFER_EVERY:
            return
        best = None
        for o, c in self.carriers.items():
            if (not self._direct(o, t, pos) or c["left"] < MIN_LEFT
                    or float(np.linalg.norm(c["pos"] - pos)) > RADIO_OFFER):
                continue
            if c["partner"] is not None and c["partner"] != b.me:
                continue
            dC = float(np.linalg.norm(c["pos"] - pos))
            seg = np.asarray([pos, c["pos"]], float)
            if any(o2 != o and t - c2["t"] <= FRESH and float(np.linalg.norm(c2["pos"] - pos)) < dC
                   and _seg_dist(seg, c2["pos"]) < QUEUE_W for o2, c2 in self.carriers.items()):
                continue                                        # un autre porteur entre lui et moi : pas lui
            m = route_dir(c["path"], c["pos"])
            behind_ = m is not None and float((pos - c["pos"]) @ m) < -20.0
            eta = float(np.linalg.norm(c["w"] - pos)) / 4.0 + (0.0 if behind_ else 60.0)
            if best is None or (not behind_, eta) < (not best[1], best[2]):
                best = (o, behind_, eta)
        if best is None or (b.budget is not None and b.nav.path is not None and b.budget.must_go_home(b, t)):
            return
        self._offer_t = t
        b.net.publish("etat", ("aide",), (t, best[0], int(best[1]), float(best[2]), 0), t=t, ttl=TTL)
        c = self.carriers[best[0]]
        if c["partner"] == b.me:                              # choisie : on y va
            self.helping, self.state = best[0], "approche"
            self.crumbs, self._w_last, self.ccrumbs = [], None, []
            self.log.append((t, f"aide le porteur {best[0]}"))
            b.events.append((t, "aide", int(best[0])))

    # ------------------------------------------------------------------ aide : conduite
    def _queued(self, t, H, c) -> bool:
        """Un autre porteur entendu est entre mon porteur et moi, sur la ligne (à QUEUE_W px près), QUEUE_N pas de suite."""
        C = c["pos"]
        dC = float(np.linalg.norm(C - H))
        seg = np.asarray([H, C], float)
        between = any(o != self.helping and t - c2["t"] <= FRESH and float(np.linalg.norm(c2["pos"] - H)) < dC
                      and _seg_dist(seg, c2["pos"]) < QUEUE_W for o, c2 in self.carriers.items())
        self._queue_n = self._queue_n + 1 if between else 0
        return self._queue_n >= QUEUE_N

    def _sight(self, a, b) -> bool:
        """Segment a -> b libre (grille de route, 10 px des murs)."""
        pl = self.body.nav.planner
        n = max(2, int(float(np.linalg.norm(b - a)) / 12.0))
        return all(_free(pl, a + (b - a) * (i / n), 10.0) for i in range(1, n))

    def _aside_step(self, f, H, C, m, path, t):
        """Aide devant la chaîne : une place hors de sa route (à ASIDE_CLEAR px au moins de la route, dégagée des murs,
        connue), la plus proche, plutôt pas plus loin devant ; j'y vais et j'y attends que la chaîne passe."""
        nav = self.body.nav
        pl = nav.planner
        P = np.asarray(path, float) if path is not None and len(path) >= 2 else np.asarray([C, C + m * 200.0], float)
        if self._aside is None or t - self._aside_t >= 10 or _seg_dist(P, self._aside) < ASIDE_CLEAR:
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
            self._aside, self._aside_t = best, t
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

    def _say(self, t, code) -> None:
        self.body.net.publish("etat", ("aide",), (t, self.helping, 1, 0.0, code), t=t, ttl=TTL)

    def stop_helping(self, t, why) -> None:
        self.log.append((t, f"fin d'aide ({why})"))
        self.body.events.append((t, "fin aide", why))
        self.body.net.publish("etat", ("aide",), None, t=t, ttl=TTL)
        self.helping, self.state = None, None
        self._queue_n = 0
        self._last_left = 1e9
        self.body.nav.request_replan(t)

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
        fresh = c is not None and t - c["t"] <= LOST
        if c is not None:
            self._last_left = c["left"]
        if not fresh or not f.comm_ok or (c is not None and c["partner"] not in (None, b.me) and not held):
            if fresh and f.comm_ok:
                why = "pas choisie"
            elif self._last_left < LATE:                       # il a fini (posé au centre) : plus d'annonce, la
                why = "porteur arrivé"                         # radio n'a pas coupé (F02 20/12 : la plupart des
            elif c is None:                                    # « radio » étaient ça)
                why = "porteur a fini"
            else:
                why = "radio"
            self.stop_helping(t, why)
            return None if not held else (0.0, 0.0, 0.0, 1)    # en main sans porteur : la main reprend (livrer)
        if not held and self._queued(t, H, c):                  # une autre chaîne entre mon porteur et moi (file de
            self.stop_helping(t, "file")                        # couloir) : je ne le rejoindrai pas ; je me
            return None                                         # propose de nouveau (au porteur juste devant moi)
        if held and c["partner"] != b.me and c["partner"] is not None:
            self.stop_helping(t, "autre aide")
            return None
        if held and (c["left"] < HANDOFF or t - c["t"] > FRESH):   # le porteur lâche à la fin : je livre
            self.stop_helping(t, "relais à la fin")
            return None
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
        straight = (turn_ahead(path, C, OK_LEN) < TURN_OK
                    and abs(float(dC @ rd)) / (float(np.linalg.norm(dC)) + 1e-9) > math.cos(0.35))
        late = c["left"] < LATE
        ahead_chain = (not held and float((H - C) @ m) > -20.0           # devant le porteur, et sur sa route (elle
                       and (path is None or len(path) < 2                # passera par moi) ; à côté d'une route qui
                            or _seg_dist(np.asarray(path, float), H) < ON_ROUTE))   # s'éloigne : je viens derrière
        if not held and late:                                   # trop tard pour accrocher : conduite normale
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
            if nav.due(t) or self._goal_t < 0 or float(np.linalg.norm(P - self._goal)) > 40.0:
                nav.replan(t, False)
                nav.set_goal(P, 40.0)
                self._goal, self._goal_t = P.copy(), t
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
            if (abs(bend) > fold or dist < FOLD_D - (6.0 if curve else 0.0)) and c["left"] > HANDOFF + 60.0:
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
                if nav.due(t) or self._goal_t < 0 or float(np.linalg.norm(P - self._goal)) > 40.0:
                    nav.replan(t, False)                             # (tout droit, l'aide restait coincée contre
                    nav.set_goal(P, 40.0)                            # les murs et perdait le porteur : F02 g7,
                    self._goal, self._goal_t = P.copy(), t           # 7 aides sur 8 finies « radio »)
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
            if f.lidar is not None:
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
        ok = err < GRASP_ALIGN and off_axis < AXIS_TOL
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

