"""L'agent : la base (base.py : SLAM, route, conduite) complétée de ce que tout cerveau utilise. Il ne décide rien.

Contenu : main (handling.py), carte sémantique, zones, mémoire partagée (world.py : blessés, drones, centre de
secours, épaves de tous), lecteur des blessés collés, centre de secours vu, maison, détection de blocage, journal. Le cerveau (brains/) choisit la mission ; l'agent l'exécute.

Un pas se fait en deux temps, pour que la radio parte avec une pose à jour (docs/radio.md, § 2) :
    body.sense(frame, reçus)    # SLAM, puis radio reçue et données publiées : dans define_message_for_all
    paquet = body.radio_out(t)  # paquet de ce pas (net.py)
    cmd = body.act(frame)       # cerveau, manœuvres, commande : dans control
    cmd = body.step(frame)      # sense + act, pour un banc à un drone

Cerveau (brains/common.py, BrainBase ; brains/auction.py pour les enchères) : `decide(body, f, pos) -> bool` (True :
une manœuvre de blessé commence ce pas), `on_hand_event(body, t, sorte, donnée)` (la main a saisi, fini, échoué...).
Ordres du cerveau sur la main : `take(piste)`, puis à la saisie `deliver()` (au centre de secours) ou
`drop_at(point, mur)` (relais). Sans ordre à la saisie : livrer. La main (handling.Hand) fait le reste seule.
"""
from __future__ import annotations

import math
import os
import time

import numpy as np

from .base import Navigator
from .brains.common import EndOfGameBudget
from .config import Params
from .gridmap import COV_SEM
from .handling import BUSY, Hand
from .missions import IDLE, RETURN
from .motion import BODY
from .net import Beacon, Net
from .routes import CLEAR_W, ROUTE_EVERY, ROUTE_TTL, DeliveryRoutes, blocking, route_points, spot_lattice, yield_plan
from .semantic import SemanticMap
from .slam import Frame
from .cibles import bouge
from .tracks import FIXED, WOUNDED
from .wallmap import LecteurCarte
from .world import R_EMPTY_FAR, R_EMPTY_SITE, R_TAKEN_SEEN, World, drop_cancelled
from . import diffuse
from . import parking as pk
from . import wfusion as wf
from .zones import KILL_R, NOCOM_BACK, NOCOM_DEPTH, NOCOM_LAT, Zones

# Battement de vie sans radio (Body._beat_step)
BEAT = os.environ.get("SLAM_BEAT", "1") != "0"
BEAT_T = 25             # pas immobile (à BEAT_R près) avant de bouger ; < zones.RED_MUTE_OBS (40) et RED_GLIDE_OBS (40) avec
#                         la marge que met un voisin à voir le déplacement (~6 pas pour BEAT_D à BEAT_V)
BEAT_R = 10.0           # px
BEAT_D = 22.0           # px : déplacement (> cibles.ANCHOR_D = 8 px, moyenne de 6 positions comprise)
BEAT_FREE = 25.0        # px : libre au lidar au-delà du point visé
BEAT_V = 3.0            # px/pas au plus
BEAT_MAX = 20           # pas : un battement qui n'arrive pas s'arrête
BEAT_OK = 12.0          # px : un battement qui m'a déplacé de moins est raté : autre direction aussitôt
BEAT_CLEAR = 35.0       # px : point de battement loin des autres drones vus
RX_WRECK_FORBID = os.environ.get("SLAM_RX_WRECK_FORBID", "0") == "1"
RX_MUTE_FORBID = os.environ.get("SLAM_RX_MUTE_FORBID", "1") == "1"   # orange muet reçu : interdit (1) ou ralentir   # orange d'épave reçu : interdit (1) ou ralentir
_ZDBG = os.environ.get("SLAM_MUTE_DBG") == "1"
ORANGE_ME_R = 30.0      # px : un orange reçu centré à moins de ça de moi est posé sur moi (je suis vivant) : ignoré
BEAT_ALL = os.environ.get("SLAM_BEAT_ALL", "1") != "0"   # avec radio aussi : un observateur SANS radio ne m'entend pas
#                         (M02 g7 : un idle avec radio, vu depuis la zone sans radio, confirmé rouge)
BEAT_RESCUE = 120.0     # px : pas de battement près du centre de secours (on s'y gare ; zones.RESCUE_FREE = 150 : pas d'épave)

SEM_EVERY = 40
FAIL_BAN = 300          # pas : un blessé dont la saisie a échoué est mis de côté autant
EMPTY_N = 8             # place d'un fixe vue vide (le rayon lidar passe au-delà, wfusion.sees_empty) autant de pas de suite : fantôme
MOBILE_N = 15           # idem pour un mobile : place vue vide et aucun blessé vu à moins de GHOST_MOB_CLEAR px, autant de pas
GHOST_T = 600           # pas : un fantôme est mis de côté autant (revu ensuite s'il revient dans une annonce)
GHOST_MOB_T = 200       # pas : idem, blessé mobile introuvable à sa place (il existe encore, ailleurs)
PARK_R = 8.0            # px : garé à moins de ça de sa place (et dans la zone de retour)
PARK_KEEP = 22.0        # px : une fois garé, la place est gardée tant que je suis à moins de ça (et dans la zone)
PARK_HOLD = 6.0         # px : garé, je ne corrige ma position qu'au-delà de ça
PARK_NEAR = 40.0        # px : approche finale directe de la place (sans route)
YIELD_EVERY = 4         # pas entre deux examens de l'écart devant un porteur (routes.yield_plan)
YIELD_V = 2.5           # px/pas au plus pour s'écarter / revenir (le contact coûte 1 pv, quelle que soit la vitesse)
YIELD_HOLD = 10         # pas sans gêne avant de revenir à ma place (une annonce manquée ne fait pas d'aller-retour)
YIELD_NEAR = 200.0      # px du centre des places : au-delà, pas d'écart (base seulement)
YIELD_KEEP = 50.0       # px : écarté, je reste dehors tant qu'une route passe à moins de CLEAR_W + ça de ma place
                        #      (un drone décalé d'une place pour faire de la place à un gênant)
PARK_TOLD_TTL = 30      # pas : place annoncée par un drone écarté (les autres comptent sa place, pas sa position)
PARK_OUT_N = 8          # pas sur ma place hors zone de retour -> place rentrée vers le centre
PARK_NUDGE = 12.0       # px : de combien
SPOT_EVERY = 10         # pas entre deux annonces de ma place (parking.py, règle 2), et à chaque changement
SPOT_TTL = 40           # pas : une annonce de place non renouvelée est périmée


class Body:
    def __init__(self, size_area, brain=None, t_limit=None, params: Params | None = None, side="devant",
                 turn="arrivee", me: int = 0, wall_limit=None):
        self.me = me
        self.nav = Navigator(size_area, params, controller=os.environ.get("SLAM_CTL") or "pilotes")
        self.p, self.slam = self.nav.p, self.nav.slam
        self.hand = Hand(self.nav, side, turn)     # seul maître de la saisie et de la dépose (handling.py)
        self.t = 0                        # pas courant (posé en tête de sense)
        self.zfield = None                # zones diffusées en pixels (diffuse.py), créées au 1er pas
        self._spot = None                 # où je me tiens en témoin (zones.watch_spot)
        self._beat = None                 # battement de vie en cours (sans radio) : {pt, t0}
        self._still_a = None              # (position, pas) : début de mon immobilité sans radio
        self._beat_fail: list = []        # points de battement pas atteints (bloqué) : on en essaie un autre
        self._sus_seen: set = set()       # bulles et épaves confirmées déjà prises en compte (_watch_zones)
        self.brain = brain
        self.t_limit = t_limit
        self.budget = EndOfGameBudget(t_limit, wall_limit)            # fin de partie (brains/common.py)
        self.home = None
        self.rescue = None            # centre de secours vu (moyenne des points vus)
        self.kind = IDLE              # mission en cours, posée par le cerveau (missions.py)
        self.blacklist: list = []     # (point, jusqu'au pas)
        self._empty: list = []        # (place d'un blessé annoncé, pas de suite vue vide) : _ghosts
        self._progress = (0, None)    # (pas, position) : détection de blocage
        self.events: list = []        # (pas, quoi, détail) : journal de mission
        self.reader = LecteurCarte()  # noms des blessés collés vus (track.msg)
        self.read_walls = False       # lecteur actif (coût : ~3 scans virtuels par lecture)
        self.sem = SemanticMap(self.p, me=me, origin=self.slam.grid.origin)   # passages, régions : tous les SEM_EVERY pas
        self.sem.base = self._base_point                     # base : racine du graphe des régions
        self.zones = Zones(self.sem)                         # zones sans radio / GPS, épaves, soupçons (zones.py)
        self.zones.vie = self.slam.cibles.vie                # état de vie des pistes (SLAM_CIBLES=2 : chaîne orange / rouge)
        self.sem.zone_gates = self.zones.known               # bords de zone : ceux de zones.py (miens + reçus)
        self.sem_ms: list = []
        self._pose = None
        self._sensed = None           # pas du dernier sense()
        self.net = Net(me)                                   # com de bas niveau (net.py)
        self.world = World(me)                               # mémoire partagée (world.py)
        self.world.on_absent = self._on_absent               # Absent (miens + reçus) : mes pistes, ma cible
        self.zones.missing = self.world.mute                 # drones sans nouvelle : épave possible confirmée
        self.zones.news = lambda o: self.world.drones.get(o, (-1,))[0]   # dernière nouvelle relayée d'un drone
        self.zones.alive = self.world.alive_at               # preuve de vie relayée (drone annoncé là)
        self.zones.remote = self.world                       # passages et soupçons reçus des autres (world.py)
        self.zones.body_visited = self.slam.body_visited     # couverture COV_BODY (mienne + reçue) : soupçons levés
        self.sem.cov = lambda: self.slam.cov_cls             # COV_BODY -> « hors zone » des étiquettes de région
        self._wire_net()
        self.comm_ms: list = []
        self._carrying = False
        self._home_starts: dict = {}                                  # origine -> position de départ (zone de retour)
        self._park_spot = None                                        # place de parking adaptative choisie
        self.parked = False                                           # garé sur sa place, dans la zone de retour
        self._park_out = 0                                            # pas sur ma place mais hors zone de retour
        self._spot_nudge: dict = {}                                   # place (arrondie) -> décalage vers le centre
        self._in_return = None                                        # dans la zone de retour (Frame.in_return)
        self._spot_heard: dict = {}                                   # autre -> (pas, sa place, sa distance) (parking.py)
        self._spot_pub = None                                         # (pas, place) de ma dernière annonce de place
        self._spot_t0 = (0, 0.0)                                      # (pas, distance) quand j'ai pris ma place
        self._n_open_seen = 0                                         # ouvertures de mon SLAM déjà vues (_radio_in)
        self.routes = DeliveryRoutes()                                # routes de porteurs entendues (routes.py)
        self._route_pub = -10 ** 9                                    # pas de ma dernière annonce de route (porteur)
        self._route_on = False                                        # j'ai une route annoncée en cours
        self._yield = None                                            # point d'écart (laisser passer un porteur)
        self._yield_home = None                                       # où revenir après l'écart (ma place, ou là où j'étais)
        self._yield_ok_t = -10 ** 9                                   # dernier pas où l'écart était encore nécessaire
        self._yield_pub = -10 ** 9                                    # pas de ma dernière annonce « ma place » (écarté)
        self._park_told: dict = {}                                    # drone écarté -> (pas, sa place dans mon repère)
        self._yield_back = None                                       # écart fini : point où je reviens (tout droit)

    @property
    def goal(self):
        return self.nav.goal

    @property
    def time_ms(self):
        return self.nav.time_ms

    @property
    def wounded(self):
        """Blessés à prendre : mes pistes de blessés au sol (perdues de vue comprises), sauf ceux que j'ai posés exprès
        (tag : relais, mur). Celui que je porte n'est plus une piste."""
        return [q for q in self.slam.tracker.tracks if q.kind == WOUNDED and q.tag is None]

    # ------------------------------------------------------------------ un pas
    def step(self, f: Frame):
        """-> (avant, latéral, rotation, pince)"""
        self.sense(f)
        return self.act(f)

    def sense(self, f: Frame, received=None):
        """SLAM du pas (une fois par pas), puis radio : paquets reçus (ceux du pas précédent), mes données publiées."""
        if self._sensed == f.t:
            return self._pose
        self._sensed = f.t
        self.t = f.t
        self._carrying = f.carrying
        self._in_return = f.in_return
        self.budget.observe(f.t, f.wall_s)
        self._pose = self.nav.update(f)
        if self._pose is not None and self.home is None:
            self.home = self.nav.pos.copy()
            self._home_starts[self.me] = self.home.copy()
        if self._pose is not None:
            t0 = time.perf_counter()
            self._radio_in(f.t, received or ())
            self.comm_ms.append(1e3 * (time.perf_counter() - t0))
        return self._pose

    def _ghosts(self, f, pos) -> None:
        """Blessé annoncé que je ne suis pas en train de voir, dont la place est vide : Absent dit à tous, et mis de
        côté chez moi (blacklist). Fixe : sa place vue vide de loin (tous les rayons du cône, EMPTY_N pas) ->
        Absent « empty_far » (n'annule que les fixes). Mobile ou pas classé (prudence : il a pu partir, il existe
        encore) : sur sa place, aucun blessé vu autour (MOBILE_N pas) -> Absent « empty_site » (son ancienne place
        est vide, il sera revu ailleurs). Mes pistes touchées tombent par l'Absent (World.apply_absent)."""
        if f.lidar is None:
            self._empty = []
            return
        t = f.t
        tr = self.slam.tracker
        seen = [q.at(t) for q in tr.tracks if q.kind == WOUNDED and not q.lost and t - q.t < 5]
        r = np.where(np.isfinite(f.lidar), f.lidar, 1e4)
        a = f.angles + self.nav.pose.theta
        cnt = []
        for w in self.world.wounded(tr.tracks, t):
            if self.banned(w.pos, t):
                continue
            if w.mine is not None and not w.mine.lost:
                continue
            d = float(np.linalg.norm(w.pos - pos))
            fixed = w.cat == FIXED
            if d >= wf.GHOST_R:         # place vue vide au lidar (ligne de vue), assez près pour ne pas la rater
                continue
            clear = wf.GHOST_MOB_CLEAR if not fixed else 40.0
            empty = (wf.sees_empty(r, a, pos, w.pos, wf.WOUNDED_R)
                     and not any(np.linalg.norm(p - w.pos) < clear for p in seen))
            need = EMPTY_N if fixed else MOBILE_N
            if not empty:
                continue
            n = 1 + next((c[1] for c in self._empty if np.linalg.norm(c[0] - w.pos) < 30.0), 0)
            if n < need:
                cnt.append((w.pos.copy(), n))
                continue
            self.blacklist.append((w.pos.copy(), t + (GHOST_T if fixed else GHOST_MOB_T)))
            self.events.append((t, "fantôme", np.round(w.pos).astype(int).tolist()))
            if fixed:
                self.world.apply_absent(t, w.pos, R_EMPTY_FAR, "empty_far")
            else:
                self.world.apply_absent(t, w.pos, R_EMPTY_SITE, "empty_site")
        self._empty = cnt

    def _on_absent(self, a) -> None:
        """Un Absent (le mien ou reçu, World._absent) : mes pistes qu'il annule tombent (même règle que la mémoire
        partagée) ; s'il touche ma cible de blessé, je redécide tout de suite ; s'il touche le blessé que j'approche
        (vu avant lui), l'approche est coupée (c'est celui d'un autre, ou il n'est plus là)."""
        t_a, x, y, r, kind = a
        tr = self.slam.tracker
        gone = drop_cancelled(tr.tracks, a)
        if gone:
            ids = {id(q) for q in gone}
            tr.tracks = [q for q in tr.tracks if id(q) not in ids]
        if self.kind == "wounded" and self.goal is not None and math.hypot(self.goal[0] - x, self.goal[1] - y) < r:
            self.request_replan()
        self.hand.forget(gone)

    # ------------------------------------------------------------------ radio (net.py)
    def _wire_net(self) -> None:
        """Qui reçoit quoi (net.subscribe), dans l'ordre : 0 SLAM, 1 mémoire partagée, 2 sémantique, 3 crochets de
        l'agent ; le reste (canal du cerveau) va à on_item."""
        net, w = self.net, self.world
        net.subscribe(("sub",), self.slam.comm_in, priority=0)
        net.subscribe(("pose",), self.slam.comm_in, priority=0)
        for k in ("drone", "w_pres", "w_abs", "secours", "epave", "porte", "soupcons", "oranges", "home", "closed", "opening"):
            net.subscribe((k,), lambda it: w.comm_in(it, self.slam), priority=1)
        ready = lambda: self.sem.origin is not None
        for k in ("bloc", "zcell", "reg"):
            net.subscribe((k,), lambda it: self.sem.comm_in(it, self.slam), ready=ready, priority=2)
        net.subscribe(("opening",), self._heard_opening, priority=2)
        net.subscribe(("route",), self._heard_route, priority=2)
        net.subscribe(("park",), self._heard_park, priority=2)
        net.subscribe(("spot",), self._heard_spot, priority=2)
        net.default_handler = self.on_item

    def _heard_opening(self, it) -> None:
        """Ouverture vue par un autre : les blocs sémantiques touchés seront redécrits (ordre (open_t, ...))."""
        x, y, _ = it.data
        self.sem.note_opening(int(it.t), self.slam.to_mine(it.origin, (x, y)))

    def _heard_park(self, it) -> None:
        """Drone écarté pour un porteur : sa place (il y revient). None : revenu."""
        if it.data is None:
            self._park_told.pop(it.origin, None)
            return
        p = self.slam.to_mine(it.origin, it.data)
        self._park_told[it.origin] = (int(it.t), np.array((float(p[0]), float(p[1]))))

    def _base_point(self):
        """Point de départ du graphe des régions : entre le centre de secours (dès qu'il est vu, par n'importe quel
        drone) et le centre de la zone de retour (les places de départ de tous) ; à défaut, ma place de départ."""
        pts = []
        if self.rescue is not None:
            pts.append(np.asarray(self.rescue, float)[:2])
        box = self._return_box()
        if box is not None:
            pts.append((box[0] + box[1])[:2] / 2.0)
        if pts:
            return np.mean(pts, axis=0)
        return None if self.home is None else np.asarray(self.home, float)[:2]

    def _return_box(self):
        """Boîte (min, max) des places de départ = la zone de retour (routes.py) ; None tant qu'on n'en connaît pas."""
        if not self._home_starts:
            return None
        P = np.asarray(list(self._home_starts.values()), float)
        return P.min(axis=0), P.max(axis=0)

    def _heard_route(self, it) -> None:
        """Route annoncée par un porteur (routes.py) : gardée dans mon repère. None : il n'en a plus."""
        if it.data is None:
            self.routes.hear(it.origin, int(it.t), [])
            return
        _, pts = it.data
        mine = [tuple(float(v) for v in self.slam.to_mine(it.origin, p)) for p in pts]
        self.routes.hear(it.origin, int(it.t), mine)

    def _announce_route(self, t, pos) -> None:
        """Porteur : début de ma route, tous les ROUTE_EVERY pas (routes.py). Quand je ne porte plus : une annonce vide.
        Elle ne sert, chez les autres, qu'aux drones arrêtés à la base (_yield_check)."""
        if self._carrying:
            if t - self._route_pub < ROUTE_EVERY:
                return
            pts = route_points(self.nav.path, pos)
            end = self.rescue if self.rescue is not None else self.home
            if len(pts) < 2 and end is not None:
                pts = [(float(pos[0]), float(pos[1])), (float(end[0]), float(end[1]))]
            if len(pts) < 2:
                return
            self._route_pub, self._route_on = t, True
            self.net.publish("etat", ("route",), (t, tuple(pts)), t=t, ttl=ROUTE_TTL)
        elif self._route_on:
            self._route_on = False
            self.net.publish("etat", ("route",), None, t=t, ttl=ROUTE_TTL)

    def _radio_in(self, t, received) -> None:
        net = self.net
        net.ingest(received, t)
        for s in net.heard:                                # voisins entendus : crochet des zones (silences)
            b = net.beacons.get(s)
            if b is not None:                              # balise : SON repère -> le mien (Slam.to_mine, comme tout)
                T = self.slam.offset_at(s, (b.x, b.y))
                c, sn = math.cos(T[2]), math.sin(T[2])
                bx, by = float(b.x), float(b.y)
                bp = (T[0] + c * bx - sn * by, T[1] + sn * bx + c * by)
                self.zones.heard(s, t, bp, (c * b.vx - sn * b.vy, sn * b.vx + c * b.vy),
                                 carrying=b.carrying, gps_ok=b.gps)
                self.slam.cibles.vie.hear(t, s, bp, b.gps, (b.vx, b.vy))   # preuve de vie d'une piste (cibles.py)
        net.dispatch()                                     # données reçues -> modules abonnés (_wire_net)
        homes = self.world.homes()                         # places de départ de tous (« home », partagé)
        for o, p in homes.items():
            if o != self.me:
                self._home_starts[o] = p
        for _, p, _ in self.slam.tracker.taken_now:       # vu porté par un autre là où j'avais sa piste : pris
            self.world.apply_absent(t, p, R_TAKEN_SEEN, "taken")
        tr = self.slam.tracker.tracks
        self.slam.extra_bodies = [w.pos for w in self.world.wounded(tr, t) if w.mine is None]   # cachés dans ma carte
        pos = self.nav.pos
        wrecks = self.zones.confirmed_points()      # épaves confirmées + capsules de glissade
        gps_ok = bool(self._pose.gps_ok) if self._pose is not None else True
        n_open = len(self.slam.openings)
        if n_open != self._n_open_seen:                    # mes ouvertures : partagées, et la sémantique prévenue
            for t_o, mid, _ in self.slam.openings[self._n_open_seen:]:
                self.sem.note_opening(int(t_o), mid)
            self._n_open_seen = n_open
        self.world.note_openings(self.slam.openings)
        self.world.home = self.home
        for st, key, data, *_ in (self.slam.comm_out(t, bool(net.neighbors(t))) + self.sem.comm_out(t)
                                    + self.world.comm_out(t, pos, self.kind, self._carrying, self.slam.tracker.tracks,
                                                          self.rescue, wrecks, self.zones, gps_ok=gps_ok)):
            net.publish(st, key, data, t=t)
        for st, key, data, t_fact in self.world.meta_out():         # horodatés au pas du fait (patron P3)
            net.publish(st, key, data, t=t_fact)
        self.routes.forget_old(t)
        self._announce_route(t, pos)

    def on_item(self, it) -> None:
        """Donnée reçue qui n'est pas de l'étage carte : mémoire partagée (étape 2), canal du cerveau."""
        h = getattr(self.brain, "on_item", None)
        if h is not None:
            h(self, it)

    def radio_out(self, t):
        """Paquet de ce pas (après sense) ; None si la pose n'existe pas encore."""
        if self._pose is None:
            return None
        t0 = time.perf_counter()
        pose = self._pose                                  # Pose 100 % monde (vitesse comprise, Slam.step)
        b = Beacon(t, float(pose.x), float(pose.y), float(pose.vx), float(pose.vy),
                   bool(self._carrying), bool(pose.gps_ok))
        pk = self.net.build(t, b)
        if self.comm_ms:
            self.comm_ms[-1] += 1e3 * (time.perf_counter() - t0)
        return pk

    def act(self, f: Frame):
        """-> (avant, latéral, rotation, pince). Appelle sense() si ce pas n'a pas encore été vu."""
        out = self._act(f)
        if self._pose is None:
            return out
        return self._beat_step(f, self.nav.pos, out)

    # ------------------------------------------------------------------ battement de vie (sans radio)
    def _beat_step(self, f: Frame, pos, out):
        """Sans radio, un drone immobile est indiscernable d'une épave pour ses voisins (zones.py : rouge par
        immobilité, RED_STILL_OBS pas observés à cibles.ANCHOR_D px près). Parties du 2026-12-19 : des vivants sans
        radio restaient 40 à 900 pas sur place (retour bloqué, porteur coincé, témoin contre un mur) et finissaient
        rouges. Preuve de vie (conception § 5.3, P5 « un garé bat ») : immobile à BEAT_R px près depuis BEAT_T pas sans
        radio (avec radio aussi, BEAT_ALL), hors du centre de secours, je me déplace de BEAT_D px vers un point sûr (traversé par un corps de drone, COV_BODY) et j'y reste ;
        l'ancre de mes voisins est rompue."""
        near_rescue = self.rescue is not None and float(np.linalg.norm(pos - self.rescue)) < BEAT_RESCUE
        if not BEAT or (f.comm_ok and not BEAT_ALL) or self.hand.state in BUSY or f.in_return or near_rescue:
            self._beat, self._still_a, self._beat_fail = None, None, []
            return out
        b = self._beat
        if b is not None:
            d = b["pt"] - pos
            n = float(np.linalg.norm(d))
            if n < 4.0 or f.t - b["t0"] > BEAT_MAX:
                moved = float(np.linalg.norm(pos - b["from"]))
                self._beat = None
                if moved < BEAT_OK:                       # bloqué (un voisin, un mur) : autre direction tout de suite
                    self._beat_fail.append(b["pt"])
                    self._still_a = (b["from"], f.t - BEAT_T + 3)
                else:
                    self._beat_fail = []
                    self._still_a = (pos.copy(), f.t)
                return out
            fwd, lat = self.nav.command(f, want=d / n * min(BEAT_V, 0.3 * n + 0.5))
            return fwd, lat, out[2], out[3]
        a = self._still_a
        if a is None or float(np.linalg.norm(pos - a[0])) > BEAT_R:
            self._still_a = (pos.copy(), f.t)
            return out
        if f.t - a[1] < BEAT_T:
            return out
        pt = self._beat_target(f, pos)
        self._still_a = (pos.copy(), f.t)                     # pas de point : on réessaie dans BEAT_T pas
        if pt is None:
            self._beat_fail = []
        else:
            self._beat = dict(pt=pt, t0=f.t, **{"from": pos.copy()})
            self.events.append((f.t, "battement", np.round(pt).astype(int).tolist()))
        return out

    def _beat_target(self, f: Frame, pos):
        """Point à BEAT_D px dans une direction libre au lidar. D'abord un point traversé par un corps de drone (COV_BODY,
        le mien compris : sûr, une KillZone tue à l'entrée), même dans un disque orange (un drone coincé entre des
        disques, MapKill04 g9) mais jamais dans un rouge ; sinon un point hors de tout disque, libre BEAT_FREE px
        au-delà. Le plus dégagé d'abord."""
        if f.lidar is None:
            return None
        r = np.where(np.isfinite(f.lidar), np.asarray(f.lidar, float), 0.0)
        a = np.asarray(f.angles, float) + self.nav.pose.theta
        red = [(x, y, rr) for x, y, rr, c in self.zones.discs if c] + [(x, y, KILL_R) for x, y in self.world.wrecks()]
        bad = red + [(x, y, rr) for x, y, rr, c in self.zones.discs if not c]
        others = [q.at(f.t) for q in self.slam.cibles.drones(f.t)]
        best, key = None, None
        for k in np.argsort(-r):
            if r[k] < BEAT_D + 10.0:
                break
            u = np.array((math.cos(a[k]), math.sin(a[k])))
            pt = pos + BEAT_D * u
            if any(math.hypot(pt[0] - o[0], pt[1] - o[1]) < BEAT_CLEAR for o in others) or any(
                    math.hypot(pt[0] - o[0], pt[1] - o[1]) < 15.0 for o in self._beat_fail):
                continue                                  # un voisin m'y bloquerait (M02 g13 : battement raté)
            safe = bool(self.slam.body_visited(pt, 0))
            if safe:
                ok = not any(math.hypot(pt[0] - x, pt[1] - y) < rr for x, y, rr in red)
            else:
                ok = r[k] >= BEAT_D + BEAT_FREE and not any(math.hypot(pt[0] - x, pt[1] - y) < rr + 10.0
                                                             for x, y, rr in bad)
            if not ok:
                continue
            kk = (safe, float(r[k]))
            if key is None or kk > key:
                best, key = pt, kk
        return best

    def _act(self, f: Frame):
        pose = self.sense(f)
        if pose is None:
            return 0.0, 0.0, 0.0, 0
        pos = self.nav.pos
        self._see_rescue(f, pose, pos)
        self._watch_zones(f, pos)
        if self.read_walls and f.t % 5 == 0:              # blessés collés : lire leur nom dans la carte
            self.reader.step(self.slam.tracker.tracks, f.t, self.slam.render_map(), self.p.lo_occ, pos)
        self._ghosts(f, pos)
        h = self.hand
        if h.state in BUSY or f.carrying:                  # la main pilote (handling.Hand), le cerveau est prévenu
            out = self._hand_step(f, pos)
            if h.state in BUSY:
                return out
            self.nav.clear_goal()                          # main libre : la route et le cerveau reprennent ce pas
        self._stuck(f.t, pos)
        nb = self.zones.nocom_bounce
        if nb is not None and not f.carrying and h.state not in BUSY:    # 1er drone en NoComZone : ressort prévenir
            d = nb["pt"] - pos
            n = math.hypot(float(d[0]), float(d[1]))
            want = d / n * min(6.0, 0.25 * n) if n > 10.0 else np.zeros(2)
            fwd, lat = self.nav.command(f, want=want)
            return fwd, lat, self.nav.rotation(), 0
        W = self.zones.watch
        if W is not None and not f.carrying and h.state not in BUSY:   # témoin d'une zone mortelle : j'y reste
            spot = self.zones.watch_spot(f.t)                            # rangé à droite, il bat (zones.watch_spot)
            if self.kind == "temoin" and self._spot is not None and float(np.linalg.norm(spot - self._spot)) > 5.0:
                self.set_mission("temoin", spot, 40.0)                   # (contre le mur : la case libre la plus proche)
                self._spot = spot
            if self.kind != "temoin":                                    # (zones.py : le plus proche, pas tous)
                self._spot = spot
                if not self.set_mission("temoin", spot, 40.0) and not self.set_mission("temoin", W["pt"], 15.0):
                    self.set_mission("temoin", pos, 15.0) or setattr(self, "kind", "temoin")
                if self.brain is not None and hasattr(self.brain, "suspend"):
                    self.brain.suspend(self, f.t, "temoin")              # ma tâche est libre pour les autres
            if self.nav.due(f.t):
                self.nav.replan(f.t, f.carrying)
        elif self.nav.due(f.t) or self.kind == "temoin":
            if self.kind == "temoin":
                self.go_idle()
            self.nav.replan(f.t, f.carrying)
            if self.brain is not None and self.brain.decide(self, f, pos):
                return self._hand_step(f, pos)
            self._leave_nocom(f, pos)
        if self.kind != RETURN:
            self.parked = False
        self._yield_check(f, pos)
        self._announce_spot(f.t, pos)
        cmd = self._park_drive(f, pos)
        fwd, lat = cmd if cmd is not None else self.nav.command(f)
        return fwd, lat, self.nav.rotation(), int(f.carrying)

    def go_idle(self) -> None:
        """Mission IDLE (missions.py) : rester sur place, sans route ni but. Hors radio, `_leave_nocom` le ramène
        ensuite au dernier point avec radio. Seul endroit où le cerveau pose cette mission."""
        self.kind = IDLE
        self.nav.clear_goal()

    def _leave_nocom(self, f: Frame, pos) -> None:
        """Sans mission (idle, ou garé sans but) et sans radio : je ne reste pas dans une zone sans radio, où un
        drone immobile et muet finit pris pour une épave (zones.py, NOCOM_CONFIRM). Je reviens à mon dernier point
        avec radio : je viens de là, il est atteignable, et là-bas on m'entend."""
        if f.comm_ok or f.carrying or self.hand.state in BUSY:
            return
        if self.kind != IDLE and not (self.kind == RETURN and self.goal is None):
            return
        out = self.zones._ok["radio"]
        if out is None or float(np.linalg.norm(pos - out)) < 20.0:
            return
        if self.set_mission(IDLE, out, 15.0):
            self.events.append((f.t, "sortie sans radio", np.round(out).astype(int).tolist()))

    def _watch_zones(self, f: Frame, pos) -> None:
        """Zones (zones.py) chaque pas ; sémantique tous les SEM_EVERY pas ; zones interdites -> route."""
        z = self.zones
        self.slam.cibles.vie.update(f.t, self.slam.tracker.tracks, self.slam.tracker.carried_now)
        z.rescue_pos = self.rescue
        z.step(f.t, pos, f.comm_ok, f.gps is not None,
               self.slam.cibles.all_drones(), carrying=f.carrying)
        sus = ({("s", o) for o in z.live_suspects}
               | {("d", round(x / 20), round(y / 20), conf) for x, y, _, conf in z.discs}
               | {("w", round(x / 20), round(y / 20)) for x, y in self.world.wrecks()}
               | {("o", round(x / 20), round(y / 20)) for x, y, _ in self.world.oranges(f.t)})
        if sus - self._sus_seen:                           # nouvelle bulle (coupure) ou épave (provisoire ou rouge) :
            self.request_replan()                 # route refaite tout de suite, la bulle est un mur
        self._sus_seen = sus
        if f.t % SEM_EVERY == (4 * self.me) % SEM_EVERY:      # étalé entre drones : pas de pic commun
            t0 = time.perf_counter()
            G = self.slam.render_map()
            self.sem.update(G.L, G.origin, f.t, self.slam.take_dirty(who="sem"))
            self.sem_ms.append(1e3 * (time.perf_counter() - t0))
        reds = [(x, y) for x, y, _, conf in z.discs if conf] + list(self.world.wrecks())
        def _rx(kind):                                                          # oranges reçus (pas sur un rouge connu,
            return [o for o in self.world.oranges(f.t, kind)                   # ni sur moi : c'est moi qu'on a vu
                    if math.hypot(o[0] - pos[0], o[1] - pos[1]) > ORANGE_ME_R  # immobile, je suis vivant)
                    and not any(math.hypot(o[0] - x, o[1] - y) < KILL_R for x, y in reds)]
        rx_mute = [o for o in _rx("muet")                                       # muet : interdit (F02, l'épave cachée),
                   if not z.nocom.heading_into(o[:2], None)]                    # sauf près de la zone sans radio que je
        #                                                                         connais (MapKill04 : 2/4 sauvés sinon)
        rx_wreck = _rx("epave") if RX_WRECK_FORBID else []                     # épave vue par un autre : seulement
        if not RX_MUTE_FORBID:
            rx_mute_slow, rx_mute = rx_mute, []
        else:
            rx_mute_slow = []
        rx = rx_mute + rx_wreck                                                 # ralentir (MapKill04 g9 : 0/4 sauvés,
        slow_only = ([] if RX_WRECK_FORBID else _rx("epave")) + rx_mute_slow  # le passage bouché)
        if _ZDBG and f.t % 50 == 0:
            print("ORDBG", f.t, self.me, "rx", [tuple(round(v) for v in o) for o in rx],
                  "brut", {o: l for o, l in self.world.oranges_rx.items()}, "partage", z.shared)
        self.nav.orange_discs = [(x, y, r) for x, y, r, conf in z.discs if not conf] + rx + slow_only   # ralentir
        discs = ([(x, y, r) for x, y, r, _ in z.discs]                         # confirmées, prudence et soupçons
                 + [(x, y, KILL_R) for x, y in self.world.wrecks()] + rx)
        if diffuse.enabled():                         # zones diffusées (goutte d'eau, murs, passages sûrs) : diffuse.py
            pl = self.nav.planner
            if self.zfield is None:
                self.zfield = diffuse.ZoneField(pl.origin, pl._zone.shape, self.me)
            if self.zfield.update(f.t, discs, pl._mocc, self.slam.cov_cls, z.nocom.cells,
                                  z.known("radio"), (NOCOM_DEPTH, NOCOM_LAT, NOCOM_BACK)):
                pl.set_zone_mask(self.zfield.kill, discs)
            if diffuse.nocom_enabled():
                z.field = self.zfield
        else:
            self.nav.planner.set_zones(discs)

    def _see_rescue(self, f: Frame, pose, pos) -> None:
        if self.rescue is None and self.world.rescue_rx:              # vu par un autre (mémoire partagée)
            self.rescue = self.world.rescue(None)
        pts = [pos + d * np.array((math.cos(pose.theta + a), math.sin(pose.theta + a)))
               for k, d, a, g in (f.sem if f.sem is not None else ()) if k == 2.0 and d > 0]
        if pts:
            q = np.mean(pts, 0)
            self.rescue = q if self.rescue is None else 0.9 * self.rescue + 0.1 * q

    # ------------------------------------------------------------------ outils pour le cerveau
    def _stuck(self, t, pos) -> None:
        if self.nav._lane is not None or self.kind in ("temoin", RETURN, IDLE, "depart"):
            self._progress = (t, pos.copy())               # attente volontaire (couloir S, témoin, maison)
            return
        t0, p0 = self._progress
        if p0 is None or np.linalg.norm(pos - p0) > 15.0:
            self._progress = (t, pos.copy())
        elif t - t0 > 60:
            if self.goal is not None:
                self.blacklist.append((self.goal.copy(), t + 200))
            self.nav.clear_goal()
            self._progress = (t, pos.copy())

    def frontiers(self):
        """Frontières à explorer (frontiers.py) : couche couverture sémantique de la carte (slam.cov_cls >= COV_SEM),
        ombres des blessés présents au sol (libre / perdu / posé) et du centre de secours comptées comme vues."""
        sh = [w.pos for w in self.world.wounded(self.slam.tracker.tracks, self.t)]
        if self.rescue is not None:
            sh.append(self.rescue)
        return self.nav.frontier_pieces(sh, near=(self.slam.cov_cls >= COV_SEM))

    # ------------------------------------------------------------------ la main (handling.Hand)
    def _hand_step(self, f: Frame, pos):
        """Un pas de la main ; ses événements passent au journal et au cerveau."""
        out, evs = self.hand.step(f, self.rescue, self.zones.neigh)
        for kind, data in evs:
            self._on_hand(f.t, pos, kind, data)
        return out

    def _on_hand(self, t, pos, kind, data) -> None:
        """Événement de la main (handling.py, en tête) : journal, mémoire partagée, puis le cerveau. À la saisie (et
        quand une pose au mur ne trouve pas de poste), le cerveau choisit livrer ou poser ; sans ordre : livrer."""
        h = self.hand
        if kind == "grasped":                              # pris : Absent « taken » là où il était, dit à tous
            self.events.append((t, "saisi", np.round(pos).astype(int).tolist()))
            self.world.taken(t, data)
        elif kind == "cut":
            self.events.append((t, "approche coupée", data))
        elif kind == "failed":
            where, log = data
            self.events.append((t, "échec", log))
            if where is not None:
                self.blacklist.append((where, t + FAIL_BAN))
        elif kind == "saved":
            self.events.append((t, "dépose", np.round(pos).astype(int).tolist()))
        elif kind == "posed" and data is not None:         # posé exprès : piste remise au sol par Hand (tag)
            self.events.append((t, "posé", np.round(data).astype(int).tolist()))
        elif kind == "unstick":                            # porteur coincé seul : pilote coupé, décoincement
            self.events.append((t, "décoincement", np.round(data).astype(int).tolist()))
        elif kind == "drop_blocked":
            self.events.append((t, "face dépose bloquée",
                                None if data is None else np.round(data).astype(int).tolist()))
        self._hand_event(t, kind, data)
        if kind in ("grasped", "no_post") and h.state == "tenu":
            self.deliver()

    def _hand_event(self, t, kind, data=None) -> None:
        h = getattr(self.brain, "on_hand_event", None)
        if h is not None:
            h(self, t, kind, data)

    # ordres du cerveau sur la main
    def take(self, track) -> None:
        """Aller saisir ce blessé (piste de tracks.py), tout droit : la main surveille l'approche (handling.py)."""
        self.hand.take(track, self.t, toward=self.rescue if self.rescue is not None else self.home)
        self.kind = "wounded"

    def deliver(self) -> None:
        """Blessé en main : le livrer au centre de secours (la maison tant que le centre n'est pas vu)."""
        h = self.hand
        h.rescue = self.rescue
        h.deliver(self.rescue if self.rescue is not None else self.home, is_rescue=self.rescue is not None)
        self.kind = "rescue"

    def drop_at(self, point, mur: bool = False) -> None:
        """Blessé en main : le poser en `point` (relais ; mur=True : collé au poste de mur le plus proche)."""
        self.hand.drop_at(point, mur)
        self.kind = "pose"

    def request_replan_at(self, t_at: int) -> None:
        """Redécider au plus tard au pas `t_at`."""
        self.nav.request_replan_at(t_at)

    def request_replan(self, delay: int = 0) -> None:
        """Le cerveau / la route redécident dans `delay` pas (au lieu d'écrire nav._last_plan partout)."""
        self.nav.request_replan(self.t, delay)

    def take_ok(self, target, t) -> bool:
        """Approche tout droit permise : pas juste après un abandon, et voie libre (handling.Hand.take_ok)."""
        return self.hand.take_ok(target, t)

    def banned(self, q, t) -> bool:
        return any(u > t and np.linalg.norm(q - b) < 40.0 for b, u in self.blacklist)

    def _home_spots(self) -> list:
        """Places de parking déterministes dans la zone de retour : grille un peu plus espacée que le départ (~45 px au
        lieu de 40 px) DANS l'emprise des places de départ (qui sont dans la zone de retour), sans marge vers
        l'extérieur : une place de coin était à ~28 px du bord et un drone arrêté à 15 px de sa place restait dehors
        (BUGS_OUVERTS F). Garde aux murs statiques (_mocc), indices bornés à la grille. Identique chez tous les drones
        pour l'affectation globale ; une place trouvée hors zone (capteur is_inside_return_area) est rentrée vers le
        centre de PARK_NUDGE px chez moi (_spot_nudge)."""
        pts = [self._home_starts[o] for o in sorted(self._home_starts)]
        if len(pts) <= 1:
            return [np.asarray(self.home, float)]
        P = np.asarray(pts, float)
        x0, y0 = float(P[:, 0].min()), float(P[:, 1].min())
        x1, y1 = float(P[:, 0].max()), float(P[:, 1].max())
        pl = self.nav.planner
        W, H = pl._mocc.shape
        spots = []
        for step in (45.0, 40.0):
            nx = max(1, int(round((x1 - x0) / step)) + 1)
            ny = max(1, int(round((y1 - y0) / step)) + 1)
            xs = np.linspace(x0, x1, nx) if nx > 1 else np.array([0.5 * (x0 + x1)])
            ys = np.linspace(y0, y1, ny) if ny > 1 else np.array([0.5 * (y0 + y1)])
            cand = []
            for x in xs:
                for y in ys:
                    ix, iy = pl.cell((x, y))
                    if 0 <= ix < W and 0 <= iy < H and not pl._mocc[ix, iy] and pl.clear[ix, iy] >= BODY + 5.0:
                        cand.append(np.array((float(x), float(y)), float))
            spots = cand
            if len(spots) >= len(pts):
                break
        for p in pts:                                      # complète avec les places de départ si un mur serre la grille
            if len(spots) >= len(pts):
                break
            if not any(math.hypot(p[0] - s[0], p[1] - s[1]) < 30.0 for s in spots):
                spots.append(np.asarray(p, float))
        return [np.asarray(s, float) for s in (spots or pts)]

    def _nudged(self, s):
        """Place `s` rentrée vers le centre de la zone de départ si elle a été trouvée hors zone de retour."""
        k = (int(round(float(s[0]))), int(round(float(s[1]))))
        off = self._spot_nudge.get(k)
        return np.asarray(s, float) if off is None else np.asarray(s, float) + off

    def _home_group(self, t_now: int, pos, home_c, told: bool = True) -> dict:
        """Drones en train de rentrer / garés près de la zone de retour (radio world.drones + balises zones.neigh).
        Même vue chez tous les drones à portée radio : permet une affectation 1-à-1 sans doublon ni croisement.
        told : un drone écarté pour un porteur compte à sa place (annoncée, `_heard_park`), pas là où il attend."""
        group = {self.me: np.asarray(pos, float)}
        for o, dr in self.world.drones.items():
            if o == self.me or t_now - dr[0] > 60:
                continue
            p = np.array((dr[1], dr[2]), float)
            nb = self.zones.neigh.get(o)
            if nb is not None and nb[0] >= dr[0] and t_now - nb[0] <= 15:
                p = np.asarray(nb[1], float)
            d_home = math.hypot(p[0] - home_c[0], p[1] - home_c[1])
            if dr[3] == RETURN or (dr[3] == IDLE and d_home < 180.0):
                pt = self._park_told.get(o)
                group[o] = pt[1] if told and pt is not None and t_now - pt[0] <= PARK_TOLD_TTL else p
        return group

    def _claims(self, t_now: int, S) -> dict:
        """Places annoncées par les autres (règle 2 de parking.py) : autre -> (indice de place, pas où il l'a prise, sa
        distance à elle alors). Un drone écarté pour un porteur (clé « park ») garde sa place, quoi qu'il arrive."""
        out = {}
        for o, (t, p, t0, d0, _) in self._spot_heard.items():
            if o != self.me and t_now - t <= SPOT_TTL:
                out[o] = (pk.claim_index(S, p), t0, d0)
        for o, (t, p) in self._park_told.items():
            if o != self.me and t_now - t <= PARK_TOLD_TTL:
                j = pk.claim_index(S, p)
                if j is not None:
                    out[o] = (j, -10 ** 9, 0.0)
        return out

    def _spot_where(self, t_now: int) -> dict:
        """Où sont ceux qui annoncent une place (position jointe à l'annonce, au plus SPOT_EVERY pas)."""
        return {o: v[4] for o, v in self._spot_heard.items() if o != self.me and t_now - v[0] <= SPOT_TTL}

    def _heard_spot(self, it) -> None:
        """Place annoncée par un drone qui rentre (parking.py, règle 2). None : il ne rentre plus."""
        if it.data is None:
            self._spot_heard.pop(it.origin, None)
            return
        x, y, t0, d0, px, py = it.data
        p = self.slam.to_mine(it.origin, (x, y))
        q = self.slam.to_mine(it.origin, (px, py))
        self._spot_heard[it.origin] = (int(it.t), np.array((float(p[0]), float(p[1]))), int(t0), float(d0),
                                       np.array((float(q[0]), float(q[1]))))

    def _announce_spot(self, t: int, pos) -> None:
        """Ma place, tous les SPOT_EVERY pas tant que je rentre (ou dès qu'elle change) ; une annonce vide ensuite."""
        spot = self._park_spot if self.kind == RETURN else None
        if spot is None:
            if self._spot_pub is not None:
                self._spot_pub = None
                self.net.publish("etat", ("spot",), None, t=t, ttl=SPOT_TTL)
            return
        if self._spot_pub is not None and t - self._spot_pub[0] < SPOT_EVERY \
                and float(np.linalg.norm(self._spot_pub[1] - spot)) < 1.0:
            return
        self._spot_pub = (t, np.asarray(spot, float).copy())
        data = (float(spot[0]), float(spot[1]), int(self._spot_t0[0]), float(self._spot_t0[1]),
                float(pos[0]), float(pos[1]))                # place, (pas, distance) de la prise, ma position
        self.net.publish("etat", ("spot",), data, t=t, ttl=SPOT_TTL)

    def go_home(self) -> bool:
        """Mission « rentrer » : se garer sur une place de la zone de retour, et y rester (parking.py, aimants).
        - ma place, annoncée par radio : à moi tant que personne ne l'a prise avant moi ; sinon la libre la plus proche ;
        - garé = à moins de PARK_R px de ma place ET dans la zone de retour (capteur officiel is_inside_return_area,
          exactement ce que compte le score), gardé tant que je suis à moins de PARK_KEEP px et dans la zone ;
        - loin de ma place : la route ; à moins de PARK_NEAR px : approche directe (_park_drive, attirée par la place,
          repoussée par les drones proches) ;
        - sur ma place mais hors zone PARK_OUT_N pas : la place est rentrée vers le centre (_spot_nudge).
        Écarté pour un porteur (_yield_check) : ma place ne change pas, j'y reviens ensuite."""
        if self.home is None:
            return False
        pos = self.nav.pos
        if pos is None:
            return self.set_mission(RETURN, self.home, 120.0)
        t_now = self.t
        inside = self._in_return
        if self._yield is not None:                        # écarté pour un porteur : ma place ne change pas
            self.kind = RETURN
            self.nav.clear_goal()
            return True
        self._yield_back = None                            # écart fini : c'est ma place qui me rappelle, pas l'écart
        base = self._home_spots()
        S = np.asarray([self._nudged(b) for b in base], float)
        old = self._park_spot
        cj = pk.claim_index(S, old) if old is not None and self.kind == RETURN else None
        if self.parked and (old is None or float(np.linalg.norm(pos - old)) > PARK_KEEP or inside is False):
            self.parked = False
        claims = self._claims(t_now, S)
        sj = pk.choose(self.me, pos, S, claims, None if cj is None else (cj, *self._spot_t0))
        if sj is None:                                     # aucune place libre : la plus proche de moi
            sj = int(np.argmin(np.linalg.norm(S - pos, axis=1)))
        sw = pk.swap(pos, sj, S, claims, self._spot_where(t_now)) if self.parked and sj == cj else None
        if sw is not None:                                 # garé sur le chemin d'un qui rentre : je prends sa place
            sj, self._spot_t0 = sw[0], (sw[1], sw[2])
            self.parked = False
            self.events.append((t_now, "échange", np.round(S[sj]).astype(int).tolist()))
        elif sj != cj:                                     # nouvelle place : prise maintenant, à cette distance
            self._spot_t0 = (t_now, round(float(np.linalg.norm(pos - S[sj])), 1))
            self.parked = False
            if cj is not None:
                self.events.append((t_now, "place perdue", np.round(S[sj]).astype(int).tolist()))
        spot = S[sj]
        self._park_spot = spot
        d = float(np.linalg.norm(pos - spot))
        if d < PARK_R:
            if inside is False:                            # sur la place mais dehors : la place est mauvaise
                self._park_out += 1
                if self._park_out >= PARK_OUT_N:
                    self._park_out = 0
                    u = S.mean(axis=0) - spot
                    n = float(np.linalg.norm(u))
                    if n > 1.0:
                        k = (int(round(float(base[sj][0]))), int(round(float(base[sj][1]))))
                        self._spot_nudge[k] = self._spot_nudge.get(k, np.zeros(2)) + PARK_NUDGE * u / n
                        self.events.append((t_now, "place hors zone", np.round(spot).astype(int).tolist()))
            else:
                self._park_out = 0
                if not self.parked:
                    self.events.append((t_now, "garé", np.round(pos).astype(int).tolist()))
                self.parked = True
        if d < PARK_NEAR:                                  # approche finale directe (_park_drive), pas de route
            self.kind = RETURN
            self.nav.clear_goal()
            return True
        if self.set_mission(RETURN, spot, 10.0) or self.set_mission(RETURN, spot, 25.0) \
                or self.set_mission(RETURN, self.home, 120.0) or self.set_mission(RETURN, self.home, 250.0):
            return True
        tr = self.slam.traj
        for i in np.linspace(0, len(tr) - 1, num=min(8, len(tr))).astype(int):
            if self.set_mission(RETURN, np.array(tr[i][1:3], float), 60.0):
                return True
        return False

    def _park_drive(self, f, pos):
        """Écarté pour un porteur, garé ou en approche finale de ma place : (avant, latéral) ; None : rien à faire
        (garé sur ma place : le repos de la conduite laisse passer les autres)."""
        tgt = self._yield if self._yield is not None else self._yield_back
        if tgt is not None and not f.carrying and self.goal is None and self.kind in (RETURN, IDLE):
            e = tgt - pos                                  # écart pour un porteur, ou retour : tout droit, doucement
            n = float(np.linalg.norm(e))
            if self._yield is None and n < PARK_R - 3.0:
                self._yield_back = None
            elif n > 2.0:
                return self.nav.command(f, want=e / n * min(YIELD_V, 0.12 * n + 0.3))
            else:
                return None
        spot = self._park_spot
        if self.kind != RETURN or self.goal is not None or spot is None or f.carrying:
            return None
        n = float(np.linalg.norm(spot - pos))
        if n < PARK_HOLD and (self.parked or n < 3.0) or n > PARK_NEAR + 10.0:   # loin : la route (go_home)
            return None
        others = self.slam.cibles.drones(f.t)
        if self.parked and n < PARK_KEEP - 6.0 and any(     # garé et un autre passe tout près : je le laisse me
                bouge(q) and float(np.linalg.norm(q.at(f.t) - pos)) < 40.0     # pousser (repos de la conduite),
                for q in others):                                            # je reviendrai
            return None
        want = pk.magnet(pos, spot, [q.at(f.t) for q in others])
        return self.nav.command(f, want=want, file=False)

    # ------------------------------------------------------------------ laisser passer un porteur (base)
    def _free_pt(self, q) -> bool:
        """Point sans mur pour mon corps (carte des murs fixes de la route). Pas de marge autour du centre de secours :
        une marge de 80 px suffisait à ne laisser aucun point dans le couloir de MapDepose01. Les points de dépose
        des porteurs sont protégés par leur route annoncée (couloir)."""
        pl = self.nav.planner
        ix, iy = pl.cell((float(q[0]), float(q[1])))
        W, H = pl._mocc.shape
        return 0 <= ix < W and 0 <= iy < H and not pl._mocc[ix, iy] and pl.clear[ix, iy] >= BODY + 2.0

    def _end_yield(self, t, why: str) -> None:
        if self._yield is None:
            return
        self._yield = None
        self.events.append((t, why, None if self._yield_home is None else np.round(self._yield_home).astype(int).tolist()))
        # retour tout droit au point de départ de l'écart ; qui rentre n'y revient pas : sa place le rappelle (go_home)
        self._yield_back = None if self.kind == RETURN else self._yield_home
        self._yield_home = None
        self.net.publish("etat", ("park",), None, t=t, ttl=PARK_TOLD_TTL)

    def _yield_check(self, f, pos) -> None:
        """Arrêté à la base (garé, ou idle) et un porteur approche avec ma place dans son couloir : je m'écarte au
        point que me donne le plan commun (routes.yield_plan : même calcul chez tous, chacun bouge le moins possible,
        pas de croisement, pas de mur), puis je reviens à ma place quand il est passé. Ma place est annoncée pendant
        l'écart (clé « park ») : les autres ne la prennent pas."""
        t = f.t
        stopped = (self.kind in (RETURN, IDLE) and not f.carrying and self.hand.state not in BUSY
                   and (self.goal is None or self._yield is not None))
        if not stopped:
            if self._yield is not None:
                self._end_yield(t, "écart abandonné")
            self._yield_back = None if self.goal is not None or f.carrying else self._yield_back
            return
        if self._yield is not None and t - self._yield_pub >= ROUTE_EVERY and self._yield_home is not None:
            self._yield_pub = t
            h = self._yield_home
            self.net.publish("etat", ("park",), (float(h[0]), float(h[1])), t=t, ttl=PARK_TOLD_TTL)
        if t % YIELD_EVERY or not self._home_starts:
            return
        routes = self.routes.active(t, self.me)
        y = self._yield
        if not routes:
            if y is not None and t - self._yield_ok_t > YIELD_HOLD:
                self._end_yield(t, "retour place")
            return
        S = np.asarray([self._nudged(b) for b in self._home_spots()], float)
        home_c = S.mean(axis=0)
        if y is None and float(np.linalg.norm(pos - home_c)) > YIELD_NEAR:
            return
        if y is not None:                                  # écarté : j'y reste tant qu'une route passe près de ma place
            if blocking([self._yield_home], routes, clear=CLEAR_W + YIELD_KEEP)[0]:
                self._yield_ok_t = t
                if not blocking([y], routes, ahead=1e9)[0]:
                    return                                 # mon point d'écart reste hors de toute route : j'y reste
            else:
                if t - self._yield_ok_t > YIELD_HOLD:
                    self._end_yield(t, "retour place")
                return
        group = self._home_group(t, pos, home_c, told=False)      # positions vraies : un écarté est là où il attend
        ids = sorted(group)
        P = np.asarray([group[o] for o in ids], float)
        if not blocking(P, routes).any():
            return
        plan = yield_plan(P, np.ones(len(ids), bool), routes, spot_lattice(home_c, P), free=self._free_pt,
                          box=self._return_box())
        q = plan.get(ids.index(self.me))
        if q is None:
            if y is None and blocking([pos], routes)[0] and not any(e[1] == "écart impossible" and t - e[0] < 100
                                                                   for e in self.events[-5:]):
                self.events.append((t, "écart impossible", np.round(pos).astype(int).tolist()))
            return
        if y is None:
            if self._yield_back is not None:
                home = self._yield_back
            elif self.kind == RETURN and self._park_spot is not None \
                    and float(np.linalg.norm(pos - self._park_spot)) < PARK_KEEP:
                home = self._park_spot
            else:
                home = pos
            self._yield_home = np.asarray(home, float).copy()
            self._yield_back = None
            self.events.append((t, "écart porteur", np.round(q).astype(int).tolist()))
            self._yield_pub = -10 ** 9
        self._yield = np.asarray(q, float)
        self._yield_ok_t = t

    def set_mission(self, kind, target, radius=60.0, sight: bool = False) -> bool:
        if not self.nav.set_goal(target, radius, sight=sight):
            return False
        self.kind = kind
        return True
