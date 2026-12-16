"""L'agent : la base (base.py : SLAM, route, conduite) complétée de ce que tout cerveau utilise. Il ne décide rien.

Contenu : main (handling.py), carte sémantique, zones, mémoire partagée (world.py : blessés, drones, centre de
secours, épaves de tous), lecteur des blessés collés, centre de secours vu, maison, détection de blocage, journal. Le cerveau (brains/) choisit la mission ; l'agent l'exécute.

Un pas se fait en deux temps, pour que la radio parte avec une pose à jour (docs/radio.md, § 2) :
    body.sense(frame, reçus)    # SLAM, puis radio reçue et données publiées : dans define_message_for_all
    paquet = body.radio_out(t)  # paquet de ce pas (net.py)
    cmd = body.act(frame)       # cerveau, manœuvres, commande : dans control
    cmd = body.step(frame)      # sense + act, pour un banc à un drone

Cerveau : un objet avec `decide(body, f, pos) -> bool` (True : une manœuvre de blessé commence ce pas).
"""
from __future__ import annotations

import math
import os
import time

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

from .base import PLAN_PERIOD, Navigator
from .brains.common import EndOfGameBudget
from .config import Params
from .gridmap import COV_SEM
from .handling import Hand
from .motion import BODY
from .net import Beacon, Net
from .route import CELL
from .semantic import SemanticMap
from .slam import Frame
from .tracks import DRONE, WOUNDED
from .wallmap import LecteurCarte
from .world import World
from .zones import KILL_R, Zones

SEM_EVERY = 40
# (essai : le drone ne sortait plus de la zone de départ, plus de frontières ; coupé, à revoir)

CUT_N = 5               # pas de suite voie fermée avant d'abandonner l'approche tout droit
PROG_T, PROG_D = 15, 8.0    # approche / saisie abandonnée si je ne me suis pas rapproché de PROG_D px en PROG_T pas
GRASP_NEAR = 55.0       # px : en saisie, déjà au contact (handling.GRASP_AT + 10) : pas d'abandon sans progrès
STAND_R = 45.0          # px : place d'arrivée d'une dépose à moins de ça du point de face visé, et le voyant
DROP_NEAR = 120.0       # px : points de surface du centre gardés autour de son centre (_drop_point)
DROP_STALL = 80         # pas à portée de la place de dépose sans voir le centre -> place bannie, autre face
TAKEN_R = 40.0          # px : un blessé vu porté par un autre à moins de ça du mien : il est pris, j'abandonne
EMPTY_FIX = 50.0        # px : rayon d'une place vide annoncée (fantôme fixe, ou blessé pris là)
NO_TAKE = 30            # pas sans nouvelle approche tout droit après un abandon (pas de va-et-vient)
APPROACH_T = 200        # pas d'approche tout droit au plus (Hand en a 900 : trop pour un blessé à 150 px de route)
LINE_DRONE = 26.0       # px : un drone à moins de ça du segment moi -> blessé le coupe (deux demi-largeurs)
EMPTY_R = 180.0         # px : place d'un blessé annoncé (fixe ou pas encore classé) vue d'au plus ça...
EMPTY_N = 8             # ... vide (le rayon lidar passe au-delà) autant de pas de suite : fantôme
MOBILE_AT = 40.0        # px : blessé mobile annoncé : sur sa place...
MOBILE_N = 15           # ... aucun blessé vu à moins de 200 px (sémantique tout autour) autant de pas : fantôme
GHOST_T = 600           # pas : un fantôme est mis de côté autant (revu ensuite s'il revient dans une annonce)
GHOST_MOB_T = 200       # pas : idem, blessé mobile introuvable à sa place (il existe encore, ailleurs)
PARK_R = 8.0            # px : garé à moins de ça de sa place (et dans la zone de retour)
PARK_KEEP = 22.0        # px : une fois garé, la place est gardée tant que je suis à moins de ça (et dans la zone)
PARK_HOLD = 6.0         # px : garé, je ne corrige ma position qu'au-delà de ça
PARK_NEAR = 40.0        # px : approche finale directe de la place (sans route)
PARK_OUT_N = 8          # pas sur ma place hors zone de retour -> place rentrée vers le centre
PARK_NUDGE = 12.0       # px : de combien
PARK_STALL = 80         # pas sans 10 px d'avance vers ma place...
PARK_JAM = 120.0        # ... à moins de ça d'elle (bouchon de garés) -> repli (garé sur place si dans la zone)
BUSY = ("approche", "saisie", "tenu", "porte", "depose", "recul", "pose", "aligne", "pousse")
DROP_BAN = 400          # pas : une face de dépose bloquée est mise de côté autant
DROP_PURGE = 18.0       # px : points de surface du centre effacés autour d'une face bloquée (faux points : un drone,
                        # un blessé devant le centre, vus au lidar dans la direction du centre)


class Body:
    def __init__(self, size_area, brain=None, t_limit=None, params: Params | None = None, side="devant",
                 turn="arrivee", me: int = 0, wall_limit=None):
        self.me = me
        self.nav = Navigator(size_area, params, controller=os.environ.get("SLAM_CTL") or "pilotes")
        self.p, self.slam = self.nav.p, self.nav.slam
        self.hand = Hand(self.nav, side, turn)
        self._cut = 0                     # pas de suite où la voie vers mon blessé est fermée (approche)
        self._prog = None                 # (meilleure distance au blessé, pas, heure de l'approche) : progrès
        self._sus_seen: set = set()       # bulles et épaves confirmées déjà prises en compte (_watch_zones)
        self._taken_rx = False            # une prise par un autre, reçue, touche mon approche (_heard_taken)
        self._no_take = -1                # pas avant lequel aucune approche tout droit ne repart (take_ok)
        self.brain = brain
        self.t_limit = t_limit
        self.budget = EndOfGameBudget(t_limit, wall_limit)            # fin de partie (brains/common.py)
        self.home = None
        self.rescue = None            # centre de secours vu (moyenne des points vus)
        self.kind = "idle"            # mission en cours, posée par le cerveau
        self.blacklist: list = []     # (point, jusqu'au pas)
        self._empty: list = []        # (place d'un blessé annoncé, pas de suite vue vide) : _ghosts
        self._progress = (0, None)    # (pas, position) : détection de blocage
        self.events: list = []        # (pas, quoi, détail) : journal de mission
        self.plan_drop = None         # (piste, position) -> (point, mur) pour poser au lieu de livrer ; None : livrer
        self.reader = LecteurCarte()  # noms des blessés collés vus (track.msg)
        self.read_walls = False       # lecteur actif (coût : ~3 scans virtuels par lecture)
        self.posed_at: list = []      # où on a posé des blessés exprès
        self.sem = SemanticMap(self.p, me=me, origin=self.slam.grid.origin)   # passages, régions : tous les SEM_EVERY pas
        self.zones = Zones(self.sem)                         # zones sans radio / GPS, épaves, soupçons (zones.py)
        self.sem.zone_gates = self.zones.known               # bords de zone : ceux de zones.py (miens + reçus)
        self.sem_ms: list = []
        self._pose = None
        self._sensed = None           # pas du dernier sense()
        self.net = Net(me)                                   # com de bas niveau (net.py)
        self.world = World(me)                               # mémoire partagée (world.py)
        self.zones.missing = self.world.mute                 # drones sans nouvelle : épave possible confirmée
        self.zones.news = lambda o: self.world.drones.get(o, (-1,))[0]   # dernière nouvelle relayée d'un drone
        self.zones.alive = self.world.alive_at               # preuve de vie relayée (drone annoncé là)
        self.zones.remote = self.world                       # passages et soupçons reçus des autres (world.py)
        self.zones.body_visited = self.slam.body_visited     # couverture COV_BODY (mienne + reçue) : soupçons levés
        self.sem.cov = lambda: self.slam.cov_cls             # COV_BODY -> « hors zone » des étiquettes de région
        self._wire_net()
        self.comm_ms: list = []
        self._carrying = False
        self._bad_drops: list = []                                    # (place, jusqu'au pas) : face derrière un mur
        self._drop_wait = None                                        # (pas, stand) : attente devant la face de dépose
        self._drop_fails = 0                                          # faces de dépose bloquées pour ce blessé
        self._home_starts: dict = {}                                  # origine -> position de départ (zone de retour)
        self._park_spot = None                                        # place de parking adaptative choisie
        self.parked = False                                           # garé sur sa place, dans la zone de retour
        self._park_out = 0                                            # pas sur ma place mais hors zone de retour
        self._spot_nudge: dict = {}                                   # place (arrondie) -> décalage vers le centre
        self._in_return = None                                        # dans la zone de retour (Frame.in_return)
        self._park_prog = None                                        # (meilleure distance à ma place, pas)
        self._park_stuck = False                                      # plus d'avance près des places : repli
        self._park_t = -10 ** 9                                       # pas du dernier go_home
        self._n_open_seen = 0                                         # ouvertures de mon SLAM déjà vues (_radio_in)

    @property
    def goal(self):
        return self.nav.goal

    @property
    def time_ms(self):
        return self.nav.time_ms

    @property
    def wounded(self):
        """Blessés à prendre : pistes de blessés ni tenues ni sauvées ni portées par un autre (perdues de vue
        comprises)."""
        return [q for q in self.slam.tracker.tracks
                if q.kind == WOUNDED and not any(getattr(q, k, False) for k in ("held", "saved", "posed"))
                and not any(np.linalg.norm(q.pos - p) < 35.0 for p in self.posed_at)]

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

    def _sense_wounded(self, f, pos) -> None:
        """Approche : où est le blessé que je vise par rapport à moi (repère du drone : x devant, y à gauche), à chaque
        pas, depuis sa piste (fusion sémantique + lidar, tracks.py). Canal à part des pistes : « mon blessé est là »,
        pas « un blessé à prendre ici ». Une fois tenu, mes capteurs ne le voient plus (invisible_when_grasped) : rien.
        -> self.hand.target_rel (np.array 2 ou None). Tuyau seulement : rien ne s'en sert encore pour conduire."""
        h = self.hand
        if f.carrying or h.track is None:
            h.target_rel = None
            return
        th = self.nav.pose.theta
        c, s_ = math.cos(th), math.sin(th)
        d = np.asarray(h.track.at(f.t), float) - pos
        h.target_rel = np.array((c * d[0] + s_ * d[1], -s_ * d[0] + c * d[1]))

    def _ghosts(self, f, pos) -> None:
        """Blessé annoncé (libre / perdu) que je ne suis pas en train de voir, dont la place est vide : mis de côté
        GHOST_T pas (blacklist). Fixe : sa place vue vide de loin (rayon lidar au-delà, EMPTY_N pas) ; sa place vide
        est dite à tous et ma piste perdue effacée. Mobile ou pas classé (prudence : il a pu partir, il existe
        encore) : sur sa place, aucun blessé vu autour (MOBILE_N pas) ; mis de côté chez moi seulement, rien
        d'effacé, rien d'annoncé. À revoir : blessé mobile (le chercher le long de sa trajectoire ?)."""
        if f.lidar is None:
            self._empty = []
            return
        t = f.t
        tr = self.slam.tracker
        seen = [q.at(t) for q in tr.tracks if q.kind == WOUNDED and not q.lost and t - q.t < 5
                and not getattr(q, "held", False)]
        r = np.where(np.isfinite(f.lidar), f.lidar, 1e4)
        a = f.angles + self.nav.pose.theta
        cnt = []
        for w in self.world.wounded(tr.tracks):
            if w.state not in ("libre", "perdu") or self.banned(w.pos, t):
                continue
            if w.mine is not None and not w.mine.lost:
                continue
            d = float(np.linalg.norm(w.pos - pos))
            fixed = w.cat == "fixe"
            if not fixed:
                empty = d < MOBILE_AT and not any(np.linalg.norm(p - pos) < 200.0 for p in seen)
                need = MOBILE_N
            else:
                if d >= EMPTY_R:
                    continue
                b = math.atan2(w.pos[1] - pos[1], w.pos[0] - pos[0])
                i = int(np.argmin(np.abs((a - b + math.pi) % (2 * math.pi) - math.pi)))
                empty = r[i] > d + 25.0 and not any(np.linalg.norm(p - w.pos) < 40.0 for p in seen)
                need = EMPTY_N
            if not empty:
                continue
            n = 1 + next((c[1] for c in self._empty if np.linalg.norm(c[0] - w.pos) < 30.0), 0)
            if n < need:
                cnt.append((w.pos.copy(), n))
                continue
            self.blacklist.append((w.pos.copy(), t + (GHOST_T if fixed else GHOST_MOB_T)))
            self.events.append((t, "fantôme", np.round(w.pos).astype(int).tolist()))
            self.world.empty_at(t, w.pos, EMPTY_FIX)       # dit à tous (même mobile vérifié sur place : ancienne place vide)
            if w.mine is not None and w.mine in tr.tracks and (fixed or w.mine.lost):
                tr.tracks.remove(w.mine)
            if self.kind == "wounded" and self.goal is not None and np.linalg.norm(self.goal - w.pos) < 40.0:
                self.nav.clear_goal()                      # c'était ma cible : le cerveau redécide
        self._empty = cnt

    # ------------------------------------------------------------------ radio (net.py)
    def _wire_net(self) -> None:
        """Qui reçoit quoi (net.subscribe), dans l'ordre : 0 SLAM, 1 mémoire partagée, 2 sémantique, 3 crochets de
        l'agent ; le reste (canal du cerveau) va à on_item."""
        net, w = self.net, self.world
        net.subscribe(("sub",), self.slam.comm_in, priority=0)
        net.subscribe(("pose",), self.slam.comm_in, priority=0)
        for k in ("drone", "blesse", "vide", "secours", "epave", "porte", "soupcons", "home", "closed", "opening"):
            net.subscribe((k,), lambda it: w.comm_in(it, self.slam), priority=1)
        ready = lambda: self.sem.origin is not None
        for k in ("bloc", "zcell"):
            net.subscribe((k,), lambda it: self.sem.comm_in(it, self.slam), ready=ready, priority=2)
        net.subscribe(("opening",), self._heard_opening, priority=2)
        net.subscribe(("vide",), lambda it: self._heard_taken(self.net.t, (it.origin, it.key[1])), priority=3)
        net.default_handler = self.on_item

    def _heard_opening(self, it) -> None:
        """Ouverture vue par un autre : les blocs sémantiques touchés seront redécrits (ordre (open_t, ...))."""
        x, y, _ = it.data
        self.sem.note_opening(int(it.t), self.slam.to_mine(it.origin, (x, y)))

    def _radio_in(self, t, received) -> None:
        net = self.net
        net.ingest(received, t)
        for s in net.heard:                                # voisins entendus : crochet des zones (silences)
            b = net.beacons.get(s)
            if b is not None:                              # balise : SON repère -> le mien (Slam.to_mine, comme tout)
                T = self.slam.offset_at(s, (b.x, b.y))
                c, sn = math.cos(T[2]), math.sin(T[2])
                bx, by = float(b.x), float(b.y)
                self.zones.heard(s, t, (T[0] + c * bx - sn * by, T[1] + sn * bx + c * by),
                                 (c * b.vx - sn * b.vy, sn * b.vx + c * b.vy),
                                 carrying=b.carrying, gps_ok=b.gps)
        net.dispatch()                                     # données reçues -> modules abonnés (_wire_net)
        homes = self.world.homes()                         # places de départ de tous (« home », partagé)
        for o, p in homes.items():
            if o != self.me:
                self._home_starts[o] = p
        tr = self.slam.tracker.tracks
        ws = self.world.wounded(tr)
        self.slam.extra_bodies = [w.pos for w in ws                                # cachés dans ma carte rendue
                                  if w.mine is None and w.state in ("libre", "perdu", "pose")]
        if self.kind == "wounded" and self.goal is not None and self.hand.state not in BUSY:   # ma cible prise par un
            near = [w for w in ws if np.linalg.norm(w.pos - self.goal) < TAKEN_R]             # autre (tenu / sauvé là,
            if near and not any(w.state in ("libre", "perdu") for w in near):                 # plus rien de libre) :
                self.request_replan()                                                # je redécide tout de suite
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
        pose = self.sense(f)
        if pose is None:
            return 0.0, 0.0, 0.0, 0
        pos = self.nav.pos
        self._see_rescue(f, pose, pos)
        self._watch_zones(f, pos)
        if self.read_walls and f.t % 5 == 0:              # blessés collés : lire leur nom dans la carte
            self.reader.step(self.slam.tracker.tracks, f.t, self.slam.render_map(), self.p.lo_occ, pos)
        self._sense_wounded(f, pos)
        self._ghosts(f, pos)
        h = self.hand
        h._t = f.t                                         # heure de Hand à jour : take() (ordre du cerveau) part d'ici
        if f.carrying and h.state not in BUSY:             # blessé en main sans saisie de Hand (départ, reprise)
            h.track, h.state = None, "tenu"
        if h.state == "tenu":
            if h.track is not None:
                h.track.held = True
            self.events.append((f.t, "saisi", np.round(pos).astype(int).tolist()))
            q = h.track                                    # pris : dit à tous, même sans piste (prise hors de la
            at = h.load() if q is None else self.world._free_pos.get(getattr(q, "id", None), q.pos)    # main)
            self.world.empty_at(f.t, at, EMPTY_FIX)        # les annonces libres d'avant la prise, là : lui (pris)
            drop = self.plan_drop(h.track, pos) if self.plan_drop is not None and not h.no_post else None
            if drop is not None:                           # poser ailleurs (relais, message au mur)
                h.drop_at(*drop)
                self.kind = "pose"
            else:
                h.deliver(self.rescue if self.rescue is not None else self.home, is_rescue=self.rescue is not None)
                if self.rescue is not None:
                    h.target, h.stand = self._drop_point()
                    h.center = self.rescue
                self.kind = "rescue"
            self._drop_wait = None
            self._drop_fails = 0
        if h.state == "porte" and self.rescue is not None and h.mode == "secours":
            if h.stand is not None and float(np.linalg.norm(pos - h.stand)) < 45.0:
                if self._drop_wait is None or float(np.linalg.norm(self._drop_wait[1] - h.stand)) > 30.0:
                    self._drop_wait = (f.t, h.stand.copy())
                elif f.t - self._drop_wait[0] > DROP_STALL:    # bloqué à la place de dépose sans voir le centre (mur entre)
                    self._bad_drops.append((h.stand.copy(), f.t + 400))
                    self.events.append((f.t, "face dépose bloquée", np.round(h.stand).astype(int).tolist()))
                    self._drop_wait = None
                    h.target, h.stand = self._drop_point()
                    h.center = self.rescue
                    self.request_replan()
            else:
                self._drop_wait = None
            if not h._has_rescue or f.t % 10 == 0:
                h._has_rescue = True
                h.target, h.stand = self._drop_point()     # la face du centre vue, la moins chère (pas son dos)
                h.center = self.rescue
        else:
            self._drop_wait = None
        if h.state in ("approche", "saisie") and not f.carrying:     # approche tout droit : abandonnée si la voie
            w = h.track.at(f.t)                                         # se ferme, si je n'avance plus, s'il est pris
            tr = self.slam.tracker
            lost_tr = h.track.lost and f.t - h.track.t > 15
            taken = (h.track not in tr.tracks or self._taken_rx or lost_tr
                     or any(np.linalg.norm(c - w) < TAKEN_R for c in tr.carried_now))
            self._taken_rx = False
            self._cut = self._cut + 1 if h.state == "approche" and not self.line_clear(w, f.t) else 0
            d = float(np.linalg.norm(w - pos))
            if self._prog is None or self._prog[2] != h.t0 or d < self._prog[0] - PROG_D:
                self._prog = (d, f.t, h.t0)                # nouvelle approche, ou progrès
            stalled = f.t - self._prog[1] > PROG_T and not (h.state == "saisie" and d < GRASP_NEAR)   # au contact :
                                                                                             # la pince se ferme
            if taken or self._cut >= CUT_N or stalled:     # pris, voie fermée, ou je n'avance plus (drone en travers) :
                why = "perdu de vue" if lost_tr else "pris par un autre" if taken else "sans progrès" if stalled else "voie fermée"
                self.events.append((f.t, "approche coupée", why))
                self._hand_event(f.t, "cut")
                h.track, h.state, self._cut, self._prog = None, "idle", 0, None
                self._no_take = f.t + NO_TAKE              # on revient à la route, pas de reprise tout de suite
                self.nav.clear_goal()
            elif f.t - h.t0 > APPROACH_T:                  # trop long : échec (blessé mis de côté un temps)
                self.events.append((f.t, "échec", "approche trop longue"))
                self._hand_event(f.t, "failed")
                h.track.held = False
                self.blacklist.append((h.track.pos.copy(), f.t + 300))
                h.track, h.state, self._cut = None, "idle", 0
                self.nav.clear_goal()
        if h.state in BUSY:
            out = h.step(f)
            for kind, data in h.events:
                if kind == "drop_blocked":
                    self._drop_blocked(f.t, *data)
            h.events.clear()
            if h.state in ("fini", "echec"):              # main libre : le cerveau rend sa tâche tout de suite
                self._hand_event(f.t, "failed" if h.state == "echec" else "saved" if h.mode == "secours" else "posed")
            if h.state == "fini" and h.track is not None and h.mode == "pose":
                h.track.posed = True                       # posé exprès : on ne le reprend pas (piste ou place,
                self.posed_at.append(h.track.pos.copy())   # si le suivi refait une piste)
                self.events.append((f.t, "posé", np.round(h.track.pos).astype(int).tolist()))
            if h.state == "fini" and h.track is not None and h.mode == "secours":
                h.track.saved = True
                self.world.saved(h.track)                  # sa piste est effacée : la mémoire partagée le garde
                self.events.append((f.t, "dépose", np.round(pos).astype(int).tolist()))
            elif h.state == "echec":
                self.events.append((f.t, "échec", h.log[-2:]))
                if h.track is not None:
                    h.track.held = False
                    self.blacklist.append((h.track.pos.copy(), f.t + 300))
            if h.state in BUSY:
                return out
            self.nav.clear_goal()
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
            if self.kind != "temoin":                                    # (zones.py : le plus proche, pas tous)
                if not self.set_mission("temoin", W["pt"], 15.0):           # point hors route : sur place
                    self.set_mission("temoin", pos, 15.0) or setattr(self, "kind", "temoin")
                if self.brain is not None and hasattr(self.brain, "suspend"):
                    self.brain.suspend(self, f.t, "temoin")              # ma tâche est libre pour les autres
            if self.nav.due(f.t):
                self.nav.replan(f.t, f.carrying)
        elif self.nav.due(f.t) or self.kind == "temoin":
            if self.kind == "temoin":
                self.kind = "idle"
                self.nav.clear_goal()
            self.nav.replan(f.t, f.carrying)
            if self.brain is not None and self.brain.decide(self, f, pos):
                return h.step(f)
            self._leave_nocom(f, pos)
        if self.kind != "home":
            self.parked = self._park_stuck = False
        cmd = self._park_drive(f, pos)
        fwd, lat = cmd if cmd is not None else self.nav.command(f)
        return fwd, lat, self.nav.rotation(), int(f.carrying)

    def _leave_nocom(self, f: Frame, pos) -> None:
        """Sans mission (idle, ou garé sans but) et sans radio : je ne reste pas dans une zone sans radio, où un
        drone immobile et muet finit pris pour une épave (zones.py, NOCOM_CONFIRM). Je reviens à mon dernier point
        avec radio : je viens de là, il est atteignable, et là-bas on m'entend."""
        if f.comm_ok or f.carrying or self.hand.state in BUSY:
            return
        if self.kind != "idle" and not (self.kind == "home" and self.goal is None):
            return
        out = self.zones._ok["radio"]
        if out is None or float(np.linalg.norm(pos - out)) < 20.0:
            return
        if self.set_mission("idle", out, 15.0):
            self.events.append((f.t, "sortie sans radio", np.round(out).astype(int).tolist()))

    def _watch_zones(self, f: Frame, pos) -> None:
        """Zones (zones.py) chaque pas ; sémantique tous les SEM_EVERY pas ; zones interdites -> route."""
        z = self.zones
        z.step(f.t, pos, f.comm_ok, f.gps is not None,
               [q for q in self.slam.tracker.tracks if q.kind == DRONE], carrying=f.carrying)
        sus = ({("s", o) for o in z.live_suspects}
               | {("d", round(x / 20), round(y / 20), conf) for x, y, _, conf in z.discs}
               | {("w", round(x / 20), round(y / 20)) for x, y in self.world.wrecks()})
        if sus - self._sus_seen:                           # nouvelle bulle (coupure) ou épave (provisoire ou rouge) :
            self.request_replan()                 # route refaite tout de suite, la bulle est un mur
        self._sus_seen = sus
        if f.t % SEM_EVERY == (4 * self.me) % SEM_EVERY:      # étalé entre drones : pas de pic commun
            t0 = time.perf_counter()
            G = self.slam.render_map()
            self.sem.update(G.L, G.origin, f.t, self.slam.take_dirty(who="sem"))
            self.sem_ms.append(1e3 * (time.perf_counter() - t0))
        self.nav.planner.set_zones([(x, y, r) for x, y, r, _ in z.discs]         # confirmées, prudence et soupçons
                                   + [(x, y, KILL_R) for x, y in self.world.wrecks()])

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
        if self.nav._lane is not None or self.kind in ("temoin", "home", "idle", "depart"):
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
        sh = [w.pos for w in self.world.wounded(self.slam.tracker.tracks) if w.state in ("libre", "perdu", "pose")]
        if self.rescue is not None:
            sh.append(self.rescue)
        return self.nav.frontier_pieces(sh, near=(self.slam.cov_cls >= COV_SEM))

    def _drop_point(self):
        """Où rendre un blessé : (point de face, place d'arrivée) dynamique.
        Parmi les points de la surface du centre vus au lidar (Slam.rescue_pts), choisit la place libre la moins chère
        d'où l'on voit la face sans mur entre, en pénalisant les places où un autre drone est déjà plus près que moi
        (capteurs locaux + balises radio) : plusieurs porteurs se répartissent le long du centre au lieu de faire la queue."""
        pts = self.slam.rescue_pts
        if not pts:
            return self.rescue.copy(), None
        P = np.asarray(list(pts), float)
        P = P[np.linalg.norm(P - self.rescue, axis=1) < DROP_NEAR]
        if len(P) == 0:
            return self.rescue.copy(), None
        pl = self.nav.planner
        me = self.nav.pos
        t_now = self.hand._t
        bad = [b for b, u in self._bad_drops if u > t_now]
        if len(bad) != len(self._bad_drops):
            self._bad_drops = [(b, u) for b, u in self._bad_drops if u > t_now]
        crowd = [np.asarray(tr.at(t_now), float) for tr in self.slam.tracker.tracks
                 if tr.kind == DRONE and not tr.lost and t_now - tr.t <= 5
                 and math.hypot(tr.pos[0] - self.rescue[0], tr.pos[1] - self.rescue[1]) < DROP_NEAR + 80.0]
        for _, (tl, p, _, _, *_) in self.zones.neigh.items():
            if t_now - tl <= 10 and math.hypot(p[0] - self.rescue[0], p[1] - self.rescue[1]) < DROP_NEAR + 80.0:
                if not any(math.hypot(p[0] - c[0], p[1] - c[1]) < 25.0 for c in crowd):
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
            near = ~pl.occ[X, Y] & (np.linalg.norm(C - q, axis=-1) < STAND_R)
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
        return (self.rescue.copy(), None) if best is None else (best[1], best[2])

    def _drop_blocked(self, t, face, stand) -> None:
        """Dépose qui n'avance plus contre une face du centre (Hand, DEPOSE_STALL) : la face et sa place mises de côté
        DROP_BAN pas, les points de surface autour effacés (souvent faux : vus sur un drone ou un blessé devant le
        centre ; ils reviennent s'ils sont vrais), nouvelle face. Après 3 échecs de suite sans autre face, les
        bannissements sont levés (on réessaie tout, plutôt que rester bloqué)."""
        self._drop_fails += 1
        self.events.append((t, "face dépose bloquée", np.round(face).astype(int).tolist()))
        self._bad_drops.append((np.asarray(face, float).copy(), t + DROP_BAN))
        if stand is not None:
            self._bad_drops.append((np.asarray(stand, float).copy(), t + DROP_BAN))
        pts = self.slam.rescue_pts
        gone = [q for q in pts if math.hypot(q[0] - face[0], q[1] - face[1]) < DROP_PURGE]
        if len(gone) < len(pts):                            # jamais tout : il faut une surface pour viser
            pts.difference_update(gone)
        if self.rescue is None:
            return
        tgt, st = self._drop_point()
        if st is None and self._drop_fails >= 3:            # plus aucune face : on réessaie tout
            self._bad_drops = []
            tgt, st = self._drop_point()
        h = self.hand
        h.target, h.stand, h.center = tgt, st, self.rescue
        self.request_replan()

    def _hand_event(self, t, kind, data=None) -> None:
        h = getattr(self.brain, "on_hand_event", None)
        if h is not None:
            h(self, t, kind, data)

    def request_replan_at(self, t_at: int) -> None:
        """Redécider au plus tard au pas `t_at`."""
        self.nav._last_plan = min(self.nav._last_plan, t_at - PLAN_PERIOD)

    def request_replan(self, delay: int = 0) -> None:
        """Le cerveau / la route redécident dans `delay` pas (au lieu d'écrire nav._last_plan partout)."""
        t = self.hand._t
        self.nav._last_plan = min(self.nav._last_plan, t - PLAN_PERIOD + delay) if delay else -10 ** 9

    def _sees(self, a, q) -> bool:
        """Aucun mur de la carte entre a et q (q sur la surface du centre, lui-même gravé comme mur : on s'arrête 5 px avant)."""
        pl = self.nav.planner
        d = q - a
        L = float(np.linalg.norm(d))
        if L < 10.0:
            return True
        u = d / L
        for s_ in np.arange(0.0, max(L - 5.0, 0.0), 3.0):
            ix, iy = pl.cell(a + u * s_)
            if 0 <= ix < pl._mocc.shape[0] and 0 <= iy < pl._mocc.shape[1] and pl._mocc[ix, iy]:
                return False
        return True

    def _heard_taken(self, t, key) -> None:
        """Un autre annonce une place vide (blessé pris là, ou fantôme) : si ma cible de blessé est dedans, je redécide
        tout de suite (sans attendre ma prochaine décision ni la fin de son offre) ; si j'approche un blessé de là que je
        n'ai pas vu depuis, l'approche est coupée (c'est le sien)."""
        v = self.world.vides.get(key)
        if v is None:
            return
        c, r = np.array(v[1:3]), v[3]
        if self.kind == "wounded" and self.goal is not None and np.linalg.norm(self.goal - c) < r:
            self.request_replan()
        h = self.hand
        if h.state in ("approche", "saisie") and h.track is not None and h.track.t < v[0] \
                and np.linalg.norm(h.track.pos - c) < r:
            self._taken_rx = True

    def take_ok(self, target, t) -> bool:
        """Approche tout droit permise : pas juste après un abandon, et voie libre."""
        return t >= self._no_take and self.line_clear(target, t)

    def line_clear(self, target, t) -> bool:
        """Rien entre moi et `target` : ni mur connu (grille de route) ni drone suivi (lidar + sémantique) sur le
        segment. Sert à ne lancer l'approche finale d'un blessé (Hand, tout droit) que la voie libre."""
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
        for tr in self.slam.tracker.tracks:
            if tr.kind != DRONE or tr.lost or t - tr.t > 3:
                continue
            e = np.asarray(tr.at(t), float) - pos
            a = float(e @ u)
            if 0.0 < a < L and abs(float(e[0] * u[1] - e[1] * u[0])) < LINE_DRONE:
                return False
        return True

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

    def _home_group(self, t_now: int, pos, home_c) -> dict:
        """Drones en train de rentrer / garés près de la zone de retour (radio world.drones + balises zones.neigh).
        Même vue chez tous les drones à portée radio : permet une affectation 1-à-1 sans doublon ni croisement."""
        group = {self.me: np.asarray(pos, float)}
        for o, dr in self.world.drones.items():
            if o == self.me or t_now - dr[0] > 60:
                continue
            p = np.array((dr[1], dr[2]), float)
            nb = self.zones.neigh.get(o)
            if nb is not None and nb[0] >= dr[0] and t_now - nb[0] <= 15:
                p = np.asarray(nb[1], float)
            d_home = math.hypot(p[0] - home_c[0], p[1] - home_c[1])
            if dr[3] == "home" or (dr[3] == "idle" and d_home < 180.0):
                group[o] = p
        return group

    def go_home(self) -> bool:
        """Mission « rentrer » : se garer sur une place de la zone de retour, et y rester.
        - garé = à moins de PARK_R px de sa place ET dans la zone de retour (capteur officiel is_inside_return_area,
          exactement ce que compte le score) ; une fois garé, la place est gardée (hystérésis PARK_KEEP) : plus de
          ré-affectation qui fait bouger des drones déjà garés (la partie ne finissait pas : chaque reprise de place
          relançait un but de 5 pas, BUGS_OUVERTS F) ;
        - affectation globale 1-à-1 (linear_sum_assignment, même calcul chez tous) des drones qui rentrent ou sont
          garés, coût légèrement convexe (d**1.15) : quand un nouveau drone arrive, les garés se décalent d'une place
          vers le fond au lieu de le laisser les croiser ; léger biais vers le fond (loin du centre de secours) ;
        - sans 10 px d'avance en PARK_STALL pas (passage fermé par des garés) : garé où je suis si je suis déjà dans
          la zone de retour ;
        - à moins de PARK_NEAR px de la place : approche finale directe (Body._park_drive), sans route : le but de route
          s'arrêtait à 25 px ;
        - sur sa place mais hors zone PARK_OUT_N pas : la place est rentrée vers le centre (_spot_nudge)."""
        if self.home is None:
            return False
        pos = self.nav.pos
        if pos is None:
            return self.set_mission("home", self.home, 120.0)
        t_now = self.hand._t
        inside = self._in_return
        if t_now - self._park_t > 10:                      # nouveau retour : rien de l'ancien (progrès, blocage)
            self._park_prog, self._park_stuck = None, False
        self._park_t = t_now
        base = self._home_spots()
        spots = [self._nudged(b) for b in base]
        S = np.asarray(spots, float)
        home_c = S.mean(axis=0)
        group = self._home_group(t_now, pos, home_c)
        ids = sorted(group)
        P = np.asarray([group[o] for o in ids], float)
        D = np.linalg.norm(P[:, None, :] - S[None, :, :], axis=2)
        C = np.power(D, 1.15)                              # convexe : se décaler d'1 place coûte moins cher que se croiser
        if self.rescue is not None:
            back = np.minimum(np.linalg.norm(S - self.rescue, axis=1), 240.0)
            C = C - 0.12 * back[None, :]                   # remplit plutôt le fond (loin du centre de secours)
        C = C + 1e-3 * np.arange(len(spots))[None, :]      # départage déterministe identique chez tous
        ri, ci = linear_sum_assignment(C)
        hit = np.flatnonzero(ri == ids.index(self.me))
        sj = int(ci[hit[0]]) if len(hit) else None
        spot = spots[sj] if sj is not None else np.asarray(self.home, float)
        old = self._park_spot
        if self.parked and old is not None and (float(np.linalg.norm(old - spot)) < 10.0 or self._park_stuck) \
                and float(np.linalg.norm(pos - old)) < PARK_KEEP and inside is not False:
            self.kind = "home"                             # garé, même place : je n'y touche plus (hystérésis)
            self.nav.clear_goal()
            return True
        self.parked = False
        if self._park_stuck and inside:                    # bloqué mais déjà dans la zone de retour : garé ici
            spot = pos.copy()
        elif self._park_stuck:                             # bloqué dehors : droit vers le centre des places, les garés
            u = home_c - pos                               # s'écartent (_park_drive)
            n = float(np.linalg.norm(u))
            if n > 1.0:
                spot = pos + u / n * min(n, PARK_NEAR - 5.0)
        if self._park_spot is None or float(np.linalg.norm(self._park_spot - spot)) > 10.0:
            self._park_prog = None                         # nouvelle place : progrès remis à zéro
        self._park_spot = spot
        d = float(np.linalg.norm(pos - spot))
        if self._park_prog is None or d < self._park_prog[0] - 10.0:
            self._park_prog = (d, t_now)
        elif t_now - self._park_prog[1] > PARK_STALL and not self._park_stuck and d < PARK_JAM:
            self._park_stuck = True                        # plus d'avance vers ma place : la plus proche de moi
            self._park_prog = None
            self.events.append((t_now, "parking bloqué", np.round(spot).astype(int).tolist()))
        if d < PARK_R:
            if inside is False:                            # sur la place mais dehors : la place est mauvaise
                self._park_out += 1
                if self._park_out >= PARK_OUT_N:
                    self._park_out = 0
                    u = home_c - spot
                    n = float(np.linalg.norm(u))
                    if n > 1.0 and sj is not None:
                        k = (int(round(float(base[sj][0]))), int(round(float(base[sj][1]))))
                        self._spot_nudge[k] = self._spot_nudge.get(k, np.zeros(2)) + PARK_NUDGE * u / n
                        self.events.append((t_now, "place hors zone", np.round(spot).astype(int).tolist()))
            else:
                self._park_out = 0
                if not self.parked:
                    self.events.append((t_now, "garé", np.round(pos).astype(int).tolist()))
                self.parked = True
        if d < PARK_NEAR:                                  # approche finale directe (_park_drive), pas de route
            self.kind = "home"
            self.nav.clear_goal()
            return True
        if self.set_mission("home", spot, 10.0) or self.set_mission("home", spot, 25.0) \
                or self.set_mission("home", self.home, 120.0) or self.set_mission("home", self.home, 250.0):
            return True
        tr = self.slam.traj
        for i in np.linspace(0, len(tr) - 1, num=min(8, len(tr))).astype(int):
            if self.set_mission("home", np.array(tr[i][1:3], float), 60.0):
                return True
        return False

    def _park_drive(self, f, pos):
        """Garé ou en approche finale de sa place : (avant, latéral) vers la place, doucement ; None : rien à faire
        (garé sur place : le repos de la conduite laisse passer les autres). Plus de place : None."""
        spot = self._park_spot
        if self.kind != "home" or self.goal is not None or spot is None or f.carrying:
            return None
        e = spot - pos
        n = float(np.linalg.norm(e))
        if n < PARK_HOLD and (self.parked or n < 3.0) or n > PARK_NEAR + 10.0:   # loin : la route (go_home)
            return None
        if self.parked and n < PARK_KEEP - 6.0 and any(     # garé et un autre passe tout près : je le laisse me
                q.kind == DRONE and not q.lost and f.t - q.t <= 3   # pousser (repos de la conduite), je reviendrai
                and float(np.linalg.norm(q.vel)) > 0.5
                and float(np.linalg.norm(q.at(f.t) - pos)) < 40.0 for q in self.slam.tracker.tracks):
            return None
        want = e / max(n, 1e-6) * min(2.0, 0.12 * n + 0.3)
        return self.nav.command(f, want=want)

    def set_mission(self, kind, target, radius=60.0, sight: bool = False) -> bool:
        if not self.nav.set_goal(target, radius, sight=sight):
            return False
        self.kind = kind
        return True
