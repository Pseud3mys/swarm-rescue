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

from .base import Navigator
from .config import Params
from .handling import Hand
from .motion import BODY
from .net import Beacon, Net
from .semantic import SemanticMap
from .route import CELL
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
NEAR_R = 185.0          # px : couverture sémantique locale (sémantique & ExploredMap = 200 px, lidar = 300 px)
NEAR_PEER_R = 175.0     # px : couverture sémantique estimée des coéquipiers / sous-cartes reçues (avec murs)
_NEAR_A = np.linspace(0.0, 2.0 * math.pi, 120, endpoint=False)
_NEAR_S = np.arange(1, int(NEAR_R / CELL) + 1, dtype=np.float32)
_NEAR_DX = np.round(np.cos(_NEAR_A)[:, None] * _NEAR_S[None, :]).astype(np.int32)
_NEAR_DY = np.round(np.sin(_NEAR_A)[:, None] * _NEAR_S[None, :]).astype(np.int32)
_NEAR_PEER_STEPS = int(NEAR_PEER_R / CELL)
BUSY = ("approche", "saisie", "tenu", "porte", "depose", "pose", "aligne", "pousse")


class Body:
    def __init__(self, size_area, brain=None, t_limit=None, params: Params | None = None, side="devant",
                 turn="arrivee", me: int = 0):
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
        self.sem = SemanticMap(self.p, me=me)                # carte sémantique (passages, régions), tous les SEM_EVERY pas
        self.sem.origin = self.slam.grid.origin.copy()
        self.zones = Zones(self.sem)                         # zones sans radio / GPS, épaves, soupçons (zones.py)
        self.sem_ms: list = []
        self._pose = None
        self._sensed = None           # pas du dernier sense()
        self.net = Net(me, budget=self.p.comm_budget)        # com de bas niveau (net.py)
        self.world = World(me)                               # mémoire partagée (world.py)
        self.zones.missing = self.world.mute                 # drones sans nouvelle : épave possible confirmée
        self.zones.news = lambda o: self.world.drones.get(o, (-1,))[0]   # dernière nouvelle relayée d'un drone
        self.zones.alive = self.world.alive_at               # preuve de vie relayée (drone annoncé là)
        self.zones.remote = self.world                       # passages et soupçons reçus des autres (world.py)
        self.comm_ms: list = []
        self._carrying = False
        self._near = np.zeros(self.nav.planner.occ.shape, np.uint8)   # couvert à portée sémantique (~185 px)
        self._near_me = None                                          # dernière pos locale marquée dans _near
        self._near_peer: dict = {}                                    # origine -> dernière pos mise en file
        self._near_q: list = []                                       # positions reçues en attente que pl.known les couvre
        self._near_sub: dict = {}                                     # sous-cartes distantes : nb de points marqués
        self._bad_drops: list = []                                    # (place, jusqu'au pas) : face derrière un mur
        self._drop_wait = None                                        # (pas, stand) : attente devant la face de dépose
        self._home_starts: dict = {}                                  # origine -> position de départ (zone de retour)
        self._park_spot = None                                        # place de parking adaptative choisie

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
        self._pose = self.nav.update(f)
        if self._pose is not None and self.home is None:
            self.home = self.nav.pos.copy()
            self._home_starts[self.me] = self.home.copy()
        if self._pose is not None:
            t0 = time.perf_counter()
            self._radio_in(f.t, received or ())
            self.comm_ms.append(1e3 * (time.perf_counter() - t0))
            if f.t <= 15:
                for o, (_, p, *_) in self.zones.neigh.items():
                    if o not in self._home_starts:
                        self._home_starts[o] = np.asarray(p, float).copy()
                for o, dr in self.world.drones.items():
                    if o not in self._home_starts:
                        self._home_starts[o] = np.array((dr[1], dr[2]), float)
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
        for it in net.take_new():
            k = it.key[0]
            if k in ("sub", "pose"):
                self.slam.comm_in(it)
            elif k in ("bloc", "zone", "in"):
                self.sem.comm_in(it, self.slam)
            elif not self.world.comm_in(it, self.slam):
                self.on_item(it)
            elif k == "vide":
                self._heard_taken(t, (it.origin, it.key[1]))
        tr = self.slam.tracker.tracks
        ws = self.world.wounded(tr)
        self.slam.extra_bodies = [w.pos for w in ws                                # cachés dans ma carte rendue
                                  if w.mine is None and w.state in ("libre", "perdu", "pose")]
        if self.kind == "wounded" and self.goal is not None and self.hand.state not in BUSY:   # ma cible prise par un
            near = [w for w in ws if np.linalg.norm(w.pos - self.goal) < TAKEN_R]             # autre (tenu / sauvé là,
            if near and not any(w.state in ("libre", "perdu") for w in near):                 # plus rien de libre) :
                self.nav._last_plan = -10 ** 9                                                # je redécide tout de suite
        pos = self.nav.pos
        wrecks = [w[2] for w in self.zones.wrecks if w[3]]
        gps_ok = bool(self._pose.gps_ok) if self._pose is not None else True
        for st, key, data, size in (self.slam.comm_out(t, bool(net.neighbors(t))) + self.sem.comm_out(t)
                                    + self.world.comm_out(t, pos, self.kind, self._carrying, self.slam.tracker.tracks,
                                                          self.rescue, wrecks, self.zones, gps_ok=gps_ok)):
            net.publish(st, key, data, size)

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
        pose, a = self._pose, self.slam.T_gl[2]
        c, s = math.cos(a), math.sin(a)
        b = Beacon(t, float(pose.x), float(pose.y), float(c * pose.vx - s * pose.vy), float(s * pose.vx + c * pose.vy),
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
        self._update_near(f, pose, pos)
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
                    self.nav._last_plan = -10 ** 9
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
                h.track, h.state, self._cut, self._prog = None, "idle", 0, None
                self._no_take = f.t + NO_TAKE              # on revient à la route, pas de reprise tout de suite
                self.nav.clear_goal()
            elif f.t - h.t0 > APPROACH_T:                  # trop long : échec (blessé mis de côté un temps)
                self.events.append((f.t, "échec", "approche trop longue"))
                h.track.held = False
                self.blacklist.append((h.track.pos.copy(), f.t + 300))
                h.track, h.state, self._cut = None, "idle", 0
                self.nav.clear_goal()
        if h.state in BUSY:
            out = h.step(f)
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
                if self.brain is not None and hasattr(self.brain, "_publish"):
                    self.brain._publish(self, f.t, None, 0.0)            # ma tâche est libre pour les autres
                    self.brain.task = None
            if self.nav.due(f.t):
                self.nav.replan(f.t, f.carrying)
        elif self.nav.due(f.t) or self.kind == "temoin":
            if self.kind == "temoin":
                self.kind = "idle"
                self.nav.clear_goal()
            self.nav.replan(f.t, f.carrying)
            if self.brain is not None and self.brain.decide(self, f, pos):
                return h.step(f)
        fwd, lat = self.nav.command(f)
        return fwd, lat, self.nav.rotation(), int(f.carrying)

    def _watch_zones(self, f: Frame, pos) -> None:
        """Zones (zones.py) chaque pas ; sémantique tous les SEM_EVERY pas ; zones interdites -> route."""
        z = self.zones
        z.step(f.t, pos, f.comm_ok, f.gps is not None,
               [q for q in self.slam.tracker.tracks if q.kind == DRONE], carrying=f.carrying)
        sus = ({("s", o) for o in z.live_suspects}
               | {("d", round(x / 20), round(y / 20), conf) for x, y, _, conf in z.discs}
               | {("w", round(x / 20), round(y / 20)) for x, y in self.world.wrecks()})
        if sus - self._sus_seen:                           # nouvelle bulle (coupure) ou épave (provisoire ou rouge) :
            self.nav._last_plan = -10 ** 9                 # route refaite tout de suite, la bulle est un mur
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

    def _mark_near_vis(self, xy, n_steps: int = _NEAR_PEER_STEPS) -> bool:
        """Marque dans _near la zone à portée sémantique visible sans traverser les murs (_mocc).
        Renvoie False si la case n'est pas encore dans pl.known (à réessayer quand la sous-carte arrivera)."""
        pl = self.nav.planner
        W, H = pl._mocc.shape
        cx, cy = pl.cell(xy)
        if not pl.known[cx, cy]:
            return False
        dx = _NEAR_DX[:, :n_steps]
        dy = _NEAR_DY[:, :n_steps]
        xs = np.clip(cx + dx, 0, W - 1)
        ys = np.clip(cy + dy, 0, H - 1)
        hit = pl._mocc[xs, ys]
        first = np.argmax(hit, axis=1)
        k = np.where(hit.any(axis=1), first, n_steps - 1)             # murs vrais uniquement (frontiers fait K = known & near)
        ar = np.arange(len(_NEAR_A))
        poly = np.stack((ys[ar, k], xs[ar, k]), axis=1).astype(np.int32)
        cv2.fillPoly(self._near, [poly.reshape(-1, 1, 2)], 1)
        return True

    def _update_near(self, f: Frame, pose, pos) -> None:
        """Couverture à portée sémantique (~185 px, alignée sur le capteur sémantique et ExploredMap=200 px)."""
        if self._near_me is None or math.hypot(pos[0] - self._near_me[0], pos[1] - self._near_me[1]) > 20.0 or f.t in (0, 10, 25):
            if self._mark_near_vis(pos, _NEAR_DX.shape[1]):
                self._near_me = (float(pos[0]), float(pos[1]))
        if f.t % 5 == 0:
            for o, dr in self.world.drones.items():
                p = (float(dr[1]), float(dr[2]))
                prev = self._near_peer.get(o)
                if prev is None or math.hypot(p[0] - prev[0], p[1] - prev[1]) > 35.0:
                    self._near_peer[o] = p
                    if not self._mark_near_vis(p, _NEAR_PEER_STEPS):
                        self._near_q.append(p)
            for k, rem in self.slam.remote.items():
                if rem.get("origin") is None or rem.get("C") is None:
                    continue
                pts = rem.get("trail") or (tuple(rem["origin"] + self.p.submap_half),)
                done = self._near_sub.get(k, 0)
                if done >= len(pts):
                    continue
                C, _ = self.slam.remote_placement(k)
                if C is not None:
                    c, s = math.cos(C[2]), math.sin(C[2])
                    cx0, cy0 = float(C[0]), float(C[1])
                    while done < len(pts):
                        ox, oy = pts[done]
                        p = (cx0 + c * ox - s * oy, cy0 + s * ox + c * oy)
                        if not self._mark_near_vis(p, _NEAR_PEER_STEPS):
                            break
                        done += 1
                    if done:
                        self._near_sub[k] = done
            if self._near_q:                                          # dépile les positions dès que leur sous-carte arrive
                self._near_q = [p for p in self._near_q if not self._mark_near_vis(p, _NEAR_PEER_STEPS)][-200:]

    def frontiers(self):
        """Frontières à explorer (frontiers.py) : couverture sémantique (_near), ombres des blessés présents au sol
        (libre / perdu / posé) et du centre de secours comptées comme vues."""
        sh = [w.pos for w in self.world.wounded(self.slam.tracker.tracks) if w.state in ("libre", "perdu", "pose")]
        if self.rescue is not None:
            sh.append(self.rescue)
        return self.nav.frontier_pieces(sh, near=self._near.view(bool))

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
                if bad and any(math.hypot(C[j][0] - b[0], C[j][1] - b[1]) < 45.0 for b in bad):
                    continue
                if self._sees(C[j], q):
                    best = (float(D[j]), q, C[j])
                    break
        return (self.rescue.copy(), None) if best is None else (best[1], best[2])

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
            self.nav._last_plan = -10 ** 9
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
        """Places de parking déterministes dans la zone de retour : grille légèrement plus espacée que le départ
        (~45 px au lieu de 40 px) dans l'emprise des départs (±8 px, marge >= 20 px sur toutes les cartes) avec
        garde aux murs statiques (_mocc). Identique chez tous les drones pour l'affectation globale."""
        pts = [self._home_starts[o] for o in sorted(self._home_starts)]
        if len(pts) <= 1:
            return [self.home]
        P = np.asarray(pts, float)
        x0, y0 = float(P[:, 0].min()) - 8.0, float(P[:, 1].min()) - 8.0
        x1, y1 = float(P[:, 0].max()) + 8.0, float(P[:, 1].max()) + 8.0
        pl = self.nav.planner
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
                    if not pl._mocc[ix, iy] and pl.clear[ix, iy] >= BODY + 5.0:
                        cand.append(np.array((float(x), float(y)), float))
            spots = cand
            if len(spots) >= len(pts):
                break
        for p in pts:                                      # complète avec les places de départ si un mur serre la grille
            if len(spots) >= len(pts):
                break
            if not any(math.hypot(p[0] - s[0], p[1] - s[1]) < 30.0 for s in spots):
                spots.append(p)
        return spots or pts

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
        """Mission « rentrer » avec parking adaptatif coordonné par radio :
        - résout l'affectation globale 1-à-1 (linear_sum_assignment) sur les drones en retour/garés avec un coût
          légèrement convexe (d**1.15) : quand un nouveau drone arrive, les drones déjà garés se décalent proprement
          d'une place vers le fond au lieu de laisser l'arrivant les croiser, et deux drones ne visent jamais la même
          place ;
        - léger biais vers le fond (loin du centre de secours) pour garder l'entrée dégagée aux porteurs."""
        if self.home is None:
            return False
        pos = self.nav.pos
        if pos is None:
            return self.set_mission("home", self.home, 120.0)
        t_now = self.hand._t
        spots = self._home_spots()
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
        row = ids.index(self.me)
        hit = np.flatnonzero(ri == row)
        spot = spots[int(ci[hit[0]])] if len(hit) else self.home
        self._park_spot = spot
        if float(np.linalg.norm(pos - spot)) < 18.0:
            self.kind = "home"
            self.nav.clear_goal()
            return True
        if self.set_mission("home", spot, 25.0) or self.set_mission("home", self.home, 120.0) \
                or self.set_mission("home", self.home, 250.0):
            return True
        tr = self.slam.traj
        for i in np.linspace(0, len(tr) - 1, num=min(8, len(tr))).astype(int):
            if self.set_mission("home", np.array(tr[i][1:3], float), 60.0):
                return True
        return False

    def set_mission(self, kind, target, radius=60.0, sight: bool = False) -> bool:
        if not self.nav.set_goal(target, radius, sight=sight):
            return False
        self.kind = kind
        return True
