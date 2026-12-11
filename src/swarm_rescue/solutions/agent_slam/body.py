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

import numpy as np

from .base import Navigator
from .config import Params
from .handling import Hand
from .net import Beacon, Net
from .semantic import SemanticMap
from .slam import Frame
from .tracks import DRONE, WOUNDED
from .wallmap import LecteurCarte
from .world import World
from .zones import KILL_R, Zones

SEM_EVERY = 40
RESCUE_SOLID = os.environ.get("RESCUE_SOLID", "0") == "1"     # surface du centre de secours = obstacle de route
# (essai : le drone ne sortait plus de la zone de départ, plus de frontières ; coupé, à revoir)

BUSY = ("approche", "saisie", "tenu", "porte", "depose", "pose", "aligne", "pousse")


class Body:
    def __init__(self, size_area, brain=None, t_limit=None, params: Params | None = None, side="devant",
                 turn="arrivee", me: int = 0):
        self.me = me
        self.nav = Navigator(size_area, params, controller=os.environ.get("SLAM_CTL") or "ancien")
        self.p, self.slam = self.nav.p, self.nav.slam
        self.hand = Hand(self.nav, side, turn)
        self.brain = brain
        self.t_limit = t_limit
        self.home = None
        self.rescue = None            # centre de secours vu (moyenne des points vus)
        self.kind = "idle"            # mission en cours, posée par le cerveau
        self.blacklist: list = []     # (point, jusqu'au pas)
        self._progress = (0, None)    # (pas, position) : détection de blocage
        self.events: list = []        # (pas, quoi, détail) : journal de mission
        self.plan_drop = None         # (piste, position) -> (point, mur) pour poser au lieu de livrer ; None : livrer
        self.reader = LecteurCarte()  # noms des blessés collés vus (track.msg)
        self.read_walls = False       # lecteur actif (coût : ~3 scans virtuels par lecture)
        self.posed_at: list = []      # où on a posé des blessés exprès
        self.sem = SemanticMap(self.p, me=me)                # carte sémantique (passages, régions), tous les SEM_EVERY pas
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
        if self._pose is not None:
            t0 = time.perf_counter()
            self._radio_in(f.t, received or ())
            self.comm_ms.append(1e3 * (time.perf_counter() - t0))
        return self._pose

    # ------------------------------------------------------------------ radio (net.py)
    def _radio_in(self, t, received) -> None:
        net = self.net
        net.ingest(received, t)
        for s in net.heard:                                # voisins entendus : crochet des zones (silences)
            b = net.beacons.get(s)
            if b is not None:
                self.zones.heard(s, t, (b.x, b.y), (b.vx, b.vy))
        for it in net.take_new():
            k = it.key[0]
            if k in ("sub", "pose"):
                self.slam.comm_in(it)
            elif k in ("bloc", "zone", "in"):
                self.sem.comm_in(it, self.slam.offset_at)
            elif not self.world.comm_in(it, self.slam.offset_at):
                self.on_item(it)
        tr = self.slam.tracker.tracks
        self.slam.extra_bodies = [w.pos for w in self.world.wounded(tr)            # cachés dans ma carte rendue
                                  if w.mine is None and w.state in ("libre", "perdu", "pose")]
        pos = self.nav.pos
        wrecks = [w[2] for w in self.zones.wrecks if w[3]]
        for st, key, data, size in (self.slam.comm_out(t, bool(net.neighbors(t))) + self.sem.comm_out(t)
                                    + self.world.comm_out(t, pos, self.kind, self._carrying, self.slam.tracker.tracks,
                                                          self.rescue, wrecks, self.zones)):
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
        self._see_rescue(f, pose, pos)
        self._watch_zones(f, pos)
        if self.read_walls and f.t % 5 == 0:              # blessés collés : lire leur nom dans la carte
            self.reader.step(self.slam.tracker.tracks, f.t, self.slam.render_map(), self.p.lo_occ, pos)
        h = self.hand
        if f.carrying and h.state not in BUSY:             # blessé en main sans saisie de Hand (départ, reprise)
            h.track, h.state = None, "tenu"
        if h.state == "tenu":
            if h.track is not None:
                h.track.held = True
            self.events.append((f.t, "saisi", np.round(pos).astype(int).tolist()))
            drop = self.plan_drop(h.track, pos) if self.plan_drop is not None and not h.no_post else None
            if drop is not None:                           # poser ailleurs (relais, message au mur)
                h.drop_at(*drop)
                self.kind = "pose"
            else:
                h.deliver(self.rescue if self.rescue is not None else self.home)
                self.kind = "rescue"
        if h.state in ("porte", "depose") and self.rescue is not None and h.mode == "secours" \
                and np.linalg.norm(h.target - self.rescue) > 30.0:
            h.target = self.rescue.copy()                  # centre vu en route : on le vise
        if h.state in BUSY:
            out = h.step(f)
            if h.state == "fini" and h.track is not None and h.mode == "pose":
                h.track.posed = True                       # posé exprès : on ne le reprend pas (piste ou place,
                self.posed_at.append(h.track.pos.copy())   # si le suivi refait une piste)
                self.events.append((f.t, "posé", np.round(h.track.pos).astype(int).tolist()))
            if h.state == "fini" and h.track is not None and h.mode == "secours":
                h.track.saved = True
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
        if self.nav.due(f.t):
            self.nav.replan(f.t, f.carrying)
            if self.brain is not None and self.brain.decide(self, f, pos):
                return h.step(f)
        fwd, lat = self.nav.command(f)
        return fwd, lat, self.nav.rotation(), int(f.carrying)

    def _watch_zones(self, f: Frame, pos) -> None:
        """Zones (zones.py) chaque pas ; sémantique tous les SEM_EVERY pas ; zones interdites -> route."""
        z = self.zones
        z.step(f.t, pos, f.comm_ok, f.gps is not None,
               [q for q in self.slam.tracker.tracks if q.kind == DRONE])
        if f.t % SEM_EVERY == (4 * self.me) % SEM_EVERY:      # étalé entre drones : pas de pic commun
            t0 = time.perf_counter()
            G = self.slam.render_map()
            self.sem.update(G.L, G.origin, f.t, self.slam.take_dirty(who="sem"))
            self.sem_ms.append(1e3 * (time.perf_counter() - t0))
        self.nav.planner.set_zones([(x, y, r) for x, y, r, conf in z.discs if conf]
                                   + [(x, y, KILL_R) for x, y in self.world.wrecks()]
                                   + [(s[0] + 50.0 * s[2], s[1] + 50.0 * s[3], 75.0) for s in z.live_suspects.values()]
                                   + ([(x, y, 5.0) for x, y in self.slam.rescue_pts] if RESCUE_SOLID else []))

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
        t0, p0 = self._progress
        if p0 is None or np.linalg.norm(pos - p0) > 15.0:
            self._progress = (t, pos.copy())
        elif t - t0 > 60:
            if self.goal is not None:
                self.blacklist.append((self.goal.copy(), t + 200))
            self.nav.clear_goal()
            self._progress = (t, pos.copy())

    def frontiers(self):
        """Frontières à explorer (frontiers.py) : ombres des blessés connus (mémoire partagée) et du centre comptées
        comme vues ; zones interdites déjà murs dans la route."""
        sh = [w.pos for w in self.world.wounded(self.slam.tracker.tracks) if w.state != "oublie"]
        if self.rescue is not None:
            sh.append(self.rescue)
        return self.nav.frontier_pieces(sh)

    def banned(self, q, t) -> bool:
        return any(u > t and np.linalg.norm(q - b) < 40.0 for b, u in self.blacklist)

    def go_home(self) -> bool:
        """Mission « rentrer », toujours sur le chemin de la base : la base ; sinon plus large ; sinon le point de ma
        trajectoire le plus proche du départ qu'une route atteint (le chemin par lequel je suis venu)."""
        if self.home is None:
            return False
        if self.kind == "home" and self.goal is not None:
            return True
        if self.set_mission("home", self.home, 120.0) or self.set_mission("home", self.home, 250.0):
            return True
        tr = self.slam.traj
        for i in np.linspace(0, len(tr) - 1, num=min(8, len(tr))).astype(int):
            if self.set_mission("home", np.array(tr[i][1:3], float), 60.0):
                return True
        return False

    def set_mission(self, kind, target, radius=60.0) -> bool:
        if not self.nav.set_goal(target, radius):
            return False
        self.kind = kind
        return True
