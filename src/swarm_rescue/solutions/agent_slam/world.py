"""Mémoire partagée d'un drone (PLAN_CERVEAU.md, étape 2) : ce que l'essaim sait des blessés, des drones, du centre de
secours et des épaves, construit sur net.py (flux « etat », relayé par tous, dernière version par clé).

Ce que chaque drone publie (clé -> données), en SON repère global (corrigé à la réception par Slam.offset_at) :
  ("drone",)            (pas, x, y, mission, porte)                   tous les DRONE_EVERY pas
  ("blesse", id)        (pas vu, x, y, catégorie, état)                quand il change (état, > MOVE px) ou tous les
                                                                       WOUNDED_EVERY pas ; état « oublie » quand ma
                                                                       piste disparaît
  ("secours",)          (x, y)                                         quand il change de plus de MOVE px
  ("epave", (x, y))     (pas, x, y)                                    épave confirmée (zones.py), une fois
  ("porte", kind, x, y) (x, y, ux, uy)                                 passage sans radio / sans GPS (zones.gates), une fois
  ("lien", kind, i, j)  (x1, y1, ux1, uy1, x2, y2, ux2, uy2)           entrée -> sortie de la même zone, une fois
  ("soupcons",)         [(origine, x, y, ux, uy, pas)]                 mes soupçons en cours, remplacés à chaque changement

États d'un blessé : libre, tenu (par moi), pris (vu porté par un autre, étape 3), pose (posé exprès), sauve, perdu
(plus vu à sa place). Un blessé sauvé le reste : un vieux message ne le fait pas revenir.

Fusion (comme swarm/world.fuse_tracks, en plus simple) : toutes les pistes, les miennes d'abord puis par fraîcheur,
regroupées à moins de GATE px ; dans un groupe, la plus récente donne l'état et la position, sauf « sauve » qui gagne.
Elle est déterministe : deux drones qui ont les mêmes données obtiennent les mêmes blessés.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .tracks import GATE, WOUNDED

DRONE_EVERY = 10        # pas entre deux annonces de ma position
WOUNDED_EVERY = 100     # pas : une piste inchangée est republiée (preuve qu'elle tient)
MOVE = 15.0             # px : un blessé (ou le centre) qui a bougé d'autant est republié
STALE = 60              # pas sans nouvelle d'un drone (direct ou relayé) : muet, pour le crochet Zones.missing


@dataclass
class Wounded:
    """Un blessé tel que l'essaim le croit."""
    pos: np.ndarray
    state: str
    t: int                              # dernier pas où quelqu'un l'a vu
    cat: str
    sources: list = field(default_factory=list)   # [(origine, id)]
    mine: object = None                 # ma piste (tracks.Track) s'il en fait partie


class World:
    def __init__(self, me: int):
        self.me = me
        self.drones: dict = {}          # origine -> (pas, x, y, mission, porte), en mon repère
        self.wounded_rx: dict = {}      # (origine, id) -> (pas, x, y, cat, état), en mon repère
        self.rescue_rx: dict = {}       # origine -> (x, y)
        self.wrecks_rx: dict = {}       # (origine, clé) -> (pas, x, y)
        self._pub_w: dict = {}          # id -> (pas publié, x, y, état)
        self._pub_r = None
        self._pub_wrecks: set = set()
        self.gates_rx: dict = {}        # (origine, kind, x, y) -> (x, y, ux, uy), en mon repère
        self.links_rx: dict = {}        # (origine, kind, i, j) -> (entrée, sortie), en mon repère
        self.suspects_rx: dict = {}     # origine de l'annonceur -> [(suspect, x, y, ux, uy, pas)], en mon repère
        self._pub_g: set = set()
        self._pub_s = None
        self._last_drone = -10 ** 9

    # ------------------------------------------------------------------ réception
    def comm_in(self, it, tf=None) -> bool:
        """Donnée du flux « etat » de l'agent ; False si elle n'est pas pour moi."""
        k = it.key[0]

        def move(x, y):
            if tf is None:
                return float(x), float(y)
            T = tf(it.origin, (x, y))
            c, s = math.cos(T[2]), math.sin(T[2])
            return T[0] + c * x - s * y, T[1] + s * x + c * y

        def gate(x, y, ux, uy):                        # passage : position déplacée, direction tournée
            if tf is None:
                return float(x), float(y), float(ux), float(uy)
            a = tf(it.origin, (x, y))[2]
            c, s = math.cos(a), math.sin(a)
            return (*move(x, y), c * ux - s * uy, s * ux + c * uy)

        if k == "drone":
            t, x, y, kind, carrying = it.data
            self.drones[it.origin] = (t, *move(x, y), kind, carrying)
        elif k == "blesse":
            t, x, y, cat, st = it.data
            self.wounded_rx[(it.origin, it.key[1])] = (t, *move(x, y), cat, st)
        elif k == "secours":
            self.rescue_rx[it.origin] = move(*it.data)
        elif k == "epave":
            t, x, y = it.data
            self.wrecks_rx[(it.origin, it.key[1])] = (t, *move(x, y))
        elif k == "porte":
            self.gates_rx[(it.origin, *it.key[1:])] = gate(*it.data)
        elif k == "lien":
            d = it.data
            self.links_rx[(it.origin, *it.key[1:])] = (gate(*d[:4]), gate(*d[4:]))
        elif k == "soupcons":
            self.suspects_rx[it.origin] = [(o, *gate(x, y, ux, uy), t) for o, x, y, ux, uy, t in it.data]
        else:
            return False
        return True

    # ------------------------------------------------------------------ publication
    @staticmethod
    def track_state(q) -> str:
        if getattr(q, "saved", False):
            return "sauve"
        if getattr(q, "held", False):
            return "tenu"
        if getattr(q, "posed", False):
            return "pose"
        if getattr(q, "taken", None) is not None:
            return "pris"
        return "perdu" if q.lost else "libre"

    def comm_out(self, t, pos, kind, carrying, tracks, rescue, wrecks, zones=None) -> list:
        """[(flux, clé, données, octets)] à publier ce pas."""
        out = []
        if t - self._last_drone >= DRONE_EVERY and pos is not None:
            self._last_drone = t
            out.append(("etat", ("drone",), (t, float(pos[0]), float(pos[1]), str(kind), bool(carrying)), 24))
        live = set()
        for q in tracks:
            if q.kind != WOUNDED or getattr(q, "id", None) is None:
                continue
            live.add(q.id)
            st = self.track_state(q)
            old = self._pub_w.get(q.id)
            if old is not None and old[3] == st and t - old[0] < WOUNDED_EVERY \
                    and math.hypot(q.pos[0] - old[1], q.pos[1] - old[2]) < MOVE:
                continue
            self._pub_w[q.id] = (t, float(q.pos[0]), float(q.pos[1]), st)
            out.append(("etat", ("blesse", q.id), (int(q.t), float(q.pos[0]), float(q.pos[1]), q.cat, st), 24))
        for i in [i for i in self._pub_w if i not in live]:      # piste disparue (doublon fondu, fantôme)
            _, x, y, _ = self._pub_w.pop(i)
            out.append(("etat", ("blesse", i), (t, x, y, "?", "oublie"), 24))
        if rescue is not None and (self._pub_r is None or np.linalg.norm(rescue - self._pub_r) > MOVE):
            self._pub_r = np.array(rescue, float)
            out.append(("etat", ("secours",), (float(rescue[0]), float(rescue[1])), 12))
        for w in wrecks:
            key = (int(round(w[0] / 20)), int(round(w[1] / 20)))
            if key not in self._pub_wrecks:
                self._pub_wrecks.add(key)
                out.append(("etat", ("epave", key), (t, float(w[0]), float(w[1])), 16))
        if zones is not None:
            out += self._zones_out(zones)
        return out

    def _zones_out(self, z) -> list:
        """Passages, liens (une fois chacun) et soupçons (liste remplacée quand elle change) de zones.py."""
        out = []
        for kind in ("radio", "gps"):
            for g in z.gates[kind]:
                key = ("porte", kind, int(round(g[0])), int(round(g[1])), int(round(10 * g[2])))
                if key not in self._pub_g:
                    self._pub_g.add(key)
                    out.append(("etat", key, tuple(g), 20))
            for a, b in z.links[kind]:
                key = ("lien", kind, tuple(int(round(v)) for v in a[:2]), tuple(int(round(v)) for v in b[:2]))
                if key not in self._pub_g:
                    self._pub_g.add(key)
                    out.append(("etat", key, (*a, *b), 36))
        cur = tuple(sorted((o, *s) for o, s in z.suspects.items()))
        if cur != self._pub_s:
            self._pub_s = cur
            out.append(("etat", ("soupcons",), [tuple(c) for c in cur], 8 + 28 * len(cur)))
        return out

    # ------------------------------------------------------------------ lecture
    def wounded(self, tracks) -> list:
        """Blessés fusionnés : mes pistes et celles reçues. Les « oublie » ne comptent pas."""
        mine = [((self.me, getattr(q, "id", -1)), int(q.t), q.pos, q.cat, self.track_state(q), q)
                for q in tracks if q.kind == WOUNDED]
        rx = [(k, v[0], np.array(v[1:3]), v[3], v[4], None) for k, v in self.wounded_rx.items() if v[4] != "oublie"]
        rx.sort(key=lambda e: (-e[1], e[0]))
        groups: list = []
        for src, t, pos, cat, st, q in mine + rx:
            g = next((g for g in groups if np.linalg.norm(g.pos - pos) < GATE), None)
            if g is None:
                groups.append(Wounded(np.array(pos, float), st, t, cat, [src], q))
                continue
            g.sources.append(src)
            if q is not None and g.mine is None:
                g.mine = q
            if st == "sauve" or (g.state != "sauve" and t > g.t):
                g.state = st
            if t > g.t:
                g.t, g.pos, g.cat = t, np.array(pos, float), cat if cat != "?" else g.cat
        return groups

    def rescue(self, own):
        """Centre de secours : le mien, sinon un reçu."""
        if own is not None:
            return own
        return np.array(next(iter(self.rescue_rx.values())), float) if self.rescue_rx else None

    def wrecks(self) -> list:
        return [(x, y) for _, x, y in self.wrecks_rx.values()]

    def gates(self, kind) -> list:
        """Passages que d'autres ont annoncés (sans doublon avec les miens : c'est Zones qui fusionne)."""
        return [g for (o, k, *_), g in self.gates_rx.items() if k == kind]

    def mute(self, t) -> list:
        """Drones dont personne n'a de nouvelle depuis STALE pas (ni directe ni relayée)."""
        return [o for o, d in self.drones.items() if t - d[0] > STALE]

    def alive_at(self, x, y, r, since) -> bool:
        """Preuve de vie : un drone annoncé à moins de r px de (x, y) depuis le pas `since`."""
        return any(d[0] >= since and math.hypot(d[1] - x, d[2] - y) < r for d in self.drones.values())
