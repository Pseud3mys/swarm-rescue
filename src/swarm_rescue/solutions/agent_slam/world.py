"""Mémoire partagée d'un drone (PLAN_CERVEAU.md, étape 2) : ce que l'essaim sait des blessés, des drones, du centre de
secours et des épaves, construit sur net.py (flux « etat », relayé par tous, dernière version par clé).

Ce que chaque drone publie (clé -> données), en SON repère global (corrigé à la réception par Slam.to_mine) :
  ("drone",)            (pas, x, y, mission, porte)                   tous les DRONE_EVERY pas
  ("blesse", id)        (pas vu, x, y, catégorie, état[, (ax, ay)])    quand il change (état, > MOVE px) ou tous les
                                                                       WOUNDED_EVERY pas ; état « oublie » quand ma
                                                                       piste disparaît. (ax, ay) : sa place avant d'être
                                                                       tenu / pris / sauvé (ancre, voir Fusion)
  ("secours",)          (x, y)                                         quand il change de plus de MOVE px
  ("epave", (x, y))     (pas, x, y)                                    épave confirmée (zones.py), une fois
  ("porte", kind, x, y) (x, y, ux, uy)                                 passage sans radio / sans GPS (zones.gates), une fois
  ("lien", kind, i, j)  (x1, y1, ux1, uy1, x2, y2, ux2, uy2)           entrée -> sortie de la même zone, une fois
  ("soupcons",)         [(origine, x, y, ux, uy, pas)]                 mes soupçons en cours, remplacés à chaque changement
  ("vide", (x, y))      (pas, x, y, r)                                 place vue vide (fantôme) ou blessé pris là, une fois :
                                                                       toute annonce libre / perdue plus ancienne à moins de
                                                                       r px est retirée, chez tous

États d'un blessé : libre, tenu (par moi), pose (posé exprès), sauve, perdu
(plus vu à sa place). Un blessé sauvé le reste : un vieux message ne le fait pas revenir ; sa piste effacée, son annonce
« sauve » reste (pas d'« oublie ») et je la garde moi-même (_saved) : son ancre absorbe toujours les vieilles annonces
« libre » de sa place d'origine (sinon : blessés imaginaires après une dépose).

Fusion (comme swarm/world.fuse_tracks, en plus simple) : toutes les pistes, les miennes d'abord puis par fraîcheur,
regroupées à moins de GATE px ; dans un groupe, la plus récente donne l'état et la position, sauf « sauve » qui gagne.
Ancre : un blessé qui bouge (tenu, pris, sauvé, posé) ne fusionne plus par position avec les vieilles annonces de sa
place d'origine. Chaque annonce de blessé en mouvement porte donc l'ancre (sa dernière place libre) : toute annonce libre
plus ancienne à moins de GATE px de l'ancre est le même blessé et tombe dans son groupe (pas de fantôme à l'ancienne place).
Elle est déterministe : deux drones qui ont les mêmes données obtiennent les mêmes blessés.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .tracks import GATE, WOUNDED

MOVING = ("tenu", "pris", "sauve", "pose")      # états où le blessé n'est plus à sa place d'origine
FREEISH = ("libre", "perdu")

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
        self.wounded_rx: dict = {}      # (origine, id) -> (pas, x, y, cat, état, ancre), en mon repère
        self.rescue_rx: dict = {}       # origine -> (x, y)
        self.wrecks_rx: dict = {}       # (origine, clé) -> (pas, x, y)
        self._pub_w: dict = {}          # id -> (pas publié, x, y, état)
        self._saved: dict = {}          # id -> (pas, (x, y), cat, ancre) : mes blessés sauvés, gardés après leur piste
        self._an: dict = {}             # id de ma piste -> (état, ancre ou None)
        self._free_pos: dict = {}       # id de ma piste -> dernière place où elle était libre
        self._pub_r = None
        self._pub_wrecks: set = set()
        self.gates_rx: dict = {}        # (origine, kind, x, y) -> (x, y, ux, uy), en mon repère
        self.links_rx: dict = {}        # (origine, kind, i, j) -> (entrée, sortie), en mon repère
        self.suspects_rx: dict = {}     # origine de l'annonceur -> [(suspect, x, y, ux, uy, pas)], en mon repère
        self._pub_g: set = set()
        self._pub_s = None
        self._last_drone = -10 ** 9
        self.vides: dict = {}           # (origine, clé) -> (pas, x, y, r), en mon repère
        self._pub_v: list = []          # mes places vides à publier

    # ------------------------------------------------------------------ réception
    def comm_in(self, it, fr=None) -> bool:
        """Donnée du flux « etat » de l'agent ; False si elle n'est pas pour moi. fr : la conversion commune des
        positions reçues (Slam.to_mine / dir_to_mine) ; None : aucune."""
        k = it.key[0]

        def move(x, y):
            if fr is None:
                return float(x), float(y)
            p = fr.to_mine(it.origin, (x, y))
            return float(p[0]), float(p[1])

        def gate(x, y, ux, uy):                        # passage : position déplacée, direction tournée
            if fr is None:
                return float(x), float(y), float(ux), float(uy)
            u = fr.dir_to_mine(it.origin, (ux, uy), (x, y))
            return (*move(x, y), float(u[0]), float(u[1]))

        if k == "drone":
            t, x, y, kind, carrying, *rest = it.data
            self.drones[it.origin] = (t, *move(x, y), kind, carrying, bool(rest[0]) if rest else True)
        elif k == "blesse":
            t, x, y, cat, st, *an = it.data
            old = self.wounded_rx.get((it.origin, it.key[1]))
            if old is not None and old[4] == "sauve":     # un blessé sauvé le reste (ni « oublie », ni vieux message)
                return True
            self.wounded_rx[(it.origin, it.key[1])] = (t, *move(x, y), cat, st, move(*an[0]) if an and an[0] else None)
        elif k == "vide":
            t, x, y, r = it.data
            self.vides[(it.origin, it.key[1])] = (t, *move(x, y), r)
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
        return "perdu" if q.lost else "libre"

    def _anchor(self, q, st):
        """Ancre de ma piste q : sa dernière place libre, tant qu'elle est tenue / prise / sauvée / posée."""
        if st not in MOVING:
            self._free_pos[q.id] = (float(q.pos[0]), float(q.pos[1]))
            self._an[q.id] = (st, None)
            return None
        old = self._an.get(q.id)
        a = old[1] if old and old[0] in MOVING else None
        if a is None:
            a = self._free_pos.get(q.id, (float(q.pos[0]), float(q.pos[1])))
        self._an[q.id] = (st, a)
        return a

    def comm_out(self, t, pos, kind, carrying, tracks, rescue, wrecks, zones=None, gps_ok: bool = True) -> list:
        """[(flux, clé, données, octets)] à publier ce pas."""
        out = []
        if t - self._last_drone >= DRONE_EVERY and pos is not None:
            self._last_drone = t
            out.append(("etat", ("drone",), (t, float(pos[0]), float(pos[1]), str(kind), bool(carrying), bool(gps_ok)), 25))
        live = set()
        for q in tracks:
            if q.kind != WOUNDED or getattr(q, "id", None) is None:
                continue
            live.add(q.id)
            st = self.track_state(q)
            an = self._anchor(q, st)
            old = self._pub_w.get(q.id)
            if old is not None and old[3] == st and t - old[0] < WOUNDED_EVERY \
                    and math.hypot(q.pos[0] - old[1], q.pos[1] - old[2]) < MOVE:
                continue
            self._pub_w[q.id] = (t, float(q.pos[0]), float(q.pos[1]), st)
            out.append(("etat", ("blesse", q.id), (int(q.t), float(q.pos[0]), float(q.pos[1]), q.cat, st) + ((an,) if an else ()),
                        24 + (8 if an else 0)))
        for i in [i for i in self._pub_w if i not in live]:      # piste disparue (doublon fondu, fantôme, sauvé)
            if i in self._saved:                # sauvé (Hand efface la piste à la dépose) : « sauve » publié une fois,
                if self._pub_w[i][3] != "sauve":    # avec son ancre ; l'annonce reste et absorbe les vieilles annonces
                    ts, p, c, an = self._saved[i]   # « libre » / « perdu » de sa place d'origine
                    self._pub_w[i] = (t, p[0], p[1], "sauve")
                    out.append(("etat", ("blesse", i), (ts, p[0], p[1], c, "sauve") + ((an,) if an else ()),
                                24 + (8 if an else 0)))
                continue
            _, x, y, st0 = self._pub_w.pop(i)
            out.append(("etat", ("blesse", i), (t, x, y, "?", "oublie"), 24))
        for key, d in self._pub_v:
            out.append(("etat", ("vide", key), d, 20))
        self._pub_v = []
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

    def empty_at(self, t, pos, r) -> None:
        """Place vue vide (fantôme) ou blessé pris là : les annonces libres / perdues plus anciennes à moins de r px
        ne comptent plus, chez moi et chez tous ceux qui l'apprennent."""
        x, y = float(pos[0]), float(pos[1])
        key = (int(round(x / 20)), int(round(y / 20)))
        self.vides[(self.me, key)] = (int(t), x, y, float(r))
        self._pub_v.append((key, (int(t), x, y, float(r))))

    def saved(self, q) -> None:
        """Ma piste q vient d'être déposée au centre (body, avant que Hand ne l'efface) : gardée comme sauvée."""
        if q is None or getattr(q, "id", None) is None:
            return
        old = self._an.get(q.id)
        an = old[1] if old and old[1] is not None else self._free_pos.get(q.id)
        self._saved[q.id] = (int(q.t), (float(q.pos[0]), float(q.pos[1])), q.cat, an)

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
        mine = []
        for q in tracks:
            if q.kind == WOUNDED:
                st = self.track_state(q)
                mine.append(((self.me, getattr(q, "id", -1)), int(q.t), q.pos, q.cat, st, q, self._anchor(q, st)))
        ids = {getattr(q, "id", None) for q in tracks if q.kind == WOUNDED}
        mine += [((self.me, i), t, np.array(p, float), c, "sauve", None, a)        # sauvés par moi, piste effacée
                 for i, (t, p, c, a) in self._saved.items() if i not in ids]
        rx = [(k, v[0], np.array(v[1:3]), v[3], v[4], None, v[5]) for k, v in self.wounded_rx.items() if v[4] != "oublie"]
        V = list(self.vides.values())
        allr = sorted([e for e in mine + rx if e[4] not in FREEISH                 # place vue vide depuis : retirée
                       or not any(v[0] > e[1] and math.hypot(e[2][0] - v[1], e[2][1] - v[2]) < v[3] for v in V)],
                      key=lambda e: (-e[1], e[0]))
        groups: list = []
        anchors: list = []                                # (ancre, pas, groupe) des blessés en mouvement
        for src, t, pos, cat, st, q, an in allr:
            g = None
            if st in FREEISH:                             # vieille annonce de la place d'origine d'un blessé emporté
                g = next((a[2] for a in anchors if a[1] > t and math.hypot(pos[0] - a[0][0], pos[1] - a[0][1]) < GATE), None)
                if g is not None:
                    g.sources.append(src)
                    continue
            g = next((g for g in groups if np.linalg.norm(g.pos - pos) < GATE), None)
            if g is None:
                groups.append(Wounded(np.array(pos, float), st, t, cat, [src], q))
                if an and st in MOVING:
                    anchors.append((an, t, groups[-1]))
                continue
            if an and st in MOVING and not any(a[2] is g for a in anchors):
                anchors.append((an, t, g))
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

    def alive_at(self, x, y, r, since, r_nogps=None) -> bool:
        """Preuve de vie : un drone annoncé à moins de r px de (x, y) depuis le pas `since`."""
        rn = r if r_nogps is None else max(r, r_nogps)
        return any(d[0] >= since and math.hypot(d[1] - x, d[2] - y) < (r if (len(d) <= 5 or d[5]) else rn)
                   for d in self.drones.values())
