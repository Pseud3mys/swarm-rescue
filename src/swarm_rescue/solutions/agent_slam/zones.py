"""Zones spéciales d'un drone seul, prêtes pour une couche radio (reprise compacte de swarm/brain_zones.py).

Sans radio (ce que le drone sait seul) :
  - passages d'une zone sans radio / sans GPS : MON signal se coupe ou revient -> passage = dernière position avec le
    signal, orienté vers l'intérieur (sens de marche des 10 derniers pas) ; envoyé à la sémantique (zone_cross,
    zone_inside) ; entrée puis sortie de la même zone -> lien ;
  - épave possible : une piste de DRONE immobile (catégorie fixe, < 20 px en kill_confirm pas) que rien n'explique
    (pas garée près d'une entrée sans radio connue) -> disque de prudence (provisoire) dans la route.
Avec une radio (crochets à remplir par la couche com, inactifs sinon) :
  - heard(origine, t, pos, vel) : voisin entendu ; un voisin proche (< 200 px) en marche qui se tait d'un coup alors
    que MA radio marche -> soupçon : disque provisoire juste devant son dernier point ; il reparle -> levé ;
  - missing(t) -> origines muettes : une épave possible qu'un drone muet a pu atteindre devient CONFIRMÉE.
Zone confirmée : disque interdit (route) ; provisoire : interdit aussi tant qu'il dure (prudence), oublié après 600 pas.

    z = Zones(semantic) ; z.step(t, pos, comm_ok, gps_ok, carrying, drone_tracks) ; z.discs -> [(x, y, r, confirmé)]
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

KILL_R = 75.0           # px : disque autour d'une épave / devant un soupçon
KILL_CONFIRM = 40       # pas d'immobilité avant de dire « épave possible »
STILL_R = 20.0          # px : immobile
MERGE = 30.0            # px : deux passages plus proches, tournés pareil = le même
AHEAD = 50.0            # px : soupçon, centre du disque devant son dernier point
LEASE = 10              # pas : un voisin entendu il y a moins que ça parle encore
PROV_LIFE = 600         # pas : un disque provisoire sans nouvelle tombe
ENTRY_R = 80.0          # px : un drone immobile près d'une entrée sans radio connue est garé, pas une épave


class Zones:
    def __init__(self, semantic=None):
        self.sem = semantic
        self.gates = {"radio": [], "gps": []}          # (x, y, ux, uy) : passages, vers l'intérieur
        self.links = {"radio": [], "gps": []}          # (entrée, sortie)
        self._in = {"radio": None, "gps": None}        # passage d'entrée de la zone où je suis
        self._prev = {"radio": True, "gps": True}
        self._ok = {"radio": None, "gps": None}        # dernière position avec le signal
        self._hist = deque(maxlen=10)
        self.wrecks: list = []                         # [premier pas, dernier pas, position, confirmée]
        self.suspects: dict = {}                       # origine -> (x, y, ux, uy, t)
        self.neigh: dict = {}                          # origine -> (t, pos, vel)
        self.missing = None                            # crochet radio : t -> [origines muettes] ; None sans radio
        self.log: list = []                            # (t, quoi, détail)
        self.discs: list = []

    # ------------------------------------------------------------------ crochets radio
    def heard(self, origin, t, pos, vel) -> None:
        self.neigh[origin] = (t, np.asarray(pos, float), np.asarray(vel, float))
        if self.suspects.pop(origin, None) is not None:
            self.log.append((t, "soupçon levé", origin))

    # ------------------------------------------------------------------ un pas
    def step(self, t, pos, comm_ok: bool, gps_ok: bool, drone_tracks=()) -> None:
        pos = np.asarray(pos, float)
        self._hist.append(pos.copy())
        for kind, ok in (("radio", comm_ok), ("gps", gps_ok)):
            if ok:
                self._ok[kind] = pos.copy()
            if ok != self._prev[kind] and len(self._hist) == self._hist.maxlen and self._ok[kind] is not None:
                self._cross(t, kind, entering=not ok)
            self._prev[kind] = ok
            if self.sem is not None:
                self.sem.zone_inside(kind, pos, not ok)
        if comm_ok:
            self._silences(t, pos)
        self._wrecks(t, drone_tracks)
        self._discs(t)

    def _cross(self, t, kind, entering) -> None:
        u = self._hist[-1] - self._hist[0]
        n = float(np.linalg.norm(u))
        if n < 3.0:
            return                                     # presque immobile : sens inconnu
        u = u / n if entering else -u / n              # vers l'intérieur
        x1 = self._ok[kind]
        g = next((g for g in self.gates[kind] if math.hypot(g[0] - x1[0], g[1] - x1[1]) < MERGE
                  and g[2] * u[0] + g[3] * u[1] > 0.0), None)
        if g is None:
            g = (round(float(x1[0]), 1), round(float(x1[1]), 1), round(float(u[0]), 2), round(float(u[1]), 2))
            self.gates[kind].append(g)
        self.log.append((t, f"{kind} {'entrée' if entering else 'sortie'}", g))
        if self.sem is not None:
            prev = self._hist[-2] if len(self._hist) > 1 else self._hist[-1]
            self.sem.zone_cross(kind, prev, self._hist[-1], entering)
        if entering:
            self._in[kind] = g
        elif self._in[kind] is not None:
            if g != self._in[kind] and (self._in[kind], g) not in self.links[kind]:
                self.links[kind].append((self._in[kind], g))
            self._in[kind] = None

    def near_entry(self, xy) -> bool:
        """Près d'un passage d'entrée sans radio connu (un drone s'y tait, s'y gare)."""
        return any(math.hypot(g[0] + 30 * g[2] - xy[0], g[1] + 30 * g[3] - xy[1]) < ENTRY_R for g in self.gates["radio"])

    # ------------------------------------------------------------------ coupures vues de dehors (radio)
    def _silences(self, t, pos) -> None:
        for o, (tl, p, v) in self.neigh.items():
            if t - tl < LEASE or o in self.suspects or t - tl > LEASE + 5:
                continue                               # parle encore, déjà suspect, ou silence ancien (déjà vu)
            sp = float(np.linalg.norm(v))
            if sp > 0.3 and float(np.linalg.norm(p - pos)) < 200.0 and not self.near_entry(p):
                self.suspects[o] = (float(p[0]), float(p[1]), float(v[0] / sp), float(v[1] / sp), t)
                self.log.append((t, "soupçon", o))

    # ------------------------------------------------------------------ épaves
    def _wrecks(self, t, drone_tracks) -> None:
        for q in drone_tracks:
            if q.lost or t - q.t > 2:
                continue
            w = next((w for w in self.wrecks if np.linalg.norm(w[2] - q.pos) < 30.0), None)
            if w is None:
                self.wrecks.append([t, t, q.pos.copy(), False])
                continue
            if np.linalg.norm(w[2] - q.pos) > STILL_R:  # bouge : pas une épave, on repart de là
                w[0], w[2] = t, q.pos.copy()
            w[1] = t
        keep = []
        mute = self.missing(t) if self.missing is not None else None
        for w in self.wrecks:
            seen = w[1] - w[0]
            if t - w[1] > (PROV_LIFE if seen >= KILL_CONFIRM else 10):
                continue
            if seen >= KILL_CONFIRM and self.near_entry(w[2]):
                continue                               # garé à l'entrée d'une zone sans radio : vivant
            if seen >= KILL_CONFIRM and not w[3] and mute:
                w[3] = True                            # il manque quelqu'un : épave confirmée
                self.log.append((t, "épave confirmée", tuple(np.round(w[2]).astype(int))))
            keep.append(w)
        self.wrecks = keep

    def _discs(self, t) -> None:
        d = [(float(w[2][0]), float(w[2][1]), KILL_R, w[3]) for w in self.wrecks if w[1] - w[0] >= KILL_CONFIRM]
        for o, s in list(self.suspects.items()):
            if t - s[4] > PROV_LIFE:
                self.suspects.pop(o)
                continue
            d.append((s[0] + AHEAD * s[2], s[1] + AHEAD * s[3], KILL_R, False))
        self.discs = d
