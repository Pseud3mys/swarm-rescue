"""Zone de dépose ouverte : les cases d'où un rayon sémantique a vraiment touché le centre de secours, mises en commun.

Le sémantique ne traverse pas les murs et ne prend jamais un mur pour le centre. Un rayon qui touche le centre prouve donc
deux choses : son point d'arrivée est sur la surface, et rien ne sépare ce point des cases que le rayon vient de traverser.
Une case hors de cette zone n'est pas « fermée », elle n'est pas prouvée : on n'y pose pas. Un mur collé au centre (F01, à une
case) n'a ainsi besoin d'aucune règle : aucun rayon n'arrive au centre à travers lui.

Chaque drone remplit la sienne (`see`), la publie (`pack`, clé ("depose",) de world.py) et y joint celles reçues (`receive`) :
un porteur qui n'a jamais vu le centre connaît quand même les places. Lu par la main (handling._drop_point, _drop_open) et par la
carte de debug (perf/slam/slam_view.py).
"""
from __future__ import annotations

import math

import numpy as np

CELL = 6.0              # px : côté d'une case
REACH = (9.0, 45.0)     # px : bout du rayon gardé, distance à la surface (au plus : handling.STAND_R)
STEP = 3.0              # px entre deux points pris sur un rayon
PUB_EVERY = 20          # pas entre deux publications de ma zone, si elle a changé


class DropZone:
    def __init__(self):
        self.mine: dict = {}            # case (ix, iy) -> (distance à la surface, x, y) : le point touché le plus proche
        self._rx: dict = {}             # origine -> la même chose, reçue
        self._all = None                # réunion (cache), None : à refaire
        self._pub = (-PUB_EVERY, 0)     # (pas, nombre de cases) de ma dernière publication

    # ------------------------------------------------------------------ remplir
    def see(self, pos, theta: float, sem) -> None:
        """Mes rayons sémantiques de ce pas : (type, distance, angle, porté)."""
        rays = [(d, theta + a) for k, d, a, _ in (sem if sem is not None else ()) if k == 2.0 and d > REACH[0]]
        if not rays:
            return
        s = np.arange(REACH[0], REACH[1] + 1e-6, STEP)
        new = False
        for d, a in rays:
            u = np.array((math.cos(a), math.sin(a)))
            hit = np.asarray(pos, float)[:2] + d * u
            r = s[s <= d]
            cells = np.floor((hit - r[:, None] * u) / CELL).astype(int).tolist()
            for (ix, iy), s_ in zip(cells, r.tolist()):
                old = self.mine.get((ix, iy))
                if old is None or s_ < old[0]:
                    self.mine[(ix, iy)] = (s_, float(hit[0]), float(hit[1]))
                    new = True
        if new:
            self._all = None

    # ------------------------------------------------------------------ partager
    def pack(self, t: int):
        """Ma zone à publier (octets), None : rien de neuf."""
        t0, n0 = self._pub
        if t - t0 < PUB_EVERY or len(self.mine) == n0:
            return None
        self._pub = (t, len(self.mine))
        return np.array([(ix, iy, round(s), round(x), round(y)) for (ix, iy), (s, x, y) in self.mine.items()],
                        np.int16).tobytes()

    def receive(self, origin: int, data: bytes, move) -> None:
        """Zone d'un autre drone. `move(x, y)` : sa position dans mon repère ; le même décalage pour toute la zone."""
        A = np.frombuffer(data, np.int16).reshape(-1, 5).astype(float)
        c = A[:, 3:5].mean(axis=0)
        off = np.asarray(move(*c), float) - c
        cells = np.floor((A[:, :2] + 0.5) + off / CELL).astype(int).tolist()
        hits = (A[:, 3:5] + off).tolist()
        self._rx[origin] = {tuple(k): (s, *h) for k, s, h in zip(cells, A[:, 2].tolist(), hits)}
        self._all = None

    # ------------------------------------------------------------------ lire
    def cells(self) -> dict:
        """Toutes les cases ouvertes connues, les miennes et les reçues."""
        if self._all is None:
            out = dict(self.mine)
            for z in self._rx.values():
                for k, v in z.items():
                    if k not in out or v[0] < out[k][0]:
                        out[k] = v
            self._all = out
        return self._all

    def places(self):
        """(milieux des cases (n, 2), points de surface touchés (n, 2), large (n,)). Large : les huit cases voisines sont
        ouvertes aussi, le passage a la largeur d'un blessé ; sinon c'est le bord de la zone, souvent un bout de mur."""
        z = self.cells()
        K = np.array(list(z), float).reshape(-1, 2)
        V = np.array(list(z.values()), float).reshape(-1, 3)
        wide = np.array([all((ix + i, iy + j) in z for i in (-1, 0, 1) for j in (-1, 0, 1)) for ix, iy in z], bool)
        return (K + 0.5) * CELL, V[:, 1:], wide

    def open_at(self, p) -> bool:
        """Le centre a-t-il été touché depuis la case du point `p`, ou une case voisine ?"""
        z = self.cells()
        ix, iy = int(math.floor(p[0] / CELL)), int(math.floor(p[1] / CELL))
        return any((ix + i, iy + j) in z for i in (-1, 0, 1) for j in (-1, 0, 1))
