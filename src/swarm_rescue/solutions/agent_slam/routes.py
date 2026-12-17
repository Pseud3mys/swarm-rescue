"""Routes des porteurs annoncées par radio, et couloir de livraison : laisser passer un porteur à la base.

Pour l'instant ce module ne sert QU'À LA BASE (zone de retour, `Body.go_home`). Les bouchons ailleurs restent gérés
sans radio (avoid.py). Il reprend l'idée de l'ancien `swarm/brain_motion._park_spot` (routes annoncées des porteurs,
garés qui se rangent à côté) mais en bougeant le moins de monde possible, une seule fois chacun :

1. Annonce. Un porteur publie, tous les ROUTE_EVERY pas, le début de sa route (au plus ROUTE_LEN px, un point tous les
   ROUTE_STEP px) : flux « etat », clé ("route",), durée de vie ROUTE_TTL pas. Un drone qui l'entend le garde
   (`DeliveryRoutes.hear`) ; une donnée vide (livré, lâché) l'efface.
2. Écart unique. Les places de parking restent une affectation globale 1-à-1 (Body.go_home). Ici on ne fournit que le
   SURCOÛT de chaque place (`DeliveryRoutes.penalty`) : une place à moins de PARK_CLEAR px d'une route annoncée coûte
   PEN_ROUTE de plus. L'affectation, qui minimise le déplacement total, ne déplace donc que les garés dont la place est
   sur la route, chacun une fois et vers la place libre la plus proche ; il reste où il est ensuite (sa place n'est plus
   sur aucune route et rien ne le fait revenir).
3. Couloir de livraison, sans radio. Les routes entendues, ramenées aux abords de la zone de retour, sont gardées en
   cases de CELL px : c'est le couloir où les porteurs passent vraiment. Il coûte PEN_CORRIDOR aux places NEUVES (un
   garé à moins de NEAR_OWN px de sa place n'est pas déplacé pour ça : il faudrait des déplacements pour rien). Tant
   qu'aucune route n'a été entendue : a priori, la bande droite du centre de secours au milieu de la zone.

Tout est pur (numpy), sans Body : testable seul (tests/agent_slam/test_routes.py).
"""
from __future__ import annotations

import math

import numpy as np

ROUTE_EVERY = 8          # pas entre deux annonces de route d'un porteur
ROUTE_LEN = 520.0        # px : longueur de route annoncée (devant le porteur)
ROUTE_STEP = 40.0        # px : un point de route tous les ça
ROUTE_TTL = 40           # pas : une annonce non renouvelée est périmée
PARK_CLEAR = 52.0        # px : une place à moins de ça d'une route annoncée est « sur la route »
PEN_ROUTE = 1500.0       # coût d'une place sur une route annoncée (devant tout déplacement raisonnable)
PEN_CORRIDOR = 140.0     # coût d'une place dans le couloir appris (place neuve seulement)
NEAR_OWN = 20.0          # px : déjà posé sur la place : le couloir appris ne le déplace pas
CELL = 20.0              # px : case du couloir appris
CORRIDOR_R = 34.0        # px : une place à moins de ça d'une case apprise est dans le couloir
ZONE_MARGIN = 60.0       # px : routes apprises seulement à ce rayon de la boîte de la zone de retour
PRIOR_W = 40.0           # px : demi-largeur du couloir a priori


def route_points(path, pos, length: float = ROUTE_LEN, step: float = ROUTE_STEP) -> list:
    """Début de la route `path` (points monde) à partir du point le plus proche de `pos` : [(x, y)], `pos` en tête, un
    point tous les `step` px sur `length` px au plus. Pas de route : []."""
    if path is None or len(path) == 0:
        return []
    P = np.asarray(path, float)
    pos = np.asarray(pos, float)
    if len(P) == 1:
        return [(float(pos[0]), float(pos[1])), (float(P[0][0]), float(P[0][1]))]
    A, B = P[:-1], P[1:]
    AB = B - A
    L2 = np.maximum((AB * AB).sum(axis=1), 1e-9)
    t = np.clip(((pos - A) * AB).sum(axis=1) / L2, 0.0, 1.0)
    d = np.linalg.norm(A + t[:, None] * AB - pos, axis=1)
    i = int(np.argmin(d))
    pts = [pos] + [P[k] for k in range(i + 1, len(P))]
    out = [pts[0]]
    run, acc = 0.0, 0.0
    for q in pts[1:]:
        seg = float(np.linalg.norm(q - out[-1]))
        acc += seg
        run += seg
        if run > length:
            break
        if acc >= step or q is pts[-1]:
            out.append(q)
            acc = 0.0
    if len(out) < 2 and len(pts) > 1:
        out.append(pts[1])
    return [(float(q[0]), float(q[1])) for q in out]


def dist_to_polyline(S, pts) -> np.ndarray:
    """Distance de chaque point de S (n, 2) à la polyligne `pts` (m >= 1 points)."""
    S = np.asarray(S, float).reshape(-1, 2)
    P = np.asarray(pts, float).reshape(-1, 2)
    if len(P) == 1:
        return np.linalg.norm(S - P[0], axis=1)
    A, B = P[:-1], P[1:]
    AB = B - A
    L2 = np.maximum((AB * AB).sum(axis=1), 1e-9)
    best = np.full(len(S), np.inf)
    for a, ab, l2 in zip(A, AB, L2):
        t = np.clip(((S - a) @ ab) / l2, 0.0, 1.0)
        best = np.minimum(best, np.linalg.norm(a + t[:, None] * ab - S, axis=1))
    return best


class DeliveryRoutes:
    """Routes de porteurs entendues et couloir de livraison appris, pour la zone de retour."""

    def __init__(self):
        self.rx: dict = {}                  # porteur -> (pas, [(x, y)]) : annonce en cours (mon repère)
        self.cells: dict = {}               # (i, j) case de CELL px -> nombre de passages entendus (couloir appris)

    # ---------------------------------------------------------------------------------------------- entendre
    def hear(self, origin: int, t: int, pts, box=None) -> None:
        """Annonce de `origin` au pas t (pts : [(x, y)] dans mon repère ; vide : plus de route, livré ou lâché)."""
        if not pts:
            self.rx.pop(origin, None)
            return
        old = self.rx.get(origin)
        if old is not None and old[0] > t:
            return
        self.rx[origin] = (int(t), [(float(x), float(y)) for x, y in pts])
        self.learn(pts, box)

    def learn(self, pts, box=None) -> None:
        """Garde en cases les points de route (densifiés) proches de la boîte `box` de la zone de retour."""
        if not pts or box is None:
            return
        lo, hi = np.asarray(box[0], float) - ZONE_MARGIN, np.asarray(box[1], float) + ZONE_MARGIN
        P = np.asarray(pts, float)
        dense = [P[0]]
        for a, b in zip(P[:-1], P[1:]):
            n = max(1, int(math.hypot(*(b - a)) // (0.5 * CELL)))
            dense += [a + (b - a) * (k / n) for k in range(1, n + 1)]
        seen = set()
        for q in dense:
            if np.all(q >= lo) and np.all(q <= hi):
                seen.add((int(q[0] // CELL), int(q[1] // CELL)))
        for c in seen:
            self.cells[c] = self.cells.get(c, 0) + 1

    def forget_old(self, t: int) -> None:
        for o in [o for o, (to, _) in self.rx.items() if t - to > ROUTE_TTL]:
            del self.rx[o]

    def active(self, t: int, exclude=None) -> list:
        """Routes annoncées encore valables (polylignes), hors celle de `exclude`."""
        return [np.asarray(p, float) for o, (to, p) in self.rx.items() if o != exclude and t - to <= ROUTE_TTL]

    # ---------------------------------------------------------------------------------------------- coût des places
    def corridor_dist(self, S) -> np.ndarray:
        """Distance de chaque place à la case apprise la plus proche (inf : aucune case apprise)."""
        S = np.asarray(S, float).reshape(-1, 2)
        if not self.cells:
            return np.full(len(S), np.inf)
        C = (np.array(list(self.cells), float) + 0.5) * CELL
        return np.linalg.norm(S[:, None, :] - C[None, :, :], axis=2).min(axis=1)

    def penalty(self, S, t: int, positions=None, rescue=None, box=None, exclude=None) -> np.ndarray:
        """Surcoût (n_drones, n_places) de chaque place pour chaque drone (`positions` : (n_drones, 2) ; None : une seule
        ligne, sans exemption). Places sur une route annoncée : PEN_ROUTE pour tous. Places dans le couloir appris (ou, à
        défaut, a priori) : PEN_CORRIDOR sauf pour le drone déjà posé dessus (< NEAR_OWN px)."""
        S = np.asarray(S, float).reshape(-1, 2)
        n = 1 if positions is None else len(positions)
        pen = np.zeros((n, len(S)))
        for R in self.active(t, exclude):
            pen[:, dist_to_polyline(S, R) < PARK_CLEAR] += PEN_ROUTE
        if self.cells:
            on = self.corridor_dist(S) < CORRIDOR_R
        elif rescue is not None and box is not None:
            on = self._prior(S, rescue, box)
        else:
            on = np.zeros(len(S), bool)
        if on.any():
            add = np.where(on, PEN_CORRIDOR, 0.0)[None, :].repeat(n, axis=0)
            if positions is not None:
                P = np.asarray(positions, float).reshape(-1, 2)
                near = np.linalg.norm(P[:, None, :] - S[None, :, :], axis=2) < NEAR_OWN
                add[near] = 0.0
            pen += add
        return pen

    @staticmethod
    def _prior(S, rescue, box) -> np.ndarray:
        """A priori : bande de PRIOR_W px de large entre le centre de secours et le milieu de la zone, prolongée jusqu'au
        bord opposé de la boîte (un porteur entre par où la zone s'ouvre, on ne sait pas encore par où)."""
        c = 0.5 * (np.asarray(box[0], float) + np.asarray(box[1], float))
        r = np.asarray(rescue, float)
        u = c - r
        n = float(np.linalg.norm(u))
        if n < 1.0:
            return np.zeros(len(S), bool)
        far = c + u / n * float(np.linalg.norm(np.asarray(box[1], float) - np.asarray(box[0], float))) * 0.5
        return dist_to_polyline(S, [r, far]) < PRIOR_W + 0.5 * CORRIDOR_R
