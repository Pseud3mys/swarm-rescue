"""Routes des porteurs annoncées par radio, et garés qui s'écartent juste le temps qu'un porteur passe (base seulement).

Pour l'instant ce module ne sert QU'À LA BASE (zone de retour). Les bouchons ailleurs restent gérés sans radio
(avoid.py). Doc : docs/routes_base.md.

1. Annonce. Un porteur publie, tous les ROUTE_EVERY pas, le début de sa route (au plus ROUTE_LEN px, un point tous les
   ROUTE_STEP px) : flux « etat », clé ("route",), durée de vie ROUTE_TTL pas. Un drone qui l'entend la garde
   (`DeliveryRoutes.hear`) ; une donnée vide (livré, lâché) l'efface.
2. Les places de parking ne dépendent PAS des routes (Body.go_home, affectation d'origine, la même chez tous).
3. Écart dynamique (`yield_plan`). Quand un porteur approche, les drones arrêtés à la base qui sont dans son couloir
   (à moins de CLEAR_W px de sa route, à moins de YIELD_AHEAD px devant lui le long de la route) s'écartent, tous
   ensemble selon UN plan, le même chez tous : affectation 1-à-1 des drones arrêtés aux points de la grille des places
   prolongée (`spot_lattice` : jamais deux au même endroit). Rester ne coûte rien, bouger coûte MOVE_COST + la
   distance : peu de drones bougent, chacun peu ; si la place d'à côté est prise, son occupant se décale d'une place
   au lieu d'être traversé. Personne ne traverse la route, ni un mur, ni un drone qui reste. Le porteur passé, chacun
   revient à sa place.

Tout est pur (numpy), sans Body : testable seul (tests/agent_slam/test_routes.py).
"""
from __future__ import annotations

import math

import numpy as np
from scipy.optimize import linear_sum_assignment

ROUTE_EVERY = 8          # pas entre deux annonces de route d'un porteur
ROUTE_LEN = 520.0        # px : longueur de route annoncée (devant le porteur)
ROUTE_STEP = 40.0        # px : un point de route tous les ça
ROUTE_TTL = 40           # pas : une annonce non renouvelée est périmée
CLEAR_W = 36.0           # px : un drone arrêté à moins de ça d'une route gêne (mon corps 14 px + le sien 14 px + marge ;
                         #      le blessé est DEVANT le porteur, sur la route)
YIELD_AHEAD = 260.0      # px : seulement la partie de route à moins de ça devant le porteur (~ 70 pas à 4 px/pas)
YIELD_STEP = 45.0        # px : pas de la grille des points d'écart si les places ne sont pas une grille régulière
YIELD_FAR = 140.0        # px : écart au plus
YIELD_GRID = 36.0        # px : pas de la grille des points d'écart (plus que DRONE_GAP : deux points voisins coexistent)
MOVE_COST = 30.0         # px : coût fixe d'un drone qui bouge (bouger peu de monde)
DRONE_GAP = 34.0         # px : point d'écart / trajet à au moins ça d'un drone qui ne bouge pas
OUT_COST = 40.0          # px de coût en plus pour un point d'écart hors de la boîte de la zone de retour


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


def _project(P, pts):
    """Pour chaque point de P : (distance à la polyligne, abscisse curviligne du projeté, côté signé)."""
    P = np.asarray(P, float).reshape(-1, 2)
    R = np.asarray(pts, float).reshape(-1, 2)
    if len(R) == 1:
        return np.linalg.norm(P - R[0], axis=1), np.zeros(len(P)), np.zeros(len(P))
    A, AB = R[:-1], R[1:] - R[:-1]
    L = np.linalg.norm(AB, axis=1)
    cum = np.concatenate(([0.0], np.cumsum(L)[:-1]))
    L2 = np.maximum(L * L, 1e-9)
    best = np.full(len(P), np.inf)
    s = np.zeros(len(P))
    side = np.zeros(len(P))
    for a, ab, l2, l, c in zip(A, AB, L2, L, cum):
        tt = np.clip(((P - a) @ ab) / l2, 0.0, 1.0)
        q = a + tt[:, None] * ab
        d = np.linalg.norm(q - P, axis=1)
        m = d < best
        best = np.where(m, d, best)
        s = np.where(m, c + tt * l, s)
        cr = ab[0] * (P[:, 1] - a[1]) - ab[1] * (P[:, 0] - a[0])
        side = np.where(m, np.sign(cr), side)
    return best, s, side


def blocking(P, routes, clear=CLEAR_W, ahead=YIELD_AHEAD) -> np.ndarray:
    """Masque des points de P (drones arrêtés) dans le couloir d'une route, à moins de `ahead` px devant le porteur
    (la route commence au porteur)."""
    P = np.asarray(P, float).reshape(-1, 2)
    out = np.zeros(len(P), bool)
    for R in routes:
        d, s, _ = _project(P, R)
        out |= (d < clear) & (s <= ahead)
    return out


def spot_lattice(anchor, P, far=YIELD_FAR, step=YIELD_GRID) -> np.ndarray:
    """Points possibles d'écart : grille de pas `step` px calée sur `anchor` (la même chez tous : le centre des places),
    couvrant les drones `P` à `far` px près. Les points sans mur, hors couloir, etc. sont triés par `yield_plan`."""
    P = np.asarray(P, float).reshape(-1, 2)
    a = np.asarray(anchor, float)
    i0 = np.floor((P.min(axis=0) - far - a) / step).astype(int)
    i1 = np.ceil((P.max(axis=0) + far - a) / step).astype(int)
    gx, gy = np.meshgrid(np.arange(i0[0], i1[0] + 1), np.arange(i0[1], i1[1] + 1), indexing="ij")
    return a + step * np.stack([gx.ravel(), gy.ravel()], axis=1).astype(float)


def yield_plan(P, movable, routes, lattice, free=None, box=None, clear=CLEAR_W, ahead=YIELD_AHEAD,
               far=YIELD_FAR, in_zone=None) -> dict:
    """Plan commun d'écart : {indice dans P : point (2,)} pour les drones qui doivent bouger (les autres : absents).

    P : positions (n, 2) des drones arrêtés autour de la base ; movable : masque de ceux qui peuvent bouger (garés,
    idle) ; lattice : points possibles (`spot_lattice`) ; free(q) -> bool : point sans
    mur ; box : (min, max) de la zone de retour (en sortir coûte OUT_COST) ; in_zone(q) -> bool : point dans la zone de
    retour sûre : un drone qui y est n'est envoyé qu'à un point qui y est (un garé ne sort jamais de la zone pour un
    porteur ; s'il n'a pas d'autre point, il reste).

    Affectation 1-à-1 de TOUS les drones mobiles à un point (le leur, rester, ne coûte rien) : un gênant (`blocking`)
    ne peut pas rester ; un point de la grille est hors de tout couloir et loin des immobiles. Coût d'un déplacement :
    MOVE_COST + distance (+ un peu de carré) : peu de drones bougent, chacun peu, et si une place à côté est prise, son
    occupant se décale d'une place plutôt que d'être traversé (trajet tout droit vérifié : ni mur, ni drone qui reste).
    Personne ne se rapproche d'une route en chemin (on s'éloigne, on ne la traverse pas). Un gênant sans point possible reste (absent du résultat)."""
    P = np.asarray(P, float).reshape(-1, 2)
    mv = np.flatnonzero(np.asarray(movable, bool).reshape(-1))
    if not routes or not len(mv):
        return {}
    blk = blocking(P, routes, clear, ahead)
    if not blk[mv].any():
        return {}
    fixed = np.array([i for i in range(len(P)) if i not in set(mv.tolist())], int)
    L = np.asarray(lattice, float).reshape(-1, 2)
    lo = P[mv].min(axis=0) - far
    hi = P[mv].max(axis=0) + far
    L = L[np.all((L >= lo) & (L <= hi), axis=1)]
    # chaque drone mobile a SON point (rester) ; la grille s'écarte de ces points (jamais deux drones à moins de DRONE_GAP)
    L = L[np.linalg.norm(L[:, None, :] - P[mv][None, :, :], axis=2).min(axis=1) >= DRONE_GAP] if len(L) else L
    keep = np.ones(len(L), bool)                         # points de la grille : hors couloirs, loin des immobiles, sans mur
    for R in routes:
        if len(L):
            keep &= _project(L, R)[0] >= clear + 2.0
    if len(fixed) and len(L):
        keep &= np.linalg.norm(L[:, None, :] - P[fixed][None, :, :], axis=2).min(axis=1) >= DRONE_GAP
    if free is not None and len(L):
        keep &= np.array([bool(free(q)) for q in L], bool)
    G = np.concatenate((L[keep], P[mv]))                 # + le point de chacun (rester)
    B = P[mv]
    D = np.linalg.norm(B[:, None, :] - G[None, :, :], axis=2)
    stay = D < 8.0
    C = np.where(stay, 0.0, MOVE_COST + D + 0.003 * D * D)
    bad = (D > far) | (blk[mv][:, None] & stay)
    n0 = len(G) - len(mv)                                # colonnes n0.. : le point de chaque drone mobile
    if in_zone is not None:                              # dans la zone de retour : j'y reste
        ok_in = np.array([bool(in_zone(q)) for q in G], bool)
        for k in range(len(B)):
            if ok_in[n0 + k]:                            # colonne n0 + k : sa propre position
                bad[k, ~ok_in & ~stay[k]] = True
    for R in routes:                                     # le point d'un autre, s'il est dans un couloir : pas pour moi
        inside = _project(P[mv], R)[0] < clear
        for m in np.flatnonzero(inside):
            bad[np.arange(len(mv)) != m, n0 + m] = True
    for R in routes:                                     # on s'éloigne de la route (jamais en la traversant)
        db = _project(B, R)[0]
        for k in range(len(B)):
            if db[k] > clear + 40.0:
                continue
            for j in np.flatnonzero(~bad[k]):
                n = max(2, int(D[k, j] // 8.0) + 1)
                seg = B[k] + (G[j] - B[k]) * np.linspace(0.0, 1.0, n)[:, None]
                if _project(seg, R)[0].min() < db[k] - 3.0:
                    bad[k, j] = True
    if box is not None:
        bl, bh = np.asarray(box[0], float), np.asarray(box[1], float)
        C = C + OUT_COST * (~np.all((G >= bl) & (G <= bh), axis=1))[None, :] * ~stay
    seg_ok = {}

    def path_ok(k, j, others) -> bool:
        if (k, j) not in seg_ok:
            n = max(2, int(D[k, j] // 10.0) + 1)
            seg_ok[(k, j)] = B[k] + (G[j] - B[k]) * np.linspace(0.0, 1.0, n)[:, None]
        seg = seg_ok[(k, j)]
        if free is not None and not all(free(q) for q in seg[1:-1]):
            return False
        return not len(others) or float(np.linalg.norm(seg[:, None, :] - others[None, :, :], axis=2).min()) >= DRONE_GAP - 8.0
    wall_bad = np.zeros_like(bad)
    if free is not None:
        for k in range(len(B)):
            for j in np.flatnonzero(~bad[k] & ~stay[k]):
                if not path_ok(k, j, np.zeros((0, 2))):
                    wall_bad[k, j] = True
    bad |= wall_bad
    for _ in range(6):                                   # trajets : pas à travers un drone qui reste là
        Cm = np.where(bad, 1e6, C) + 1e-4 * np.arange(len(G))[None, :]
        ri, ci = linear_sum_assignment(Cm)
        stays = [B[r] for r, c in zip(ri, ci) if stay[r, c]]
        others = np.asarray(stays + ([P[i] for i in fixed] if len(fixed) else []), float).reshape(-1, 2)
        clash = False
        for r, c in zip(ri, ci):
            if stay[r, c] or Cm[r, c] >= 1e5:
                continue
            if not path_ok(r, c, others):
                bad[r, c] = True
                clash = True
        if not clash:
            break
    return {int(mv[r]): G[c].copy() for r, c in zip(ri, ci) if not stay[r, c] and Cm[r, c] < 1e5}


class DeliveryRoutes:
    """Routes de porteurs entendues (annonces encore valables)."""

    def __init__(self):
        self.rx: dict = {}                  # porteur -> (pas, [(x, y)]) : annonce en cours (mon repère)

    # ---------------------------------------------------------------------------------------------- entendre
    def hear(self, origin: int, t: int, pts) -> None:
        """Annonce de `origin` au pas t (pts : [(x, y)] dans mon repère ; vide : plus de route, livré ou lâché)."""
        if not pts:
            self.rx.pop(origin, None)
            return
        old = self.rx.get(origin)
        if old is not None and old[0] > t:
            return
        self.rx[origin] = (int(t), [(float(x), float(y)) for x, y in pts])

    def forget_old(self, t: int) -> None:
        for o in [o for o, (to, _) in self.rx.items() if t - to > ROUTE_TTL]:
            del self.rx[o]

    def active(self, t: int, exclude=None) -> list:
        """Routes annoncées encore valables (polylignes), hors celle de `exclude`."""
        return [np.asarray(p, float) for o, (to, p) in self.rx.items() if o != exclude and t - to <= ROUTE_TTL]
