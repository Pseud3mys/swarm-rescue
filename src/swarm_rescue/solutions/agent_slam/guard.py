"""Dernier frein : la commande (avant, latéral, rotation) changée le moins possible pour que mon corps ne touche rien.

Un seul filtre, à la sortie de l'agent (Body.act), pour tout ce qui commande le drone : pilote, main, parking, aide en
approche. Il juge la vraie forme du drone (BODY, un carré aux coins coupés, tourné comme lui) et le vrai mouvement :
  - tourner fait avancer un coin ;
  - avec un blessé tenu, tourner pousse aussi le drone de côté (il pivote autour de la prise), presque autant que sa
    poussée latérale. C'était la cause des chocs lents des porteurs contre un mur (mesuré, 26/12/2026).

Chaque mur droit et chaque impact lidar proche est un contact possible : le point de mon corps le plus près, l'écart, et la
vitesse à laquelle il se fermera au pas suivant, une fonction affine de la commande. Elle ne doit pas dépasser ce que je peux
encore freiner. Un solide que ma marche laisse nettement de côté ne limite que mon écart vers lui. Loin de tout, ou en longeant un mur,
aucune limite n'est atteinte et la commande ne change pas. Coincé entre deux murs, les limites sont incompatibles : l'écart
manquant est partagé entre elles. Entre un mur et un drone qui arrive, le mur l'emporte (FIRM) : je ne recule pas dedans.

Le centre de secours et les blessés au sol ne comptent pas : les toucher ne coûte rien. Un blessé porté non plus, mais son
porteur est juste derrière : il est approché jusqu'au contact, pas plus (SOFT).
"""
from __future__ import annotations

import math

import numpy as np

from .config import ACC, DRAG, ROT_MAX
from .motion import wall_faces

# Contour du drone dans son repère (px) : celui du simulateur (DroneBase), le même que voient les chocs.
BODY = np.array([(-12.0, -5.0), (-11.0, -12.0), (11.0, -12.0), (13.0, -10.0), (13.0, 10.0), (10.0, 13.0), (-10.0, 13.0),
                 (-12.0, 11.0)])
_EDGE = np.roll(BODY, -1, axis=0) - BODY
_LEN2 = (_EDGE ** 2).sum(1)
_OUT = np.stack((_EDGE[:, 1], -_EDGE[:, 0]), 1) / np.sqrt(_LEN2)[:, None]      # normales sortantes

# Mouvement d'un porteur au pas suivant, mesuré sur 38 000 pas de 6 parties (écart type 0,10 px/pas ; 0,4° en cap).
# Axe : du drone vers le blessé tenu. Droite : à droite de cet axe. rot : commande ; w : rotation du pas d'avant (rad).
CARRY_AXIS = (0.946, 0.19)                     # vitesse, poussée -> vitesse le long de l'axe
CARRY_SIDE = (0.905, 0.41, 0.565, -2.94)       # vitesse, poussée, rot, w -> vitesse vers la droite
CARRY_TURN = (0.635, 0.018, 0.053)             # w, poussée vers la droite, rot -> rotation

REACH = 150.0              # px : impacts regardés
GAP = 2.5                  # px gardés entre mon corps et un mur ou un drone (bruit du lidar lissé : 1 px)
SOFT = 0.5                 # px : idem avec un blessé porté
BRAKE = 0.6                # part de ma poussée comptée pour freiner
BACK = 0.25                # trop près : part de l'écart manquant reprise à chaque pas
HARD = 1000.0              # poids d'une limite dépassée, contre 1 pour un écart à la commande demandée
BAND = 2.5                 # px : un impact débruité plus loin d'une droite n'en fait pas partie (coin, bout de mur)
ROUGH = 1.5                # px : écart type autour d'une vraie droite ; au-delà elle est à cheval sur les deux faces d'un coin
FIRM = 4.0                 # limite d'un mur face à celle d'un drone : le drone freine et s'écarte aussi, le mur jamais
FACE_REACH = 95.0          # px : murs droits cherchés jusque-là
SLOW = 0.5                 # px/pas : en deçà, ma marche n'a pas de sens net
PAST = 4                   # scans d'avant gardés
SURE = 1.0                 # px : écart mesuré qui n'est pas du bruit
SAME = 8.0                 # px : deux rayons sur la même surface
HOLE = 26.0                # px : trou d'un mur droit plus étroit que mon corps


def motion_model(vel, w=0.0, carry=None):
    """-> (c, M) : (vx, vy, rotation) au pas suivant = c + M @ (avant, latéral, rot), repère du drone.
    vel : ma vitesse (repère du drone) ; carry : direction (rad) du blessé tenu, None à vide ; w : ma rotation du pas."""
    vel = np.asarray(vel, float)
    if carry is None:
        return np.array((DRAG * vel[0], DRAG * vel[1], 0.0)), np.diag((ACC, ACC, ROT_MAX))
    e = np.array((math.cos(carry), math.sin(carry)))
    r = np.array((e[1], -e[0]))
    c, M = np.zeros(3), np.zeros((3, 3))
    c[:2] = e * (CARRY_AXIS[0] * float(vel @ e)) + r * (CARRY_SIDE[0] * float(vel @ r) + CARRY_SIDE[3] * w)
    M[:2, :2] = CARRY_AXIS[1] * np.outer(e, e) + CARRY_SIDE[1] * np.outer(r, r)
    M[:2, 2] = CARRY_SIDE[2] * r
    c[2] = CARRY_TURN[0] * w
    M[2, :2], M[2, 2] = CARRY_TURN[1] * r, CARRY_TURN[2]
    return c, M


def stop_push(carry=None):
    """Ma poussée utile pour freiner pendant plusieurs pas (2, 2). Un porteur qui pousse de côté se met à tourner, et cette
    rotation lui en reprend un tiers."""
    if carry is None:
        return ACC * np.eye(2)
    e = np.array((math.cos(carry), math.sin(carry)))
    r = np.array((e[1], -e[0]))
    side = CARRY_SIDE[1] + CARRY_SIDE[3] * CARRY_TURN[1] / (1.0 - CARRY_TURN[0])
    return CARRY_AXIS[1] * np.outer(e, e) + side * np.outer(r, r)


def contacts(P):
    """Pour chaque point P (n, 2) du repère du drone : (point de mon corps le plus proche, normale vers P, écart ;
    négatif : P est dans mon corps)."""
    P = np.asarray(P, float)
    d = P[:, None, :] - BODY[None]
    s = np.clip((d * _EDGE).sum(2) / _LEN2, 0.0, 1.0)
    q = BODY[None] + s[:, :, None] * _EDGE[None]
    h = P[:, None, :] - q
    dist = np.hypot(h[:, :, 0], h[:, :, 1])
    k = dist.argmin(1)
    i = np.arange(len(P))
    q, gap = q[i, k], dist[i, k]
    inside = (d * _OUT[None]).sum(2).max(1) < 0.0
    n = np.where((inside | (gap < 0.5))[:, None], _OUT[k], h[i, k] / np.maximum(gap, 1e-6)[:, None])
    return q, n, np.where(inside, -gap, gap)


class Scans:
    """Lidar débruité : 2,5 px d'erreur par rayon, c'est l'écart que je garde, et le plus proche de plusieurs rayons est
    toujours le plus faux (un bout de mur surtout, vu par peu de rayons). Les murs ne bougent pas : chaque rayon est moyenné
    avec les PAST derniers scans, ramenés à ma place d'après ma vitesse et ma rotation (ni carte ni position), et avec ses
    deux voisins, s'ils touchent la même surface."""

    def __init__(self):
        self.past, self.t = [], None               # impacts sur des murs (k, 2), dans mon repère de ce pas

    def step(self, t, r, angles, fixed, vel, w):
        """r, angles : lidar du pas t ; fixed : rayons sur un mur ; vel : ma vitesse (mon repère), w : ma rotation du pas.
        -> distances débruitées (les autres rayons ne sont moyennés qu'avec leurs voisins)."""
        if self.t != t - 1:
            self.past = []
        self.t = t
        c, s = math.cos(w), math.sin(w)
        self.past = [P @ np.array(((c, -s), (s, c))) - np.asarray(vel, float) for P in self.past[-PAST:]]
        r = np.where(np.isfinite(r), r, 1e6)
        total, count = r.copy(), np.ones(len(r))

        def add(o, ok):
            same = ok & (np.abs(o - r) < SAME)
            total[same] += o[same]
            count[same] += 1.0
        add(np.roll(r, 1), True)
        add(np.roll(r, -1), True)
        for P in self.past:
            a = np.arctan2(P[:, 1], P[:, 0])
            k = np.argsort(a)
            add(np.interp(angles, a[k], np.hypot(P[k, 0], P[k, 1]), period=2.0 * math.pi), fixed)
        on = np.flatnonzero(fixed & (r < REACH))
        if len(on) > 2:
            self.past.append(r[on, None] * np.stack((np.cos(angles[on]), np.sin(angles[on])), 1))
        else:
            self.past = []
        return total / count


def _pieces(P, n, dist):
    """Morceaux du mur droit (n, dist) vus par les impacts P : [impacts posés sur la droite]. Un trou plus étroit que moi
    n'en est pas un."""
    t = np.array((-n[1], n[0]))
    s = np.sort(P @ t)
    step = np.maximum(HOLE, 0.09 * (s[1:] ** 2 + dist * dist) / dist)      # rayons rasants : impacts espacés (2° par rayon)
    return [q[:, None] * t + dist * n for q in np.split(s, np.flatnonzero(np.diff(s) > step) + 1)]


def _unit(x):
    m = math.hypot(x[0], x[1])
    return np.array((x[0] / m, x[1] / m, min(max(x[2], -1.0), 1.0))) if m > 1.0 else \
        np.array((x[0], x[1], min(max(x[2], -1.0), 1.0)))


_DISC = np.array([(math.cos(a), math.sin(a), 0.0) for a in np.linspace(0.0, 2.0 * math.pi, 32, endpoint=False)])


def _solve(A, b, x0, rot, bounded):
    """Commande la plus proche de x0 avec A x <= b ; limites incompatibles : dépassements au carré les plus petits.
    rot : bornes de la rotation ; bounded : poussée dans le disque unité (32 côtés, des limites comme les autres).
    Coût convexe, quadratique par morceaux : Newton, et le meilleur point exact le long de chaque direction."""
    A = np.vstack((A, (0.0, 0.0, FIRM), (0.0, 0.0, -FIRM), _DISC if bounded else np.zeros((0, 3))))
    b = np.concatenate((b, (FIRM * rot[1], -FIRM * rot[0]), np.ones(len(_DISC) if bounded else 0)))
    x = x0.copy()
    for _ in range(30):
        e = A @ x - b
        on = e > 0.0
        grad = x - x0 + HARD * A[on].T @ e[on]
        if float(np.abs(grad).max()) < 1e-3:
            break
        d = -np.linalg.solve(np.eye(3) + HARD * A[on].T @ A[on], grad)
        s, lo, hi = A @ d, 0.0, 1.0

        def slope(t):
            return float(d @ (x + t * d - x0) + HARD * (np.maximum(e + t * s, 0.0) @ s))
        if slope(1.0) > 0.0:                                # d'autres limites sont franchies avant le bout
            for _ in range(16):
                t = 0.5 * (lo + hi)
                lo, hi = (t, hi) if slope(t) < 0.0 else (lo, t)
        x = x + (hi if hi == 1.0 else 0.5 * (lo + hi)) * d
    x[2] = min(max(x[2], rot[0]), rot[1])
    return x


def guard(cmd, vel, r, angles, free=None, soft=None, body=None, body_vel=None, w=0.0, carry=None):
    """-> (avant, latéral, rotation) dans le disque unité et [-1, 1]. cmd peut dépasser : ce qu'un mur refuse est retiré
    d'abord, et la poussée ainsi libérée va au reste. La rotation n'est que réduite, jamais ajoutée. Repère du drone.
    r, angles : lidar, débruité par Scans ; free : rayons à ne pas compter ; soft : rayons sur un blessé
    porté ; body, body_vel : rayons sur un autre drone ou le blessé qu'il porte, et sa vitesse (n, 2) ; w, carry : voir motion_model."""
    x0 = np.asarray(cmd, float)
    if r is None:
        return _unit(x0)
    r = np.asarray(r, float)
    use = np.isfinite(r) & (r < REACH)
    if free is not None:
        use &= ~free
    if not use.any():
        return _unit(x0)
    body = np.zeros(len(r), bool) if body is None else body
    soft = np.zeros(len(r), bool) if soft is None else soft
    U = np.stack((np.cos(angles), np.sin(angles)), 1)
    c, M = motion_model(vel, w, carry)
    stop = stop_push(carry)
    want = _unit(x0)

    def limits(q, n, gap, vo=0.0, keep=GAP):
        """Lignes A x <= b : la vitesse de fermeture de chaque contact reste celle que je peux encore freiner. vo : vitesse du
        solide selon n. Il s'éloigne : je peux le suivre, mais il peut s'arrêter, et un porteur freine trois fois moins bien
        que lui ; je compte sa distance d'arrêt et la mienne. Il vient : à chacun la moitié."""
        J = np.column_stack((n, q[:, 0] * n[:, 1] - q[:, 1] * n[:, 0]))      # fermeture = J @ (vx, vy, rotation)
        away = np.maximum(vo, 0.0)
        room, brake = gap - keep + away * (1.0 + away / (2.0 * BRAKE * ACC)), BRAKE * np.hypot(*(n @ stop).T)
        most = np.where(room > 0.0, np.sqrt(brake * brake + 2.0 * brake * np.maximum(room, 0.0)) - brake, BACK * room)
        return J @ M, most + 0.5 * np.minimum(vo, 0.0) - J @ c

    def least(options):
        """La moins gênante des séparations possibles : une seule suffit pour ne pas se toucher."""
        return min(options, key=lambda o: float((o[0] @ want - o[1]).max()))

    ahead = (c + M @ want)[:2]                             # ma vitesse au pas suivant, si rien ne me freine
    rows, wall = [], np.flatnonzero(use & ~body & ~soft)
    raw = r[wall, None] * U[wall]
    loose = use.copy()
    speed = math.hypot(ahead[0], ahead[1])
    for n, dist, on in wall_faces(raw, FACE_REACH, band=BAND, rough=ROUGH):        # un mur droit : le longer ne freine pas, avancer vers lui, si
        loose[wall[on]] = False
        along = np.array((-n[1], n[0]))
        side = BODY @ along
        for S in _pieces(raw[on], n, dist):
            options, t = [limits(BODY, np.broadcast_to(n, BODY.shape), dist - BODY @ n)], S @ along
            if t[0] > side.min() or t[-1] < side.max():    # pas en face de tout mon corps : j'ai peut-être son bout à côté
                q, m, gap = contacts(S)
                i = int(gap.argmin())
                near = [m[i]]                                # tous mes coins comptent : tourner en amène un autre
                if speed > SLOW:
                    m = np.array((-ahead[1], ahead[0])) / speed
                    m = m if float(m @ S[i]) > 0.0 else -m
                    if float((S @ m).min()) - float((BODY @ m).max()) > GAP:
                        near.append(m)
                if float((dist - BODY @ n).min()) < SURE:   # je déborde déjà sur le côté de ce mur : seul son bout me sépare de lui
                    options = []
                options += [limits(BODY, np.broadcast_to(m, BODY.shape), float((S @ m).min()) - BODY @ m) for m in near]
            a, h = least(options)
            rows.append((FIRM * a, FIRM * h))
    at = np.flatnonzero(loose)
    if len(at):
        P = r[at, None] * U[at]
        keep = np.where(soft[at], SOFT, GAP)
        v = np.zeros((len(at), 2)) if body_vel is None else np.asarray(body_vel, float)[at] * body[at, None]

        def point(q, n, gap):
            return limits(q, n, gap, (v * n).sum(1), keep)

        A, b = point(*contacts(P))
        rel = ahead - v                                    # il passera à côté de moi, sans me frôler : seul mon écart de
        m = np.stack((-rel[:, 1], rel[:, 0]), 1) / np.maximum(np.hypot(rel[:, 0], rel[:, 1]), 1e-6)[:, None]      # côté compte
        m = np.where(((m * P).sum(1) > 0.0)[:, None], m, -m)
        q = BODY[(m @ BODY.T).argmax(1)]
        gap = ((P - q) * m).sum(1)
        A2, b2 = point(q, m, gap)
        pick = (np.hypot(rel[:, 0], rel[:, 1]) > SLOW) & (gap > keep) & (A2 @ want - b2 < A @ want - b)
        firm = np.where(body[at] | soft[at], 1.0, FIRM)
        rows.append((firm[:, None] * np.where(pick[:, None], A2, A), firm * np.where(pick, b2, b)))
    A, b = np.vstack([a for a, _ in rows]), np.concatenate([h for _, h in rows])
    rot = (min(want[2], 0.0), max(want[2], 0.0))
    x = _solve(A, b, np.array((x0[0], x0[1], want[2])), rot, False)
    return _unit(_solve(A, b, _unit(x), rot, True))
