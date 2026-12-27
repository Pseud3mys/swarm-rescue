"""Drones entre eux et murs vus : un seul système, des particules qui glissent les unes sur les autres (Alexandre, 25/12).

Chaque drone est une particule amortie. Sa route le tire ; ce qu'il touche le repousse :

  - contact : tout ce qui est solide (drone, blessé porté par un autre, mur vu au lidar) repousse mes disques (mon corps,
    et le blessé que je porte), d'autant plus fort que l'écart est petit (`contact`). La force est la même des deux côtés ;
  - priorité : chacun divise ce qu'il reçoit par la force avec laquelle il tient sa route (`DRIVE`). Un porteur s'approche
    donc plus près qu'un explorateur avant de ralentir, et c'est l'explorateur qui recule. Personne n'a besoin de savoir
    qui est l'autre : l'écart transmet la force ;
  - glissement : la vitesse que le contact m'enlève de face m'est rendue sur le côté (`_slide`). Le sens est une rotation
    commune autour du point de contact, vers ma droite : les deux drones partent donc de côtés opposés, et deux forces
    égales face à face ne s'annulent pas. S'il est déjà nettement d'un côté, je passe de l'autre ;
  - rencontre prévue : le glissement commence avant le contact, d'après la distance où nous allons nous croiser ;
  - file (`follow`) : derrière un drone qui roule comme moi sur ma route, je garde de quoi m'arrêter s'il meurt devant moi.
    Un drone lent ou arrêté (garé, porteur, blocage) n'est jamais une tête de file : je le contourne.

Tout vient des capteurs de ce pas (lidar et pistes, dans mon repère) : une carte ou une position fausse, ou l'absence
de radio, n'y changent rien. Derrière elles, un dernier frein à la vraie forme du drone : guard.py.

    v = follow(v, pos, lane, others)                       # la file d'abord : ma vitesse le long de ma route
    v, held, shift = glide(want, vel, drive, mine, others, walls, way)
    ecart = bend(ecart, shift, way)                        # le pilote suit sa route écartée d'autant
"""
from __future__ import annotations

import math

import numpy as np

from .motion import wall_faces
from .config import ACC, ACC_CARRY, DRONE_CORNER, DRONE_R, DRONE_SIDE, WOUNDED_R

# Force avec laquelle chacun tient sa route (1 = un explorateur). Seul réglage de priorité.
DRIVE = {"repos": 0.5, "explore": 1.0, "retour": 1.0, "blesse": 1.5, "porteur": 3.0, "binome": 4.0}
NEAR_GOAL = 0.5            # un porteur tout près de son but tient sa route plus fort de cette part ...
NEAR_GOAL_D = 200.0        # ... et de moins en moins sur cette longueur de route (px) : départage deux porteurs
REACH = 16.0               # px entre deux corps : le contact commence
REACH_REST = 11.0          # idem au repos ou vers ma place de parking : deux garés voisins, à 40 px, ne se poussent pas
STOP_MAX = 24.0            # px : distance de freinage comptée au plus (loin, c'est la rencontre prévue qui dévie)
WALL_STOP = 12.0           # px : idem devant un mur (3,6 px/pas) ; plus vite, c'est un virage que le pilote a déjà prévu
WALL_REACH = 10.0          # px entre un corps et un mur (centre à 24 px : une route normale ne sent rien)
STIFF = 4.0                # force corps contre corps ; à mi-portée elle vaut 1 : un explorateur ne peut plus avancer
BLUNT = 0.6                # contre un mur, part de ma route le long de lui en deçà de laquelle je bute de face
OPEN_R = 60.0              # px : murs regardés pour trouver le côté dégagé
BEND_V, BEND_MAX = 1.0, 40.0   # px par pas de contact plein, et au plus (l'erreur de position sans GPS atteint 35 px)
BEND_KEEP = 0.98           # par pas loin des murs : l'écart s'oublie en une centaine de px
WALL_PUSH = 3.0            # pas de poussée pleine : vitesse que donne une force de mur de 1 (ce que je peux corriger vite)
WALL_KEEP = 8.0            # px au-delà de WALL_REACH : le mur est encore à côté, l'écart est gardé
HORIZON = 25.0             # pas : rencontres prévues
MISS = 14.0                # px entre deux corps : en deçà, on va se frôler
AHEAD = 1.5                # force d'une rencontre prévue juste devant
V_REST = 2.2               # px/pas : vitesse que la force d'un explorateur donne à un drone qui ne veut rien
FILE_T = 8.0               # pas entre la mort d'un drone devant et mon freinage : 4 de silence (zones.LEASE), radio et route
FILE_W = 45.0              # px de ma route : au-delà, il n'est pas dans ma file
FILE_SOON = 15.0           # pas : ... ou il y sera d'ici là (deux drones qui se rejoignent de biais)
FILE_K = 0.12              # (px/pas) par px d'écart en trop ou en moins
FILE_MIN = 0.5             # part de sa vitesse que je garde toujours : l'écart se creuse sans que je m'arrête
FILE_LIKE = (0.3, 0.5)     # sa vitesse / la mienne : file coupée en deçà, pleine au-delà
FILE_V = 6.0               # px/pas : ma vitesse comptée au plus. Le pilote demande 11 dès que c'est droit, on roule à 5 en moyenne
FILE_SIDE = 0.3            # côte à côte : px d'avance que vaut un px à droite (l'un des deux passe, les deux le savent)
FILE_BACK = 60.0           # px de route prolongée derrière moi
TURN = 0.35                # je ne tourne à gauche que si ma route y va nettement (part de la vitesse voulue)


def drive(kind: str, left: float | None = None) -> float:
    """Force de route. left : px de route restante d'un porteur (None : inconnue)."""
    k = DRIVE[kind]
    if left is not None and kind in ("porteur", "binome"):
        k *= 1.0 + NEAR_GOAL * math.exp(-max(left, 0.0) / NEAR_GOAL_D)
    return k


def contact(gap, reach):
    """Force de contact d'après l'écart entre les corps (px) : 0 à `reach`, STIFF au contact, encore plus dedans."""
    x = np.maximum((reach - np.asarray(gap, float)) / reach, 0.0)
    return STIFF * x * x


def stop_dist(closing, acc=2.0 * ACC, most=STOP_MAX):
    """Distance (px) que deux corps mangent encore pendant qu'ils freinent ; closing : vitesse de rapprochement. La force de
    contact se juge sur l'écart qui restera, pas sur celui d'aujourd'hui : à l'écart seul, elle vient trop tard. acc : le
    freinage possible (le mien contre un mur, plus le sien contre un drone : un porteur freine trois fois moins) ; closing : un
    nombre ou un tableau."""
    return np.minimum(np.maximum(closing, 0.0) ** 2 / (2.0 * acc), most)


def body_reach(n, theta):
    """Du centre du drone au bord de son corps dans le sens n (unité, monde), au moins DRONE_R : ses coins dépassent.
    n : (2,) ou (k, 2) ; theta : son cap."""
    n = np.asarray(n, float)
    c, s = math.cos(theta), math.sin(theta)
    x, y = c * n[..., 0] + s * n[..., 1], c * n[..., 1] - s * n[..., 0]
    return np.clip(DRONE_SIDE * (np.abs(x) + np.abs(y)), DRONE_R, DRONE_CORNER)


def _sum(F, N):
    """Plusieurs points de contact d'un même solide : la plus grande force, dans leur direction moyenne."""
    s = float(F.sum())
    return (F @ N) * (float(F.max()) / s) if s > 1e-9 else np.zeros(2)


def wall_push(mine, walls, theta=None, vel=(0.0, 0.0), acc=ACC):
    """-> (force des murs vus sur mes disques, un mur est à côté). Chaque mur droit compte une fois, pour le disque le plus
    proche de lui ; les autres impacts (bout de mur, pilier) un par un, en moyenne pondérée. theta : mon cap, pour compter
    les coins de mon corps (None : un rond) : un coin tourné vers le mur ne le fait pas sentir de plus loin, mais plus fort.
    vel, acc : ma vitesse et mon freinage, l'écart jugé est celui qui restera."""
    vel = np.asarray(vel, float)
    me = np.asarray(mine[0][0], float)
    P = np.asarray(walls, float) - me
    span = max(float(np.linalg.norm(np.asarray(c, float) - me)) + r for c, r in mine) + WALL_REACH \
        + max(WALL_KEEP, WALL_STOP)
    W, near, rest = np.zeros(2), False, np.ones(len(P), bool)
    for n, dist, on in wall_faces(P, span + 10.0):
        t, stop = np.array((-n[1], n[0])), stop_dist(float(vel @ n), acc, WALL_STOP)
        gaps, push = [], 0.0
        for i, (c, r) in enumerate(mine):
            q = np.asarray(c, float) - me
            if int((np.abs(P[on] @ t - float(q @ t)) < r).sum()) >= 2:      # le mur est bien là, à côté de ce disque
                b = float(body_reach(n, theta)) if i == 0 and theta is not None else r
                gaps.append(dist - float(q @ n) - r)
                push = max(push, float(contact(gaps[-1] + r - b - stop, WALL_REACH + r - b)))
        rest &= ~on
        if gaps:
            near = near or min(gaps) < WALL_REACH + WALL_KEEP
            W = W - n * push
    F, N = [], []
    for i, (c, r) in enumerate(mine):
        d = np.asarray(c, float) - me - P[rest]
        dist = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-3)
        n = d / dist[:, None]
        b = body_reach(n, theta) if i == 0 and theta is not None else r
        near = near or bool((dist - r < WALL_REACH + WALL_KEEP).any())
        F.append(contact(dist - b - stop_dist(-(n @ vel), acc, WALL_STOP), WALL_REACH + r - b))
        N.append(n)
    F, N = np.concatenate(F), np.concatenate(N)
    s = float(F.sum())
    return (W + (F * F) @ N / s if s > 1e-9 else W), near


def file_gap(v, acc=ACC):
    """Écart (px, entre centres) gardé derrière un drone à la vitesse v : le temps de comprendre, puis de freiner."""
    return 2.0 * DRONE_R + FILE_T * v + v * v / (2.0 * acc)


def _along(P, seg, L, s, p):
    """-> (abscisse, écart à droite, sens) du point p sur la route P."""
    t = np.clip(((p - P[:-1]) * seg).sum(1) / (L * L), 0.0, 1.0)
    d = p - P[:-1] - seg * t[:, None]
    k = int(np.argmin((d * d).sum(1)))
    u = seg[k] / L[k]
    return float(s[k] + t[k] * L[k]), float(d[k, 0] * u[1] - d[k, 1] * u[0]), u


def follow(v, pos, path, others, acc=ACC):
    """File : la vitesse v de mon pilote, réduite pour garder mon écart (`file_gap`) derrière qui roule comme moi devant moi
    sur ma route. path : ma route à partir d'ici ; others : comme `glide`. Rien que mes capteurs.
    Seul compte un drone qui avance, et je garde au moins FILE_MIN de sa vitesse : personne ne s'arrête ici. Deux drones côte
    à côte jugent la même quantité, de signe opposé : un seul des deux laisse passer l'autre."""
    v = np.asarray(v, float)
    sp = float(np.linalg.norm(v))
    if sp < 0.3 or not others or path is None or len(path) < 2:
        return v
    P = np.asarray(path, float)
    P = P[np.concatenate(([True], np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-3))]
    if len(P) < 2:
        return v
    pos = np.asarray(pos, float)
    u = (P[1] - P[0]) / float(np.linalg.norm(P[1] - P[0]))
    P = np.vstack((P[0] - FILE_BACK * u, P))
    seg = np.diff(P, axis=0)
    L = np.linalg.norm(seg, axis=1)
    s = np.concatenate(([0.0], np.cumsum(L)))
    s0, r0, _ = _along(P, seg, L, s, pos)
    part = 1.0
    for disks, vo in others:
        if len(disks) > 1 and acc > ACC_CARRY:
            continue                                       # un porteur est lent : à vide, je le double
        q = np.asarray(disks[0][0], float)
        s1, r1, u = _along(P, seg, L, s, q)
        vl = float(np.asarray(vo, float) @ u)
        soon = r1 + FILE_SOON * float(vo[0] * u[1] - vo[1] * u[0])
        off = 0.0 if r1 * soon < 0.0 else min(abs(r1), abs(soon))        # le plus près de ma route, d'ici FILE_SOON pas
        like = min(max((vl / min(sp, FILE_V) - FILE_LIKE[0]) / (FILE_LIKE[1] - FILE_LIKE[0]), 0.0), 1.0)
        if like <= 0.0 or off > FILE_W or s1 - s0 + FILE_SIDE * (r1 - r0) <= 0.0:
            continue
        lim = max(vl + FILE_K * (float(np.linalg.norm(q - pos)) - file_gap(vl, acc)), FILE_MIN * vl)
        part = min(part, 1.0 - like * (1.0 - min(lim / sp, 1.0)))
    return v * part


def _slide(n, u):
    """Côté où glisser contre un solide (n : de lui vers moi). À droite, sauf si ma route va nettement à gauche."""
    right = np.array((-n[1], n[0]))                       # à droite de la ligne qui va de moi à lui
    return -right if float(right @ u) < -TURN else right


def glide(want, vel, drive_me, mine, others, walls=None, way=None, acc=ACC, theta=None):
    """want : vitesse voulue par ma route (0 : repos) ; vel : ma vitesse ; mine : [(centre, rayon)] mes disques, le
    drone d'abord ; others : [[(centre, rayon), ...], vitesse] par drone vu (son corps, puis le blessé qu'il porte) ;
    walls : impacts lidar (n, 2) sur des murs ; way : sens de la route (unité), sans la correction de position du pilote,
    qui peut être fausse (None : le sens de want) ; acc : mon freinage ; theta : mon cap, pour mes coins
    (None : un rond). -> (vitesse, part de ma marche que d'autres drones me prennent, écart que les murs vus imposent à ma
    route, None loin d'eux)."""
    want = np.asarray(want, float)
    vel = np.asarray(vel, float)
    sp = float(np.linalg.norm(want))
    u = want / sp if sp > 0.3 else np.zeros(2)
    ref = max(sp, V_REST)
    me = np.asarray(mine[0][0], float)
    reach = REACH_REST if drive_me <= DRIVE["repos"] else REACH
    push, turn, lost, shift = np.zeros(2), np.zeros(2), 0.0, None

    def touch(F):                                          # une force de contact : recul, et la marche perdue de côté
        nonlocal push, turn
        f = float(np.linalg.norm(F))
        if f < 1e-6:
            return 0.0
        n = F / f
        front = max(-float(n @ u), 0.0) * min(f, 1.0)      # part de ma marche arrêtée de face
        push = push + F
        turn = turn + _slide(n, u) * front
        return front

    for disks, vo in others:
        F, N, brake = [], [], acc + (ACC_CARRY if len(disks) > 1 else ACC)
        for i, (c, r) in enumerate(mine):
            for q, rq in disks:
                d = np.asarray(c, float) - np.asarray(q, float)
                dist = max(float(np.linalg.norm(d)), 1e-3)
                b = r if theta is None or i else float(body_reach(-d / dist, theta))     # mes coins ; les siens : le lidar,
                stop = stop_dist(float((np.asarray(vo, float) - vel) @ d) / dist, brake)  # vus par le dernier frein
                F.append(float(contact(dist - b - rq - stop, reach + r - b)))
                N.append(d / dist)
        lost += touch(_sum(np.array(F), np.array(N)) / drive_me)
        if sp <= 0.3:
            continue                                       # au repos : seul le contact me déplace
        best = None                                        # rencontre prévue, la plus serrée de ses disques
        rv = np.asarray(vo, float) - 0.5 * (vel + want)    # ma marche : entre ma vitesse et celle que je veux
        rv2 = float(rv @ rv)
        for c, r in mine:
            for q, rq in disks:
                d = np.asarray(q, float) - np.asarray(c, float)
                tc = -float(d @ rv) / rv2 if rv2 > 0.05 else -1.0
                if 0.0 < tc < HORIZON and float(d @ u) > 0.0:
                    m = d + rv * tc
                    k = (1.0 - float(np.linalg.norm(m)) / (r + rq + MISS)) * (1.0 - tc / HORIZON)
                    if k > 0.0 and (best is None or k > best[0]):
                        best = (k, m, d)
        if best is not None:
            k, m, d = best
            line = d / max(float(np.linalg.norm(d)), 1e-3)
            side = np.array((line[1], -line[0]))           # droite de la ligne vers lui
            if float(m @ side) > 10.0:                     # il passera nettement à ma droite : je prends la gauche
                side = -side
            turn = turn + side * (AHEAD * k / drive_me)
    if walls is not None and len(walls):                   # un mur ne cède pas : même effet pour tous
        W, near = wall_push(mine, walls, theta, vel, acc)
        shift = np.zeros(2) if near else None
        f = float(np.linalg.norm(W))
        if f > 1e-6:
            n = W / f
            g = min(f, 1.0)
            into = -float(want @ n)
            if into > 0.0:                                 # ma marche entre dans le mur : elle le suit
                t = np.array((-n[1], n[0]))
                w = u if way is None else way
                c = float(w @ t)
                blunt = abs(c) < BLUNT
                if blunt:                                  # de face (bout de mur) : vers le côté dégagé
                    d = me - walls
                    dist = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-3)
                    o = (np.maximum(OPEN_R - dist, 0.0) / dist) @ d
                    side = np.array((-w[1], w[0]))         # jugé en travers de ma route : la normale, elle, est bruitée
                    c = float(o @ side) * float(side @ t)
                t = t if c >= 0.0 else -t
                want = (1.0 - g) * want + t * (g * sp)
                if way is not None:                        # ce que le mur refuse à ma route, en travers d'elle, l'écarte
                    shift = n * min(into, 1.0) * min(4.0 * f, 1.0) + (t * g if blunt else 0.0)
                    shift = shift - float(shift @ way) * way
            turn = turn - n * min(float(turn @ n), 0.0) * g      # ne pas glisser dans le mur
            push = push + W * (WALL_PUSH * acc / ref)
    v = want + ref * (push + turn)
    n = float(np.linalg.norm(v))
    return (v * (ref / n) if n > ref else v), min(lost, 1.0), shift


def bend(b, shift, way):
    """La route est un élastique que les murs vus écartent : écart (px, monde) à ajouter à ma route au pas suivant. Sans
    lui, une route qui passe dans un mur (position fausse) me ramène contre lui dès que je m'en décolle.
    Un écart est de côté : le long de la route (`way`) il ne ferait que me croire plus loin ou plus près du but. Gardé
    au tournant d'un bout de mur, il me croyait déjà de l'autre côté, me poussait dans le mur, et grandissait encore."""
    b = b * BEND_KEEP if shift is None else b + shift * BEND_V      # plus de mur à côté : l'écart s'oublie
    if way is not None:
        b = b - float(b @ way) * way
    n = float(np.linalg.norm(b))
    return b * (BEND_MAX / n) if n > BEND_MAX else b
