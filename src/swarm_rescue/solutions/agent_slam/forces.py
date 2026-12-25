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
  - rencontre prévue : le glissement commence avant le contact, d'après la distance où nous allons nous croiser.

Tout vient des capteurs de ce pas (lidar et pistes, dans mon repère) : une carte ou une position fausse, ou l'absence
de radio, n'y changent rien. Le filtre `motion.safety` reste derrière, comme dernier frein.

    v, held = glide(want, vel, drive, mine, others, walls)
"""
from __future__ import annotations

import math

import numpy as np

from .config import DRONE_R, WOUNDED_R

# Force avec laquelle chacun tient sa route (1 = un explorateur). Seul réglage de priorité.
DRIVE = {"repos": 0.5, "explore": 1.0, "retour": 1.0, "blesse": 1.5, "porteur": 3.0, "binome": 4.0}
NEAR_GOAL = 0.5            # un porteur tout près de son but tient sa route plus fort de cette part ...
NEAR_GOAL_D = 200.0        # ... et de moins en moins sur cette longueur de route (px) : départage deux porteurs
REACH = 16.0               # px entre deux corps : le contact commence (deux garés voisins, à 45 px : rien)
WALL_REACH = 10.0          # px entre un corps et un mur (centre à 24 px : une route normale ne sent rien)
STIFF = 4.0                # force corps contre corps ; à mi-portée elle vaut 1 : un explorateur ne peut plus avancer
HORIZON = 25.0             # pas : rencontres prévues
MISS = 14.0                # px entre deux corps : en deçà, on va se frôler
AHEAD = 1.5                # force d'une rencontre prévue juste devant
V_REST = 2.2               # px/pas : vitesse que la force d'un explorateur donne à un drone qui ne veut rien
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


def _sum(F, N):
    """Plusieurs points de contact d'un même solide : la plus grande force, dans leur direction moyenne."""
    s = float(F.sum())
    return (F @ N) * (float(F.max()) / s) if s > 1e-9 else np.zeros(2)


def _slide(n, u):
    """Côté où glisser contre un solide (n : de lui vers moi). À droite, sauf si ma route va nettement à gauche."""
    right = np.array((-n[1], n[0]))                       # à droite de la ligne qui va de moi à lui
    return -right if float(right @ u) < -TURN else right


def glide(want, vel, drive_me, mine, others, walls=None):
    """want : vitesse voulue par ma route (0 : repos) ; vel : ma vitesse ; mine : [(centre, rayon)] mes disques, le
    drone d'abord ; others : [[(centre, rayon), ...], vitesse] par drone vu (son corps, puis le blessé qu'il porte) ;
    walls : impacts lidar (n, 2) sur des murs. -> (vitesse, part de ma marche que d'autres drones me prennent)."""
    want = np.asarray(want, float)
    vel = np.asarray(vel, float)
    sp = float(np.linalg.norm(want))
    u = want / sp if sp > 0.3 else np.zeros(2)
    ref = max(sp, V_REST)
    push, turn, lost, room = np.zeros(2), np.zeros(2), 0.0, []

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
        F, N = [], []
        for c, r in mine:
            for q, rq in disks:
                d = np.asarray(c, float) - np.asarray(q, float)
                dist = max(float(np.linalg.norm(d)), 1e-3)
                F.append(float(contact(dist - r - rq, REACH)))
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
        F, N = [], []
        for c, r in mine:
            d = np.asarray(c, float) - walls
            dist = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-3)
            f = contact(dist - r, WALL_REACH)
            on = f > 0.0
            F.append(f[on])
            N.append(d[on] / dist[on, None])
        F, N = np.concatenate(F), np.concatenate(N)
        if len(F):
            W = _sum(F, N)
            f = float(np.linalg.norm(W))
            if f > 1e-6:
                n = W / f
                into = min(float(want @ n), 0.0)           # ma route entre dans le mur : cette part suit le mur
                along = want - into * n
                a = float(np.linalg.norm(along))
                g = min(f, 1.0)
                want = want - g * into * n
                if a > 0.2 * sp:
                    want = want + along / a * (g * (sp - a))
                turn = turn - n * min(float(turn @ n), 0.0) * g      # ne pas glisser dans le mur
                push = push + W
    v = want + ref * (push + turn)
    n = float(np.linalg.norm(v))
    return (v * (ref / n) if n > ref else v), min(lost, 1.0)
