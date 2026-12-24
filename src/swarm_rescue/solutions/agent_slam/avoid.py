"""Drones entre eux, sans radio (contrôleur « ancien ») : une règle commune que chacun applique seul.

Pistes de drones (tracks.py : position, vitesse) -> rencontre prévue sur HORIZON pas (distance minimale < CLEAR) :
  - chacun s'écarte vers SA DROITE (par rapport à sa marche) : deux drones face à face se croisent sans se parler ;
  - même sens (je le rattrape) : je ralentis à sa vitesse, je ne double pas dans un couloir ;
  - passage étroit (place sur le côté < NARROW) et face à face : celui qui n'y est pas encore entré attend, serré
    à droite ; celui qui y est passe (c'est lui qui a la place la plus étroite). Égalité : les deux serrent à droite.
La vitesse voulue est modifiée avant le filtre de sécurité (qui reste le dernier mot contre les chocs).

    want = give_way(pos, vel, want, drones, room)       room(p) -> place libre (px) autour de p
"""
from __future__ import annotations

import math
import os

import numpy as np

from .config import CARRIER_MATCH_R, DRONE_R, DRONE_SPAN

HORIZON = 30            # pas
CLEAR = 42.0            # px entre centres : en dessous, on se frôle
NEAR = 160.0            # px : on ne regarde que les drones plus proches
NARROW = 30.0           # px de place autour de soi (distance au mur) : passage étroit (couloir de 88 px : ~44)
SIDE = 0.9              # part de la vitesse donnée au pas de côté
GW_NARROW = os.environ.get("SLAM_GW_NARROW", "0") == "1"   # essai : pas de dépassement dans un passage à un drone


def _right(u):
    return np.array((u[1], -u[0]))                       # droite de u (repère monde, y vers le haut)


def give_way(pos, vel, want, drones, room=None):
    """want modifié (np.array 2). drones : [(position, vitesse)] des autres."""
    sp = float(np.linalg.norm(want))
    if sp < 0.3 or not drones:
        return want
    u = want / sp
    out = want.copy()
    my_room = room(pos) if room is not None else 1e3
    for q, v in drones:
        d = np.asarray(q, float) - pos
        dist = float(np.linalg.norm(d))
        if dist > NEAR or dist < 1e-6:
            continue
        rv = np.asarray(v, float) - want                  # sa vitesse par rapport à ma marche voulue
        rv2 = float(rv @ rv)
        tc = float(np.clip(-(d @ rv) / rv2, 0.0, HORIZON)) if rv2 > 1e-6 else 0.0
        dmin = float(np.linalg.norm(d + rv * tc))
        if dmin >= CLEAR or float(d @ u) < -10.0:          # pas de rencontre, ou il est derrière moi
            continue
        k = 1.0 - dmin / CLEAR
        vo = np.asarray(v, float)
        head_on = float(vo @ u) < -0.3                     # il vient vers moi
        if not head_on:
            ahead = float(d @ u)
            if ahead > 15.0:                               # même sens, il est devant : pas plus vite que lui
                along = max(float(vo @ u), 0.0)
                if dist < 2.5 * CLEAR:
                    out = out - u * max(float(out @ u) - along, 0.0) * k
                if GW_NARROW and my_room < NARROW:         # passage à un drone : pas de dépassement, je reste derrière
                    continue
            elif GW_NARROW and my_room < NARROW and ahead > -10.0:       # côte à côte dans un passage à un drone : je ne force pas
                out = out - u * max(float(out @ u), 0.0) * k
            else:                                          # côte à côte : chacun s'écarte de l'autre, sans freiner
                side = -1.0 if float(d @ _right(u)) > 0 else 1.0
                out = out + _right(u) * side * SIDE * sp * k
            continue
        his_room = room(q) if room is not None else 1e3
        if my_room < NARROW or his_room < NARROW:          # passage étroit
            if my_room >= his_room + 4.0 and dist < 3.0 * CLEAR:
                out = _right(u) * SIDE * sp * 0.5          # il y est, pas moi : j'attends serré à droite
                continue
        out = out + _right(u) * SIDE * sp * k              # croisement : chacun à sa droite
        out = out - u * float(out @ u) * 0.5 * k           # en ralentissant
    return out


# ---------------------------------------------------------------------------------------------------------------------
# File (règle Q) : sans radio, d'après les pistes de drones (lidar + sémantique). Deux files qui se croisent à droite
# (écart latéral ~32 px) ne se gênent pas : rien ne se déclenche quand tout roule.
FILE_W = 30.0           # px : écart latéral en deçà duquel l'autre est dans ma file (2 x 13 + 4)
LOOK = 90.0             # px : on regarde les drones devant à moins de ça
BODIES = DRONE_SPAN     # px : deux demi-largeurs de drone
GAP = 28.0              # px : écart voulu entre deux drones qui se suivent (un drone)
K_GAP = 0.12            # (px/pas) par px d'écart en trop


# Q. « file » : je suis un drone qui va DANS MON SENS, devant moi dans ma file
#    (écart latéral < FILE_W, devant à moins de LOOK) : je ne vais pas plus vite que lui plus de quoi garder un écart d'un
#    drone (GAP) ; arrêté, je m'arrête derrière lui (file d'attente). « Dans mon sens » : sa vitesse vue, ou s'il est arrêté
#    son dernier sens de marche franc (Track.heading, gardé HEADING_MEM pas), fait moins de 60° avec ma marche. Un drone
#    qui vient en face, arrêté de face ou de sens inconnu ne me freine PAS ici : glisser à droite (give_way) et le filtre de
#    sécurité s'en chargent.
SAME_COS = 0.5          # cos 60°
HEADING_MEM = 300       # pas : un sens de marche retenu sert encore ce temps après l'arrêt (drone lent qui avance)
STOP_MEM = int(os.environ.get("SLAM_STOP_MEM", "300"))     # pas : un drone ARRÊTÉ depuis plus que ça n'est plus une tête
                                                           # de file. Essai à 60 (2026-12-19) : la file contourne plus tôt,
                                                           # mais plus de contacts (MapDepose01 g3 : 18 pv perdus contre 9)
BEHIND_D = float(os.environ.get("SLAM_BEHIND_D", "12"))   # px : je dois être au moins ça derrière lui, mesuré dans SON
                                                           # sens ; côte à côte, deux drones ne s'attendent pas l'un l'autre
LEAD_V = float(os.environ.get("SLAM_LEAD_V", "0.3"))       # px/pas ; essai 0.8 (porteur coincé qui tourne)


def follow_file(pos, want, drones, t=0):
    """Q. drones : [(position, vitesse, sens retenu ou None, pas du sens)]. -> (want modifié, position du drone suivi ou None)."""
    sp = float(np.linalg.norm(want))
    if sp < 0.3 or not drones:
        return want, None
    u = want / sp
    r = _right(u)
    lim, who = sp, None
    for q, v, h, ht in drones:
        d = np.asarray(q, float) - pos
        ahead, lat = float(d @ u), abs(float(d @ r))
        if ahead <= 0.0 or ahead > LOOK or lat >= FILE_W:
            continue
        v = np.asarray(v, float)
        vn = float(np.linalg.norm(v))
        known = h is not None and t - ht <= HEADING_MEM
        if vn > LEAD_V or (vn > 0.3 and not known):
            hd = v / vn
        elif known and t - ht <= STOP_MEM:              # lent, arrêté, poussé ou qui tourne sur place : sa vitesse vue
            hd = np.asarray(h, float)                   # est du bruit, son sens retenu dit où il va
        else:
            continue
        if float(hd @ u) <= SAME_COS:                   # pas dans mon sens
            continue
        if BEHIND_D > 0 and float(d @ hd) < BEHIND_D:                    # je ne suis pas derrière lui dans SON sens : côte à côte, on ne
            continue                                    # s'attend pas l'un l'autre (sinon les deux s'arrêtent)
        va = max(float(v @ u), 0.0)
        l_ = max(va + K_GAP * (ahead - BODIES - GAP), 0.0)
        if l_ < lim:
            lim, who = l_, np.asarray(q, float)
    return (want if lim >= sp else u * lim), who


# ---------------------------------------------------------------------------------------------------------------------
# Repos (garé / idle) : s'écarter doucement si un autre drone passe tout près ou vient vers moi (plus large si porteur).
IDLE_R, IDLE_R_CARRY = 56.0, 80.0      # px : rayon regardé (autre drone à vide / porteur)
IDLE_NEAR, IDLE_NEAR_CARRY = 35.0, 58.0  # px : en deçà, on s'écarte même s'il ne vient pas vers moi
IDLE_CLOSE, IDLE_CLOSE_CARRY = 0.4, 0.3  # px/pas : vitesse vers moi au-delà de laquelle on s'écarte
IDLE_V = 2.2                           # px/pas au plus


def idle_push(pos, others, carried, v):
    """Poussée au repos : v (np.array 2) remplacée par un écart doux si un autre drone passe ; sinon v inchangé.
    carried : positions des blessés portés vus (un drone à moins de CARRIER_MATCH_R de l'un d'eux est porteur)."""
    push = np.zeros(2)
    for q, vo in others:
        q_arr = np.asarray(q, float)
        d = pos - q_arr
        dist = float(np.linalg.norm(d))
        is_carrier = any(math.hypot(c[0] - q_arr[0], c[1] - q_arr[1]) < CARRIER_MATCH_R for c in carried)
        rad = IDLE_R_CARRY if is_carrier else IDLE_R
        if 1e-3 < dist < rad:
            u_away = d / dist
            closing = max(0.0, float(np.asarray(vo, float) @ u_away))
            if is_carrier:
                if dist < IDLE_NEAR_CARRY or closing > IDLE_CLOSE_CARRY:
                    push += u_away * (1.0 - dist / rad) * 1.3 * (1.0 + 0.6 * closing)
            elif dist < IDLE_NEAR or closing > IDLE_CLOSE:   # voisins garés à 45 px immobiles : ne pas se repousser
                push += u_away * (1.0 - dist / rad) * (1.0 + 0.5 * closing)
    pn = float(np.linalg.norm(push))
    if pn > 1e-3:
        return push / pn * min(IDLE_V, 1.8 * pn)
    return v
