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

import numpy as np

HORIZON = 30            # pas
CLEAR = 42.0            # px entre centres : en dessous, on se frôle
NEAR = 160.0            # px : on ne regarde que les drones plus proches
NARROW = 30.0           # px de place autour de soi (distance au mur) : passage étroit (couloir de 88 px : ~44)
SIDE = 0.9              # part de la vitesse donnée au pas de côté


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
# Bouchons (règles B, E et F, actives) : sans radio, d'après les pistes de drones (lidar + sémantique)
#   B. ne pas coller : un drone devant moi, dans ma file (écart latéral < FILE_W), qui va dans mon sens : je ne vais pas
#      plus vite que lui plus de quoi garder un écart d'un drone (GAP). Un drone arrêté ou qui vient en face ne me
#      freine pas ici (l'ancienne règle D, « ne pas pousser », figeait les deux files) : le filtre de sécurité me fait
#      glisser à droite ; s'il me bloque vraiment, E tranche.
# Deux files qui se croisent à droite (écart latéral ~32 px) ne se gênent pas : rien ne se déclenche quand tout roule.
FILE_W = 30.0           # px : écart latéral en deçà duquel l'autre est dans ma file (2 x 13 + 4)
LOOK = 90.0             # px : on regarde les drones devant à moins de ça
BODIES = 26.0           # px : deux demi-largeurs de drone
GAP = 28.0              # px : écart voulu entre deux drones qui se suivent (un drone)
K_GAP = 0.12            # (px/pas) par px d'écart en trop
FACE_D = 60.0           # px : un drone arrêté ou de face dans ma file, plus près que ça : bloqueur possible (E)


def keep_gap(pos, want, drones, room=None):
    """B. drones : [(position, vitesse)] des autres ; room inutilisé (gardé pour l'appel).
    -> (want modifié, bloqueur, de face) ; bloqueur = position du drone arrêté ou qui vient en face le plus proche dans
    ma file (ou None) ; de face : il vient vers moi (vitesse vers moi > 0,3 px/pas)."""
    sp = float(np.linalg.norm(want))
    if sp < 0.3 or not drones:
        return want, None, False
    u = want / sp
    r = _right(u)
    lim, who, head, dw = sp, None, False, FACE_D
    for q, v in drones:
        d = np.asarray(q, float) - pos
        ahead, lat = float(d @ u), abs(float(d @ r))
        if ahead <= 0.0 or ahead > LOOK or lat >= FILE_W:
            continue
        va = float(np.asarray(v, float) @ u)
        if va < 0.3:                                    # arrêté ou de face : ralentir à l'approche (sans figer)
            if ahead < dw:
                who, head, dw = np.asarray(q, float), va < -0.3, ahead
            if va < -0.3:
                lim = min(lim, max(math.sqrt(max(0.0, 0.30 * (ahead - BODIES - 10.0))), 1.5))
            elif ahead < 70.0:
                lim = min(lim, max(math.sqrt(max(0.0, 0.55 * (ahead - BODIES - 6.0))), 1.5))
            continue
        lim = min(lim, max(va + K_GAP * (ahead - BODIES - GAP), 0.0))
    return (want if lim >= sp else u * lim), who, head


# E. face à face bloqué plus de FACE_WAIT pas (passage d'une file) : UN des deux cède. Face à face = le bloqueur est
#    venu vers moi (vitesse vers moi > 0,3 px/pas) il y a moins de FACE_MEM pas, à moins de FACE_MOVED px d'où il est ;
#    un drone arrêté qui va dans mon sens n'est pas un face à face (F s'en charge), même règle chez les deux, sans
#    radio : le porteur passe (blessé « saisi » vu contre lui) ; sinon celui qui a le moins de place autour de lui (le plus
#    engagé dans l'étroit) ; à égalité, la direction de marche (cap dans [0, pi) : je cède ; deux drones face à face ont
#    des caps opposés, un seul cède). Celui qui cède recule en biais vers sa droite (YIELD_V) pendant YIELD_T pas au plus
#    ou jusqu'à ce que plus personne ne le bloque de face.
FACE_WAIT = 15          # pas bloqué de face (je n'avance plus, un bloqueur de face devant) avant de trancher
FACE_MEM = 60           # pas : un drone vu venir vers moi reste « de face » ce temps
FACE_MOVED = 20.0       # px : ... s'il n'a pas bougé de plus que ça
YIELD_T = 40            # pas de recul au plus
YIELD_V = 1.5           # px/pas
ROOM_TIE = 4.0          # px : écart de place en deçà duquel on départage par la direction


def must_yield(pos, u, other, room, me_carry: bool, him_carry: bool) -> bool:
    if me_carry != him_carry:
        return not me_carry
    if room is not None:
        rm, rh = room(pos), room(other)
        if abs(rm - rh) > ROOM_TIE:
            return rm > rh
    return float((other[0] - pos[0]) + 0.37 * (other[1] - pos[1])) > 0.0


def back_off(u):
    """Direction de recul : en arrière et vers ma droite."""
    b = -u + 0.6 * _right(u)
    return b / float(np.linalg.norm(b))


# F. tas (plusieurs drones collés, je n'avance plus) : il se défait par les bords. Bloqué (je veux avancer et j'ai fait
#    moins de STUCK_D px en JAM_WAIT pas), sans face à face (sinon E), avec au moins JAM_N drones ARRÊTÉS à moins de JAM_R (s'ils bougent : une sortie de base, pas un tas) : si j'ai
#    la place derrière moi (pas de mur ni de drone sur JAM_BACK px), je recule de JAM_BACK px, puis j'attends JAM_HOLD
#    pas sur place, puis je repars ; pas de nouveau recul avant JAM_COOL pas. Sinon (coincé) : rien ne change.
JAM_WAIT = 20           # pas bloqué avant d'agir (fenêtre de mesure du déplacement)
STUCK_D = 10.0          # px : moins que ça en JAM_WAIT pas (en voulant avancer) = bloqué
JAM_N = 2               # drones proches au moins
JAM_R = 60.0            # px
JAM_BACK = 40.0         # px de recul
JAM_HOLD = 20           # pas d'attente après le recul
JAM_COOL = 60           # pas sans nouveau recul


# S. couloir à UN drone (largeur < LANE1 : sur les cartes, 40 à 50 px ; ceux de 70 px et plus restent à deux, rien ne
#    change) : un drone en face dans le couloir, qui ne s'éloigne pas. On ne s'y croise pas : l'un recule jusqu'à la
#    sortie derrière lui, s'écarte du côté qui a le plus de place, et attend que le couloir soit libre. Qui ? Le
#    non-porteur si un seul porte (un blessé porté par l'autre se voit) ; sinon celui dont la sortie derrière est
#    nettement la plus proche (EVIDENT px) ; sinon la règle de E (cap). Sans radio : chacun voit l'autre et a la même
#    carte, la décision est la même des deux côtés.
LANE1 = 60.0            # px : en deçà, un couloir ne laisse passer qu'un drone
EVIDENT = 80.0          # px d'écart entre les deux reculs pour que le choix soit évident
CARRY_OUT = 50.0        # px : un porteur à moins de ça de sa sortie arrière recule quand même (sort vite fait, plutôt
                        # que de faire reculer toute une file), si l'autre en est loin (écart > EVIDENT)
S_AHEAD = 320.0         # px : drone en face cherché jusque-là
S_LAT = 22.0            # px : écart latéral au plus (même couloir)
S_STEP = 9.0            # px entre deux mesures de largeur le long du couloir
S_MAX = 1500.0          # px : longueur de couloir parcourue au plus pour trouver sa sortie
S_OUT = 50.0            # px au-delà de la sortie, puis S_SIDE de côté (dégage franchement la bouche, même porteur)
S_SIDE = 55.0
S_V = 4.5               # px/pas de recul (à vide ; réduit si porteur)
S_CLEAR = 15            # pas sans personne en face dans le couloir : on repart
S_MAX_T = 500           # pas d'attente au plus


def width(occ, cell, p, n, reach=45.0) -> float:
    """Largeur libre en p selon la normale n (murs de la grille de route), bornée à 2 x reach."""
    w = 0.0
    for sgn in (1.0, -1.0):
        d = 0.0
        while d < reach:
            ix, iy = cell(p + sgn * d * n)
            if occ[ix, iy]:
                break
            d += 3.0
        w += d
    return w


def lane_end(occ, cell, p, d):
    """Sortie du couloir étroit depuis p dans la direction d : (distance, point) ; (inf, None) si cul-de-sac."""
    n = np.array((-d[1], d[0]))
    s = 0.0
    while s < S_MAX:
        q = p + s * d
        ix, iy = cell(q)
        if occ[ix, iy]:
            return math.inf, None
        if width(occ, cell, q, n) >= LANE1:
            return s, q
        s += S_STEP
    return math.inf, None


def lane_conflict(occ, cell, pos, u, drones):
    """Un drone en face dans un couloir à un drone entre lui et moi, qui ne s'éloigne pas : sa position, sinon None.
    Un drone arrêté dans une grande salle AU-DELÀ du passage (ex. garé en zone de retour) ne bloque pas le couloir."""
    n = np.array((-u[1], u[0]))
    best = None
    for q, v in drones:
        e = np.asarray(q, float) - pos
        a = float(e @ u)
        vu = float(np.asarray(v, float) @ u)
        if not (0.0 < a < S_AHEAD) or abs(float(e @ n)) > S_LAT or vu > 0.3:
            continue
        q_arr = np.asarray(q, float)
        if vu >= -0.25 and width(occ, cell, q_arr, n) >= LANE1:
            continue
        if best is None or a < best[0]:
            best = (a, q_arr)
    if best is None:
        return None
    a, q = best
    narrow = False
    s = 0.0
    while s <= a:                                       # un passage étroit (sans mur entre nous) ?
        pt = pos + s * u
        ix, iy = cell(pt)
        if occ[ix, iy]:
            return None
        if width(occ, cell, pt, n) < LANE1:
            narrow = True
        s += S_STEP
    return q if narrow else None


def room_behind(pos, u, drones, room) -> bool:
    """Place derrière moi pour reculer de JAM_BACK px : pas de mur (room) ni de drone dans ce couloir."""
    for k in (0.5, 1.0):
        if room is not None and room(pos - u * JAM_BACK * k) < BODIES:
            return False
    for q, _ in drones:
        d = np.asarray(q, float) - pos
        back = -float(d @ u)
        if 0.0 < back < JAM_BACK + BODIES and abs(float(d @ _right(u))) < FILE_W:
            return False
    return True
