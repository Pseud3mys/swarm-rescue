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
BODIES = DRONE_SPAN     # px : deux demi-largeurs de drone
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


def lane_end(occ, cell, p, d, wall=None):
    """Sortie du couloir étroit depuis p dans la direction d : (distance, point) ; (inf, None) si cul-de-sac.
    occ : tout ce qui rétrécit le passage (murs, et blessés couchés : la route les voit, pas le lidar) ; wall : les
    murs seuls, pour savoir si la ligne de recul est barrée (par défaut occ). Un blessé dans un couloir fin le rétrécit
    (largeur mesurée avec occ) mais ne fait pas un cul-de-sac : on le contourne si la place est là."""
    wall = occ if wall is None else wall
    n = np.array((-d[1], d[0]))
    s = 0.0
    while s < S_MAX:
        q = p + s * d
        ix, iy = cell(q)
        if wall[ix, iy]:
            return math.inf, None
        if width(occ, cell, q, n) >= LANE1:
            return s, q
        s += S_STEP
    return math.inf, None


def lane_conflict(occ, cell, pos, u, drones, wall=None):
    """Un drone en face dans un couloir à un drone entre lui et moi, qui ne s'éloigne pas : sa position, sinon None.
    Un drone arrêté dans une grande salle AU-DELÀ du passage (ex. garé en zone de retour) ne bloque pas le couloir.
    occ / wall : comme lane_end (un blessé couché rétrécit le passage ; seul un mur le barre)."""
    wall = occ if wall is None else wall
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
        if wall[ix, iy]:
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


# ---------------------------------------------------------------------------------------------------------------------
# Repos (garé / idle) : s'écarter doucement si un autre drone passe tout près ou vient vers moi (plus large si porteur).
IDLE_R, IDLE_R_CARRY = 56.0, 80.0      # px : rayon regardé (autre drone à vide / porteur)
IDLE_NEAR, IDLE_NEAR_CARRY = 35.0, 58.0  # px : en deçà, on s'écarte même s'il ne vient pas vers moi
IDLE_CLOSE, IDLE_CLOSE_CARRY = 0.4, 0.3  # px/pas : vitesse vers moi au-delà de laquelle on s'écarte
IDLE_V = 2.2                           # px/pas au plus
OUT_ROOM = DRONE_R + 2.0               # px : place libre exigée aux points de recul de S (sortie, puis côté)
# C. céder au porteur DE CÔTÉ (E ou S contre un porteur, moi à vide) : reculer dans l'axe le fait suivre par le porteur
#    (convoi au pas, cas D3 de M02). Si la place le permet, je m'écarte hors de sa file (écart latéral >= FILE_W + 2 à
#    sa ligne), d'abord à ma droite (lui serre à SA droite : l'autre côté), et j'attends là qu'il soit passé.
SIDE_STEPS = (24.0, 30.0, 36.0, 42.0, 48.0)   # px : écarts latéraux essayés (le plus court qui sort de sa file)
SIDE_V = 2.5                           # px/pas vers le point d'écart
SIDE_T = 150                           # pas au plus (porteur lent : 3,6 px/pas, convoi possible)
SIDE_TRACK = 40.0                      # px : le porteur suivi d'un pas à l'autre (piste la plus proche)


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


# ---------------------------------------------------------------------------------------------------------------------
# A. Priorité unique, la même chez tous, sans radio : porteur > saisie > explorateur > idle.
#    Sans radio, un drone ne voit des autres que ce que disent ses capteurs : « porte un blessé » (blessé tenu vu à moins
#    de CARRIER_MATCH_R : tracks.carried_now), « arrêté » (vitesse nulle), sinon « en marche ». Le rang d'un autre est donc
#    porteur (3) > en marche (1) > arrêté (0) ; « saisie » (2) et « explorateur » (1) se ressemblent de l'extérieur, ils ne
#    se départagent que par les règles de face à face (E, S : place disponible, puis cap, comme avant). Le drone de rang
#    le plus bas cède TOUT DE SUITE, avant d'être bloqué : un porteur n'a pas à ralentir ni à attendre (il avance déjà à
#    3,6 px/pas : le moindre arrêt lui coûte un trajet entier, et un blessé tenu balance).
#    Où ? Seulement là où l'on ne se croise pas à côté : place libre (distance au mur) < ANT_ROOM chez l'un des deux ;
#    dans une salle, « chacun à sa droite » (give_way) suffit et personne ne bouge pour rien (les pv comptent).
ANT_R = 150.0           # px : porteur cherché jusque-là
ANT_T = 40              # pas : horizon de la rencontre
ANT_ROOM = 40.0         # px : place libre (distance au mur) en deçà de laquelle un porteur ne se croise pas à côté
ANT_MISS = FILE_W + 2.0   # px : écart latéral à la rencontre au-delà duquel on se croise sans se toucher (comme C)
P_CARRY, P_MOVE, P_REST = 3, 1, 0                       # rangs vus de l'extérieur
_tr = os.environ.get("SLAM_TRACE")           # « drone:pas0:pas1 » : trace des bouchons d'un drone (mesures)
TRACE = tuple(int(x) for x in _tr.split(":")) if _tr else None
ANT_ON = os.environ.get("SLAM_ANT", "0") == "1"    # SLAM_ANT=1 : règle A, champ du porteur et niche au repos ACTIVÉS. Coupés par
                                                   # défaut : mesurés plus lents que sans (voir docs/BUGS_OUVERTS.md, § H bis)


def rank_seen(q, v, carried) -> int:
    """Rang d'un autre drone tel que n'importe quel voisin peut le lire sur ses capteurs."""
    if any(math.hypot(c[0] - q[0], c[1] - q[1]) < CARRIER_MATCH_R for c in carried):
        return P_CARRY
    return P_MOVE if float(np.hypot(v[0], v[1])) > 0.3 else P_REST


def carrier_conflict(pos, want, others, carried, room):
    """Un porteur sur ma route que je dois laisser passer : (sa position, sa vitesse) du plus proche, sinon None.
    Rencontre = distance minimale prévue sur ANT_T pas < ANT_MISS, le porteur n'est pas derrière moi, et la place
    manque (room < ANT_ROOM chez l'un des deux). Il vient en face ou me coupe la route : un porteur qui va dans mon sens
    ne compte pas (je le suis, B garde l'écart). `want` : ma vitesse voulue (non nulle) ; au repos : voir rest_conflict."""
    sp = float(np.linalg.norm(want))
    if sp < 0.3 or not carried:
        return None
    u = want / sp
    best = None
    for q, v in others:
        q, v = np.asarray(q, float), np.asarray(v, float)
        d = q - pos
        dist = float(np.linalg.norm(d))
        if dist > ANT_R or dist < 1e-6 or rank_seen(q, v, carried) != P_CARRY or float(d @ u) < -10.0:
            continue
        if float(v @ u) >= 0.3:                         # il va dans mon sens (je le suis) : B garde l'écart, rien à céder
            continue
        rv = v - want
        rv2 = float(rv @ rv)
        tc = float(np.clip(-(d @ rv) / rv2, 0.0, ANT_T)) if rv2 > 1e-6 else 0.0
        if float(np.linalg.norm(d + rv * tc)) >= ANT_MISS:
            continue
        if room is not None and min(room(pos), room(q)) >= ANT_ROOM:
            continue
        if best is None or dist < best[0]:
            best = (dist, q, v)
    return None if best is None else (best[1], best[2])


YR = 90.0               # px : un porteur plus près que ça, qui vient sur ma route : je lui laisse la place
YR_STOP = 60.0          # px : plus près, je n'avance plus vers lui (seul le glissement de côté reste)
YR_SIDE = 2.2           # px/pas : glissement de côté au plus (comme IDLE_V : doux, les pv comptent)
YR_BACK = 80.0          # px : un porteur qui me rattrape par derrière, dans ma file : je lui libère la file


def carrier_field(pos, v, others, carried):
    """Dans le libre (pas de niche, pas de couloir) : un drone à vide ne pousse pas sa route à travers un porteur qui
    vient sur lui ou lui coupe la route. v : vitesse voulue (np.array 2) -> v modifiée : la part qui va vers sa trajectoire
    est coupée à l'approche (nulle sous YR_STOP) et je glisse de côté, loin de sa ligne. Un porteur devant moi qui va dans
    mon sens ne compte pas (B garde l'écart) ; un porteur derrière moi non plus."""
    sp = float(np.hypot(v[0], v[1]))
    if sp < 0.3 or not carried:
        return v
    u = v / sp
    out = v.copy()
    for q, vq in others:
        q, vq = np.asarray(q, float), np.asarray(vq, float)
        d = q - pos
        dist = float(np.hypot(d[0], d[1]))
        if dist > YR or dist < 1e-6 or rank_seen(q, vq, carried) != P_CARRY:
            continue
        ahead = float(d @ u)
        if ahead < -10.0:                                      # porteur derrière moi, dans ma file : B l'arrête derrière
            sv = float(np.hypot(vq[0], vq[1]))                 # moi (mesuré : 0 px/pas pendant 250 pas, F02 et M02), je
            if sv > 0.3 and dist < YR_BACK and abs(float(d @ np.array((-u[1], u[0])))) < FILE_W and float(vq @ u) > 0.0:
                n = np.array((-u[1], u[0]))                    # lui laisse passer : de côté, sans freiner
                side = float((pos - q) @ n)
                out = out + n * (1.0 if side >= 0.0 else -1.0) * YR_SIDE
            continue
        if float(vq @ u) >= 0.3 and ahead > 0.0:
            continue
        rv = vq - v
        rv2 = float(rv @ rv)
        tc = float(np.clip(-(d @ rv) / rv2, 0.0, ANT_T)) if rv2 > 1e-6 else 0.0
        if float(np.linalg.norm(d + rv * tc)) >= ANT_MISS:
            continue
        k = 1.0 - dist / YR
        along = float(out @ u)
        if along > 0.0:                                       # ne pas avancer vers lui : freiner, à l'arrêt sous YR_STOP
            keep = 0.0 if dist < YR_STOP else (dist - YR_STOP) / (YR - YR_STOP)
            out = out - u * along * (1.0 - keep)
        sv = float(np.hypot(vq[0], vq[1]))
        line = vq / sv if sv > 0.3 else d / dist                 # sa marche, sinon la direction vers lui
        n = np.array((-line[1], line[0]))
        side = float((pos - q) @ n)
        s_ = 1.0 if side > 0.0 else (-1.0 if side < 0.0 else 1.0)
        out = out + n * s_ * YR_SIDE * (0.4 + k)
    return out


REST_NEAR = 70.0        # px : porteur arrêté / lent plus près que ça de moi (au repos) : je le bloque sans doute


def rest_conflict(pos, others, carried, room):
    """Au repos (idle, hors zone de retour) : un porteur qui vient sur ma place, OU arrêté tout près (REST_NEAR : B
    l'arrête derrière moi, il n'avance plus et ne me « vient » donc plus dessus : sans ce cas, chacun attend l'autre),
    dans un passage où l'on ne se croise pas à côté : (sa position, sa vitesse), sinon None."""
    best = None
    for q, v in others:
        q, v = np.asarray(q, float), np.asarray(v, float)
        d = q - pos
        dist = float(np.linalg.norm(d))
        sv = float(np.linalg.norm(v))
        if dist > ANT_R or dist < 1e-6 or rank_seen(q, v, carried) != P_CARRY:
            continue
        if sv >= 0.3 and float(v @ -d) / (sv * dist) >= 0.5:         # il vient vers moi : sa ligne de marche
            miss = abs(float(v[0] * -d[1] - v[1] * -d[0])) / sv      # distance de ma place à sa ligne
        elif dist < REST_NEAR:                                       # arrêté ou lent tout près : je suis sur son chemin
            miss = 0.0
        else:
            continue
        if miss >= ANT_MISS or (room is not None and min(room(pos), room(q)) >= ANT_ROOM):
            continue
        if best is None or dist < best[0]:
            best = (dist, q, v)
    return None if best is None else (best[1], best[2])


class TrafficController:
    """Règles de bouchon B, E, F et S (ci-dessus) pour un drone : leur état et leur ordre. Sans radio.

        tc.step(nav, f, want, others, has_goal) -> vitesse voulue modifiée (monde)
        tc.clear_active()                       au repos : plus aucun recul ni attente en cours

    nav fournit pos, room(p), calm, planner (_mocc, occ, cell) et slam.tracker.carried_now."""

    def __init__(self):
        self.face = 0                     # pas bloqué de face (E)
        self.yield_ = None                # E : dict(end, dir) recul ; ou C : dict(end, side, q, u) écart au porteur
        self.stuck = 0                    # pas de suite où je veux avancer (E, F)
        self.trail = []                   # mes positions, quand je veux avancer (JAM_WAIT derniers pas)
        self.heads = []                   # (pas, position) des drones vus venir vers moi (E)
        self.jam_n = {"E": 0, "F": 0, "S": 0, "C": 0, "A": 0, "R": 0}   # déclenchements (mesure) ; C : écart de côté
                                                              # au porteur ; A : priorité anticipée ; R : au repos
        self.lane = None                  # S en cours : dict(out, exit_, target, at, u, t0, seen)
        self.jam = None                   # (fin du recul, fin de l'attente, direction) : je défais un tas (F)
        self.jam_cool = -10 ** 9          # pas avant lequel pas de nouveau recul (F)
        self.jam_f = os.environ.get("SLAM_JAM_F", "1") != "0"      # règle F (SLAM_JAM_F=0 : coupée)

    @property
    def active(self) -> bool:
        """Un recul ou une attente en cours (S, E ou F) : à poursuivre même si plus aucun drone n'est vu."""
        return self.lane is not None or self.yield_ is not None or self.jam is not None

    def clear_active(self) -> None:
        self.lane = self.yield_ = self.jam = None
        self.stuck, self.trail, self.face = 0, [], 0

    # ------------------------------------------------------------------ S
    @staticmethod
    def _spot_ok(nav, p) -> bool:
        ix, iy = nav.planner.cell(p)
        return not nav.planner.occ[ix, iy] and nav.room(p) >= OUT_ROOM

    @staticmethod
    def _seg_ok(nav, a, b) -> bool:
        d = float(np.linalg.norm(b - a))
        for k in np.arange(0.0, d + 1e-6, 3.0):
            ix, iy = nav.planner.cell(a + (b - a) * (k / max(d, 1e-9)))
            if nav.planner.occ[ix, iy]:                         # murs, blessés couchés, zones interdites
                return False
        return True

    def side_spot(self, nav, u, q):
        """C : point d'écart hors de la file du porteur en q (qui vient vers moi selon -u), ou None si pas la place."""
        pos = nav.pos
        r = _right(u)
        for sgn in (r, -r):                                         # ma droite d'abord
            for k in SIDE_STEPS:
                cand = pos + k * sgn
                if abs(float((cand - q) @ r)) < FILE_W + 2.0:
                    continue
                if self._spot_ok(nav, cand) and self._seg_ok(nav, pos, cand):
                    return cand
                break                                               # mur de ce côté : l'autre côté
        return None

    def _start_side(self, f, side, q, u) -> None:
        self.yield_ = dict(end=f.t + SIDE_T, side=side, q=np.asarray(q, float).copy(), u=u.copy())
        self.stuck, self.trail, self.face = 0, [], 0
        self.jam_n["C"] += 1

    def side_step(self, nav, f, others):
        """C en cours : aller au point d'écart, y attendre que le porteur soit passé. None : fini."""
        Y = self.yield_
        best = None
        for q, _ in others:                                         # le porteur suivi
            q = np.asarray(q, float)
            d = float(np.linalg.norm(q - Y["q"]))
            if d < SIDE_TRACK and (best is None or d < best[0]):
                best = (d, q)
        if best is None or f.t >= Y["end"] or float((best[1] - nav.pos) @ Y["u"]) < -DRONE_SPAN:
            self.yield_ = None                                      # perdu de vue, trop long, ou passé derrière moi
            return None
        Y["q"] = best[1]
        d = Y["side"] - nav.pos
        n = float(np.linalg.norm(d))
        return d / n * min(SIDE_V, 0.3 * n) if n > 4.0 else np.zeros(2)

    def lane_points(self, nav, exit_, u):
        """Points de recul de S : sortie (au-delà de la bouche, dans l'axe) puis cible de côté. Sondés contre les murs
        (jonction en T : un mur juste derrière la bouche) : la sortie est raccourcie jusqu'à une case où le corps tient,
        le côté est celui où l'écart le plus long tient (puis le plus de place)."""
        out = exit_.copy()
        for s_ in (S_OUT, 40.0, 30.0, 20.0, 10.0):
            cand = exit_ - s_ * u
            if self._spot_ok(nav, cand) and self._seg_ok(nav, exit_, cand):
                out = cand
                break
        n = np.array((-u[1], u[0]))
        best, best_key = out, None
        for sgn in (n, -n):
            for k in (S_SIDE, 45.0, 35.0, 25.0):
                cand = out + k * sgn
                if self._spot_ok(nav, cand) and self._seg_ok(nav, out, cand):
                    key = (k, nav.room(cand))
                    if best_key is None or key > best_key:
                        best, best_key = cand, key
                    break
        return out, best

    def lane_decide(self, nav, f, u, q) -> None:
        """S : qui recule ? Moi : cible = au-delà de la sortie derrière moi, puis de côté."""
        occ, wall, cell = nav.planner.occ, nav.planner._mocc, nav.planner.cell
        him = any(np.linalg.norm(c - q) < CARRIER_MATCH_R for c in nav.slam.tracker.carried_now)
        mine, exit_ = lane_end(occ, cell, nav.pos, -u, wall)
        his, _ = lane_end(occ, cell, q, u, wall)
        if bool(f.carrying) != him:                     # un seul porte : l'autre recule, sauf porteur tout près de
            c, o = (mine, his) if f.carrying else (his, mine)   # sa sortie et l'autre loin de la sienne
            quick = math.isfinite(c) and c < CARRY_OUT and (not math.isfinite(o) or o - c > EVIDENT)
            go = bool(f.carrying) == quick
        elif math.isfinite(mine) and (not math.isfinite(his) or his - mine > EVIDENT):
            go = True
        elif math.isfinite(his) and (not math.isfinite(mine) or mine - his > EVIDENT):
            go = False
        else:
            go = math.isfinite(mine) and float((q[0] - nav.pos[0]) + 0.37 * (q[1] - nav.pos[1])) > 0.0
        if go and him and not f.carrying:                           # C : céder au porteur sur place si possible,
            side = self.side_spot(nav, u, q)                        # plutôt que reculer devant lui jusqu'à la sortie
            if side is not None:
                self._start_side(f, side, q, u)
                return
        if not go or exit_ is None:
            return
        out, target = self.lane_points(nav, exit_, u)
        self.lane = dict(out=out, exit_=exit_, target=target, at=exit_ + 10.0 * u, u=u.copy(), t0=f.t, seen=f.t)
        self.jam_n["S"] += 1

    def lane_step(self, nav, f, others):
        """S en cours : recul droit jusqu'à la sortie, puis de côté, puis attente. None : S fini."""
        L = self.lane
        in_corr = float((nav.pos - L["exit_"]) @ L["u"]) > -12.0 and np.linalg.norm(nav.pos - L["out"]) > 15.0
        probe = nav.pos if in_corr else L["at"]                    # encore dedans : voir devant moi, pas à 400 px
        if lane_conflict(nav.planner.occ, nav.planner.cell, probe, L["u"], others, nav.planner._mocc) is not None:
            L["seen"] = f.t
        if f.t - L["seen"] > S_CLEAR or f.t - L["t0"] > S_MAX_T:
            self.lane = None
            return None
        goal = L["out"] if in_corr else L["target"]
        d = goal - nav.pos
        n = float(np.linalg.norm(d))
        v_s = 2.5 if f.carrying else S_V
        return d / n * min(v_s, 0.25 * n) if n > 6.0 else np.zeros(2)

    # ------------------------------------------------------------------ A
    def give_priority(self, nav, f, u, q, others):
        """A : le porteur q passe d'abord, je cède tout de suite (rang le plus bas) en m'écartant hors de sa file, dans la
        niche la plus proche (C : écart latéral court, SIDE_STEPS). Seulement ça : pas de niche à portée -> None, et
        S / E / F (couloir à un drone, face à face, tas) restent seuls maîtres. Mesuré sur F02 : reculer d'office
        jusqu'à la sortie du passage (S) ou en biais (E) devant tous les porteurs a multiplié S par 10, les chocs
        entre drones aussi (1 pv perdu -> 3 à 15) : un long recul devant un porteur est lui-même un bouchon. -> vitesse."""
        side = self.side_spot(nav, u, q)
        if side is None:
            return None
        self.jam_n["A"] += 1
        self._start_side(f, side, q, u)
        return self.side_step(nav, f, others)

    def rest_step(self, nav, f, others):
        """Au repos hors zone de retour : s'écarter dans une niche pour un porteur qui vient sur moi (idle bouche le
        couloir sinon : seule la poussée douce idle_push le déplaçait). None : rien à faire, le repos continue.
        Je reste où je me suis rangé : ce sont des places équivalentes pour un drone sans mission."""
        if not ANT_ON:
            return None
        if self.yield_ is not None and "side" in self.yield_:
            v = self.side_step(nav, f, others)
            if v is not None:
                return v
        carried = nav.slam.tracker.carried_now
        hit = rest_conflict(nav.pos, others, carried, nav.room) if carried else None
        if hit is None:
            return None
        q = hit[0]
        d = q - nav.pos
        u = d / max(float(np.linalg.norm(d)), 1e-6)               # comme si j'allais vers lui : C s'écarte de sa ligne
        side = self.side_spot(nav, u, q)
        if side is None:
            return None
        self.jam_n["R"] += 1
        self._start_side(f, side, q, u)
        return self.side_step(nav, f, others)

    # ------------------------------------------------------------------ B, E, F, S
    def step(self, nav, f, want, others, has_goal: bool = True):
        """Un pas de bouchons (_step) ; puis, si aucune manœuvre n'est en cours, le drone à vide laisse la place aux
        porteurs dans le libre (A, carrier_field)."""
        v = self._step(nav, f, want, others, has_goal)
        v1 = v
        if ANT_ON and not f.carrying and not self.active and others:
            carried = nav.slam.tracker.carried_now
            if carried:
                v = carrier_field(nav.pos, v, others, carried)
        if TRACE is not None and getattr(self, "me", -1) == TRACE[0] and TRACE[1] <= f.t <= TRACE[2]:
            print("TRACE", self.me, f.t, np.round(nav.pos).astype(int).tolist(), "carry", bool(f.carrying), "want", np.round(want, 2).tolist(),
                  "step", np.round(v1, 2).tolist(), "final", np.round(v, 2).tolist(),
                  "lane", self.lane is not None, "yield", None if self.yield_ is None else sorted(self.yield_)[:2], "jam", self.jam is not None,
                  "stuck", self.stuck, "others", [(np.round(q).astype(int).tolist(), np.round(vq, 1).tolist()) for q, vq in others][:4], flush=True)
        return v

    def _step(self, nav, f, want, others, has_goal: bool = True):
        """Bouchons : B (keep_gap), E (face à face bloqué : l'un recule), F (tas : il se défait par les bords), S
        (couloir à un drone). Bloqué = je veux avancer et j'ai fait moins de STUCK_D px en JAM_WAIT pas.
        has_goal : une route (ou une vitesse imposée) est suivie ; arrêté avec un but (porteur qui tourne sur place),
        le compte de blocage est gelé, pas remis à zéro."""
        pos = nav.pos
        sp = float(np.linalg.norm(want))
        u = want / sp if sp > 0.3 else None
        out, who, head = keep_gap(pos, want, others, nav.room)
        if head:
            self.heads.append((f.t, who.copy()))
        self.heads = [(t, q) for t, q in self.heads if f.t - t <= FACE_MEM]
        face = who is not None and any(np.linalg.norm(q - who) < FACE_MOVED for _, q in self.heads)
        if self.lane is not None:                                       # S en cours
            v = self.lane_step(nav, f, others)
            if v is not None:
                return v
        if self.yield_ is not None and "side" in self.yield_:          # C en cours
            v = self.side_step(nav, f, others)
            if v is not None:
                return v
        if self.yield_ is not None:                                     # E en cours
            if f.t < self.yield_["end"] and who is not None:
                return self.yield_["dir"] * YIELD_V
            self.yield_ = None
        if self.jam is not None:                                        # F en cours : recul, puis attente
            if f.t < self.jam[0]:
                return self.jam[2] * YIELD_V
            if f.t < self.jam[1]:
                return np.zeros(2)
            self.jam = None
        if u is None:
            if not has_goal:                                            # plus de but : rien n'est bloqué
                self.stuck, self.trail = 0, []
            return out                                                  # but gardé (tourne sur place) : gelé
        self.stuck += 1
        self.trail = (self.trail + [pos.copy()])[-JAM_WAIT:]
        stuck = self.stuck >= JAM_WAIT and np.linalg.norm(self.trail[-1] - self.trail[0]) < STUCK_D
        self.face = self.face + 1 if face and stuck else 0
        if nav.calm:                                                    # départ : B seulement
            return out
        if self.lane is None:                                           # S : couloir à un drone, l'autre en face
            q = lane_conflict(nav.planner.occ, nav.planner.cell, pos, u, others, nav.planner._mocc)
            if q is not None:
                self.lane_decide(nav, f, u, q)
                if self.lane is not None:                               # S décidé : il agit dès ce pas (pas de E / F)
                    v = self.lane_step(nav, f, others)
                    if v is not None:
                        return v
                elif self.yield_ is not None:                           # C décidé (porteur en face) : idem
                    v = self.side_step(nav, f, others)
                    if v is not None:
                        return v
        if ANT_ON and not f.carrying and u is not None and self.lane is None and self.yield_ is None and self.jam is None:
            hit = carrier_conflict(pos, want, others, nav.slam.tracker.carried_now, nav.room)      # A
            if hit is not None:
                v = self.give_priority(nav, f, u, hit[0], others)
                if v is not None:
                    return v
        if face and self.face > FACE_WAIT:                              # E
            him = any(np.linalg.norm(c - who) < CARRIER_MATCH_R for c in nav.slam.tracker.carried_now)
            if must_yield(pos, u, who, nav.room, bool(f.carrying), him):
                side = self.side_spot(nav, u, who) if him and not f.carrying else None
                if side is not None:                                    # C : de côté, hors de sa file
                    self._start_side(f, side, who, u)
                    v = self.side_step(nav, f, others)
                    if v is not None:
                        return v
                self.yield_, self.face = dict(end=f.t + YIELD_T, dir=back_off(u)), 0
                self.stuck, self.trail = 0, []
                self.jam_n["E"] += 1
                return self.yield_["dir"] * YIELD_V
        if self.jam_f and not face and stuck and f.t >= self.jam_cool:  # F
            near = sum(np.linalg.norm(np.asarray(q, float) - pos) < JAM_R           # proches ET arrêtés :
                       and np.linalg.norm(np.asarray(v, float)) < 0.3 for q, v in others)  # s'ils bougent, pas un tas
            if near >= JAM_N and room_behind(pos, u, others, nav.room):
                t_back = f.t + int(JAM_BACK / YIELD_V)
                self.jam = (t_back, t_back + JAM_HOLD, -u)
                self.jam_cool = t_back + JAM_HOLD + JAM_COOL
                self.stuck, self.trail = 0, []
                self.jam_n["F"] += 1
                return -u * YIELD_V
        return out
