"""Côté du blessé en portant (carry_side.py) et pilote remorque (pilots.py) : décisions pures, sans simulateur."""
import math

import numpy as np

from swarm_rescue.solutions.agent_slam import carry_side
from swarm_rescue.solutions.agent_slam.pilots import DriveIn, Porteur, Remorque
from swarm_rescue.solutions.agent_slam.route import CELL, RoutePlanner

RES = 3.0


def corridor(width_px, length_px=600.0):
    """Couloir horizontal de `width_px` de large (mur à mur), murs de 6 px, origine (0, 0). -> planificateur, y du milieu."""
    h = int((width_px + 12.0 + 120.0) / RES)
    w = int(length_px / RES)
    walls = np.zeros((w, h), bool)
    y0 = int(60.0 / RES)
    y1 = y0 + 2 + int(width_px / RES)
    walls[:, :y0 + 2] = True
    walls[:, y1:] = True
    walls[:2, :] = walls[-2:, :] = True
    L = np.where(walls, 3.0, -2.0).astype(np.float32)
    P = RoutePlanner(np.zeros(2), L.shape, 1.0)
    P.update(L)
    return P, (y0 + 2) * RES + width_px / 2.0


def straight(y, x0=100.0, x1=500.0):
    return np.array([(x, y) for x in np.arange(x0, x1 + 1.0, 10.0)])


# ---------------------------------------------------------------------------------------------- côté à la saisie
def test_side_at_grasp_no_rotation():
    path = straight(0.0)                                   # la route part vers +x
    pos = path[0]
    # venu de la base (vers -x), nez vers le blessé : blessé à l'opposé de la route -> derrière, sans tourner
    assert carry_side.side_at_grasp(math.pi, 0.0, path, pos) == "derriere"
    # blessé déjà du côté de la route -> devant
    assert carry_side.side_at_grasp(0.0, 0.0, path, pos) == "devant"
    # de côté (90°) : dans le doute, devant (comportement d'avant)
    assert carry_side.side_at_grasp(math.pi / 2, 0.0, path, pos) == "devant"
    # sans route : devant
    assert carry_side.side_at_grasp(math.pi, 0.0, None, pos) == "devant"


def test_front_reached():
    path = straight(0.0)
    assert carry_side.front_reached(0.1, 0.0, path, path[0])
    assert not carry_side.front_reached(2.0, 0.0, path, path[0])
    assert carry_side.front_reached(0.0, 0.3, path, path[0])              # off compté


# ---------------------------------------------------------------------------------------------- tronçon de bascule
def test_flip_place_width():
    wide, yw = corridor(120.0)
    ok, sgn, why = carry_side.flip_place(straight(yw), straight(yw)[0], wide.clear, wide.origin, CELL)
    assert ok and why == "ok" and sgn in (-1, 1)
    narrow, yn = corridor(48.0)
    ok, sgn, why = carry_side.flip_place(straight(yn), straight(yn)[0], narrow.clear, narrow.origin, CELL)
    assert not ok and why == "etroit"


def test_flip_place_crowd_turn_short():
    P, y = corridor(120.0)
    path = straight(y)
    ok, _, why = carry_side.flip_place(path, path[0], P.clear, P.origin, CELL, drones=[path[0] + (50.0, 0.0)])
    assert not ok and why == "monde"
    ok, _, _ = carry_side.flip_place(path, path[0], P.clear, P.origin, CELL, drones=[path[0] + (200.0, 0.0)])
    assert ok                                                              # loin : pas compté
    ok, _, why = carry_side.flip_place(path[:5], path[0], P.clear, P.origin, CELL)
    assert not ok and why == "court"
    bend = np.vstack((path[:4], [(path[3][0], y + 10.0 * k) for k in range(1, 12)]))
    ok, _, why = carry_side.flip_place(bend, bend[0], P.clear, P.origin, CELL)
    assert not ok and why == "virage"


def test_flip_turns_toward_free_side():
    """Route collée au mur du bas (y petit) : le blessé doit passer par le haut (gauche de la marche vers +x) ->
    rotation horaire (-1)."""
    P, y = corridor(120.0)
    low = straight(y - 35.0)
    ok, sgn, _ = carry_side.flip_place(low, low[0], P.clear, P.origin, CELL)
    assert ok and sgn == -1
    high = straight(y + 35.0)
    ok, sgn, _ = carry_side.flip_place(high, high[0], P.clear, P.origin, CELL)
    assert ok and sgn == 1


# ---------------------------------------------------------------------------------------------- pilote remorque
def _drive(pilot, theta, carry="derriere", flip=0):
    path = straight(0.0, 0.0, 400.0)
    s = DriveIn(pos=np.array((0.0, 0.0)), theta=theta, vel=np.zeros(2), path=path, carrying=True, t=0,
                carry=carry, flip=flip)
    return pilot.want(s)


def test_remorque_never_stops_for_heading():
    """Blessé derrière (nez vers -x, route vers +x) : le porteur tourne d'abord sur place (vitesse nulle), la remorque
    part tout de suite et garde son cap."""
    v_p, _ = _drive(Porteur(), math.pi)
    v_r, rot_r = _drive(Remorque(), math.pi)
    assert v_p[0] < 0.2
    assert v_r[0] > 0.1
    assert abs(rot_r) < 0.05                                               # déjà bien tourné : rien à corriger


def test_remorque_flip_turns_in_chosen_sense_and_keeps_going():
    for sgn in (-1, 1):
        v, rot = _drive(Remorque(), math.pi, carry="bascule", flip=sgn)
        assert v[0] > 0.1
        assert rot == sgn * Remorque.FLIP_ROT
