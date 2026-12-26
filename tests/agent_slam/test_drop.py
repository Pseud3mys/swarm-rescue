"""Départ de la dépose (handling.Hand) : seulement si le blessé a un passage libre jusqu'à la face du centre."""
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam.handling import DROP_AT, Hand
from swarm_rescue.solutions.agent_slam.route import CELL


def _hand(walls, pos=(0.0, 0.0), stand=(60.0, 0.0)):
    """Carte de 300 x 300 px centrée en 0 ; walls : [(x0, y0, x1, y1)] ; face du centre en x = 80, y de -30 à 30."""
    h = Hand.__new__(Hand)
    origin = np.array((-150.0, -150.0))
    n = int(300 / CELL)
    c = origin[0] + (np.arange(n) + 0.5) * CELL
    X, Y = np.meshgrid(c, c, indexing="ij")
    mocc = np.zeros((n, n), bool)
    for x0, y0, x1, y1 in list(walls) + [(80.0, -30.0, 110.0, 30.0)]:
        mocc |= (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)
    pts = {(80.0, float(y)) for y in range(-30, 31, 6)}
    h.nav = SimpleNamespace(pos=np.array(pos), planner=SimpleNamespace(_mocc=mocc, origin=origin),
                            slam=SimpleNamespace(rescue_pts=pts))
    h.stand = None if stand is None else np.array(stand)
    return h


FACE = (80.0, 0.0)


def test_drop_starts_in_the_open():
    assert _hand([])._drop_open(FACE)


def test_drop_waits_while_a_wall_end_is_in_the_way_of_the_wounded():
    """Le bout de mur est à côté du rayon vers la face (rien ne le cache à la vue), mais le blessé le toucherait."""
    h = _hand([(35.0, 8.0, 45.0, 60.0)], stand=(75.0, 0.0))
    assert not h._drop_open(FACE)
    h.nav.pos = np.array((55.0, 0.0))                       # le mur est passé
    assert h._drop_open(FACE)


def test_drop_starts_at_the_chosen_place_even_if_narrow():
    walls = [(35.0, 8.0, 45.0, 60.0)]
    assert _hand(walls, stand=(DROP_AT - 5.0, 0.0))._drop_open(FACE)
    assert not _hand(walls, stand=(DROP_AT + 20.0, 0.0))._drop_open(FACE)


def test_drop_starts_without_a_known_place():
    """Aucune place de dépose connue : rien à atteindre, la dépose ne doit pas attendre un passage pour toujours."""
    assert _hand([(35.0, 8.0, 45.0, 60.0)], stand=None)._drop_open(FACE)
