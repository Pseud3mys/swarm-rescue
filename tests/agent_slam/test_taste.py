"""Goût de direction (brains/enchere.py) : chaque drone préfère un peu un côté, sans jamais choisir une mauvaise frontière."""
import math
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np

from swarm_rescue.solutions.agent_slam.brains.enchere import TASTE, TASTE_MAX, EnchereBrain, taste
from swarm_rescue.solutions.agent_slam.frontiers import Frontier


def _choice(me, frs, radio=False):
    b = MagicMock()
    b.me, b.nav.pos, b.budget = me, np.zeros(2), None
    b.world.wounded.return_value, b.world.closed_points.return_value = [], []
    b.banned.return_value = False
    b.frontiers.return_value = [Frontier(c, np.array(p, float), 5, 300, (i, 0), 5000) for i, (c, p) in enumerate(frs)]
    br = EnchereBrain()
    br.start = lambda body, t, pos: False
    got = {}
    br.auction = lambda body, t: got.setdefault("tasks", br.generate_tasks(body, t)) and None
    b.goal = None
    b.zones.fleet.lost_at.return_value = None
    br.decide(b, SimpleNamespace(t=100, carrying=False, comm_ok=radio), np.zeros(2))
    return min(got["tasks"], key=lambda o: o[1])[0][1][0]


def test_taste_is_bounded():
    for me in range(10):
        for a in np.linspace(0, 2 * math.pi, 17):
            u = np.array((math.cos(a), math.sin(a)))
            assert abs(taste(me, (0, 0), 100 * u, 150.0)) <= TASTE * 150.0 + 1e-9        # part du trajet
            assert abs(taste(me, (0, 0), 900 * u, 5000.0)) <= TASTE_MAX + 1e-9           # et plafond
    assert taste(3, (5, 5), (5, 5), 50.0) == 0.0


def test_equal_frontiers_split_the_swarm():
    """Quatre frontières équivalentes autour de la même entrée, sans rien savoir des autres : l'essaim se partage."""
    frs = [(300.0, (300, 0)), (300.0, (0, 300)), (300.0, (-300, 0)), (300.0, (0, -300))]
    got = [_choice(me, frs) for me in range(10)]
    assert set(got) == {0, 1, 2, 3} and max(got.count(i) for i in range(4)) <= 4


def test_clearly_better_frontier_wins_for_everyone():
    """Deux fois plus loin, ou 2 x TASTE_MAX plus loin : personne n'y va, même si c'est de son côté."""
    assert {_choice(me, [(200.0, (200, 0)), (400.0, (-250, 0))]) for me in range(10)} == {0}
    assert {_choice(me, [(1500.0, (900, 0)), (1501.0 + 2 * TASTE_MAX, (-900, 0))]) for me in range(10)} == {0}


def test_no_taste_with_radio():
    """Avec la radio, l'enchère répartit déjà les drones : tout le monde voit les mêmes coûts, donc le même premier choix."""
    frs = [(300.0, (300, 0)), (301.0, (0, 300)), (301.0, (-300, 0)), (301.0, (0, -300))]
    assert {_choice(me, frs, radio=True) for me in range(10)} == {0}
    assert len({_choice(me, frs, radio=False) for me in range(10)}) > 1
