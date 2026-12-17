"""Missions hors tâche (agent_slam/missions.py) : IDLE et RETURN, décidées par le cerveau enchère."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np

from swarm_rescue.solutions.agent_slam.brains.enchere import LOST_N, QUIET, EnchereBrain
from swarm_rescue.solutions.agent_slam.missions import IDLE, RETURN


def _body(kind, goal=None):
    b = MagicMock()
    b.kind, b.nav.goal = kind, goal
    b.goal = goal
    b.budget = None
    b.go_home.side_effect = lambda: setattr(b, "kind", RETURN) or True
    b.go_idle.side_effect = lambda: setattr(b, "kind", IDLE)
    b.world.own_closed.return_value = []
    return b


def _brain(active_at=None):
    br = EnchereBrain()
    br.start.slot = 0                       # départ passé
    br.auction = lambda body, t: None       # l'enchère ne rend rien
    br.bids = {} if active_at is None else {1: (active_at, "f", (0, 0), 0.0, 0.0, 1.0)}
    return br


def _frame(t, comm=True):
    return SimpleNamespace(t=t, carrying=False, comm_ok=comm)


def test_explorer_finishes_route_then_idles():
    """Une enchère perdue ne l'arrête pas ; LOST_N de suite : IDLE (et plus de but)."""
    br, body, pos = _brain(active_at=200), _body("explore", goal=np.array([100.0, 0.0])), np.zeros(2)
    for i in range(LOST_N - 1):
        br.decide(body, _frame(200 + 5 * i), pos)
        assert body.kind == "explore"
        body.go_idle.assert_not_called()
    br.decide(body, _frame(200 + 5 * LOST_N), pos)
    assert body.kind == IDLE and br.state == IDLE


def test_idle_stays_idle_while_swarm_works():
    br, body = _brain(active_at=300), _body(IDLE)
    for t in (300, 305, 310):
        br.decide(body, _frame(t), np.zeros(2))
        assert body.kind == IDLE
    body.go_home.assert_not_called()


def test_swarm_finished_returns_and_never_goes_back_to_idle():
    """Plus aucune offre depuis QUIET pas : RETURN ; une offre qui revient chez un autre ne le fait pas repasser IDLE."""
    br, body = _brain(), _body(IDLE)
    br._last_active = 0
    br.decide(body, _frame(QUIET + 150), np.zeros(2))
    assert body.kind == RETURN and br.state == RETURN
    br.bids = {1: (QUIET + 151, "f", (0, 0), 0.0, 0.0, 1.0)}      # un autre re-publie une offre
    br.decide(body, _frame(QUIET + 155), np.zeros(2))
    assert body.kind == RETURN
    body.go_idle.assert_not_called()


def test_return_without_home_falls_back_to_idle():
    br, body = _brain(), _body(IDLE)
    body.go_home.side_effect = lambda: False
    br._last_active = 0
    br.decide(body, _frame(QUIET + 150), np.zeros(2))
    assert body.kind == IDLE
