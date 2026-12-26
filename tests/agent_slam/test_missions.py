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
    b.budget, b.pair = None, None
    b.go_home.side_effect = lambda: setattr(b, "kind", RETURN) or True
    b.go_idle.side_effect = lambda: setattr(b, "kind", IDLE)
    b.world.own_closed.return_value = []
    b.zones.fleet.lost_at.return_value = None      # personne de perdu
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


def test_late_returns_even_while_the_swarm_works():
    """L'heure de rentrer sans rien de faisable : RETURN tout de suite, même si d'autres travaillent encore."""
    br, body = _brain(active_at=300), _body("explore", goal=np.array([500.0, 0.0]))
    body.budget = SimpleNamespace(must_go_home=lambda b, t: True)
    br.decide(body, _frame(300), np.zeros(2))
    assert body.kind == RETURN and br.state == RETURN


def test_late_still_takes_a_wounded_that_fits():
    """En retard pour l'exploration, mais un blessé encore faisable : il est proposé, les frontières non."""
    br, body = _brain(), _body(IDLE)
    br._late = True
    br.budget = SimpleNamespace(fits_time=lambda *a, **k: True)
    body.banned.return_value = False
    body.nav.pos, body.nav.cost_to.return_value = np.zeros(2), 100.0
    body.world.wounded.return_value = [SimpleNamespace(pos=np.array([100.0, 0.0]))]
    body.frontiers.side_effect = AssertionError("frontières calculées pour rien")
    assert [task[0] for task, _, _ in br.generate_tasks(body, 300)] == ["w"]
