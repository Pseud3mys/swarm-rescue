"""Étape 7 (docs/AUDIT_UNIFICATION_AGENT_SLAM.md § 7) : fin de partie unique, cerveau qui rend sa tâche, parking."""
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam.brains.common import EndOfGameBudget
from swarm_rescue.solutions.agent_slam.brains.enchere import LOCK, EnchereBrain


class _Nav:
    def __init__(self, pos, cost=None):
        self.pos = np.asarray(pos, float)
        self._cost = cost
        self._last_plan = 0

    def cost_to(self, p, **kw):
        return self._cost


def _body(pos=(0.0, 0.0), home=(0.0, 0.0), cost=None):
    pub = []
    net = SimpleNamespace(publish=lambda st, key, data, t=None, ttl=None: pub.append((t, key, data, ttl)))
    b = SimpleNamespace(home=np.asarray(home, float), nav=_Nav(pos, cost), net=net, me=0, pub=pub)
    b.request_replan = lambda delay=0: setattr(b.nav, "_last_plan", -10 ** 9)
    return b


# ---------------------------------------------------------------------------------------------- fin de partie
def test_budget_must_go_home_and_fits_time_agree():
    """Un point juste « faisable » à t l'est aussi pour must_go_home : même estimateur des deux côtés."""
    B = EndOfGameBudget(t_limit=1000, use_walltime=False)
    body = _body(pos=(400.0, 0.0), cost=None)
    steps_back = B.steps_for(B.est_dist(400.0, None))
    t_edge = int(1000 - steps_back)
    assert not B.must_go_home(_body(pos=(400.0, 0.0), cost=400.0), 0)
    # aller-retour vers mon propre point = trajet de retour seul
    assert B.fits_time(body, t_edge - 1, body.nav.pos, body.nav.pos, 0.0)
    assert not B.fits_time(body, t_edge + 2, body.nav.pos, body.nav.pos, 0.0)


def test_budget_walltime_off_by_default_ticks_only():
    B = EndOfGameBudget(t_limit=5000, wall_limit=100.0, use_walltime=False)
    for t in range(0, 200):
        B.observe(t, t * 1.0)                              # 1 s par pas : le temps réel serait épuisé à 100 pas
    assert B.remaining_steps(199) == 5000 - 199


def test_budget_walltime_on_triggers_on_wall_clock():
    B = EndOfGameBudget(t_limit=5000, wall_limit=100.0, use_walltime=True)
    for t in range(0, 60):
        B.observe(t, t * 1.0)
    rem = B.remaining_steps(59)
    assert rem < 45                                        # ~ (100 - 1.5 - 59) s / 1 s par pas
    assert B.must_go_home(_body(pos=(300.0, 0.0), cost=300.0), 59)


def test_budget_walltime_ema_ignores_one_spike():
    B = EndOfGameBudget(t_limit=5000, wall_limit=1000.0, use_walltime=True)
    w = 0.0
    for t in range(0, 100):
        w += 5.0 if t == 50 else 0.1                       # un pas lent isolé
        B.observe(t, w)
    assert B._s_step < 0.5


# ---------------------------------------------------------------------------------------------- cerveau
def test_hand_cut_releases_lock_same_step():
    br = EnchereBrain()
    body = _body()
    br.task = ("w", (1, 1), np.array((45.0, 45.0)))
    br._my_score = LOCK
    br._publish(body, 10, br.task, LOCK)
    br.on_hand_event(body, 11, "cut")
    assert br.task is None
    t, key, data, ttl = body.pub[-1]
    assert t == 11 and key == ("cerveau", "offre") and data[0] is None     # offre vide publiée au même pas
    assert body.nav._last_plan == -10 ** 9                                   # et je redécide


def test_suspend_releases_task_for_others():
    br = EnchereBrain()
    body = _body()
    br.task = ("f", (3, 4), np.array((10.0, 10.0)))
    br._publish(body, 5, br.task, 120.0)
    br.suspend(body, 6, "temoin")
    assert br.task is None and br.state == "temoin"
    assert body.pub[-1][2][0] is None
