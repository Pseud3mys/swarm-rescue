"""Finir sa zone avant de prendre un blessé (finish.py, brains/enchere.py)."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from swarm_rescue.solutions.agent_slam.brains import enchere
from swarm_rescue.solutions.agent_slam.brains.enchere import EnchereBrain
from swarm_rescue.solutions.agent_slam.finish import beyond, to_finish
from swarm_rescue.solutions.agent_slam.frontiers import Frontier
from swarm_rescue.solutions.agent_slam.semantic_regions import REdge, RegionGraph, RNode
from swarm_rescue.solutions.agent_slam.tracks import FIXED, MOBILE
from swarm_rescue.solutions.agent_slam.world import Wounded

# base (0) -- couloir (1) -- salle (2) -- alcôve (3) ; une autre salle (4) au bout du couloir. Une région tous les 500 px.
AT = {0: (0, 0), 1: (500, 0), 2: (1000, 0), 3: (1500, 0), 4: (500, 500)}
G = {i: (0, i) for i in AT}


@pytest.fixture(autouse=True)
def _on(monkeypatch):
    monkeypatch.setattr(enchere, "FINISH", True)          # coupé par défaut


def _sem():
    nodes = {G[i]: RNode(G[i], "piece", 1e4, np.array(p, float), 100.0, True, 1.0, set(), (G[i],), 1) for i, p in AT.items()}
    edges = [REdge(G[a], G[b], 500.0, k, np.zeros(2), 50.0) for k, (a, b) in enumerate(((0, 1), (1, 2), (2, 3), (1, 4)))]
    def gid_at(p):
        return min(nodes, key=lambda g: np.hypot(*(nodes[g].center - np.asarray(p, float)[:2])))
    return SimpleNamespace(graph=RegionGraph(nodes, edges, G[0], (0, 0)), gid_at=gid_at)


def _fr(cost, p, behind=50, k=0):
    return Frontier(cost, np.array(p, float), 5, behind, (int(p[0]) // 60, int(p[1]) // 60), 5000)


def test_zone_is_what_lies_behind_its_entrance():
    g = _sem().graph
    assert beyond(g, G[2]) == {G[2], G[3]} and beyond(g, G[1]) == {G[1], G[2], G[3], G[4]}


def test_finish_when_cheaper_than_coming_back():
    sem, me = _sem(), (1000, 20)
    z = to_finish(sem, me, [_fr(200.0, (1100, 0))])
    assert z.gid == G[2] and z.finish < z.leave == 1000.0
    assert to_finish(sem, me, [_fr(1200.0, (1100, 0))]) is None                 # trop long
    assert to_finish(sem, (10, 0), [_fr(200.0, (100, 0))]) is None              # à la base : y revenir ne coûte rien
    assert to_finish(sem, me, [_fr(100.0, (0, 50))]) is None                    # rien dans mes zones utiles


def test_another_explorer_or_waiting_wounded_release_the_zone():
    sem, me, frs = _sem(), (1000, 20), [_fr(400.0, (1100, 0))]
    assert to_finish(sem, me, frs) is not None
    assert to_finish(sem, me, frs, others=[(1490, 0)]) is None                  # un autre y est, dans l'alcôve
    assert to_finish(sem, me, frs, others=[(500, 490)]) is not None             # lui est dans une autre salle
    assert to_finish(sem, me, frs, waiting=[(1000, 0)]) is None                 # un autre blessé y attend : on reviendra
    assert to_finish(sem, me, frs, waiting=[(500, 490)]).leave == 1000.0        # il attend loin : autant de trajet


def _brain(wounded, frs, bids=None):
    b = MagicMock()
    b.me, b.nav.pos, b.budget, b.goal, b.pair, b.sem = 1, np.array((1000.0, 20.0)), None, None, None, _sem()
    b.world.wounded.return_value, b.world.closed_points.return_value = wounded, []
    b.banned.return_value = False
    b.frontiers.return_value = frs
    b.nav.cost_to.side_effect = lambda p, **k: float(np.hypot(*(np.asarray(p) - b.nav.pos)))
    b.zones.fleet.lost_at.return_value = None
    br = EnchereBrain()
    br.start = lambda body, t, pos: False
    br.bids.update(bids or {})
    return b, br


def _decide(b, br, t=100):
    got = {}
    br.commit = lambda body, t, best: got.update(best=best) and False
    br.decide(b, SimpleNamespace(t=t, carrying=False, comm_ok=True), b.nav.pos)
    return got["best"]


def _next(b):
    return [c.args[2] for c in b.net.publish.call_args_list if c.args[1] == EnchereBrain.NEXT]


def test_finishes_first_and_reserves_the_wounded():
    w = Wounded(np.array((900.0, 0.0)), 90, FIXED)
    b, br = _brain([w], [_fr(300.0, (1150, 0))])
    task, score, _ = _decide(b, br)
    assert task[0] == "f"
    kind, _, x, y, s = _next(b)[-1]
    assert kind == "w" and (x, y) == (900.0, 0.0) and s > np.hypot(100, 20) - 900.0 + 300.0   # avec le retard


def test_faster_drone_takes_the_reserved_wounded():
    w = Wounded(np.array((900.0, 0.0)), 90, FIXED)
    b, br = _brain([w], [_fr(300.0, (1150, 0))], {5: (99, "w", (20, 0), 900.0, 0.0, -700.0)})
    assert _decide(b, br)[0][0] == "f" and not _next(b)                         # je finis, sans le réserver


def test_reservation_beats_a_farther_drone():
    b, br = _brain([], [])
    br.nexts[5] = (99, "w", (20, 0), 900.0, 0.0, -500.0)
    task = ("w", (20, 0), np.array((900.0, 0.0)))
    assert br.beaten(b, 100, task, -400.0) and not br.beaten(b, 100, task, -600.0)


def test_mobile_wounded_of_my_zone_is_taken_now():
    w = Wounded(np.array((900.0, 0.0)), 90, MOBILE)
    b, br = _brain([w], [_fr(300.0, (1150, 0))])
    b.nav.cost_to.side_effect = lambda p, **k: 120.0
    assert _decide(b, br)[0][0] == "w"
