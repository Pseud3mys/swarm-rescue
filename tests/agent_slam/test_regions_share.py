"""Régions partagées et fusionnées, graphe depuis la base (semantic_regions.py). Sans simulateur : deux SemanticMap
qui voient chacun une partie d'un même plan, et qui s'échangent comm_out -> comm_in."""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam.config import Params
from swarm_rescue.solutions.agent_slam.semantic import SemanticMap


def _plan(n=200):
    """Trois pièces en ligne (murs de 2 cases, portes de 16 cases), cases 3 px."""
    L = np.full((n, n), -2.0, np.float32)
    L[:2], L[-2:], L[:, :2], L[:, -2:] = 3.0, 3.0, 3.0, 3.0
    for x in (66, 132):
        L[x:x + 2, :] = 3.0
        L[x:x + 2, 90:106] = -2.0
    return L


def _view(L, x0, x1):
    V = np.zeros_like(L)
    V[x0:x1] = L[x0:x1]
    return V


def _send(src, dst, t):
    for _, key, data in src.comm_out(t):
        dst.comm_in(SimpleNamespace(key=key, data=data, origin=src.me))


def _two_drones():
    L = _plan()
    A, B = SemanticMap(Params(), me=0, origin=(0.0, 0.0)), SemanticMap(Params(), me=1, origin=(0.0, 0.0))
    for s in (A, B):
        s.base = lambda: np.array((60.0, 300.0))
    for t in (0, 40):
        A.update(_view(L, 0, 140), (0.0, 0.0), t)
        B.update(_view(L, 60, 200), (0.0, 0.0), t + 1)
    for t in (100, 140):
        _send(A, B, t)
        _send(B, A, t)
        A.update(_view(L, 0, 140), (0.0, 0.0), t)
        B.update(_view(L, 60, 200), (0.0, 0.0), t + 1)
    return A, B


def test_two_drones_converge_on_same_regions_and_graph():
    A, B = _two_drones()
    assert A.graph.nodes.keys() == B.graph.nodes.keys() and len(A.graph.nodes) == 3
    assert {(e.a, e.b) for e in A.graph.edges} == {(e.a, e.b) for e in B.graph.edges} and len(A.graph.edges) == 2
    assert A.graph.root == B.graph.root and A.graph.root is not None
    assert A.graph.dist == B.graph.dist
    assert A.conflicts == 0 and B.conflicts == 0
    # chacun voit 2 drones sur les régions où ils se recouvrent ; la pièce que A connaît à peine est fusionnée avec
    # celle de B (qui la connaît en entier : plus de « ouverte »)
    assert all(not nd.open for nd in A.graph.nodes.values())
    assert max(nd.n_drones for nd in A.graph.nodes.values()) == 2


def test_graph_from_base_uses_straight_line_weights_and_hops():
    A, _ = _two_drones()
    g = A.graph
    far = max(g.dist, key=g.dist.get)
    assert g.hops[far] == 2 and len(g.path(far)) == 3 and g.path(far)[0] == g.root
    for e in g.edges:
        d = np.hypot(*(g.nodes[e.a].center - e.pos)) + np.hypot(*(g.nodes[e.b].center - e.pos))
        assert abs(e.w - float(d)) < 1e-6
    assert abs(g.dist[far] - g.dist[g.root] - sum(e.w for e in g.edges)) < 1e-6
    assert abs(g.dist[g.root] - float(np.hypot(*(g.base - g.nodes[g.root].center)))) < 1e-6      # ici les passages sont en série


def test_region_is_not_a_tree_when_a_room_has_two_entries():
    L = _plan()
    L[66:68, 20:36] = -2.0                                # seconde porte entre les deux premières pièces
    sm = SemanticMap(Params(), me=0, origin=(0.0, 0.0))
    sm.base = lambda: np.array((60.0, 300.0))
    sm.update(L, (0.0, 0.0), 0)
    sm.update(L, (0.0, 0.0), 40)
    assert sm.graph.cycles >= 1


def test_same_author_regions_never_merged_and_republication_is_throttled():
    A, B = _two_drones()
    ids = [k for nd in A.graph.nodes.values() for k in nd.members if k[0] == 0]
    assert len(ids) == len(set(ids)) == len(A.regions)
    n = sum(1 for t in range(200, 240) for _, key, _ in A.comm_out(t) if key == ("reg",))
    assert n == 0                                         # rien n'a changé : pas de republication


def test_removed_remote_region_disappears_with_next_publication():
    A, B = _two_drones()
    n0 = len(A.graph.nodes)
    B.regions.clear()
    B._reg_last = ()
    B._reg_pub_t = -10 ** 9
    _send(B, A, 500)
    A.update(_view(_plan(), 0, 140), (0.0, 0.0), 520)
    assert len(A.graph.nodes) <= n0 and all(k[0] == 0 for nd in A.graph.nodes.values() for k in nd.members)
