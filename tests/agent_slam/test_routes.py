"""Routes annoncées des porteurs et places de parking (routes.py, Body.go_home) : laisser passer un porteur à la base."""
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam import routes as R
from swarm_rescue.solutions.agent_slam.body import Body
from swarm_rescue.solutions.agent_slam.brains.common import EndOfGameBudget


# ---------------------------------------------------------------------------------------------- routes.py
def test_route_points_starts_at_me_and_is_bounded():
    path = [(0.0, 0.0), (300.0, 0.0), (300.0, 600.0)]
    pts = R.route_points(path, (100.0, 5.0))
    assert pts[0] == (100.0, 5.0)
    L = sum(np.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:]))
    assert L <= R.ROUTE_LEN + R.ROUTE_STEP + 220          # pas de route au-delà (un point de plus au plus)
    assert pts[1][0] > 100.0                              # on part devant moi, pas derrière
    assert R.route_points(None, (0, 0)) == [] and R.route_points([], (0, 0)) == []


def test_route_points_skips_what_is_behind():
    path = [(0.0, 0.0), (200.0, 0.0), (400.0, 0.0)]
    pts = R.route_points(path, (250.0, 0.0))
    assert min(p[0] for p in pts) >= 250.0 - 1e-6


def test_dist_to_polyline():
    d = R.dist_to_polyline([(5.0, 10.0), (50.0, 0.0), (-10.0, 0.0)], [(0.0, 0.0), (20.0, 0.0)])
    assert np.allclose(d, [10.0, 30.0, 10.0])


def test_routes_expire_and_are_erased():
    dr = R.DeliveryRoutes()
    dr.hear(3, 100, [(-100.0, 0.0), (100.0, 0.0)])
    assert len(dr.active(110)) == 1 and dr.active(110, exclude=3) == []
    assert dr.active(100 + R.ROUTE_TTL + 1) == []                # périmée
    dr.hear(3, 120, [])                                          # livré : effacée
    assert dr.active(121) == []


def test_blocking_only_in_the_corridor_ahead_of_the_carrier():
    route = [(0.0, 0.0), (400.0, 0.0)]                           # le porteur est en (0, 0) et va vers +x
    P = [(100.0, 10.0), (100.0, 80.0), (350.0, 0.0), (-60.0, 0.0)]
    assert R.blocking(P, [route]).tolist() == [True, False, False, False]   # loin devant (350) : pas encore


# ---------------------------------------------------------------------------------------------- plan d'écart
def _grid(xs, ys):
    return np.array([(x, y) for x in xs for y in ys], float)


def _check_layout(P, plan, routes, movable=None):
    final = np.array([plan.get(i, P[i]) for i in range(len(P))])
    blk = R.blocking(P, routes)
    if movable is not None:
        blk &= np.asarray(movable, bool)
    for i in np.flatnonzero(blk):                                # chaque gênant est sorti du couloir
        assert i in plan and min(R.dist_to_polyline([plan[i]], r)[0] for r in routes) >= R.CLEAR_W
    for i, q in plan.items():                                    # personne ne traverse une route
        for r in routes:
            _, _, s0 = R._project([P[i]], r)
            _, _, s1 = R._project([q], r)
            assert s0[0] * s1[0] >= 0
    d = np.linalg.norm(final[:, None] - final[None], axis=2) + 1e3 * np.eye(len(P))
    assert d.min() >= R.DRONE_GAP - 1e-6                         # jamais deux au même endroit
    return final


def test_yield_plan_clears_the_corridor_in_a_full_parking():
    P = _grid((0.0, 45.0, 90.0), (0.0, 45.0, 90.0, 135.0))      # 12 garés, places pleines
    route = [(-200.0, 60.0), (300.0, 60.0)]                      # passe entre y = 45 et y = 90
    plan = R.yield_plan(P, np.ones(len(P), bool), [route], R.spot_lattice(P.mean(axis=0), P))
    _check_layout(P, plan, [route])
    assert all(np.linalg.norm(plan[i] - P[i]) <= 95.0 for i in plan)          # au plus deux places


def test_yield_plan_moves_nobody_when_nobody_blocks_and_few_otherwise():
    P = _grid((0.0, 45.0, 90.0), (0.0, 45.0, 90.0))
    assert R.yield_plan(P, np.ones(len(P), bool), [[(-200.0, 300.0), (300.0, 300.0)]], R.spot_lattice(P.mean(axis=0), P)) == {}
    P = np.array(((0.0, 0.0), (0.0, 90.0), (90.0, 0.0)))        # places libres autour : seul le gênant bouge
    S = _grid((0.0, 45.0, 90.0), (0.0, 45.0, 90.0))
    route = [(-200.0, 95.0), (300.0, 95.0)]
    plan = R.yield_plan(P, np.ones(3, bool), [route], R.spot_lattice(S.mean(axis=0), S))
    assert set(plan) == {1}
    _check_layout(P, plan, [route])


def test_yield_plan_respects_walls():
    P = np.array(((0.0, 0.0),))
    S = _grid((0.0, 45.0), (0.0, 45.0))
    route = [(-200.0, 0.0), (200.0, 0.0)]
    plan = R.yield_plan(P, [True], [route], R.spot_lattice(S.mean(axis=0), P), free=lambda q: q[1] <= 0.0)
    assert plan and plan[0][1] < 0.0
    assert R.yield_plan(P, [True], [route], R.spot_lattice(S.mean(axis=0), P), free=lambda q: False) == {}   # nulle part : reste
    assert R.yield_plan(P, [False], [route], R.spot_lattice(S.mean(axis=0), S)) == {}                         # pas un garé : rien


def test_yield_plan_same_movers_for_slightly_different_views():
    S = _grid((0.0, 45.0), (0.0, 45.0, 90.0))
    route = [(-100.0, 40.0), (200.0, 40.0)]
    anchor = S.mean(axis=0)
    a = R.yield_plan(S, np.ones(len(S), bool), [route], R.spot_lattice(anchor, S))
    b = R.yield_plan(S + 1.5, np.ones(len(S), bool), [route], R.spot_lattice(anchor, S + 1.5))
    assert a.keys() == b.keys()                                  # les mêmes drones bougent
    assert all(np.linalg.norm(a[k] - b[k]) < 2 * R.YIELD_GRID for k in a)


def test_spot_lattice_covers_the_drones_and_is_anchored():
    P = _grid((0.0, 45.0, 90.0), (10.0, 55.0))
    L = R.spot_lattice((5.0, 5.0), P, far=60.0)
    assert (L.min(axis=0) <= P.min(axis=0) - 60.0 + R.YIELD_GRID).all() and (L.max(axis=0) >= P.max(axis=0) + 60.0 - R.YIELD_GRID).all()
    assert np.allclose((L[0] - (5.0, 5.0)) % R.YIELD_GRID, 0.0) or np.allclose(((L[0] - (5.0, 5.0)) % R.YIELD_GRID), R.YIELD_GRID)


# ---------------------------------------------------------------------------------------------- go_home : places
def _body_at(me, spots, positions, parked_spot_of):
    b = Body.__new__(Body)
    b.me, b.t = me, 1000
    b.home = np.array(positions[me], float)
    b.rescue = np.array((-300.0, 0.0))
    b.kind, b.parked = "home", True
    b._yield = b._yield_back = None
    b._park_told = {}
    b._in_return, b._park_t, b._park_prog, b._park_stuck = True, 995, None, False
    b._park_spot = np.array(parked_spot_of, float)
    b._park_out, b._spot_nudge, b.events = 0, {}, []
    b._in_box, b.budget = None, EndOfGameBudget(None)
    b._home_starts = {i: np.array(p, float) for i, p in enumerate(positions)}
    b.routes = R.DeliveryRoutes()
    b.nav = SimpleNamespace(pos=np.array(positions[me], float), goal=None,
                            clear_goal=lambda: None, set_goal=lambda *a, **k: True)
    b._home_spots = lambda: [np.array(s, float) for s in spots]
    b.world = SimpleNamespace(drones={i: (990, *positions[i], "home", False) for i in range(len(positions)) if i != me})
    b.zones = SimpleNamespace(neigh={})
    return b


def test_go_home_places_do_not_depend_on_carrier_routes():
    spots = [(x, y) for x in (0.0, 45.0, 90.0) for y in (0.0, 45.0, 90.0, 135.0, 180.0)]
    occupied = [(0.0, 0.0), (0.0, 180.0), (90.0, 90.0), (45.0, 180.0)]
    route = [(-200.0, 90.0), (300.0, 90.0)]
    for me, spot in enumerate(occupied):
        b = _body_at(me, spots, occupied, spot)
        b.routes.hear(9, 990, route)
        b.go_home()
        assert np.linalg.norm(b._park_spot - np.array(spot)) < 10.0      # garé : il garde sa place


def test_go_home_counts_a_yielded_drone_at_its_place():
    spots = [(0.0, 0.0), (45.0, 0.0)]
    # le drone 1 s'est écarté vers (0, 30), sa place est (0, 0) ; le drone 0 arrive de (45, 40)
    b = _body_at(0, spots, [(45.0, 40.0), (0.0, 30.0)], (45.0, 0.0))
    b.parked, b._park_spot = False, None
    b._park_told = {1: (995, np.array((0.0, 0.0)))}
    b.go_home()
    assert np.linalg.norm(b._park_spot - np.array((45.0, 0.0))) < 1.0
