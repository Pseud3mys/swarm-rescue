"""Routes annoncées des porteurs et places de parking (routes.py, Body.go_home) : laisser passer un porteur à la base."""
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam import routes as R
from swarm_rescue.solutions.agent_slam.body import Body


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


def test_penalty_route_hits_only_spots_on_it_and_expires():
    dr = R.DeliveryRoutes()
    S = np.array([(0.0, 0.0), (0.0, 90.0), (0.0, 180.0)])
    dr.hear(3, 100, [(-100.0, 0.0), (100.0, 0.0)])         # passe sur la place 0
    pen = dr.penalty(S, 110)
    assert pen[0, 0] >= R.PEN_ROUTE and pen[0, 1] == 0.0 and pen[0, 2] == 0.0
    assert dr.penalty(S, 100 + R.ROUTE_TTL + 1).max() == 0.0     # périmée : plus rien
    assert dr.penalty(S, 110, exclude=3).max() == 0.0            # ma propre route ne me déplace pas
    dr.hear(3, 120, [])                                          # livré : effacée
    assert dr.penalty(S, 121).max() == 0.0


def test_learned_corridor_spares_the_drone_already_on_it():
    dr = R.DeliveryRoutes()
    box = (np.array((0.0, 0.0)), np.array((200.0, 200.0)))
    dr.hear(1, 0, [(300.0, 100.0), (100.0, 100.0)], box)         # couloir appris : y = 100
    S = np.array(((100.0, 100.0), (100.0, 190.0)))
    pen = dr.penalty(S, 500, positions=np.array(((100.0, 100.0), (150.0, 150.0))), box=box)
    assert pen[0, 0] == 0.0                # déjà posé dessus : pas déplacé pour ça
    assert pen[1, 0] == R.PEN_CORRIDOR     # un autre arrivant : évite
    assert pen[:, 1].max() == 0.0


def test_prior_band_when_nothing_heard():
    dr = R.DeliveryRoutes()
    box = (np.array((-600.0, 300.0)), np.array((-500.0, 500.0)))
    S = np.array(((-600.0, 400.0), (-600.0, 300.0)))
    pen = dr.penalty(S, 0, rescue=(-770.0, 400.0), box=box)
    assert pen[0, 0] == R.PEN_CORRIDOR and pen[0, 1] == 0.0


# ---------------------------------------------------------------------------------------------- go_home : un seul écart
def _body_at(me, spots, positions, parked_spot_of):
    b = Body.__new__(Body)
    b.me, b.t = me, 1000
    b.home = np.array(positions[me], float)
    b.rescue = np.array((-300.0, 0.0))
    b.kind, b.parked, b._shift = "home", True, False
    b._in_return, b._park_t, b._park_prog, b._park_stuck = True, 995, None, False
    b._park_spot = np.array(parked_spot_of, float)
    b._park_out, b._spot_nudge, b.events = 0, {}, []
    b._home_starts = {i: np.array(p, float) for i, p in enumerate(positions)}
    b.routes = R.DeliveryRoutes()
    b.nav = SimpleNamespace(pos=np.array(positions[me], float), goal=None,
                            clear_goal=lambda: None, set_goal=lambda *a, **k: True)
    b._home_spots = lambda: [np.array(s, float) for s in spots]
    b.world = SimpleNamespace(drones={i: (990, *positions[i], "home", False) for i in range(len(positions)) if i != me})
    b.zones = SimpleNamespace(neigh={})
    return b


def test_go_home_moves_only_the_parked_drone_on_the_carrier_route_and_only_once():
    spots = [(x, y) for x in (0.0, 45.0, 90.0) for y in (0.0, 45.0, 90.0, 135.0, 180.0)]
    occupied = [(0.0, 0.0), (0.0, 180.0), (90.0, 90.0), (45.0, 180.0)]            # 4 garés, 11 places libres
    route = [(-200.0, 90.0), (300.0, 90.0)]                                       # un porteur passe en y = 90
    moved = {}
    for me, spot in enumerate(occupied):
        b = _body_at(me, spots, occupied, spot)
        b.routes.hear(9, 990, route)
        b.go_home()
        moved[me] = float(np.linalg.norm(b._park_spot - np.array(spot)))
    assert moved[2] > 30.0                                    # (90, 90) est sur la route : il se range
    assert moved[0] < 10.0 and moved[1] < 10.0 and moved[3] < 10.0     # les autres ne bougent pas
    # une fois : le porteur passé (annonce périmée), il reste à sa nouvelle place
    b = _body_at(2, spots, occupied, (90.0, 90.0))
    b.routes.hear(9, 990, route)
    b.go_home()
    new = b._park_spot.copy()
    b.nav.pos = new.copy()
    b._home_starts[2] = new.copy()
    b.world.drones = {i: (999, *b._home_starts[i], "home", False) for i in (0, 1, 3)}
    b.parked, b.t = True, 1100
    b.routes.rx.clear()
    b.go_home()
    assert np.linalg.norm(b._park_spot - new) < 10.0
