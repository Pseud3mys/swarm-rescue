"""Parking « aimants » (agent_slam/parking.py) : affectation commune, répulsion."""
import numpy as np

from swarm_rescue.solutions.agent_slam import parking as P

# deux colonnes : x = 0 (fond) et x = 40 (côté entrée), trois rangées
S = np.array([(x, y) for x in (0.0, 40.0) for y in (0.0, 40.0, 80.0)])


def test_i_take_the_nearest_free_place():
    assert P.assign(S, {0: ((35.0, 75.0), None, True)}) == {0: 5}
    assert P.assign(S, {0: ((38.0, 70.0), None, True)}, held={5}) == {0: 4}      # prise par un écarté : la suivante


def test_the_whole_line_shifts_by_one_for_a_newcomer():
    """F01 graine 2 du 24/12 : la seule place libre est au fond de la ligne. Le nouveau attendait 360 pas derrière les garés."""
    line = np.array([(0.0, 40.0 * k) for k in range(5)])            # libre : 0 ; entrée : 4
    parked = {o: (line[o], o, True) for o in (1, 2, 3, 4)}
    got = P.assign(line, {**parked, 9: ((0.0, 195.0), None, True)})
    assert got == {1: 0, 2: 1, 3: 2, 4: 3, 9: 4}
    after = {o: (line[j], j, True) for o, j in got.items()}
    assert P.assign(line, after) == got                             # rangés : plus personne ne bouge


def test_a_far_drone_moves_nobody():
    line = np.array([(0.0, 40.0 * k) for k in range(5)])
    parked = {o: (line[o], o, True) for o in (1, 2, 3, 4)}
    got = P.assign(line, {**parked, 9: ((0.0, 700.0), None, False)})
    assert got == {1: 1, 2: 2, 3: 3, 4: 4, 9: 0}


def test_two_arriving_drones_never_cross():
    """F01 graine 5 du 24/12 : deux drones pas encore garés visaient chacun la place derrière l'autre, 415 pas face à face."""
    got = P.assign(S, {0: ((45.0, 5.0), 5, True), 1: ((45.0, 75.0), 3, True)})
    assert got == {0: 3, 1: 5}


def test_a_pushed_parked_drone_keeps_its_place():
    pushed = {o: (S[o] + (0.0, 21.0), o, True) for o in range(5)}
    assert P.assign(S, pushed) == {o: o for o in range(5)}


def test_same_answer_whatever_the_order_and_no_double_booking():
    rng = np.random.default_rng(0)
    for _ in range(300):
        d = {o: (rng.uniform(-60, 140, 2), int(rng.integers(6)) if rng.random() < 0.6 else None, bool(rng.random() < 0.7))
             for o in range(5)}
        a = P.assign(S, d)
        assert a == P.assign(S, dict(reversed(list(d.items())))) and len(set(a.values())) == 5
        again = P.assign(S, {o: (v[0], a[o], v[2]) for o, v in d.items()})
        assert again == a                                          # places adoptées : le calcul redonne les mêmes


def test_a_newcomer_stopped_at_the_entrance_has_arrived():
    """F01 graine 5 : arrêté à l'entrée, sa place à 180 px au fond, il doit compter comme arrivé (sinon rien ne se décale)."""
    line = np.array([(0.0, 40.0 * k) for k in range(5)])
    straight = [(0.0, y) for y in range(200, -1, -5)]
    assert P.route_to_zone((0.0, 200.0), straight, line) == 0.0
    assert P.route_to_zone((0.0, 200.0), None, line) == 0.0
    # derrière un mur, à 50 px à vol d'oiseau : la route fait le tour
    around = [(50.0, y) for y in range(0, 401, 10)] + [(x, 400.0) for x in range(40, -1, -10)] + [(0.0, y) for y in range(390, -1, -10)]
    assert P.route_to_zone((50.0, 0.0), around, line) > P.NEAR_R


def test_more_drones_than_places():
    got = P.assign(S, {o: ((100.0, 10.0 * o), None, True) for o in range(8)})
    assert len(got) == len(S) == len(set(got.values()))


def test_magnet_pulls_to_the_place_and_pushes_close_drones():
    v = P.magnet((0.0, 0.0), (30.0, 0.0), [])
    assert v[0] > 0 and abs(v[1]) < 1e-9
    v2 = P.magnet((0.0, 0.0), (30.0, 0.0), [(5.0, 20.0)])
    assert v2[1] < 0                                               # repoussé loin du voisin
    assert np.linalg.norm(P.magnet((0.0, 0.0), (300.0, 0.0), [(1.0, 0.0)])) <= P.V_MAX + 1e-9


def test_a_parked_drone_is_not_a_queue_head():
    """Un drone arrivé à sa place n'ira pas plus loin : qui rentre ne fait pas la file derrière lui (F01 graine 2 du
    20/12 : cinq drones arrêtés à l'entrée jusqu'à la fin). Un drone encore en route, lui, est suivi."""
    from types import SimpleNamespace

    from swarm_rescue.solutions.agent_slam.base import Navigator
    from swarm_rescue.solutions.agent_slam.body import Body

    spot = np.array((100.0, 0.0))
    heard = {1: (50, spot, np.array((104.0, 3.0)), True),          # à sa place
             2: (50, spot, np.array((10.0, 0.0)), True),           # encore en route
             3: (0, spot, np.array((100.0, 0.0)), True)}           # annonce périmée
    parked = Body._parked_others(SimpleNamespace(me=0, _spot_heard=heard), 55)
    assert len(parked) == 1 and np.allclose(parked[0], (104.0, 3.0))
    nav = SimpleNamespace(parked=parked)
    assert Navigator._is_parked(nav, (110.0, 0.0)) and not Navigator._is_parked(nav, (10.0, 0.0))


def test_in_the_zone_at_the_very_end_i_stay():
    """Dans la zone, à 30 pas de la fin : je reste (rentré du bord), sans chercher une autre place ni ressortir."""
    from types import SimpleNamespace

    from swarm_rescue.solutions.agent_slam.body import Body

    cleared = []
    b = SimpleNamespace(home=np.zeros(2), t=970, _in_return=True, _yield=None, _last_spot=None, events=[],
                        budget=SimpleNamespace(remaining_steps=lambda t: 1000 - t),
                        nav=SimpleNamespace(pos=np.array((52.0, 40.0)), clear_goal=lambda: cleared.append(1)),
                        _return_box=lambda: (np.zeros(2), np.array((40.0, 80.0))))
    assert Body.go_home(b) and cleared and b.parked
    assert np.allclose(b._park_spot, (40.0, 40.0))
    b.nav.pos = np.array((60.0, 42.0))                               # poussé : la même place, pas une nouvelle
    b._in_return = False
    assert Body.go_home(b) and np.allclose(b._park_spot, (40.0, 40.0)) and not b.parked
