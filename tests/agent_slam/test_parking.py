"""Parking « aimants » (agent_slam/parking.py) : qui prend quelle place, répulsion."""
import numpy as np

from swarm_rescue.solutions.agent_slam import parking as P

# deux colonnes : x = 0 (fond) et x = 40 (côté entrée), trois rangées
S = np.array([(x, y) for x in (0.0, 40.0) for y in (0.0, 40.0, 80.0)])


def test_i_take_the_nearest_free_place():
    assert tuple(S[P.choose(0, (35.0, 75.0), S, {})]) == (40.0, 80.0)
    assert tuple(S[P.choose(0, (38.0, 70.0), S, {1: (5, 0, 3.0)})]) == (40.0, 40.0)   # prise : la suivante


def test_a_place_belongs_to_whoever_took_it_first():
    far = 1                                                        # (0, 40)
    j = P.choose(0, (20.0, 40.0), S, {1: (far, 100, 90.0)}, None)
    assert j != far                                                # prise par un autre : j'en prends une autre
    assert P.choose(0, (20.0, 40.0), S, {1: (far, 100, 90.0)}, (far, 60, 150.0)) == far    # prise avant : à moi
    assert P.choose(0, (20.0, 40.0), S, {1: (far, 100, 90.0)}, (far, 105, 150.0)) != far   # même fenêtre : au plus proche
    assert P.choose(0, (20.0, 40.0), S, {1: (far, 100, 90.0)}, (far, 105, 50.0)) == far
    assert P.choose(0, (20.0, 40.0), S, {1: (far, 100, 90.0)}, (far, 100, 90.0)) == far    # égalité : plus petit numéro
    assert P.choose(2, (20.0, 40.0), S, {1: (far, 100, 90.0)}, (far, 100, 90.0)) != far


def test_i_keep_my_place_while_it_is_mine_unless_a_free_one_is_much_closer():
    assert P.choose(0, (500.0, 500.0), S, {}, (4, 10, 600.0)) == 4
    assert P.choose(0, (60.0, 40.0), S, {}, (5, 10, 60.0)) == 5     # (40, 40) plus proche de 20 px seulement : je garde
    assert P.choose(0, (-60.0, 0.0), S, {}, (5, 10, 60.0)) == 0     # poussé loin : la plus proche libre


def test_no_double_booking_after_a_few_rounds():
    pos = {0: np.array((70.0, 0.0)), 1: np.array((70.0, 80.0)), 2: np.array((90.0, 40.0)), 3: np.array((80.0, 50.0))}
    claims = {}
    for t in range(4):                                             # quelques tours d'annonces (même pas : conflit)
        new = {}
        for me, p in pos.items():
            others = {o: c for o, c in claims.items() if o != me}
            cur = claims.get(me)
            j = P.choose(me, p, S, others, cur)
            new[me] = cur if cur is not None and cur[0] == j else (j, t, float(np.linalg.norm(S[j] - p)))
        claims = new
    assert len({c[0] for c in claims.values()}) == len(pos)


def test_full_parking_gives_none():
    claims = {o: (o - 1, 0, 0.0) for o in range(1, len(S) + 1)}
    assert P.choose(0, (100.0, 0.0), S, claims, None) is None


def test_magnet_pulls_to_the_place_and_pushes_close_drones():
    v = P.magnet((0.0, 0.0), (30.0, 0.0), [])
    assert v[0] > 0 and abs(v[1]) < 1e-9
    v2 = P.magnet((0.0, 0.0), (30.0, 0.0), [(5.0, 20.0)])
    assert v2[1] < 0                                               # repoussé loin du voisin
    assert np.linalg.norm(P.magnet((0.0, 0.0), (300.0, 0.0), [(1.0, 0.0)])) <= P.V_MAX + 1e-9


def test_parked_drone_on_the_way_swaps_with_the_arriving_one():
    # je suis garé en (40, 80) (place 5) ; il arrive de (90, 80) et vise (0, 80) (place 2), derrière moi
    sw = P.swap((40.0, 80.0), 5, S, {1: (2, 300, 90.0)}, {1: (90.0, 80.0)})
    assert sw == (2, 300, 89.0)                                   # je prends sa place avec sa clé, un poil devant
    mine = (2, 300, 90.0)                                         # chez lui : sa place est prise, il prend la mienne
    assert P.choose(1, (90.0, 80.0), S, {0: sw}, mine) == 5


def test_no_swap_when_my_place_is_not_on_his_way_or_he_is_far_or_parked():
    assert P.swap((40.0, 80.0), 5, S, {1: (2, 300, 90.0)}, {1: (-60.0, 80.0)}) is None   # il arrive par le fond
    assert P.swap((40.0, 80.0), 5, S, {1: (2, 300, 90.0)}, {1: (300.0, 80.0)}) is None   # loin
    assert P.swap((40.0, 80.0), 5, S, {1: (2, 300, 90.0)}, {1: (5.0, 80.0)}) is None     # déjà garé
    assert P.swap((40.0, 0.0), 3, S, {1: (2, 300, 90.0)}, {1: (90.0, 80.0)}) is None     # pas une voisine


def test_a_parked_drone_is_not_a_queue_head():
    """Un drone arrivé à sa place n'ira pas plus loin : qui rentre ne fait pas la file derrière lui (F01 graine 2 du
    20/12 : cinq drones arrêtés à l'entrée jusqu'à la fin). Un drone encore en route, lui, est suivi."""
    from types import SimpleNamespace

    from swarm_rescue.solutions.agent_slam.base import Navigator
    from swarm_rescue.solutions.agent_slam.body import Body

    spot = np.array((100.0, 0.0))
    heard = {1: (50, spot, 0, 0.0, np.array((104.0, 3.0))),          # à sa place
             2: (50, spot, 0, 0.0, np.array((10.0, 0.0))),           # encore en route
             3: (0, spot, 0, 0.0, np.array((100.0, 0.0)))}           # annonce périmée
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
