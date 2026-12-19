"""Parking « aimants » (agent_slam/parking.py) : qui prend quelle place, glissement, répulsion."""
import numpy as np

from swarm_rescue.solutions.agent_slam import parking as P


def _cols():
    # deux colonnes : x = 0 (fond, loin du centre de secours) et x = 40 (entrée) ; secours à l'est
    S = np.array([(x, y) for x in (0.0, 40.0) for y in (0.0, 40.0, 80.0)])
    return S, P.depths(S, (200.0, 40.0))


def test_arriving_drone_fills_the_back_first():
    S, D = _cols()
    j = P.choose(0, (120.0, 40.0), S, D, {}, None, parked=False)
    assert S[j][0] == 0.0                                          # le fond, pas l'entrée


def test_a_place_belongs_to_the_closest_claimant():
    S, D = _cols()
    me_far = P.choose(0, (150.0, 40.0), S, D, {1: (1, 5.0)}, None, parked=False)
    assert me_far != 1                                             # l'autre est plus près de la place 1
    me_near = P.choose(0, (1.0, 40.0), S, D, {1: (1, 60.0)}, None, parked=False)
    assert me_near == 1                                            # j'en suis plus près : elle est à moi


def test_same_view_gives_no_double_booking():
    S, D = _cols()
    pos = {0: np.array((70.0, 0.0)), 1: np.array((70.0, 80.0)), 2: np.array((90.0, 40.0))}
    claims = {}
    for _ in range(4):                                             # quelques tours d'annonces
        new = {}
        for me, p in pos.items():
            others = {o: c for o, c in claims.items() if o != me}
            j = P.choose(me, p, S, D, others, claims.get(me, (None,))[0], parked=False)
            new[me] = (j, float(np.linalg.norm(S[j] - p)))
        claims = new
    assert len({c[0] for c in claims.values()}) == len(pos)


def test_parked_drone_slides_to_a_free_deeper_neighbour_only():
    S, D = _cols()
    entry = 4                                                      # (40, 40)
    assert P.choose(0, S[entry], S, D, {}, entry, parked=True) in (0, 1, 2)         # le fond est libre : il glisse
    full = {o: (j, 0.0) for o, j in zip((1, 2, 3), (0, 1, 2))}
    assert P.choose(0, S[entry], S, D, full, entry, parked=True) == entry           # fond plein : il reste
    far = {o: (j, 0.0) for o, j in zip((1, 2), (0, 1))}            # seule la place (0, 80) est libre : voisine en diagonale
    assert P.choose(0, S[entry], S, D, far, entry, parked=True) == 2


def test_magnet_pulls_to_the_place_and_pushes_close_drones():
    v = P.magnet((0.0, 0.0), (30.0, 0.0), [])
    assert v[0] > 0 and abs(v[1]) < 1e-9
    v2 = P.magnet((0.0, 0.0), (30.0, 0.0), [(5.0, 20.0)])
    assert v2[1] < 0                                               # repoussé loin du voisin
    assert np.linalg.norm(P.magnet((0.0, 0.0), (300.0, 0.0), [(1.0, 0.0)])) <= P.V_MAX + 1e-9
