"""Départ de la dépose (handling.Hand) : seulement si le blessé a un passage libre jusqu'à la face du centre."""
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam.drop_zone import DropZone
from swarm_rescue.solutions.agent_slam.handling import DROP_AT, Hand
from swarm_rescue.solutions.agent_slam.route import CELL


def _look(zone, eyes, hits):
    """Chaque œil touche au sémantique tous les points `hits` de la surface du centre."""
    for e in eyes:
        zone.see(e, 0.0, [(2.0, np.hypot(x - e[0], y - e[1]), np.arctan2(y - e[1], x - e[0]), 0.0) for x, y in hits])


def _hand(walls, pos=(0.0, 0.0), stand=(60.0, 0.0)):
    """Carte de 300 x 300 px centrée en 0 ; walls : [(x0, y0, x1, y1)] ; face du centre en x = 80, y de -30 à 30."""
    h = Hand.__new__(Hand)
    origin = np.array((-150.0, -150.0))
    n = int(300 / CELL)
    c = origin[0] + (np.arange(n) + 0.5) * CELL
    X, Y = np.meshgrid(c, c, indexing="ij")
    mocc = np.zeros((n, n), bool)
    for x0, y0, x1, y1 in list(walls) + [(80.0, -30.0, 110.0, 30.0)]:
        mocc |= (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)
    pts = {(80.0, float(y)) for y in range(-30, 31, 6)}
    h.nav = SimpleNamespace(pos=np.array(pos), planner=SimpleNamespace(_mocc=mocc, origin=origin),
                            slam=SimpleNamespace(rescue_pts=pts))
    h.zone = DropZone()
    _look(h.zone, [(x, y) for x in (-40.0, 20.0) for y in range(-60, 61, 5)], pts)   # le centre vu d'en face
    h.stand = None if stand is None else np.array(stand)
    return h


FACE = (80.0, 0.0)


def test_drop_starts_in_the_open():
    assert _hand([])._drop_open(FACE)


def test_drop_waits_while_a_wall_end_is_in_the_way_of_the_wounded():
    """Le bout de mur est à côté du rayon vers la face (rien ne le cache à la vue), mais le blessé le toucherait."""
    h = _hand([(35.0, 8.0, 45.0, 60.0)], stand=(75.0, 0.0))
    assert not h._drop_open(FACE)
    h.nav.pos = np.array((55.0, 0.0))                       # le mur est passé
    assert h._drop_open(FACE)


def test_drop_starts_at_the_chosen_place_even_if_narrow():
    walls = [(35.0, 8.0, 45.0, 60.0)]
    assert _hand(walls, stand=(DROP_AT - 5.0, 0.0))._drop_open(FACE)
    assert not _hand(walls, stand=(DROP_AT + 20.0, 0.0))._drop_open(FACE)


def test_drop_starts_without_a_known_place():
    """Aucune place de dépose connue : rien à atteindre, la dépose ne doit pas attendre un passage pour toujours."""
    assert _hand([(35.0, 8.0, 45.0, 60.0)], stand=None)._drop_open(FACE)


def _choose(h, cost):
    """_drop_point sur la carte de `h` ; cost(places) : coût de route d'un tableau de places."""
    pl = h.nav.planner
    pl.occ, pl.clear = pl._mocc, np.where(pl._mocc, 0.0, 100.0)
    pl.cell = lambda p: tuple(np.floor((np.asarray(p, float) - pl.origin) / CELL).astype(int))
    pl.center = lambda X, Y: pl.origin + (np.stack((X, Y), axis=-1) + 0.5) * CELL
    pl._costs = lambda X, Y: cost(pl.center(X, Y))
    h.nav.slam.tracker = SimpleNamespace(tracks=[])
    h.rescue, h._t, h._bad_drops, h._neigh = np.array((95.0, 0.0)), 0, [], {}
    return h._drop_point()


def test_a_thick_centre_surface_does_not_hide_the_places_in_front_of_it():
    """Face du centre gravée sur trois cases, ses points au fond (F02 graine 1) : la place reste devant, pas derrière."""
    h = _hand([(72.0, -150.0, 90.0, 150.0)])                # la face et les murs qui la prolongent, sur trois cases
    x = h.nav.planner.origin[0] + (np.arange(h.nav.planner._mocc.shape[0]) + 0.5) * CELL
    h.nav.planner._mocc[x > 90.0] = False                   # l'intérieur du centre : libre sur la carte
    h.nav.slam.rescue_pts = {(x_, float(y)) for x_ in (81.0, 87.0) for y in range(-30, 31, 6)}
    cost = lambda C: np.where(C[..., 0] < 84.0, 80.0, 1600.0) + np.linalg.norm(C, axis=-1) / 10.0
    q, c = _choose(h, cost)
    assert c is not None and c[0] < 72.0


def test_a_wall_against_the_centre_needs_no_place_behind_it():
    """Mur à une case du centre (F01) : le centre n'a été touché que par en haut, à droite du mur. Ni place ni départ de l'autre
    côté, même si la place y est bien moins chère."""
    h = _hand([(74.0, -60.0, 79.0, 24.0)], pos=(45.0, 0.0), stand=(90.0, 75.0))
    h.zone = DropZone()
    top = [(float(x), 30.0) for x in range(80, 111, 3)]
    h.nav.slam.rescue_pts = set(top)
    _look(h.zone, [(float(x), 120.0) for x in range(60, 131, 5)], top)
    assert not h._drop_open(np.array(top[0]))
    q, place = _choose(h, lambda C: np.linalg.norm(C - h.nav.pos, axis=-1))
    assert place is not None and place[1] > 30.0 and abs(q[1] - 30.0) < 1.0


def test_a_wall_end_the_lidar_took_for_the_centre_still_blocks_the_drop():
    """Coin de mur près du centre, étiqueté centre au lidar mais jamais touché au sémantique (MapDepose01 graine 1) : il compte."""
    h = _hand([(35.0, 8.0, 45.0, 60.0)], stand=(75.0, 0.0))
    h.nav.slam.rescue_pts |= {(float(x), float(y)) for x in range(35, 46, 5) for y in range(8, 61, 6)}
    assert not h._drop_open(FACE)


def test_no_place_without_a_ray_on_the_centre():
    h = _hand([])
    h.zone = DropZone()
    assert _choose(h, lambda C: np.linalg.norm(C, axis=-1))[1] is None


def test_the_open_zone_is_shared():
    """Un drone qui n'a jamais vu le centre pose là où un autre l'a touché, dans son propre repère."""
    a, b = DropZone(), DropZone()
    _look(a, [(0.0, 0.0)], [(80.0, 0.0)])
    data = a.pack(100)
    assert isinstance(data, bytes) and a.pack(200) is None          # rien de neuf : rien à publier
    b.receive(1, data, lambda x, y: (x + 12.0, y))
    assert not a.open_at((52.0, 60.0)) and a.open_at((52.0, 0.0)) and b.open_at((64.0, 0.0))
    _, hits, _ = b.places()
    assert np.allclose(hits, (92.0, 0.0))
