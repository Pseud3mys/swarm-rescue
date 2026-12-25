"""Étape 3 du plan d'unification (docs/AUDIT_UNIFICATION_AGENT_SLAM.md § 10) : couverture native cov_cls / cov_t,
IsolatedFilter aligné sur la couverture, frontières en 4-connexité ; plus les points 3 et 4a de l'étape 1
(fast-path to_mine sans recalage croisé, carte globale sans compteur d'impacts).

Tests purement unitaires (aucun simulateur) : `pytest tests/agent_slam/test_coverage_frontiers.py`."""
from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest

from swarm_rescue.solutions.agent_slam import isolated as iso_mod
from swarm_rescue.solutions.agent_slam.config import Params
from swarm_rescue.solutions.agent_slam.frontiers import SHADOW_R, _axes, _in_box, _shadow_disc, pieces
from swarm_rescue.solutions.agent_slam.gridmap import (COV_BODY, COV_LIDAR, COV_SCALE, COV_SEM, COV_SEM_R, Grid)
from swarm_rescue.solutions.agent_slam.isolated import BORN_WALL, DOUBT, SEEN, WALL, IsolatedFilter
from swarm_rescue.solutions.agent_slam.route import CELL, RoutePlanner
from swarm_rescue.solutions.agent_slam.slam import Slam
from swarm_rescue.solutions.agent_slam.submap import Submap

ANGLES = np.linspace(-math.pi, math.pi, 181)


def _ray_to_segments(x, y, th, segs, rmax=300.0):
    """Lidar synthétique : distance de (x, y) à la première paroi (segments (x0, y0, x1, y1)), ou rmax."""
    out = np.full(len(ANGLES), rmax)
    for i, a in enumerate(ANGLES + th):
        dx, dy = math.cos(a), math.sin(a)
        for x0, y0, x1, y1 in segs:
            ex, ey = x1 - x0, y1 - y0
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((x0 - x) * ey - (y0 - y) * ex) / den
            u = ((x0 - x) * dy - (y0 - y) * dx) / den
            if 0.0 <= u <= 1.0 and 0.0 < t < out[i]:
                out[i] = t
    return out


def _cov_centers(g: Grid):
    cr = g.res * COV_SCALE
    cx = g.origin[0] + (np.arange(g.cov_cls.shape[0]) + 0.5) * cr
    cy = g.origin[1] + (np.arange(g.cov_cls.shape[1]) + 0.5) * cr
    return cx, cy


# ---------------------------------------------------------------------------------------------- couverture (gridmap)
@pytest.mark.parametrize("x_drone,d_wall", [(0.0, 60.0), (1.5, 60.0), (4.4, 60.0), (0.0, 17.0), (2.0, 19.0)])
def test_thin_wall_no_cov_behind(x_drone, d_wall):
    """Scan face à un mur fin (1 case 3 px) à 60 px, ou frôlé à 17-19 px (disque du corps 24 px) : aucune case
    COV_SEM / COV_BODY derrière le mur."""
    p = Params()
    g = Grid((-301.0, -301.0), (200, 200), p, alloc_cov=True)
    wall_x = x_drone + d_wall
    segs = [(wall_x, -150.0, wall_x, 150.0)]
    r = _ray_to_segments(x_drone, 0.0, 0.0, segs)
    g.insert(x_drone, 0.0, 0.0, r, ANGLES, t=5)
    cx, cy = _cov_centers(g)
    behind = (cx[:, None] > wall_x + 3.0 + 3.0) & (np.abs(cy[None, :]) < 120.0)
    assert behind.any()
    assert int(g.cov_cls[behind].max()) == 0, "couverture derrière le mur fin"
    assert int(g.cov_t[behind].max()) == 0
    # devant le mur : vu, et le drone lui-même est « traversé »
    front = (cx[:, None] > x_drone - 40.0) & (cx[:, None] < min(wall_x, x_drone + 60.0) - 12.0) \
        & (np.abs(cy[None, :]) < 40.0)
    assert (g.cov_cls[front] >= COV_SEM).all()
    ix = int((x_drone - g.origin[0]) // (g.res * COV_SCALE))
    iy = int((0.0 - g.origin[1]) // (g.res * COV_SCALE))
    assert g.cov_cls[ix, iy] == COV_BODY
    assert g.cov_t[ix, iy] == 6


def test_cov_classes_by_distance_and_exact_pooling():
    """Sans mur : COV_BODY <= 24 px, COV_SEM <= 185 px, COV_LIDAR au-delà ; la couverture d'une case 6 px est
    exactement le OU des 4 cases 3 px libres du scan (pas de décalage d'une case quand le patch est impair)."""
    p = Params()
    g = Grid((-450.0, -450.0), (300, 300), p, alloc_cov=True)
    L0 = g.L.copy()
    g.insert(1.7, -2.2, 0.3, np.full(181, 300.0), ANGLES, t=0)
    free = (g.L - L0) < 0
    pooled = free.reshape(150, 2, 150, 2).any(axis=(1, 3))
    assert np.array_equal(pooled, g.cov_cls > 0)
    cx, cy = _cov_centers(g)
    d = np.hypot(cx[:, None] - 1.7, cy[None, :] + 2.2)
    seen = g.cov_cls > 0
    assert (g.cov_cls[seen & (d <= 20.0)] == COV_BODY).all()
    assert (g.cov_cls[seen & (d > 26.0) & (d <= COV_SEM_R - 2)] == COV_SEM).all()
    assert (g.cov_cls[seen & (d > COV_SEM_R + 2)] == COV_LIDAR).all()


def test_grid_without_hits():
    """Étape 1, 4a : la carte globale n'a pas de compteur d'impacts ; l'insertion marche sans."""
    p = Params()
    g = Grid((-100.0, -100.0), (70, 70), p, alloc_hits=False)
    assert g.hits is None
    r = _ray_to_segments(0.0, 0.0, 0.0, [(40.0, -90.0, 40.0, 90.0)])
    g.insert(0.0, 0.0, 0.0, r, ANGLES)
    assert g.L.max() > 0 and g.L.min() < 0
    s = Slam((400, 400), Params())
    assert s.grid.hits is None


def test_submap_shape_multiple_of_cov_scale():
    p = Params()
    p.submap_half = 451.0                                   # 2 h / res impair
    s = Submap(0, (0.0, 0.0, 0.0), p, 0)
    assert s.grid.L.shape[0] % COV_SCALE == 0
    assert s.grid.cov_cls.shape[0] * COV_SCALE == s.grid.L.shape[0]


# ---------------------------------------------------------------------------------------------- slam : boucle (ROI)
def _slam_with_one_submap():
    p = Params()
    p.use_graph = True
    s = Slam((800, 600), p)
    segs = [(-150.0, -150.0, 150.0, -150.0), (150.0, -150.0, 150.0, 150.0), (150.0, 150.0, -150.0, 150.0),
            (-150.0, 150.0, -150.0, -150.0)]
    s.submaps.insert(0, 0.0, 0.0, 0.0, _ray_to_segments(0.0, 0.0, 0.0, segs), ANGLES, None)
    k = s.graph.add_node(0, np.zeros(3), np.zeros(3))
    s.submaps.all[0].node = k
    s.traj.append((0, 0.0, 0.0, 0.0))
    return s


def test_loop_closure_moves_cov_footprint():
    """Déplacement d'une sous-carte de 60 px (fermeture de boucle simulée) : l'ancienne empreinte cov_cls est
    entièrement effacée, la nouvelle est exactement l'ancienne décalée de 10 cases 6 px."""
    s = _slam_with_one_submap()
    s.render_map()
    before = s.cov_cls.copy()
    t_before = s.cov_t.copy()
    assert before.max() == COV_BODY
    s.graph.nodes[0].x = np.array((60.0, 0.0, 0.0))
    s.traj.append((1, 60.0, 0.0, 0.0))
    s.render_map()
    shift = int(round(60.0 / (s.p.res * COV_SCALE)))
    expect = np.zeros_like(before)
    expect[shift:] = before[:-shift]
    diff = s.cov_cls.astype(int) - expect.astype(int)
    # rééchantillonnage au plus proche : tolérance d'une case sur les bords de l'empreinte
    assert np.count_nonzero(diff) <= 0.02 * np.count_nonzero(expect)
    ghost = (before > 0) & (expect == 0)                    # ancienne empreinte hors de la nouvelle
    assert ghost.any()
    from scipy.ndimage import binary_dilation
    far_ghost = ghost & ~binary_dilation(expect > 0, iterations=1)
    assert int(s.cov_cls[far_ghost].max(initial=0)) == 0, "fantôme de couverture après la boucle"
    assert int(s.cov_t[far_ghost].max(initial=0)) == 0
    assert s.cov_t.max() == t_before.max()


def test_unmoved_source_survives_roi_rebuild():
    """Une sous-carte reçue qui recoupe la ROI d'une sous-carte déplacée est replaquée : sa couverture reste."""
    s = _slam_with_one_submap()
    other = _slam_with_one_submap()
    for it in other.comm_out(10, neighbors=True):
        if it[1][0] == "sub":
            s.comm_in(_item(7, it[0], it[1], it[2]))
    s.render_map()
    base = s.cov_cls.copy()
    s.graph.nodes[0].x = np.array((60.0, 0.0, 0.0))
    s.traj.append((1, 60.0, 0.0, 0.0))
    s.render_map()
    assert (s.cov_cls[base > 0] > 0).all()                  # couvert par la sous-carte reçue, immobile


# ---------------------------------------------------------------------------------------------- slam_comm
def _item(origin, stream, key, data, rev=1):
    """Item reçu (net.Item) : comm_in ne lit que origin, key et data (le format d'Item évolue à l'étape 4)."""
    return SimpleNamespace(origin=origin, stream=stream, key=key, rev=rev, data=data)


def test_sub_payload_cbox_roundtrip_and_scan_t():
    """La sous-carte publiée porte sa boîte de couverture ; reçue, sa couverture est plaquée datée de son scan
    (scan_t), et une correction « pose » plus récente ne rajeunit pas cov_t."""
    a = _slam_with_one_submap()
    b = Slam((800, 600), a.p)
    b.traj.append((0, 0.0, 0.0, 0.0))
    out = a.comm_out(10, neighbors=True)
    subs = [o for o in out if o[1][0] == "sub"]
    assert subs
    data = subs[0][2]
    cbox, cz = data[5]
    assert len(cbox) == 4
    b.comm_in(_item(3, "carte", subs[0][1], data))
    cls, box = b._remote_cov(b.remote[(3, 0)])
    assert box == tuple(cbox)
    sm = a.submaps.all[0].grid
    assert np.array_equal(cls, sm.cov_cls[cbox[0]:cbox[1], cbox[2]:cbox[3]])
    b.render_map()
    assert b.cov_cls.max() == COV_BODY
    assert b.cov_t.max() == 11                              # scan_t = 10 (+1)
    b.comm_in(_item(3, "petit", ("pose", 0), (0.0, 0.0, 0.0, 500)))
    assert b.remote[(3, 0)]["scan_t"] == 10 and b.remote[(3, 0)]["C_t"] == 500
    b.traj.append((1, 0.0, 0.0, 0.0))
    b.render_map()
    assert b.cov_t.max() == 11


def test_sub_payload_legacy_bytes_still_read():
    a = _slam_with_one_submap()
    b = Slam((800, 600), a.p)
    data = list(next(o for o in a.comm_out(10, neighbors=True) if o[1][0] == "sub")[2])
    box = data[1]
    cb = (box[0] // 2, (box[1] + 1) // 2, box[2] // 2, (box[3] + 1) // 2)
    data[5] = np.ascontiguousarray(a.submaps.all[0].grid.cov_cls[cb[0]:cb[1], cb[2]:cb[3]]).tobytes()
    b.comm_in(_item(3, "carte", ("sub", 0), tuple(data)))
    cls, _ = b._remote_cov(b.remote[(3, 0)])
    assert cls is not None


def test_to_mine_identity_without_xreg():
    """Étape 1, 3 : sans recalage croisé, toute position reçue est déjà dans mon repère (chemin rapide)."""
    a = _slam_with_one_submap()
    b = Slam((800, 600), a.p)
    for o in a.comm_out(10, neighbors=True):
        b.comm_in(_item(3, o[0], o[1], o[2]))
    b.comm_in(_item(3, "petit", ("pose", 0), (25.0, -10.0, 0.2, 20)))
    assert not b.xreg
    assert np.allclose(b.to_mine(3, (12.5, -7.0)), (12.5, -7.0))
    assert np.allclose(b.dir_to_mine(3, (1.0, 0.5), (0.0, 0.0)), (1.0, 0.5))
    assert np.allclose(b.offset_at(3, (0.0, 0.0)), 0.0)
    # identique au calcul complet (sans le chemin rapide)
    b.xreg = {("x",): dict(ok=False)}
    assert np.allclose(b.offset_at(3, (0.0, 0.0)), 0.0, atol=1e-9)


# ---------------------------------------------------------------------------------------------- isolated
def _iso_scan(d, n_rays=3, r_far=295.0):
    """Lidar : rien (au-delà de la portée) sauf n_rays rayons autour de l'angle 0 qui touchent un petit objet à d."""
    r = np.full(181, r_far)
    mid = 90
    r[mid - n_rays // 2: mid + n_rays // 2 + 1] = d
    return r


def test_isolated_born_wall_close_doubt_far():
    f = IsolatedFilter()
    f((0.0, 0.0, 0.0), _iso_scan(100.0), ANGLES, np.zeros(181, bool))
    assert f.state[-1] == WALL
    g = IsolatedFilter()
    g((0.0, 0.0, 0.0), _iso_scan(160.0), ANGLES, np.zeros(181, bool))
    assert g.state[-1] == DOUBT
    assert BORN_WALL < 160.0 < COV_SEM_R
    assert iso_mod.CHECK == COV_SEM_R


def test_isolated_doubt_promoted_by_sem_coverage():
    """Obstacle isolé à 160 px (entre l'ancien CHECK 140 et COV_SEM_R 185) : la couverture le dit vu à portée
    sémantique, aucun corps reconnu -> promu WALL en au plus SEEN vues."""
    origin = np.array((-300.0, -300.0))
    shape = (100, 100)
    f = IsolatedFilter()
    L = np.zeros((200, 200), np.float32)
    cov_cls = np.zeros(shape, np.uint8)
    cov_t = np.zeros(shape, np.int32)
    f.apply(L, origin, 3.0, 1.0, cov_cls=cov_cls, cov_t=cov_t, t=0)
    f((0.0, 0.0, 0.0), _iso_scan(160.0), ANGLES, np.zeros(181, bool))
    i = len(f.c) - 1
    assert f.state[i] == DOUBT
    c = f.c[i]
    ix, iy = int((c[0] - origin[0]) // 6.0), int((c[1] - origin[1]) // 6.0)
    for t in range(1, SEEN + 1):
        cov_cls[ix - 4:ix - 1, iy - 2:iy + 3] = COV_SEM      # le sol devant lui vu au sémantique à ce pas
        cov_t[ix - 4:ix - 1, iy - 2:iy + 3] = t + 1
        f.apply(L, origin, 3.0, 1.0, cov_cls=cov_cls, cov_t=cov_t, t=t)
        if t < SEEN:
            assert f.state[i] == DOUBT
    assert f.state[i] == WALL


def test_isolated_doubt_not_promoted_without_fresh_coverage():
    """Couverture ancienne (avant sa naissance) : ne compte pas ; un corps reconnu n'est jamais promu."""
    origin = np.array((-300.0, -300.0))
    f = IsolatedFilter()
    L = np.zeros((200, 200), np.float32)
    cov_cls = np.full((100, 100), COV_SEM, np.uint8)
    cov_t = np.full((100, 100), 3, np.int32)
    f.apply(L, origin, 3.0, 1.0, cov_cls=cov_cls, cov_t=cov_t, t=40)
    f((0.0, 0.0, 0.0), _iso_scan(160.0), ANGLES, np.zeros(181, bool))
    for t in range(41, 41 + 3 * SEEN):
        f.apply(L, origin, 3.0, 1.0, cov_cls=cov_cls, cov_t=cov_t, t=t)
    assert f.state[-1] == DOUBT


def test_isolated_doubt_promoted_when_drone_passes_by():
    origin = np.array((-300.0, -300.0))
    f = IsolatedFilter()
    L = np.zeros((200, 200), np.float32)
    cov_cls = np.zeros((100, 100), np.uint8)
    cov_t = np.zeros((100, 100), np.int32)
    f.apply(L, origin, 3.0, 1.0, cov_cls=cov_cls, cov_t=cov_t, t=0)
    f((0.0, 0.0, 0.0), _iso_scan(160.0), ANGLES, np.zeros(181, bool))
    c = f.c[-1]
    ix, iy = int((c[0] - origin[0]) // 6.0), int((c[1] - origin[1]) // 6.0)
    cov_cls[ix - 1, iy] = COV_BODY
    cov_t[ix - 1, iy] = 2
    f.apply(L, origin, 3.0, 1.0, cov_cls=cov_cls, cov_t=cov_t, t=1)
    assert f.state[-1] == WALL


# ---------------------------------------------------------------------------------------------- frontières
def _planner(L, origin, start=(-100.0, 0.0)):
    rp = RoutePlanner(origin, L.shape, 1.0)
    rp.update(L)
    rp.plan(np.array(start), False)
    return rp


def _room_map(wall_cells=1, gap=False):
    """Carte 3 px : salle connue libre x < 0, mur vertical de `wall_cells` cases 3 px à x = 0, inconnu au-delà."""
    origin = np.array((-300.0, -300.0))
    L = np.zeros((200, 200), np.float32)
    ix0 = int((0.0 - origin[0]) / 3.0)
    L[20:ix0, 20:180] = -2.0                                  # salle libre connue
    L[ix0:ix0 + wall_cells, 10:190] = 3.0                     # mur fin
    L[10:20, 10:190] = 3.0
    L[10:ix0, 10:20] = 3.0
    L[10:ix0, 180:190] = 3.0
    return L, origin


def test_frontier_thin_wall_no_pocket_leak():
    """Frontière séparée d'une grande poche d'inconnu par un mur d'une case 6 px : aucun morceau ne compte cette
    poche (zéro fuite topologique à travers le mur)."""
    L, origin = _room_map(wall_cells=2)
    rp = _planner(L, origin)
    out = pieces(rp, near=None)
    assert all(f.pocket == 0 for f in out)
    assert out == []


def test_frontier_edge_is_4_connected():
    """Une case libre qui ne touche l'inconnu qu'en diagonale n'est pas une case frontière."""
    origin = np.array((-150.0, -150.0))
    L = np.full((100, 100), -2.0, np.float32)
    L[60:, 60:] = 0.0                                          # quart inconnu
    L[:60, 60:] = 3.0                                          # murs qui le bordent, sauf le coin diagonal
    L[60:, :60] = 3.0
    rp = _planner(L, origin, start=(-100.0, -100.0))
    out = pieces(rp, near=None)
    assert out == []


def test_shadow_disc_stops_at_wall():
    """Ombre d'un blessé à 20 px d'un mur : disque de SHADOW_R, mais rien derrière le mur."""
    L, origin = _room_map(wall_cells=2)
    rp = _planner(L, origin)
    wx = -20.0
    sl, m = _shadow_disc(rp, (wx, 0.0), 0, 0, rp.known.shape)
    gx = rp._ox + (np.arange(sl[0].start, sl[0].stop) + 0.5) * CELL
    gy = rp._oy + (np.arange(sl[1].start, sl[1].stop) + 0.5) * CELL
    d = np.hypot(gx[:, None] - wx, gy[None, :])
    assert not m[gx >= 6.0].any(), "ombre derrière le mur"
    assert not m[d > SHADOW_R + 0.01].any(), "ombre hors du disque"
    assert m[(d < 15.0) & (gx[:, None] < -6.0)].all()
    # corps sur un mur : disque entier
    sl2, m2 = _shadow_disc(rp, (1.5, 0.0), 0, 0, rp.known.shape)
    assert m2.sum() > m.sum()


def test_frontier_found_in_open_unknown():
    """Contrôle : une salle ouverte sur un grand inconnu donne bien un morceau de frontière avec une poche."""
    L, origin = _room_map(wall_cells=2)
    ix0 = int((0.0 - origin[0]) / 3.0)
    L[ix0:ix0 + 2, 80:120] = 0.0                               # porte de 120 px dans le mur
    L[ix0:ix0 + 2, 80:120] = -2.0
    rp = _planner(L, origin)
    out = pieces(rp, near=None)
    assert out and max(f.pocket for f in out) > 0


def _holed_room(hole=16):
    """La salle de _room_map (libre x < 0, inconnu au-delà), avec un trou de `hole` cases 3 px dans son mur de droite."""
    L, origin = _room_map(wall_cells=2)
    ix0 = int((0.0 - origin[0]) / 3.0)
    L[ix0:ix0 + 2, 100 - hole // 2:100 + hole // 2] = -2.0
    return _planner(L, origin)


@pytest.mark.parametrize("hole,margin", [(16, 0.0), (120, 0.0), (120, 10.0)])
def test_no_frontier_at_the_field_edge(hole, margin):
    """Mur extérieur percé, même sur 360 px : ni dehors, ni dans les derniers px avant le bord (l'épaisseur du mur), rien
    n'est à explorer. Le même trou dans un mur intérieur (terrain plus grand) reste une frontière."""
    rp = _holed_room(hole)
    rp._ox += 300.0 - margin                                   # le mur percé tombe à `margin` px du bord x = 300
    assert pieces(rp, near=None, size=(600.0, 600.0)) == []
    assert pieces(rp, near=None, size=(900.0, 600.0))


def test_no_frontier_inside_the_rescue_centre():
    """Trou dans le bord du centre de secours : l'intérieur n'est pas à explorer dès que deux faces voisines sont vues,
    même par des drones différents ; l'inconnu à côté du centre le reste."""
    from swarm_rescue.solutions.agent_slam.world import World
    rp = _holed_room()
    left = (3.0, -60.0, 3.0, 60.0)
    w = World(0)
    assert w.centre(None) is None
    assert pieces(rp, near=None, centre=w.centre(left))        # une seule face : on ne sait pas encore ce qu'il y a derrière
    w.centre_rx[1] = (3.0, -60.0, 120.0, -60.0)                # la face du bas, vue par un autre
    assert w.centre(left) == (3.0, -60.0, 120.0, 60.0)
    assert pieces(rp, near=None, centre=w.centre(left)) == []
    m = _in_box(_axes(rp, 0, 0, rp.known.shape), w.centre(left))
    assert m[rp.cell((60.0, 0.0))]
    assert not m[rp.cell((60.0, 75.0))] and not m[rp.cell((135.0, 0.0))]


def test_centre_box_is_shared():
    """Chaque drone publie la boîte du centre qu'il a vue, seulement quand elle change ; les autres la joignent à la leur."""
    from swarm_rescue.solutions.agent_slam.net import Item
    from swarm_rescue.solutions.agent_slam.world import World, box_of
    a, b = World(0), World(1)

    def sent(box):
        return [d for _, k, d in a.comm_out(0, None, "idle", False, [], None, [], centre=box) if k == ("centre",)]
    assert sent(None) == []
    box = box_of([(0.0, 0.2), (0.0, 60.0), (40.0, 0.0)])
    assert sent(box) == [(0.0, 0.0, 40.0, 60.0)]
    assert sent(box_of([(6.0, 6.0)], box)) == []
    b.comm_in(Item(0, "etat", ("centre",), 1, box, 0, None))
    assert b.centre((50.0, 10.0, 50.0, 20.0)) == (0.0, 0.0, 50.0, 60.0)
