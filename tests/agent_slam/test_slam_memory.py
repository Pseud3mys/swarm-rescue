"""Tests unitaires mémoire sous-cartes sans zlib, LRU Field, _rend/_cov_src sans copies et RoutePlanner allégé (Étape A)."""
from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest

from swarm_rescue.solutions.agent_slam.config import Params
from swarm_rescue.solutions.agent_slam.gridmap import COV_BODY, COV_LIDAR, COV_SEM, Grid
from swarm_rescue.solutions.agent_slam.route import B, RoutePlanner, TIGHT
from swarm_rescue.solutions.agent_slam.slam import Slam
from swarm_rescue.solutions.agent_slam.submap import SubmapSet

ANGLES = np.linspace(-math.pi, math.pi, 181)


def _ray_to_box(x, y, half=150.0, rmax=300.0):
    segs = [(-half, -half, half, -half), (half, -half, half, half),
            (half, half, -half, half), (-half, half, -half, -half)]
    out = np.full(len(ANGLES), rmax)
    for i, a in enumerate(ANGLES):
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


def _item(origin, stream, key, data, rev=1):
    return SimpleNamespace(origin=origin, stream=stream, key=key, rev=rev, data=data)


def test_grid_compact_lossless_and_readonly():
    p = Params()
    g = Grid((-450.0, -450.0), (300, 300), p, alloc_cov=True)
    r = _ray_to_box(0.0, 0.0, half=120.0)
    for k in range(5):
        g.insert(2.0 * k, -1.0 * k, 0.0, r, ANGLES, t=10 + k)
    L0 = g.L.copy()
    H0 = g.hits.copy()
    C0 = g.cov_cls.copy()
    T0 = g.cov_t.copy()
    assert not g.is_compacted
    g.compact()
    assert g.is_compacted
    assert g._L is None and g._hits is None and g._cov_cls is None and g._cov_t is None
    assert g.shape == (300, 300) and g.has_cov and g.has_hits

    _, qL, scale = g.L_crop()
    assert qL.dtype == np.int8 and scale == 0.1 and not qL.flags.writeable
    assert g._hits_pack[0] == "coo_u16"
    assert g._hits_pack[1].dtype == np.int32 and not g._hits_pack[1].flags.writeable
    assert g._hits_pack[2].dtype == np.uint16 and not g._hits_pack[2].flags.writeable
    _, qC = g.cov_crop()
    assert qC.dtype == np.uint8 and not qC.flags.writeable
    _, qT = g.cov_t_crop()
    assert qT.dtype == np.uint16 and not qT.flags.writeable

    assert np.allclose(g.L, L0, atol=1e-4)
    assert np.array_equal(g.hits, H0)
    assert np.array_equal(g.cov_cls, C0)
    assert np.array_equal(g.cov_t, T0)
    # idempotent
    g.compact()
    assert np.allclose(g.L, L0, atol=1e-4)
    with pytest.raises(RuntimeError):
        g.insert(0.0, 0.0, 0.0, r, ANGLES)


def test_grid_compact_fallbacks_and_empty():
    p = Params()
    g_empty = Grid((0.0, 0.0), (40, 40), p, alloc_cov=True)
    g_empty.compact()
    assert g_empty.L_crop() is None and g_empty.cov_crop() is None and g_empty.cov_t_crop() is None
    assert g_empty._hits_pack == ("empty",)
    assert (g_empty.L == 0).all() and (g_empty.hits == 0).all()

    g_weird = Grid((0.0, 0.0), (40, 40), p, alloc_cov=True)
    g_weird.L[5, 6] = 0.12345  # non multiple de 0,1
    g_weird.L[7, 8] = 20.0     # hors [-12,7, 12,7]
    g_weird.hits[5, 6] = 1.5   # non entier
    g_weird.hits[7, 8] = 70000.0
    g_weird.cov_cls[2, 3] = COV_SEM
    g_weird.cov_t[2, 3] = 70000
    L0, H0, C0, T0 = g_weird.L.copy(), g_weird.hits.copy(), g_weird.cov_cls.copy(), g_weird.cov_t.copy()
    g_weird.compact()
    _, qL, scale = g_weird.L_crop()
    assert qL.dtype == np.float32 and scale == 1.0 and not qL.flags.writeable
    assert g_weird._hits_pack[0] == "coo_f32" and not g_weird._hits_pack[2].flags.writeable
    _, qT = g_weird.cov_t_crop()
    assert qT.dtype == np.int32 and not qT.flags.writeable
    assert np.allclose(g_weird.L, L0)
    assert np.allclose(g_weird.hits, H0)
    assert np.array_equal(g_weird.cov_cls, C0)
    assert np.array_equal(g_weird.cov_t, T0)


def test_submap_finish_compacts_and_clears_field():
    p = Params()
    ss = SubmapSet(p)
    r = _ray_to_box(0.0, 0.0, half=140.0)
    ss.insert(0, 0.0, 0.0, 0.0, r, ANGLES, None)
    s0 = ss.all[0]
    lv = s0.field.get(s0.grid)
    _ = lv[0], lv[1]
    assert s0.field.levels is not None
    # s'éloigner pour fermer s0
    ss.insert(10, p.submap_half / 2, 0.0, 0.0, r, ANGLES, None)
    assert s0.finished
    assert s0.grid.is_compacted
    assert s0.field.levels is None


def test_comm_zero_zlib_reference_sharing_and_active_copy():
    p = Params()
    a = Slam((900, 900), p)
    b = Slam((900, 900), p)
    r = _ray_to_box(0.0, 0.0, half=140.0)
    a.submaps.insert(0, 0.0, 0.0, 0.0, r, ANGLES, None)
    s0 = a.submaps.all[0]
    s0.node = a.graph.add_node(0, np.zeros(3), np.zeros(3))
    a.traj.append((0, 0.0, 0.0, 0.0))

    # active : copie en lecture seule (ne mute pas avec la grille)
    out_act = a.comm_out(1, neighbors=True)
    sub_act = next(o for o in out_act if o[1][0] == "sub")
    q_act = sub_act[2][2]
    assert isinstance(q_act, np.ndarray) and not q_act.flags.writeable
    snap = q_act.copy()
    a.submaps.insert(2, 10.0, 0.0, 0.0, r, ANGLES, None)
    assert np.array_equal(q_act, snap)

    # finie : partagée par référence sans copie entre Grid et comm_out et remote
    a.submaps.insert(10, p.submap_half / 2, 0.0, 0.0, r, ANGLES, None)
    assert s0.finished and s0.grid.is_compacted
    out_fin = a.comm_out(20, neighbors=True)
    sub_fin = next(o for o in out_fin if o[1] == ("sub", 0))
    data = sub_fin[2]
    q_fin = data[2]
    _, q_grid, scale_grid = s0.grid.L_crop()
    assert q_fin is q_grid and data[6] == scale_grid and not q_fin.flags.writeable
    c_fin = data[5][1]
    _, c_grid = s0.grid.cov_crop()
    assert c_fin is c_grid and not c_fin.flags.writeable

    b.comm_in(_item(0, "carte", ("sub", 0), data))
    assert b.remote[(0, 0)]["q"] is q_grid
    rcov, _ = b._remote_cov(b.remote[(0, 0)])
    assert rcov is c_grid


def test_field_lru_bounded_and_evicts_oldest():
    p = Params()
    s = Slam((900, 900), p)
    s._field_lru_max = 3
    r = _ray_to_box(0.0, 0.0, half=120.0)
    for i in range(5):
        s.submaps.insert(i * 10, i * (p.submap_half / 2), 0.0, 0.0, r, ANGLES, None)
    fin = [sm for sm in s.submaps.all if sm.finished]
    assert len(fin) >= 4
    for sm in fin[:4]:
        lv = s._get_field(sm)
        _ = lv[0]
    assert len(s._field_lru) == 3
    assert fin[0].field.levels is None
    assert all(sm.field.levels is not None for sm in fin[1:4])
    # réutiliser fin[1] le remet en tête -> fin[2] sera évincé à l'insertion suivante
    s._get_field(fin[1])
    s._get_field(fin[0])
    assert fin[2].field.levels is None
    assert fin[1].field.levels is not None


def test_rend_and_cov_src_retain_no_crops_and_handle_move():
    p = Params()
    a = Slam((1000, 1000), p)
    b = Slam((1000, 1000), p)
    r = _ray_to_box(0.0, 0.0, half=250.0)
    a.submaps.insert(0, 0.0, 0.0, 0.0, r, ANGLES, None)
    s0 = a.submaps.all[0]
    s0.node = a.graph.add_node(0, np.zeros(3), np.zeros(3))
    a.traj.append((0, 0.0, 0.0, 0.0))
    # rendu tant qu'active puis finition sans nouveau scan ni mouvement : old["L"] doit être libéré
    a.render_map()
    assert a._rend[0]["L"] is not None
    # vérifier que _cov_src ne retient pas de ndarray
    for meta, _ in a._cov_src.values():
        assert not any(isinstance(x, np.ndarray) and x.ndim >= 2 for x in meta)
    s0.finished = True
    a._finalize_submap(s0, 0)
    a.traj.append((1, 0.0, 0.0, 0.0))
    a.render_map()
    assert a._rend[0]["L"] is None
    # boucle sur une sous-carte propre compactée (avec tbox != cbox : COV_LIDAR loin sans cov_t)
    assert s0.grid.cov_crop()[0] != s0.grid.cov_t_crop()[0] and (s0.grid.cov_cls == COV_LIDAR).any()
    a.graph.nodes[0].x = np.array((42.0, 0.0, 0.0))
    a._graph_rev += 1
    a.traj.append((2, 42.0, 0.0, 0.0))
    a.render_map()
    assert a.cov_cls.max() == COV_BODY
    assert a.cov_t.max() == 1
    # côté receveur : aucun crop/ccrop décompressé dans _rend ni dans _cov_src
    out = a.comm_out(10, neighbors=True)
    sub = next(o for o in out if o[1] == ("sub", 0))
    b.comm_in(_item(0, "carte", ("sub", 0), sub[2]))
    b.traj.append((10, 0.0, 0.0, 0.0))
    b.render_map()
    entry = b._rend[("r", 0, 0)]
    assert "crop" not in entry and "ccrop" not in entry and "cbox" not in entry
    assert entry["q"] is s0.grid.L_crop()[1]
    for meta, _ in b._cov_src.values():
        assert not any(isinstance(x, np.ndarray) and x.ndim >= 2 for x in meta)
    # déplacement de la sous-carte reçue via correction pose
    b.comm_in(_item(0, "petit", ("pose", 0), (18.0, 0.0, 0.0, 20)))
    b.traj.append((20, 0.0, 0.0, 0.0))
    g2 = b.render_map()
    assert (np.abs(g2.L) > 0.5).any()
    assert b.cov_cls.max() == COV_BODY


def test_route_planner_lightweight_intra():
    origin = np.array((-300.0, -300.0))
    L = np.full((200, 200), -2.0, np.float32)
    L[98:102, :140] = 3.0       # mur avec passage à y > 140
    L[40:160, 180:184] = 3.0    # petite impasse pour tester cases inatteignables
    L[40:44, 180:200] = 3.0
    L[156:160, 180:200] = 3.0
    rp = RoutePlanner(origin, L.shape, 1.0)
    rp.update(L)
    rp.plan(np.array((-100.0, -100.0)), False)
    intra = rp._mode[0]["intra"]
    assert intra
    for k, d in intra.items():
        assert "data" not in d
        assert d["dist"].dtype == np.float32
        assert d["pred"].dtype == np.int16
        assert d["dist"].shape[1] == B * B
    found = rp.nearest_reachable(np.array((100.0, -100.0)), radius=40.0)
    assert found is not None and found[0] < TIGHT
    path = rp.path(found[1])
    assert len(path) >= 2
    assert np.linalg.norm(path[-1] - rp.center(*found[1])) < 12.0
    # vérifier que le bloc de départ recalculé à la volée fonctionne aussi en portant
    rp.plan(np.array((-100.0, -100.0)), True)
    found_c = rp.nearest_reachable(np.array((100.0, -100.0)), radius=40.0)
    assert found_c is not None and found_c[0] < TIGHT
    assert "data" not in rp._mode[1]["intra"][rp._sb]


# ---------------------------------------------------------------------------------------------- Étape B
def test_redundant_submap_skipped_and_not_stacked():
    p = Params()
    s = Slam((1200, 1200), p)
    r = _ray_to_box(0.0, 0.0, half=140.0)
    # s0 : première sous-carte explorant la salle
    s.submaps.insert(10, 0.0, 0.0, 0.0, r, ANGLES, None)
    s.submaps.all[0].node = s.graph.add_node(10, np.zeros(3), np.zeros(3))
    s.traj.append((10, 0.0, 0.0, 0.0))
    s.render_map()
    out0 = s.comm_out(10, neighbors=False)
    assert out0 == []  # active, neighbors=False
    # Forcer fermeture de s0 via éloignement (s1 ouvre à côté), mais s0 doit être gardée
    s0 = s.submaps.all[0]
    s.submaps.insert(20, 0.0, 0.0, 0.0, r, ANGLES, None)
    s.submaps.insert(30, 0.0, 0.0, 0.0, r, ANGLES, None)
    s0.finished = True
    s._finalize_submap(s0, 30)
    assert not s0.redundant and s0.keep_loop
    s.traj.append((30, 0.0, 0.0, 0.0))
    s.render_map()
    sum_after_s0 = s._sum.copy()
    pub0 = s.comm_out(30, neighbors=False)
    assert any(o[1] == ("sub", 0) for o in pub0)

    # s1 : identique à s0 au même endroit -> redondante, non publiée, non empilée dans _sum
    from swarm_rescue.solutions.agent_slam.submap import Submap
    s1 = Submap(1, (0.0, 0.0, 0.0), p, 20)
    s.submaps.all.append(s1)
    for k in range(3):
        s1.grid.insert(0.0, 0.0, 0.0, r, ANGLES, t=20 + k)
        s1.n_scans += 1
    s1.node = s.graph.add_node(20, np.zeros(3), np.zeros(3))
    s1.finished = True
    s._finalize_submap(s1, 40)
    assert s1.redundant and not s1.keep_loop
    assert s1.grid.L_crop() is None  # clear_data appliqué
    pub1 = s.comm_out(40, neighbors=True)
    assert not any(o[1] == ("sub", 1) for o in pub1)
    assert np.allclose(s._sum, sum_after_s0)


def test_new_exploration_kept_and_nocom_reconnection():
    p = Params()
    a = Slam((1400, 1400), p)
    r_left = _ray_to_box(0.0, 0.0, half=120.0)
    r_right = _ray_to_box(0.0, 0.0, half=120.0)
    a.submaps.insert(0, -150.0, 0.0, 0.0, r_left, ANGLES, None)
    a.submaps.all[0].node = a.graph.add_node(0, np.array((-150.0, 0.0, 0.0)), np.array((-150.0, 0.0, 0.0)))
    a.traj.append((0, -150.0, 0.0, 0.0))
    a.render_map()
    # s1 dans une zone entièrement nouvelle (en NoCom : neighbors=False)
    a.submaps.insert(20, 200.0, 0.0, 0.0, r_right, ANGLES, None)
    s0, s1 = a.submaps.all[0], a.submaps.all[1]
    s1.node = a.graph.add_node(20, np.array((200.0, 0.0, 0.0)), np.array((200.0, 0.0, 0.0)))
    a.traj.append((20, 200.0, 0.0, 0.0))
    a.render_map()
    assert s0.finished and s0.finalized and not s0.redundant
    # terminer s1 puis drainer via comm_out (reconnexion NoCom)
    a.submaps.insert(40, 400.0, 0.0, 0.0, r_right, ANGLES, None)
    out = a.comm_out(40, neighbors=False)
    assert s1.finished and s1.finalized and not s1.redundant
    keys = {o[1] for o in out if o[1][0] == "sub"}
    assert ("sub", 0) in keys and ("sub", 1) in keys


def test_opened_door_flip_never_filtered():
    p = Params()
    s = Slam((1200, 1200), p)
    # Salle fermée par un mur vertical à x = 80
    segs_closed = [(80.0, -150.0, 80.0, 150.0), (-150.0, -150.0, 80.0, -150.0),
                   (-150.0, 150.0, 80.0, 150.0), (-150.0, -150.0, -150.0, 150.0)]
    def _rays(segs):
        out = np.full(len(ANGLES), 300.0)
        for i, a in enumerate(ANGLES):
            dx, dy = math.cos(a), math.sin(a)
            for x0, y0, x1, y1 in segs:
                ex, ey = x1 - x0, y1 - y0
                den = dx * ey - dy * ex
                if abs(den) < 1e-12:
                    continue
                t = ((x0 - 0.0) * ey - (y0 - 0.0) * ex) / den
                u = ((x0 - 0.0) * dy - (y0 - 0.0) * dx) / den
                if 0.0 <= u <= 1.0 and 0.0 < t < out[i]:
                    out[i] = t
        return out
    r_closed = _rays(segs_closed)
    for k in range(4):
        s.submaps.insert(k, 0.0, 0.0, 0.0, r_closed, ANGLES, None)
    s0 = s.submaps.all[0]
    s0.node = s.graph.add_node(0, np.zeros(3), np.zeros(3))
    s.traj.append((5, 0.0, 0.0, 0.0))
    s.render_map()
    s0.finished = True
    s._finalize_submap(s0, 5)
    s.render_map()
    s.comm_out(5, neighbors=False)

    # Porte ouverte au milieu du mur à x = 80 (de y=-40 à y=40), vue libre sur 3 scans
    segs_open = [(80.0, -150.0, 80.0, -40.0), (80.0, 40.0, 80.0, 150.0),
                 (-150.0, -150.0, 80.0, -150.0), (-150.0, 150.0, 80.0, 150.0),
                 (-150.0, -150.0, -150.0, 150.0), (220.0, -150.0, 220.0, 150.0)]
    r_open = _rays(segs_open)
    from swarm_rescue.solutions.agent_slam.submap import Submap
    s1 = Submap(1, (0.0, 0.0, 0.0), p, 20)
    s.submaps.all.append(s1)
    for k in range(3):
        s1.grid.insert(0.0, 0.0, 0.0, r_open, ANGLES, t=20 + k)
        s1.n_scans += 1
    s1.node = s.graph.add_node(20, np.zeros(3), np.zeros(3))
    s1.finished = True
    s._finalize_submap(s1, 25)
    assert not s1.redundant, "une porte ouverte ne doit jamais être filtrée comme redondante"
    out = s.comm_out(25, neighbors=False)
    assert any(o[1] == ("sub", 1) for o in out)


def test_loop_anchor_kept_even_when_remote_covers_map():
    p = Params()
    a = Slam((1200, 1200), p)
    b = Slam((1200, 1200), p)
    r = _ray_to_box(0.0, 0.0, half=140.0)
    for k in range(3):
        a.submaps.insert(k, 0.0, 0.0, 0.0, r, ANGLES, None)
    a.submaps.all[0].node = a.graph.add_node(0, np.zeros(3), np.zeros(3))
    a.traj.append((5, 0.0, 0.0, 0.0))
    a.submaps.all[0].finished = True
    a._finalize_submap(a.submaps.all[0], 5)
    for o in a.comm_out(5, neighbors=False):
        if o[1][0] == "sub":
            b.comm_in(_item(0, "carte", o[1], o[2]))
    b.traj.append((10, 0.0, 0.0, 0.0))
    b.render_map()

    # b passe exactement dans la même zone (couverte par la sous-carte reçue de a) :
    # redondante pour la carte globale/radio, mais gardée en local pour fermeture de boucle NoGpsZone
    from swarm_rescue.solutions.agent_slam.submap import Submap
    sb = Submap(0, (0.0, 0.0, 0.0), p, 15)
    b.submaps.all.append(sb)
    for k in range(3):
        sb.grid.insert(0.0, 0.0, 0.0, r, ANGLES, t=15 + k)
    sb.node = b.graph.add_node(15, np.zeros(3), np.zeros(3))
    sb.finished = True
    b._finalize_submap(sb, 20)
    assert sb.redundant
    assert sb.keep_loop
    assert sb in b._loop_submaps
    assert sb.grid.L_crop() is not None
    assert not any(o[1] == ("sub", 0) for o in b.comm_out(20, neighbors=True))


def test_gps_shifted_redundant_submap_filtered():
    """Un décalage GPS de 6 px (2 cases) sur un mur connu ne doit pas déclencher un faux flip de porte."""
    p = Params()
    s = Slam((1200, 1200), p)
    segs = [(80.0, -150.0, 80.0, 150.0), (-150.0, -150.0, 80.0, -150.0),
            (-150.0, 150.0, 80.0, 150.0), (-150.0, -150.0, -150.0, 150.0)]
    def _rays(ox, sg):
        out = np.full(len(ANGLES), 300.0)
        for i, a in enumerate(ANGLES):
            dx, dy = math.cos(a), math.sin(a)
            for x0, y0, x1, y1 in sg:
                ex, ey = x1 - x0, y1 - y0
                den = dx * ey - dy * ex
                if abs(den) < 1e-12:
                    continue
                t = ((x0 - ox) * ey - (y0 - 0.0) * ex) / den
                u = ((x0 - ox) * dy - (y0 - 0.0) * dx) / den
                if 0.0 <= u <= 1.0 and 0.0 < t < out[i]:
                    out[i] = t
        return out
    r0 = _rays(0.0, segs)
    for k in range(4):
        s.submaps.insert(k, 0.0, 0.0, 0.0, r0, ANGLES, None)
    s0 = s.submaps.all[0]
    s0.node = s.graph.add_node(0, np.zeros(3), np.zeros(3))
    s.traj.append((5, 0.0, 0.0, 0.0))
    s.render_map()
    s0.finished = True
    s._finalize_submap(s0, 5)
    s.render_map()

    from swarm_rescue.solutions.agent_slam.submap import Submap
    # s1 décalée de 6 px (biais GPS) : mur vu en x = 86 au lieu de 80
    segs_shift = [(x0 + 6.0 if x0 == 80.0 else x0, y0, x1 + 6.0 if x1 == 80.0 else x1, y1) for x0, y0, x1, y1 in segs]
    r_shift = _rays(0.0, segs_shift)
    s1 = Submap(1, (0.0, 0.0, 0.0), p, 20)
    s.submaps.all.append(s1)
    for k in range(3):
        s1.grid.insert(0.0, 0.0, 0.0, r_shift, ANGLES, t=20 + k)
        s1.n_scans += 1
    s1.node = s.graph.add_node(20, np.zeros(3), np.zeros(3))
    s1.finished = True
    s._finalize_submap(s1, 25)
    assert s1.redundant, "un décalage GPS de 6 px ne doit pas passer pour une porte ouverte"


def test_narrow_30px_door_not_filtered():
    """Une ouverture de porte étroite (30 px) dans un mur connu doit toujours être gardée."""
    p = Params()
    s = Slam((1200, 1200), p)
    segs_closed = [(80.0, -150.0, 80.0, 150.0), (-150.0, -150.0, 80.0, -150.0),
                   (-150.0, 150.0, 80.0, 150.0), (-150.0, -150.0, -150.0, 150.0)]
    def _rays(sg):
        out = np.full(len(ANGLES), 300.0)
        for i, a in enumerate(ANGLES):
            dx, dy = math.cos(a), math.sin(a)
            for x0, y0, x1, y1 in sg:
                ex, ey = x1 - x0, y1 - y0
                den = dx * ey - dy * ex
                if abs(den) < 1e-12:
                    continue
                t = ((x0 - 0.0) * ey - (y0 - 0.0) * ex) / den
                u = ((x0 - 0.0) * dy - (y0 - 0.0) * dx) / den
                if 0.0 <= u <= 1.0 and 0.0 < t < out[i]:
                    out[i] = t
        return out
    r_closed = _rays(segs_closed)
    for k in range(4):
        s.submaps.insert(k, 0.0, 0.0, 0.0, r_closed, ANGLES, None)
    s0 = s.submaps.all[0]
    s0.node = s.graph.add_node(0, np.zeros(3), np.zeros(3))
    s.traj.append((5, 0.0, 0.0, 0.0))
    s.render_map()
    s0.finished = True
    s._finalize_submap(s0, 5)
    s.render_map()

    segs_open = [(80.0, -150.0, 80.0, -15.0), (80.0, 15.0, 80.0, 150.0),
                 (-150.0, -150.0, 80.0, -150.0), (-150.0, 150.0, 80.0, 150.0),
                 (-150.0, -150.0, -150.0, 150.0), (220.0, -150.0, 220.0, 150.0)]
    r_open = _rays(segs_open)
    from swarm_rescue.solutions.agent_slam.submap import Submap
    s1 = Submap(1, (0.0, 0.0, 0.0), p, 20)
    s.submaps.all.append(s1)
    for k in range(3):
        s1.grid.insert(0.0, 0.0, 0.0, r_open, ANGLES, t=20 + k)
        s1.n_scans += 1
    s1.node = s.graph.add_node(20, np.zeros(3), np.zeros(3))
    s1.finished = True
    s._finalize_submap(s1, 25)
    assert not s1.redundant, "une porte de 30 px doit toujours être détectée comme nouveauté"


def test_persistent_ghost_wall_bounded():
    """Un faux mur fantôme saturé à +50 dans _sum ne doit déclencher au plus que 2 confirmations real_open en 600 pas."""
    p = Params()
    s = Slam((1200, 1200), p)
    segs_closed = [(80.0, -150.0, 80.0, 150.0), (-150.0, -150.0, 80.0, -150.0),
                   (-150.0, 150.0, 80.0, 150.0), (-150.0, -150.0, -150.0, 150.0)]
    segs_open = [(80.0, -150.0, 80.0, -15.0), (80.0, 15.0, 80.0, 150.0),
                 (-150.0, -150.0, 80.0, -150.0), (-150.0, 150.0, 80.0, 150.0),
                 (-150.0, -150.0, -150.0, 150.0), (220.0, -150.0, 220.0, 150.0)]
    def _rays(sg):
        out = np.full(len(ANGLES), 300.0)
        for i, a in enumerate(ANGLES):
            dx, dy = math.cos(a), math.sin(a)
            for x0, y0, x1, y1 in sg:
                ex, ey = x1 - x0, y1 - y0
                den = dx * ey - dy * ex
                if abs(den) < 1e-12:
                    continue
                t = ((x0 - 0.0) * ey - (y0 - 0.0) * ex) / den
                u = ((x0 - 0.0) * dy - (y0 - 0.0) * dx) / den
                if 0.0 <= u <= 1.0 and 0.0 < t < out[i]:
                    out[i] = t
        return out
    r_closed, r_open = _rays(segs_closed), _rays(segs_open)
    for k in range(4):
        s.submaps.insert(k, 0.0, 0.0, 0.0, r_closed, ANGLES, None)
    s0 = s.submaps.all[0]
    s0.node = s.graph.add_node(0, np.zeros(3), np.zeros(3))
    s.traj.append((5, 0.0, 0.0, 0.0))
    s.render_map()
    s0.finished = True
    s._finalize_submap(s0, 5)
    s.render_map()
    # Saturer artificiellement le mur fermé à +50 dans _sum
    s._sum[s._sum > p.lo_occ] = 50.0
    from swarm_rescue.solutions.agent_slam.submap import Submap
    kept = []
    for i in range(1, 7):
        sm = Submap(i, (0.0, 0.0, 0.0), p, 20 + i)
        s.submaps.all.append(sm)
        for k in range(3):
            sm.grid.insert(0.0, 0.0, 0.0, r_open, ANGLES, t=20 + i + k)
            sm.n_scans += 1
        sm.node = s.graph.add_node(20 + i, np.zeros(3), np.zeros(3))
        sm.finished = True
        s._finalize_submap(sm, 30 + i)
        kept.append(not sm.redundant)
        s.traj.append((30 + i, 0.0, 0.0, 0.0))
        s.render_map()
    # 1re sous-carte : découvre l'arrière de la porte (far_new) ; 2 suivantes : real_open (plafond _open_seen = 2) ; ensuite écartées
    assert kept == [True, True, True, False, False, False]


def test_scattered_ghost_pixels_do_not_trigger_real_open():
    """Des pixels fantômes isolés (ou seulement 2 rayons libres à -0,8) ne doivent pas garder une sous-carte redondante."""
    p = Params()
    s = Slam((1200, 1200), p)
    r = _ray_to_box(0.0, 0.0, half=140.0)
    for k in range(4):
        s.submaps.insert(k, 0.0, 0.0, 0.0, r, ANGLES, None)
    s0 = s.submaps.all[0]
    s0.node = s.graph.add_node(0, np.zeros(3), np.zeros(3))
    s.traj.append((5, 0.0, 0.0, 0.0))
    s.render_map()
    s0.finished = True
    s._finalize_submap(s0, 5)
    s.render_map()
    # Ajouter 6 faux points de mur isolés dans la zone libre connue (espacés de > 12 px)
    cx, cy = int(round((0.0 - s.grid.origin[0]) / p.res)), int(round((0.0 - s.grid.origin[1]) / p.res))
    for dx, dy in [(-20, -20), (-20, 0), (-20, 20), (20, -20), (20, 0), (20, 20)]:
        s._sum[cx + dx, cy + dy] = 30.0
    from swarm_rescue.solutions.agent_slam.submap import Submap
    s1 = Submap(1, (0.0, 0.0, 0.0), p, 20)
    s.submaps.all.append(s1)
    for k in range(4):
        s1.grid.insert(0.0, 0.0, 0.0, r, ANGLES, t=20 + k)
        s1.n_scans += 1
    s1.node = s.graph.add_node(20, np.zeros(3), np.zeros(3))
    s1.finished = True
    s._finalize_submap(s1, 25)
    assert s1.redundant, "des pixels fantômes isolés ne doivent pas déclencher real_open"




