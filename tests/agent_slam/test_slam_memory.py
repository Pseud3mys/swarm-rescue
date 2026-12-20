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
    s0.grid.compact()
    s0.field.clear()
    a.traj.append((1, 0.0, 0.0, 0.0))
    a.render_map()
    assert a._rend[0]["L"] is None
    # boucle sur une sous-carte propre compactée (avec tbox != cbox : COV_LIDAR loin sans cov_t)
    assert s0.grid.cov_crop()[0] != s0.grid.cov_t_crop()[0] and (s0.grid.cov_cls == COV_LIDAR).any()
    a.graph.nodes[0].x = np.array((42.0, 0.0, 0.0))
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
