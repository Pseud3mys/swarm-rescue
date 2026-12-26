"""Zones diffusées (agent_slam/diffuse.py) : la goutte s'arrête aux murs, est rognée où un drone est passé vivant,
jamais autour de son centre ; la zone sans radio part des cellules sans radio et s'arrête à la ligne d'une entrée."""
import numpy as np

from swarm_rescue.solutions.agent_slam.diffuse import CELL, ZoneField
from swarm_rescue.solutions.agent_slam.gridmap import COV_BODY


def _field(n=80):
    return ZoneField((0.0, 0.0), (n, n)), np.zeros((n, n), bool), np.zeros((n, n), np.uint8)


def _c(x):
    return int(x // CELL)


def test_kill_stops_at_wall():
    zf, walls, cov = _field()
    walls[_c(300):_c(306), :] = True                 # mur vertical à x = 300
    zf.update(0, [(250.0, 240.0, 90.0)], walls, cov)
    assert zf.in_kill((250, 240)) and zf.in_kill((290, 240))
    assert not zf.in_kill((330, 240))                # derrière le mur : rien (un disque l'aurait couvert)


def test_kill_cut_where_alive_body_passed_but_not_at_center():
    zf, walls, cov = _field()
    cov[_c(150):_c(350), _c(156):_c(204)] = COV_BODY   # corps (rayon 24) passé vivant le long de y = 180
    zf.update(0, [(240.0, 240.0, 90.0)], walls, cov)
    assert not zf.in_kill((180, 180))                # passage sûr : rogné
    assert zf.in_kill((180, 260))                    # ailleurs : gardé
    cov[:] = COV_BODY
    zf.update(EVERY_T := 10, [(240.0, 240.0, 90.0)], walls, cov)
    assert zf.in_kill((240, 240)) and zf.in_kill((240, 215))   # jamais rogné près du centre (trace du mort)


def test_nocom_diffuses_from_cells_and_stops_at_gate_line():
    zf, walls, cov = _field()
    walls[:, _c(150):_c(156)] = True                 # couloir horizontal entre y = 156 et y = 300
    walls[:, _c(300):_c(306)] = True
    zcells = {(int(300 // 24), int(228 // 24))}      # un drone sans radio vers (300, 228)
    gate = (240.0, 228.0, 1.0, 0.0)                  # entrée : dernier point avec radio à x = 240, vers +x
    zf.update(0, [], walls, cov, zcells, [gate])
    assert zf.in_nocom((310, 230)) and zf.in_nocom((340, 200))
    assert not zf.in_nocom((225, 228))               # derrière la ligne de l'entrée : radio
    assert not zf.in_nocom((310, 120))               # derrière le mur


def test_gate_cut_is_short_and_goes_through_points():
    zf, walls, cov = _field()
    walls[:, _c(150):_c(156)] = True                   # couloir horizontal entre y = 156 et y = 300 (indices [x, y])
    walls[:, _c(300):_c(306)] = True
    gates = [(240.0, 228.0, 1.0, 0.0), (244.0, 236.0, 1.0, 0.0)]   # deux points de la même entrée, marche vers +x
    P, u = zf._gate_groups(gates)[0]
    a, b = zf.gate_cut(P, u, walls)
    assert abs(a[0] - b[0]) < 30 and abs(a[1] - b[1]) > 100   # courte (~144 px), en travers, pas le long   # courte, en travers du couloir (pas le long)
    assert min(abs(a[0] - 240), abs(b[0] - 240)) < 30


def test_nocom_never_crosses_the_entry_line_even_from_a_straddling_cell():
    zf, walls, cov = _field()
    walls[:, _c(150):_c(156)] = True                 # couloir horizontal entre y = 156 et y = 300
    walls[:, _c(300):_c(306)] = True
    gate = (240.0, 228.0, 1.0, 0.0)                  # entrée vers +x : la ligne est en travers, vers x = 240
    zcells = {(10, 9), (11, 9), (14, 9)}             # (10, 9) : cellule x 240-264 (à cheval sur la ligne), 11 et 14 dedans
    zf.update(0, [], walls, cov, zcells, [gate])
    for x in range(100, 232, 6):                     # tout le côté radio reste hors zone
        assert not zf.in_nocom((x, 228)), x
    assert zf.in_nocom((290, 228))


def test_nocom_lobe_not_clamped_by_single_bounce_cell():
    """Une cellule de rebond unique juste après l'entrée ne doit pas couper le lobe du reste de la salle."""
    zf, walls, cov = _field(100)
    walls[:, _c(150):_c(156)] = True
    walls[:, _c(350):_c(356)] = True
    gate = (180.0, 250.0, 1.0, 0.0)
    bounce_cell = {(int(196 // 24), int(250 // 24))}
    zf.update(0, [], walls, cov, bounce_cell, [gate], lobe=(240.0, 80.0, 35.0))
    assert zf.in_nocom((340, 250))                   # 160 px derrière l'entrée : bien dans la NoComZone
    assert not zf.in_nocom((150, 250))               # côté radio : hors NoComZone


def test_the_red_disc_reaches_the_edge_of_the_zone_but_not_behind_a_wall():
    """G01 graine 2 : l'épave a glissé à 109 px du bord où le drone est mort ; un disque de 90 px laissait ce bord libre."""
    from swarm_rescue.solutions.agent_slam.zones import RED_R
    zf, walls, cov = _field()
    walls[_c(300):_c(306), :] = True
    zf.update(0, [(250.0, 240.0, RED_R)], walls, cov)
    assert zf.in_kill((250, 240 - 109)) and not zf.in_kill((318, 240))
