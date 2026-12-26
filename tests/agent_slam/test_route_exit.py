"""Route (route.py) : jamais à travers un mur ; pris dans une zone interdite, on en sort par le côté libre ; hors d'une
zone, on n'y entre pas. Cas d'origine : F01 graine 3, vers le pas 3000 (couloir, zone étirée en bandes fines)."""
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam.base import Navigator
from swarm_rescue.solutions.agent_slam.config import DRONE_R
from swarm_rescue.solutions.agent_slam.route import B, CELL, REFRESH_PLANS, RoutePlanner

RES = 3.0
W, H = 900, 480                       # px ; couloir du haut : y de 390 à 474, ouvert à l'ouest (x < 150) sur la pièce


def corridor(open_east=False):
    walls = np.zeros((int(W / RES), int(H / RES)), bool)
    walls[:2, :] = walls[-2:, :] = walls[:, :2] = walls[:, -2:] = True
    walls[int(150 / RES):int((750 if open_east else W) / RES), int(378 / RES):int(390 / RES)] = True       # 12 px
    return walls


def planner(walls, zone=None):
    L = np.where(walls, 3.0, -2.0).astype(np.float32)
    P = RoutePlanner(np.zeros(2), L.shape, 1.0)
    if zone is not None:
        z = np.zeros(P.occ.shape, bool)
        for x0, x1, y0, y1 in zone:
            z[int(x0 / CELL):int(x1 / CELL), int(y0 / CELL):int(y1 / CELL)] = True
        P.set_zone_mask(z, [(1.0, 1.0, 90.0)])
    P.update(L)
    return P


def cells(P, path, res=CELL):
    path = np.asarray(path, float)
    pts = np.concatenate([a + (b - a) * np.linspace(0, 1, 200)[:, None] for a, b in zip(path[:-1], path[1:])])
    c = ((pts - P.origin) // res).astype(int)
    return c[:, 0], c[:, 1]


def crosses_wall(P, path):
    return bool((P.L[cells(P, path, RES)] > P.lo_occ).any() or P._mocc[cells(P, path)].any())


# rond de la zone (tout le couloir) et ses deux bandes fines, qui dépassent le drone vers l'ouest
BANDS = [(420, 500, 390, 474), (318, 420, 414, 420), (318, 420, 444, 450)]
TARGET = np.array((400.0, 200.0))     # dans la pièce, juste de l'autre côté du mur


def test_drone_caught_in_a_zone_leaves_by_the_free_side_not_through_the_wall():
    for y in (417.0, 432.0, 447.0):                                  # sur une bande, ou entre les deux
        P = planner(corridor(), BANDS)
        P.plan(np.array((400.0, y)), False)
        assert P.in_zone
        found = P.nearest_reachable(TARGET, 30.0)
        assert found is not None
        path = P.path(found[1])
        assert not crosses_wall(P, path)
        assert path[:, 0].min() < 150.0 and path[:, 0].max() < 420.0  # par l'ouest, sans traverser le rond
        out = P.exit_path()
        assert not crosses_wall(P, out) and out[-1][0] < 320.0


def test_drone_outside_a_zone_never_enters_it():
    P = planner(corridor(), [(420, 500, 390, 474)])
    for x, y in ((250.0, 425.0), (250.0, 399.0)):                    # au large, puis collé au mur (corps trop près)
        P.plan(np.array((x, y)), False)
        assert not P.in_zone and P.exit_path() is None
        assert P.nearest_reachable(np.array((800.0, 425.0)), 30.0) is None
        assert P.nearest_reachable(TARGET, 30.0) is not None


def test_no_route_when_only_a_wall_or_a_zone_separates():
    walls = corridor()
    walls[:int(150 / RES), int(378 / RES):int(390 / RES)] = True     # couloir fermé aux deux bouts
    P = planner(walls)
    P.plan(np.array((400.0, 399.0)), False)                          # collé au mur mince
    assert P.nearest_reachable(TARGET, 30.0) is None
    P = planner(walls, [(6, 896, 390, 474)])                         # tout le couloir est une zone : aucune sortie
    P.plan(np.array((400.0, 425.0)), False)
    assert P.in_zone and P.exit_path() is None and P.nearest_reachable(TARGET, 30.0) is None


def test_a_small_free_hole_inside_a_zone_is_not_an_exit():
    P = planner(corridor(), [(300, 500, 390, 474)])
    z = P._zone.copy()
    z[int(396 / CELL):int(432 / CELL), int(408 / CELL):int(444 / CELL)] = False
    P.set_zone_mask(z, [(1.0, 1.0, 90.0)])
    P.update(P.L)
    start = np.array((414.0, 426.0))
    ix, iy = P.cell(start)
    assert not P.occ[ix, iy] and P.clear[ix, iy] >= DRONE_R
    P.plan(start, False)
    assert P.in_zone
    out = P.exit_path()
    assert out is not None and not crosses_wall(P, out)
    assert out[-1][0] < 300.0 or out[-1][0] > 500.0


def test_start_placed_inside_a_wall_stays_on_the_side_it_came_from():
    P = planner(corridor())
    P.plan(np.array((400.0, 410.0)), False)
    P.plan(np.array((400.0, 381.0)), False)                          # erreur de position : dans le mur, plus près de l'autre côté
    assert P._start[1] > 390.0
    path = P.path(P.nearest_reachable(TARGET, 30.0)[1])
    assert not crosses_wall(P, path) and path[:, 0].min() < 150.0


def test_far_part_of_the_route_does_not_cut_wall_corners():
    walls = np.zeros((int(1200 / RES), int(600 / RES)), bool)
    walls[:2, :] = walls[-2:, :] = walls[:, :2] = walls[:, -2:] = True
    for i, x in enumerate(range(150, 1100, 100)):                    # chicanes minces
        a, b = (0, 480) if i % 2 else (120, 600)
        walls[int(x / RES):int((x + 9) / RES), int(a / RES):int(b / RES)] = True
    P = planner(walls)
    for y in range(60, 560, 20):
        P.plan(np.array((60.0, y)), False)
        path = P.path(P.nearest_reachable(np.array((1150.0, 300.0)), 30.0)[1])
        assert not crosses_wall(P, path)


def test_one_new_wall_cell_on_the_route_is_enough_to_move_it():
    """update() ignore un changement de moins de 2 cases par bloc : la route passait à travers jusqu'au suivant."""
    walls = np.zeros((int(1200 / RES), int(600 / RES)), bool)
    walls[:2, :] = walls[-2:, :] = walls[:, :2] = walls[:, -2:] = True
    P = planner(walls)
    P._flush()
    P.plan(np.array((60.0, 300.0)), False)
    goal = np.array((1150.0, 300.0))
    P.path(P.nearest_reachable(goal, 30.0)[1])
    c = P.coarse_cells(P.nearest_reachable(goal, 30.0)[1])[120]
    P.L[2 * c[0]:2 * c[0] + 2, 2 * c[1]:2 * c[1] + 2] = 3.0
    P.update(P.L)
    P.plan(np.array((60.0, 300.0)), False)
    assert not P._pending
    assert not crosses_wall(P, P.path(P.nearest_reachable(goal, 30.0)[1]))


# ---------------------------------------------------------------------------------------------- Navigator
def navigator(P, pos):
    nav = Navigator((W, H), controller="pilotes")
    nav.planner, nav.pos = P, np.asarray(pos, float)
    nav.pose = SimpleNamespace(x=pos[0], y=pos[1], theta=0.0, vx=0.0, vy=0.0)

    def replan(t, carrying):
        nav._last_plan = t
        P.plan(nav.pos, carrying)
    nav.replan = replan
    replan(0, False)
    return nav


def test_old_route_is_dropped_when_a_zone_closes_it():
    P = planner(corridor())
    nav = navigator(P, (250.0, 425.0))
    far = np.array((800.0, 425.0))
    assert nav.set_goal(far, 30.0)
    z = np.zeros(P.occ.shape, bool)
    z[int(420 / CELL):int(500 / CELL), int(390 / CELL):int(474 / CELL)] = True
    P.set_zone_mask(z, [(460.0, 425.0, 40.0)])
    P.update(P.L)
    nav.replan(5, False)
    assert not nav.set_goal(far, 30.0)
    assert nav.path is None and nav.goal is None
    assert nav.set_goal(TARGET)                                      # route libre : gardée même si le but suivant est refusé
    keep = nav.path
    assert not nav.set_goal(far, 30.0) and nav.path is keep


def test_without_any_goal_a_drone_caught_in_a_zone_still_drives_out():
    nav = navigator(planner(corridor(), BANDS), (400.0, 432.0))
    f = SimpleNamespace(t=1, carrying=False, lidar=None, angles=np.zeros(0), sem=None)
    fwd, _ = nav.command(f)                                          # cap 0 (vers l'est) : reculer = aller à l'ouest
    assert nav.path is None and fwd < -0.2
    nav2 = navigator(planner(corridor(), BANDS), (200.0, 425.0))     # hors de la zone : reste au repos
    assert np.allclose(nav2.command(f), 0.0)


def test_a_drone_leaving_a_zone_holds_its_route_like_one_going_home(monkeypatch):
    """PR 28 + PR 29 : sans but, `path` est vide mais la sortie de zone est une vraie route, pas du repos."""
    from swarm_rescue.solutions.agent_slam import forces
    P = planner(corridor(), BANDS)
    nav = navigator(P, np.array((400.0, 432.0)))
    nav.kind, seen, glide = "repos", [], forces.glide
    monkeypatch.setattr(forces, "glide", lambda *a, **k: (seen.append((a[2], a[6])), glide(*a, **k))[1])
    f = SimpleNamespace(t=100, carrying=False, lidar=None, angles=None, sem=None)
    nav.command(f)
    k, way = seen[-1]
    assert nav.path is None and k == forces.DRIVE["retour"]
    assert way is not None and way[0] < 0.0                          # vers l'ouest, le côté libre


# ---------------------------------------------------------------------------------------------- inconnu
def shortcut_map():
    """Deux salles : par un long chemin connu (3 000 px environ), ou tout droit par 120 px jamais vus.
    F01, blessé du coin en bas à droite : le couloir inconnu était sans issue."""
    w, h = 1800, 1200
    walls = np.zeros((int(w / RES), int(h / RES)), bool)
    walls[:2, :] = walls[-2:, :] = walls[:, :2] = walls[:, -2:] = True
    walls[int(100 / RES):int(1700 / RES), int(600 / RES):int(612 / RES)] = True       # mur du milieu, ouvert aux deux bouts
    walls[int(880 / RES):int(890 / RES), :int(600 / RES)] = True                      # deux salles en bas
    walls[int(880 / RES):int(890 / RES), int(200 / RES):int(280 / RES)] = False       # porte entre elles
    L = np.where(walls, 3.0, -2.0).astype(np.float32)
    L[int(820 / RES):int(940 / RES), :int(600 / RES)] = 0.0                           # la porte et son mur : jamais vus
    P = RoutePlanner(np.zeros(2), L.shape, 1.0)
    P.update(L)
    return P


def unknown_px(P, path):
    path = np.asarray(path, float)
    s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))))
    q = np.arange(0.0, s[-1], 3.0)
    c = ((np.stack([np.interp(q, s, path[:, i]) for i in (0, 1)], 1) - P.origin) // CELL).astype(int)
    return 3.0 * float((~P.known[c[:, 0], c[:, 1]]).sum())


def test_carrier_takes_the_known_way_not_an_unseen_shortcut():
    start, goal = np.array((700.0, 240.0)), np.array((1100.0, 240.0))
    P = shortcut_map()
    P.plan(start, True)
    path = P.path(P.nearest_reachable(goal, 30.0)[1])
    assert unknown_px(P, path) == 0.0 and path[:, 1].max() > 612.0           # par le chemin connu
    P.plan(start, False)
    assert unknown_px(P, P.path(P.nearest_reachable(goal, 30.0)[1])) > 0.0   # à vide : le raccourci reste permis


def test_carrier_still_crosses_the_unknown_when_nothing_else_leads_there():
    P = shortcut_map()
    P.known[int(100 / CELL):, int(612 / CELL):] = False
    P._flush()
    P.plan(np.array((700.0, 240.0)), True)
    found = P.nearest_reachable(np.array((1100.0, 240.0)), 30.0)
    assert found is not None
    assert unknown_px(P, P.path(found[1])) > 0.0


def test_a_few_cells_just_seen_are_no_longer_unknown_for_the_route():
    """Moins de KNOWN_CHANGED cases dans un bloc : son coût gardé les croyait inconnues sans fin, ce qui fermerait un
    chemin connu à un porteur."""
    P = shortcut_map()
    start = np.array((700.0, 240.0))
    spot = (slice(300, 304), slice(300, 308))                        # 2 x 4 cases de 6 px, dans la salle du haut
    seen = P.L[spot].copy()
    k = (150 // B, 150 // B)
    for value, top in ((0.0, True), (seen, False)):                  # jamais vue, puis vue
        P.L[spot] = value
        for _ in range(2 * REFRESH_PLANS):
            P.update(P.L)
            P.plan(start, True)
        assert P.known[150, 150] != top
        assert (P._mode[1]["cost"][k].max() > 60.0) == top


# ---------------------------------------------------------------------------- bord d'une zone : un mur pour la sécurité
def _pushed(guard, start=(300.0, 250.0), steps=60):
    """Un drone poussé à fond vers une zone interdite (y < 200), sans mur en vue. -> sa plus petite ordonnée."""
    from swarm_rescue.solutions.agent_slam.config import ACC, DRAG
    from swarm_rescue.solutions.agent_slam.pilots import secure_default
    nav = SimpleNamespace(planner=planner(corridor(), [(6, 894, 6, 200)]))
    nav.planner.plan(np.array(start), False)
    pos, vel, low = np.array(start), np.array((0.0, -4.0)), 1e9
    angles = np.linspace(-np.pi, np.pi, 181)
    f = SimpleNamespace(lidar=np.full(181, 300.0), angles=angles)
    for _ in range(steps):
        nav.pos = pos
        lidar = Navigator._guard_zone(nav, f, SimpleNamespace(theta=0.0), None, None, None)[0] if guard else f.lidar
        u = secure_default(np.array((0.0, -1.0)), vel, 0.0, lidar, angles, None, False)
        vel = DRAG * vel + ACC * u
        pos = pos + vel
        low = min(low, pos[1])
    return low


def test_a_push_never_takes_a_drone_into_a_forbidden_zone():
    assert _pushed(False) < 200.0
    assert _pushed(True) > 200.0 + DRONE_R


def test_the_edge_of_a_zone_does_not_hold_a_drone_that_is_inside_it():
    P = planner(corridor(), [(6, 894, 6, 200)])
    V = np.array(((0.0, -1.0), (0.0, 1.0)))
    d = P.zone_rays((300.0, 230.0), V, 100.0)
    assert 28.0 <= d[0] <= 36.0 and np.isinf(d[1])
    assert P.zone_rays((300.0, 100.0), V, 100.0) is None and P.zone_rays((300.0, 330.0), V, 100.0) is None
    assert P.crosses_zone([(300.0, 230.0), (300.0, 150.0)], 60.0) and not P.crosses_zone([(300.0, 230.0), (500.0, 230.0)], 60.0)
