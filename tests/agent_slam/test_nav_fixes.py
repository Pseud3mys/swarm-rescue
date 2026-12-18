"""Étape 2 (docs/AUDIT_UNIFICATION_AGENT_SLAM.md § 10) : correctifs conduite, route et trafic."""
import math
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam import avoid
from swarm_rescue.solutions.agent_slam.avoid import TrafficController
from swarm_rescue.solutions.agent_slam.cibles import Cibles
from swarm_rescue.solutions.agent_slam.config import DRONE_R
from swarm_rescue.solutions.agent_slam.pilots import DriveIn, Rapide
from swarm_rescue.solutions.agent_slam.route import B, CELL, RoutePlanner

RES = 3.0


def planner_from(walls):
    """walls : booléens en cases de 3 px, [ix, iy] ; origine (0, 0). Tout est connu."""
    L = np.where(walls, 3.0, -2.0).astype(np.float32)
    P = RoutePlanner(np.zeros(2), L.shape, 1.0)
    P.update(L)
    return P


def box(w_px, h_px):
    walls = np.zeros((int(w_px / RES), int(h_px / RES)), bool)
    walls[:2, :] = walls[-2:, :] = walls[:, :2] = walls[:, -2:] = True
    return walls


# ---------------------------------------------------------------------------------------------- pilotes
def test_rapide_final_approach_no_u_turn():
    path = np.array(((0.0, 0.0), (10.0, 0.0), (100.0, 0.0)))     # route calculée d'où était le drone
    s = DriveIn(pos=np.array((75.0, 0.0)), theta=0.0, vel=np.array((2.0, 0.0)), path=path, t=0)
    v, _ = Rapide().want(s)
    assert v[0] > 0.5                                              # vers le but, pas vers path[1] derrière
    assert abs(v[1]) < 0.5


def test_seen_ahead_measured_from_pos():
    walls = box(600, 300)
    P = planner_from(walls)
    P.known[int(400 / CELL):, :] = False                           # inconnu au-delà de x = 400
    path = np.array(((50.0, 150.0), (550.0, 150.0)))
    assert P.seen_ahead(path) is None                                # depuis le début : rien d'inconnu sur 200 px
    assert abs(P.seen_ahead(path, np.array((250.0, 152.0))) - 150.0) <= CELL   # depuis le drone


# ---------------------------------------------------------------------------------------------- route
def test_start_block_fully_narrow_target_still_reachable():
    walls = box(600, 300)
    for x in range(0, int(96 / RES), 7):                             # bloc (0, 1) rayé : passages de 18 px
        walls[x, int(96 / RES):int(192 / RES)] = True
    P = planner_from(walls)
    bx0, by0 = 0, 1
    sl = (slice(bx0 * B, (bx0 + 1) * B), slice(by0 * B, (by0 + 1) * B))
    assert not (~P.occ[sl] & (P.clear[sl] >= DRONE_R)).any()        # le bloc de départ est entièrement étroit
    start = np.array((40.0, 130.0))
    P.plan(start, False)
    found = P.nearest_reachable(np.array((400.0, 150.0)), 30.0)
    assert found is not None


def test_keep_right_never_simplified_into_wall():
    walls = box(600, 400)
    walls[int(200 / RES):int(206 / RES), :int(300 / RES)] = True    # mur fin vertical : route en U autour
    P = planner_from(walls)
    P.plan(np.array((100.0, 100.0)), False)
    found = P.nearest_reachable(np.array((300.0, 100.0)), 30.0)
    path = P.path(found[1])
    seg = np.diff(path, axis=0)
    for a, d in zip(path[:-1], seg):
        n = max(int(np.linalg.norm(d) / 2.0), 1)
        for k in range(n + 1):
            ix, iy = P.cell(a + d * k / n)
            assert not P._mocc[ix, iy]


# ---------------------------------------------------------------------------------------------- trafic
def nav_stub(P, pos):
    def room(p):
        ix, iy = P.cell(p)
        return float(P.clear[ix, iy])
    tracker = SimpleNamespace(carried_now=[], tracks=[])
    return SimpleNamespace(pos=np.asarray(pos, float), room=room, calm=False, planner=P,
                           slam=SimpleNamespace(tracker=tracker, cibles=Cibles(tracker)))


def t_junction():
    """Couloir vertical de 42 px (x 180..222, y 0..240) qui débouche en T dans un couloir horizontal de 48 px
    (y 240..288) : le mur du haut est à ~30 px de la bouche."""
    walls = np.ones((int(400 / RES), int(300 / RES)), bool)
    walls[int(180 / RES):int(222 / RES), int(6 / RES):int(240 / RES)] = False
    walls[int(6 / RES):int(394 / RES), int(240 / RES):int(288 / RES)] = False
    return planner_from(walls)


def test_lane_points_stay_free_in_t_junction():
    P = t_junction()
    nav = nav_stub(P, (201.0, 120.0))
    u = np.array((0.0, -1.0))                                       # je descends ; je recule vers le haut
    mine, exit_ = avoid.lane_end(P._mocc, P.cell, nav.pos, -u)
    assert exit_ is not None
    old_out = exit_ - avoid.S_OUT * u                               # ancienne sortie : dans le mur du haut
    ix, iy = P.cell(old_out)
    assert P._mocc[ix, iy] or nav.room(old_out) < DRONE_R + 2.0
    out, target = TrafficController().lane_points(nav, exit_, u)
    for p in (out, target):
        ix, iy = P.cell(p)
        assert not P.occ[ix, iy] and nav.room(p) >= DRONE_R + 2.0
    assert abs(target[0] - exit_[0]) >= 25.0                       # rangé de côté, hors de la bouche


def test_lane_decision_acts_same_step():
    P = t_junction()
    nav = nav_stub(P, (201.0, 200.0))                               # près de la bouche (sortie la plus proche : moi)
    tc = TrafficController()
    f = SimpleNamespace(t=50, carrying=False)
    want = np.array((0.0, -3.0))
    others = [(np.array((201.0, 60.0)), np.array((0.0, 2.0)))]      # un drone vient en face dans le couloir
    v = tc.step(nav, f, want, others, has_goal=True)
    assert tc.jam_n["S"] == 1 and tc.lane is not None
    assert tc.jam_n["E"] == tc.jam_n["F"] == 0
    assert v[1] > 0.5                                               # recule (vers la bouche) dès ce pas


def test_porteur_turning_in_place_keeps_stuck_count():
    P = planner_from(box(400, 300))
    nav = nav_stub(P, (200.0, 150.0))
    tc = TrafficController()
    others = [(np.array((330.0, 250.0)), np.zeros(2))]
    for t in range(12):
        tc.step(nav, SimpleNamespace(t=t, carrying=True), np.array((1.0, 0.0)), others, has_goal=True)
    assert tc.stuck == 12
    tc.step(nav, SimpleNamespace(t=12, carrying=True), np.zeros(2), others, has_goal=True)   # tourne sur place
    assert tc.stuck == 12 and len(tc.trail) == 12
    tc.step(nav, SimpleNamespace(t=13, carrying=True), np.zeros(2), others, has_goal=False)  # plus de but
    assert tc.stuck == 0 and tc.trail == []


def test_clear_active_and_continuation_without_others():
    P = planner_from(box(400, 300))
    nav = nav_stub(P, (200.0, 150.0))
    tc = TrafficController()
    tc.jam = (20, 40, np.array((-1.0, 0.0)))
    assert tc.active
    v = tc.step(nav, SimpleNamespace(t=10, carrying=False), np.array((2.0, 0.0)), [], has_goal=True)
    assert np.allclose(v, np.array((-1.0, 0.0)) * avoid.YIELD_V)    # le recul F continue sans drone vu
    tc.clear_active()
    assert not tc.active and tc.stuck == 0


# ---------------------------------------------------------------------------------------------- C : céder au porteur
def carrier_nav(P, pos, carrier):
    nav = nav_stub(P, pos)
    nav.slam.tracker.carried_now = [np.asarray(carrier, float) + np.array((26.0, 0.0))]   # blessé tenu devant lui
    return nav


def test_yield_to_carrier_steps_aside_not_back():
    P = planner_from(box(600, 300))                                 # couloir large (salle)
    me, carrier = np.array((300.0, 150.0)), np.array((250.0, 150.0))
    nav = carrier_nav(P, me, carrier)
    tc = TrafficController()
    want = np.array((-3.0, 0.0))                                    # je vais à l'ouest, le porteur vient de l'ouest
    v = None
    for t in range(60):
        nav.slam.tracker.carried_now = [carrier + np.array((26.0, 0.0))]
        v = tc.step(nav, SimpleNamespace(t=t, carrying=False), want, [(carrier, np.array((0.5, 0.0)))], True)
        if tc.jam_n["C"]:
            break
    assert tc.jam_n["C"] == 1 and tc.jam_n["E"] == 0
    assert abs(v[1]) > 2.0 * abs(v[0])                              # de côté, pas en arrière dans l'axe
    side = tc.yield_["side"]
    assert abs(side[1] - carrier[1]) >= avoid.FILE_W + 2.0
    # il passe derrière moi : fini
    nav.pos = side.copy()
    v = tc.step(nav, SimpleNamespace(t=100, carrying=False), want, [(me + np.array((40.0, 0.0)), np.array((1.0, 0.0)))])
    assert tc.yield_ is None


def test_lane_conflict_with_carrier_steps_aside_at_mouth():
    walls = np.ones((int(600 / RES), int(300 / RES)), bool)
    walls[int(300 / RES):int(594 / RES), int(6 / RES):int(294 / RES)] = False       # salle à l'est
    walls[int(6 / RES):int(300 / RES), int(129 / RES):int(171 / RES)] = False      # couloir de 42 px à l'ouest
    P = planner_from(walls)
    me, carrier = np.array((330.0, 150.0)), np.array((150.0, 150.0))
    nav = carrier_nav(P, me, carrier)
    tc = TrafficController()
    v = tc.step(nav, SimpleNamespace(t=5, carrying=False), np.array((-3.0, 0.0)),
                [(carrier, np.array((1.0, 0.0)))], True)
    assert tc.jam_n["C"] == 1 and tc.lane is None
    assert abs(v[1]) > abs(v[0])

