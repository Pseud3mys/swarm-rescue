"""Étape 2 (docs/AUDIT_UNIFICATION_AGENT_SLAM.md § 10) : correctifs conduite, route et trafic."""
import math
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam import avoid
from swarm_rescue.solutions.agent_slam.avoid import TrafficController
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
    return SimpleNamespace(pos=np.asarray(pos, float), room=room, calm=False, planner=P,
                           slam=SimpleNamespace(tracker=SimpleNamespace(carried_now=[])))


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



# ---------------------------------------------------------------------------------------------- blessés dans la route
def corridor(w_px, length=400, wall=6):
    """Couloir horizontal de w_px de large entre deux salles : (walls, y du milieu)."""
    H = 300
    walls = np.ones((int((length + 200) / RES), int(H / RES)), bool)
    walls[int(6 / RES):int((length + 194) / RES), int((H / 2 - w_px / 2) / RES):int((H / 2 + w_px / 2) / RES)] = False
    return walls


def test_wounded_in_thin_corridor_blocks_it_but_not_a_wide_one():
    far = np.array((560.0, 150.0))
    for width, blocked in ((50.0, True), (140.0, False)):
        P = planner_from(corridor(width))
        P.plan(np.array((40.0, 150.0)), False)
        assert P.nearest_reachable(far, 20.0) is not None            # libre : on y va
        P.set_bodies([np.array((300.0, 150.0))])                     # un blessé couché au milieu du couloir
        P.update(P.L, None)
        P._flush()                                                   # le rafraîchissement général (tous les 100 pas)
        P.plan(np.array((40.0, 150.0)), False)
        got = P.nearest_reachable(far, 20.0)
        assert (got is None) == blocked, (width, got)


def test_wounded_far_from_the_route_costs_nothing_and_near_it_weighs():
    P = planner_from(corridor(140.0))
    start, far = np.array((40.0, 150.0)), np.array((560.0, 150.0))
    P.plan(start, False)
    c0 = P.nearest_reachable(far, 20.0)[0]
    P.set_bodies([np.array((300.0, 150.0))])
    P.update(P.L, None)
    P._flush()
    P.plan(start, False)
    c1 = P.nearest_reachable(far, 20.0)[0]
    assert c1 > c0                                                   # il faut le contourner : coût plus grand
    assert c1 < 0.5 * 1e5                                            # mais pas infranchissable


def test_route_bodies_seen_are_walls_unseen_are_weights():
    from swarm_rescue.solutions.agent_slam.body import Body
    seen = SimpleNamespace(lost=False, at=lambda t: np.array((10.0, 10.0)))
    lost = SimpleNamespace(lost=True, at=lambda t: np.array((999.0, 999.0)))
    wl = [SimpleNamespace(pos=np.array((11.0, 9.0)), t=40, mine=seen, tag=None),       # ma piste, vue
          SimpleNamespace(pos=np.array((50.0, 50.0)), t=30, mine=lost, tag=None),      # ma piste, perdue de vue
          SimpleNamespace(pos=np.array((90.0, 90.0)), t=20, mine=None, tag=None),      # vu par un autre seulement
          SimpleNamespace(pos=np.array((120.0, 5.0)), t=10, mine=None, tag="relais"),  # posé exprès : un corps aussi
          SimpleNamespace(pos=np.array((300.0, 300.0)), t=5, mine=None, tag=None)]     # fantôme mis de côté
    stub = SimpleNamespace(banned=lambda p, t: bool(np.linalg.norm(np.asarray(p) - (300.0, 300.0)) < 40.0))
    hard, soft = Body._route_bodies(stub, wl, 100)
    assert [tuple(np.round(b[0]).astype(int)) for b in hard] == [(10, 10)]
    assert [tuple(np.round(b[0]).astype(int)) for b in soft] == [(50, 50), (90, 90), (120, 5)]


def test_unseen_wounded_weighs_the_route_but_never_closes_a_corridor():
    start, far = np.array((40.0, 150.0)), np.array((560.0, 150.0))
    for width in (50.0, 140.0):
        P = planner_from(corridor(width))
        P.plan(start, False)
        c0 = P.nearest_reachable(far, 20.0)[0]
        P.set_soft([np.array((300.0, 150.0))])
        P.update(P.L, None)
        P._flush()
        P.plan(start, False)
        got = P.nearest_reachable(far, 20.0)
        assert got is not None                                       # jamais fermé : il a pu partir, ou n'exister pas
        assert got[0] > c0 + 5.0                                     # mais le coût monte (tâches au-delà, route)
        P.set_soft([])                                               # il part : le coût revient
        P.update(P.L, None)
        P._flush()
        P.plan(start, False)
        assert abs(P.nearest_reachable(far, 20.0)[0] - c0) < 1e-6


def test_lane_width_sees_a_wounded_in_the_corridor():
    walls = corridor(90.0)                                          # deux drones de front en temps normal
    P = planner_from(walls)
    me = np.array((150.0, 150.0))
    assert avoid.width(P.occ, P.cell, np.array((300.0, 150.0)), np.array((0.0, 1.0))) >= avoid.LANE1
    P.set_bodies([np.array((300.0, 150.0))])
    P.update(P.L, None)
    assert avoid.width(P.occ, P.cell, np.array((300.0, 135.0)), np.array((0.0, 1.0))) < avoid.LANE1
    # le recul n'est pas barré pour autant : le blessé n'est pas un mur (cul-de-sac faux sinon)
    dist, out = avoid.lane_end(P.occ, P.cell, np.array((330.0, 150.0)), np.array((-1.0, 0.0)), P._mocc)
    assert out is not None


# ---------------------------------------------------------------------------------------------- A : priorité du porteur
import pytest


@pytest.fixture(autouse=True)
def _ant_on(monkeypatch):
    """La règle A est coupée par défaut (SLAM_ANT) : ces tests l'allument, les autres ne la voient pas."""
    monkeypatch.setattr(avoid, "ANT_ON", True)


def alcove_corridor(w_px=72.0, alcove_x=(280.0, 330.0), alcove_up=70.0):
    """Couloir horizontal de w_px (y centré sur 150) avec une niche au nord, large de 50 px et profonde de alcove_up."""
    walls = corridor(w_px)
    y1 = 150.0 + w_px / 2
    walls[int(alcove_x[0] / RES):int(alcove_x[1] / RES), int((y1 - 3) / RES):int((y1 + alcove_up) / RES)] = False
    return walls


def test_rank_seen_reads_only_sensors():
    carried = [np.array((126.0, 0.0))]
    assert avoid.rank_seen(np.array((100.0, 0.0)), np.array((1.0, 0.0)), carried) == avoid.P_CARRY
    assert avoid.rank_seen(np.array((900.0, 0.0)), np.array((1.0, 0.0)), carried) == avoid.P_MOVE
    assert avoid.rank_seen(np.array((900.0, 0.0)), np.array((0.0, 0.1)), carried) == avoid.P_REST
    assert avoid.P_CARRY > avoid.P_MOVE > avoid.P_REST


def test_empty_drone_yields_at_once_to_a_carrier_in_a_tight_corridor():
    P = planner_from(alcove_corridor())
    me, carrier = np.array((300.0, 150.0)), np.array((180.0, 150.0))          # 120 px : le porteur vient de l'ouest
    nav = nav_stub(P, me)
    nav.slam.tracker.carried_now = [carrier + np.array((26.0, 0.0))]
    tc = TrafficController()
    v = tc.step(nav, SimpleNamespace(t=50, carrying=False), np.array((-3.0, 0.0)), [(carrier, np.array((2.0, 0.0)))], True)
    assert tc.jam_n["A"] == 1 and tc.jam_n["E"] == 0           # tout de suite : pas après 15 pas de blocage
    assert v[0] > -0.5 or abs(v[1]) > 1.0                       # je ne continue pas vers lui
    assert tc.active


def test_no_yield_in_a_wide_room_or_when_the_carrier_is_behind():
    P = planner_from(box(600, 300))
    me = np.array((300.0, 150.0))
    nav = nav_stub(P, me)
    carrier = np.array((180.0, 150.0))
    nav.slam.tracker.carried_now = [carrier + np.array((26.0, 0.0))]
    tc = TrafficController()
    tc.step(nav, SimpleNamespace(t=50, carrying=False), np.array((-3.0, 0.0)), [(carrier, np.array((2.0, 0.0)))], True)
    assert tc.jam_n["A"] == 0                                   # salle : chacun à sa droite, personne ne recule
    P2 = planner_from(alcove_corridor())
    nav2 = nav_stub(P2, me)
    nav2.slam.tracker.carried_now = [carrier + np.array((26.0, 0.0))]
    tc2 = TrafficController()
    tc2.step(nav2, SimpleNamespace(t=50, carrying=False), np.array((3.0, 0.0)), [(carrier, np.array((2.0, 0.0)))], True)
    assert tc2.jam_n["A"] == 0                                  # il est derrière moi, nous allons dans le même sens
    ahead = np.array((420.0, 150.0))                            # il est DEVANT moi et va dans mon sens : je le suis
    nav2.slam.tracker.carried_now = [ahead + np.array((26.0, 0.0))]
    tc3 = TrafficController()
    tc3.step(nav2, SimpleNamespace(t=50, carrying=False), np.array((6.0, 0.0)), [(ahead, np.array((3.6, 0.0)))], True)
    assert tc3.jam_n["A"] == 0


def test_carrier_never_yields_to_an_empty_drone():
    P = planner_from(alcove_corridor())
    me, other = np.array((300.0, 150.0)), np.array((180.0, 150.0))
    nav = nav_stub(P, me)
    nav.slam.tracker.carried_now = [me + np.array((26.0, 0.0))]         # c'est moi qui porte
    tc = TrafficController()
    tc.step(nav, SimpleNamespace(t=50, carrying=True), np.array((-2.0, 0.0)), [(other, np.array((3.0, 0.0)))], True)
    assert tc.jam_n["A"] == 0


def test_idle_drone_steps_into_a_niche_for_a_carrier_but_not_in_open_space():
    P = planner_from(alcove_corridor())
    me, carrier = np.array((305.0, 150.0)), np.array((180.0, 150.0))
    nav = nav_stub(P, me)
    nav.slam.tracker.carried_now = [carrier + np.array((26.0, 0.0))]
    tc = TrafficController()
    f = SimpleNamespace(t=10, carrying=False)
    v = tc.rest_step(nav, f, [(carrier, np.array((3.0, 0.0)))])
    assert v is not None and tc.jam_n["R"] == 1 and v[1] > 0.5       # vers la niche (nord)
    nav.pos = nav.pos + np.array((0.0, 40.0))                         # rangé dans la niche : plus rien à faire tant qu'il passe
    assert tc.rest_step(nav, f, [(np.array((345.0, 150.0)), np.array((3.0, 0.0)))]) is None      # passé derrière moi
    assert not tc.active or tc.yield_ is None
    P2 = planner_from(box(600, 300))
    nav2 = nav_stub(P2, me)
    nav2.slam.tracker.carried_now = [carrier + np.array((26.0, 0.0))]
    assert TrafficController().rest_step(nav2, f, [(carrier, np.array((3.0, 0.0)))]) is None


def test_carrier_field_in_the_open_stops_the_approach_and_slides_aside():
    carrier, vq = np.array((250.0, 150.0)), np.array((2.5, 0.0))
    carried = [carrier + np.array((26.0, 0.0))]
    me, v = np.array((300.0, 150.0)), np.array((-4.0, 0.0))                  # je vais droit sur lui, il vient droit sur moi
    out = avoid.carrier_field(me, v, [(carrier, vq)], carried)
    assert out[0] > -0.1                                                     # plus d'avance vers lui (51 px : sous YR_STOP)
    assert abs(out[1]) > 0.5                                                 # et je glisse de côté
    out2 = avoid.carrier_field(me, v, [(carrier, np.array((0.0, 0.0)))], carried)   # lui arrêté sur ma route : pareil
    assert out2[0] > -0.1
    far = avoid.carrier_field(me, v, [(carrier - np.array((100.0, 0.0)), vq)], carried)
    assert np.allclose(far, v)                                               # hors de portée
    ahead, behind = (np.array((380.0, 150.0)), np.array((3.0, 0.0))), (np.array((250.0, 150.0)), np.array((-3.0, 0.0)))
    assert np.allclose(avoid.carrier_field(me, np.array((5.0, 0.0)), [ahead], [ahead[0] + 26.0]), (5.0, 0.0))   # je le suis
    assert np.allclose(avoid.carrier_field(me, np.array((5.0, 0.0)), [behind], [behind[0] + 26.0]), (5.0, 0.0))  # derrière
    other = [(carrier, vq)]
    assert np.allclose(avoid.carrier_field(me, v, other, [np.array((900.0, 900.0))]), v)   # il ne porte pas : rien


def test_carrier_field_is_for_empty_drones_only():
    P = planner_from(box(600, 300))
    me, carrier = np.array((300.0, 150.0)), np.array((250.0, 150.0))
    nav = nav_stub(P, me)
    nav.slam.tracker.carried_now = [carrier + np.array((26.0, 0.0))]
    others = [(carrier, np.array((3.0, 0.0)))]
    f_full, f_empty = SimpleNamespace(t=50, carrying=True), SimpleNamespace(t=50, carrying=False)
    v_carry = TrafficController().step(nav, f_full, np.array((-3.0, 0.0)), others, True)
    assert np.allclose(v_carry, TrafficController()._step(nav, f_full, np.array((-3.0, 0.0)), others, True))   # inchangé
    v_empty = TrafficController().step(nav, f_empty, np.array((-3.0, 0.0)), others, True)
    assert abs(v_empty[1]) > 0.5                                             # le drone à vide, lui, s'écarte


def test_carrier_field_clears_the_file_for_a_carrier_catching_up_from_behind():
    me, v = np.array((300.0, 150.0)), np.array((1.0, 0.0))                   # je crawle vers l'est
    carrier, vq = np.array((240.0, 152.0)), np.array((3.0, 0.0))             # il me rattrape dans ma file
    out = avoid.carrier_field(me, v, [(carrier, vq)], [carrier + np.array((26.0, 0.0))])
    assert out[0] == v[0] and abs(out[1]) > 1.0                              # je ne freine pas, je libère la file
    wide = avoid.carrier_field(me, v, [(carrier + np.array((0.0, 40.0)), vq)], [carrier + np.array((26.0, 40.0))])
    assert np.allclose(wide, v)                                              # déjà hors de ma file : rien
    slow = avoid.carrier_field(me, v, [(carrier, np.array((-1.0, 0.0)))], [carrier])
    assert np.allclose(slow, v)                                              # il s'éloigne : rien


def test_idle_drone_makes_room_for_a_carrier_stopped_right_behind_it():
    P = planner_from(alcove_corridor())
    me, carrier = np.array((305.0, 150.0), float), np.array((250.0, 150.0))
    nav = nav_stub(P, me)
    nav.slam.tracker.carried_now = [carrier + np.array((26.0, 0.0))]
    tc = TrafficController()
    v = tc.rest_step(nav, SimpleNamespace(t=10, carrying=False), [(carrier, np.zeros(2))])   # arrêté : B l'a stoppé derrière moi
    assert v is not None and tc.jam_n["R"] == 1 and v[1] > 0.5                # sans cela : chacun attend l'autre
    far = np.array((150.0, 150.0))
    assert TrafficController().rest_step(nav, SimpleNamespace(t=10, carrying=False), [(far, np.zeros(2))]) is None
