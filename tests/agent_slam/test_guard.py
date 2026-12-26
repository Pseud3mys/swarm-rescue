"""Dernier frein (agent_slam/guard.py) : vraie forme du drone, rotation et portage compris."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from swarm_rescue.solutions.agent_slam import guard as G
from swarm_rescue.solutions.agent_slam.base import Navigator
from swarm_rescue.solutions.agent_slam.schema import Pose
from swarm_rescue.solutions.agent_slam.slam import Frame
from swarm_rescue.solutions.agent_slam.tracks import DRONE

A = np.linspace(-math.pi, math.pi, 181)


def _rays(walls, p, th, rng, noise=2.5):
    D, r = np.column_stack((np.cos(A + th), np.sin(A + th))), np.full(len(A), 300.0)
    for a, b in walls:
        e, w = np.subtract(b, a), np.subtract(a, p)
        with np.errstate(divide="ignore", invalid="ignore"):
            den = D[:, 0] * e[1] - D[:, 1] * e[0]
            t, s = (w[0] * e[1] - w[1] * e[0]) / den, (w[0] * D[:, 1] - w[1] * D[:, 0]) / den
        ok = (t > 0) & (s >= 0) & (s <= 1) & (t < r)
        r[ok] = t[ok]
    return r + rng.normal(0.0, noise, len(A))


def _gap(walls, p, th):
    """Écart vrai entre le corps du drone et les murs (négatif : choc)."""
    c, s = math.cos(th), math.sin(th)
    R = np.array(((c, s), (-s, c)))
    k = np.linspace(0.0, 1.0, 600)[:, None]
    return min(float(G.contacts((np.array(a) + k * np.subtract(b, a) - p) @ R.T)[2].min()) for a, b in walls)


def _warm(walls, p, v, th, rng):
    """Scans des pas d'avant (t < 0), comme en partie : le frein ne juge pas sur un seul scan."""
    scans, R = G.Scans(), np.array(((math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))))
    for t in range(-G.PAST, 0):
        scans.step(t, _rays(walls, p + t * v, th, rng), A, np.ones(len(A), bool), R @ v, 0.0)
    return scans


def _drive(walls, p, v, th, cmd, carry=None, n=60, seed=0):
    """cmd : poussée (monde) et rotation demandées à chaque pas. -> (positions, vitesses, écart le plus petit)."""
    rng, p, v, w, P, V, gap = np.random.default_rng(seed), np.array(p, float), np.array(v, float), 0.0, [], [], 1e9
    wall = np.ones(len(A), bool)
    scans = _warm(walls, p, v, th, rng)
    for t in range(n):
        c, s = math.cos(th), math.sin(th)
        R = np.array(((c, s), (-s, c)))
        r = scans.step(t, _rays(walls, p, th, rng), A, wall, R @ v, w)
        u = G.guard((*(R @ np.array(cmd[:2], float)), cmd[2]), R @ v, r, A, w=w, carry=carry)
        assert math.hypot(u[0], u[1]) <= 1.0 + 1e-9 and abs(u[2]) <= 1.0
        c0, M = G.motion_model(R @ v, w, carry)
        x = c0 + M @ u
        v, w = R.T @ x[:2], x[2]
        p, th = p + v, th + w
        gap = min(gap, _gap(walls, p, th))
        P.append(p.copy())
        V.append(v.copy())
    return np.array(P), np.array(V), gap


WALL = [((-300, 0), (300, 0))]


def _tube(w):
    return WALL + [((-300, -w), (300, -w))]


@pytest.mark.parametrize("rot", [1.0, -1.0])
@pytest.mark.parametrize("heading", [0.0, math.pi / 2, math.pi])
def test_a_carrier_turning_next_to_a_wall_does_not_swing_into_it(rot, heading):
    """Avec un blessé tenu, tourner pousse le drone de côté : F01 pas 1138, F02 pas 2424, G01 pas 5725."""
    for seed in range(4):
        assert _drive(WALL, (0, -18.5), (0, 0), heading, (0, 0, rot), carry=0.0, seed=seed)[2] > 0.3


def test_turning_near_the_end_of_a_wall_does_not_swing_another_corner_into_it():
    """F01 graine 3 pas 2341 : seul mon point le plus proche du bout de mur était surveillé."""
    for seed in range(6):
        assert _drive([((-300, 0), (6, 0))], (1.5, -15.6), (-2.0, 0.6), 0.0, (1.0, 0.3, 1.0), seed=seed, n=12)[2] > 0.0


def test_without_the_guard_the_same_turn_hits_the_wall():
    p, v, th, w = np.array((0.0, -18.0)), np.zeros(2), 0.0, 0.0
    gap = 1e9
    for _ in range(30):
        c, s = math.cos(th), math.sin(th)
        R = np.array(((c, s), (-s, c)))
        c0, M = G.motion_model(R @ v, w, 0.0)
        x = c0 + M @ np.array((0.0, 0.0, -1.0))
        v, w = R.T @ x[:2], x[2]
        p, th = p + v, th + w
        gap = min(gap, _gap(WALL, p, th))
    assert gap < 0.0


@pytest.mark.parametrize("v, y, carry", [(10.5, -200.0, None), (4.0, -110.0, 0.0), (4.0, -110.0, math.pi)])
def test_full_thrust_at_a_wall_stops_short_of_it(v, y, carry):
    P, V, gap = _drive(WALL, (0, y), (0, v), 0.3, (0, 1, 0), carry=carry, n=90)
    assert 0.0 < gap < 5.0 and abs(V[-1][1]) < 0.5


def test_following_a_wall_costs_nothing():
    P, V, gap = _drive(WALL, (-280, -19), (10.5, 0), 0.0, (1, 0, 0), n=50)
    assert V[:, 0].min() > 10.0 and gap > 2.0


def test_the_push_a_wall_refuses_goes_to_the_way_forward():
    rng, p, v = np.random.default_rng(0), np.array((0.0, -16.0)), np.array((3.0, 0.0))
    r = _warm(WALL, p, v, 0.0, rng).step(0, _rays(WALL, p, 0.0, rng), A, np.ones(len(A), bool), v, 0.0)
    u = G.guard((0.9, 4.0, 0.0), (3.0, 0.0), r, A)
    assert u[0] > 0.8 and u[1] < 0.6


def test_narrow_passages_stay_open():
    assert _drive(_tube(39), (-280, -19.5), (5, 0), 0.0, (1, 0, 0), n=60)[1][30:, 0].mean() > 7.0
    P, V, gap = _drive(_tube(33), (-280, -16.5), (5, 0), 0.0, (1, 0.3, 0.1), n=60)       # de biais, 3 px de chaque côté
    assert V[30:, 0].mean() > 4.0 and gap > 0.0
    door = [((0, 22), (0, 300)), ((0, -22), (0, -300))]
    P, V, gap = _drive(door, (-150, 3), (8, 0), 0.0, (1, 0, 0), n=40)                    # une porte : pas de coup de frein
    assert V[:, 0].min() > 7.5 and gap > 2.0


@pytest.mark.parametrize("v, carry", [(1.7, -0.4), (4.5, None)])
def test_the_tip_of_a_wall_is_not_hit_when_the_way_grazes_it(v, carry):
    """F01 pas 655 : la marche frôle un bout de mur, et la poussée continue vers lui. Frôler n'est pas passer à côté."""
    tip = [((0, 0), (0, -160)), ((0, 0), (5, 0)), ((5, 0), (5, -160))]
    for k, deg in enumerate((-115, -130, -145, -160)):
        d = np.array((math.cos(math.radians(deg)), math.sin(math.radians(deg))))
        for off in (0, 12):
            p = np.array((2.5, 0.0)) - 45 * d + off * np.array((-d[1], d[0]))
            assert _drive(tip, p, d * v, math.radians(deg) + 0.4, (*d, 0.3), carry=carry, seed=2, n=30)[2] > 0.0


def test_the_corner_of_a_wall_is_not_flattened_by_a_line_across_its_two_faces():
    """F02 pas 924 : une seule droite ajustée sur les deux faces mettait la pointe 3 à 4 px trop loin."""
    corner, d = [((0, 0), (-160, 0)), ((0, 0), (0, -160))], np.array((0.53, -0.848))
    for seed in range(4):
        p = 11.3 * np.array((0.848, 0.53)) - 30.0 * d
        assert _drive(corner, p, 1.6 * d, math.radians(69), (*d, 0.0), carry=-0.4, seed=seed, n=28)[2] > 0.0


def test_the_tip_of_a_wall_is_measured_to_a_pixel():
    """F02 pas 3513, M02 pas 912 : au bruit d'un seul scan, le coin d'un mur est vu 2 px trop loin une fois sur trois."""
    tip = [((-21, 3), (-300, 3)), ((-21, 3), (-21, 20)), ((-21, 20), (-300, 20))]
    err = []
    for seed in range(40):
        rng, scans, v = np.random.default_rng(seed), G.Scans(), np.array((-1.0, 0.5))
        for t in range(6):                                 # j'arrive en tournant ; mon repère au pas 5 est celui du monde
            p, th = v * (t - 5), 0.05 * (t - 5)
            c, s = math.cos(th), math.sin(th)
            r = scans.step(t, _rays(tip, p, th, rng), A, np.ones(181, bool), np.array(((c, s), (-s, c))) @ v, 0.05)
        near = r < 100.0
        err.append(float(G.contacts(r[near, None] * np.stack((np.cos(A[near]), np.sin(A[near])), 1))[2].min()) - _gap(tip, p, th))
    assert -2.0 < np.mean(err) < 0.3 and np.std(err) < 1.0          # plutôt trop près que trop loin


def test_a_carrier_counts_the_braking_it_really_has():
    """Freiner de côté fait tourner le porteur, ce qui lui reprend un tiers de sa poussée (F01, dépose près du centre)."""
    c, v, w = 0.0, np.zeros(2), 0.0
    for _ in range(40):                                      # poussée tenue vers la droite, vitesse remise à zéro
        c0, M = G.motion_model((0.0, 0.0), w, c)
        x = c0 + M @ np.array((0.0, -1.0, 0.0))
        w = x[2]
    assert abs(-x[1] - G.stop_push(c)[1, 1]) < 0.01 and G.stop_push(c)[1, 1] < 0.7 * M[1, 1]


def test_the_command_found_is_really_the_best_one():
    """F01 pas 753 : le calcul s'arrêtait loin du but dans un cas serré sur dix, et laissait tourner contre un mur."""
    rng = np.random.default_rng(1)
    for _ in range(60):
        n = rng.uniform(-1, 1, (12, 3))
        b, x0 = rng.uniform(-0.6, 1.0, 12), rng.uniform(-3, 3, 3)
        rot = (min(x0[2], 0.0), max(x0[2], 0.0))

        def cost(x):
            return float((x - x0) @ (x - x0)) + G.HARD * float((np.maximum(n @ x - b, 0.0) ** 2).sum())
        x = G._solve(n, b, x0, rot, False)
        near = x + rng.normal(0.0, 1.0, (300, 3)) * rng.choice((0.003, 0.03, 0.3), (300, 1))
        near[:, 2] = np.clip(near[:, 2], *rot)
        assert cost(x) <= 1.02 * min(cost(y) for y in near) + 0.02


def test_nothing_near_leaves_the_command_alone():
    for r in (None, np.full(181, 300.0), np.full(181, np.nan)):
        assert np.allclose(G.guard((0.3, -0.4, 0.5), (8.0, 0.0), r, A), (0.3, -0.4, 0.5))
    assert np.allclose(G.guard((3.0, 4.0, 2.0), (0.0, 0.0), None, A), (0.6, 0.8, 1.0))


def _on(d, half=0.35):
    """Rayons sur un corps à d px devant moi."""
    r = np.full(181, 300.0)
    on = np.abs(A) < half
    r[on] = d
    return r, on


def test_a_drone_is_kept_at_a_distance_and_a_carried_wounded_only_not_pushed():
    r, on = _on(16.0)
    v = np.zeros((181, 2))
    assert G.guard((1.0, 0.0, 0.0), (0.0, 0.0), r, A, body=on, body_vel=v)[0] < 0.3
    assert G.guard((1.0, 0.0, 0.0), (1.5, 0.0), r, A, soft=on)[0] < 0.3
    r, on = _on(14.8)                                      # presque au contact : je recule du drone, pas du blessé
    assert G.guard((0.0, 0.0, 0.0), (0.0, 0.0), r, A, body=on, body_vel=v)[0] < -0.1
    assert abs(G.guard((0.0, 0.0, 0.0), (0.0, 0.0), r, A, soft=on)[0]) < 0.1
    assert G.guard((1.0, 0.0, 0.0), (0.0, 0.0), r, A, free=on)[0] == 1.0                  # un blessé au sol


@pytest.mark.parametrize("carry", [None, 0.0])
def test_a_drone_that_comes_does_not_push_me_into_a_wall(carry):
    """F03 pas 2083 et 2139 : un drone arrive de l'autre côté ; reculer devant lui menait dans le mur."""
    for seed in range(4):
        rng, scans = np.random.default_rng(seed), G.Scans()
        p, v, w, th, y = np.array((0.0, -18.0)), np.zeros(2), 0.0, 0.0, -70.0      # y : bord du drone, qui vient à 3 px/pas
        gap = 1e9
        for t in range(25):
            vy = 3.0 if p[1] - 13.0 - y > 4.0 else 0.0
            y += vy
            R = np.array(((math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))))
            other = _rays([((-12, y), (12, y))], p, th, rng)
            walls = _rays(WALL, p, th, rng)
            body = other < walls
            r = scans.step(t, np.minimum(other, walls), A, ~body, R @ v, w)
            u = G.guard((0.0, 0.0, 0.0), R @ v, r, A, body=body, body_vel=np.tile(R @ np.array((0.0, vy)), (len(A), 1)),
                        w=w, carry=carry)
            c0, M = G.motion_model(R @ v, w, carry)
            x = c0 + M @ u
            v, w = R.T @ x[:2], x[2]
            p, th = p + v, th + w
            gap = min(gap, _gap(WALL, p, th))
        assert gap > 0.5


def test_a_drone_moving_away_can_be_followed():
    r, on = _on(18.0)
    v = np.zeros((181, 2))
    slow = G.guard((1.0, 0.0, 0.0), (4.0, 0.0), r, A, body=on, body_vel=v)[0]
    v[on] = (4.0, 0.0)
    assert slow < -0.5 and G.guard((1.0, 0.0, 0.0), (4.0, 0.0), r, A, body=on, body_vel=v)[0] > 0.3


def test_a_carrier_that_follows_a_drone_keeps_room_to_stop():
    """M02 pas 1207 : le drone suivi s'arrête contre un mur, le porteur qui freine trois fois moins bien lui rentrait dedans."""
    for seed in range(4):
        rng, scans, x, v, front, vo = np.random.default_rng(seed), G.Scans(), 0.0, np.array((2.4, 0.0)), 24.0, 2.6
        w = 0.0
        for t in range(40):
            vo = max(vo - 0.56, 0.0) if t > 8 else vo
            front += vo
            r = _rays([((front, -12), (front, 12))], np.array((x, 0.0)), 0.0, rng)
            body = r < 200.0
            u = G.guard((1.0, 0.0, 0.0), v, scans.step(t, r, A, ~body, v, w), A, body=body,
                        body_vel=np.tile((vo, 0.0), (len(A), 1)), carry=0.0)
            c0, M = G.motion_model(v, 0.0, 0.0)
            v = np.array((float((c0 + M @ u)[0]), 0.0))
            x += v[0]
            assert front - x - 13.0 > 0.0


def test_the_body_is_the_one_of_the_simulator():
    from swarm_rescue.solutions.agent_slam.drone import SlamDrone
    shape = SlamDrone().base._pm_shapes[0]
    S = np.array([list(p) for p in shape.get_vertices()])
    a = np.linspace(-math.pi, math.pi, 73)
    N = np.stack((np.cos(a), np.sin(a)))
    assert np.abs((S @ N).max(0) - (G.BODY @ N).max(0)).max() < 0.7


def _grab(taking, seed, apart=27.0, n=60, solid=True):
    """L'aide arrive derrière un blessé porté qui avance à 2,4 px/pas ; son porteur est à `apart` px devant lui.
    solid=False : blessé ni solide ni vu au lidar, pour voir si le frein protège son porteur, tout près derrière.
    -> (distance la plus courte au blessé, écart le plus petit au porteur)."""
    rng, nav, x, v = np.random.default_rng(seed), Navigator((800, 600), controller="pilotes"), -60.0, 2.4
    best, room = 1e9, 1e9
    for t in range(n):
        W, C = np.array((2.4 * t, 0.0)), np.array((2.4 * t + apart, 0.0))
        r = np.full(len(A), 300.0)
        for q, rq in ((C, 13.0), (W, 12.0))[:2 if solid else 1]:   # le capteur voit les deux disques
            d = q[0] - x
            b2 = rq ** 2 - (d * np.sin(A)) ** 2
            on = (b2 > 0.0) & (np.cos(A) > 0.0)
            r[on] = np.minimum(r[on], d * np.cos(A[on]) - np.sqrt(b2[on]))
        r = r + rng.normal(0.0, 2.5, len(A))
        nav.pose, nav.pos = Pose(x, 0.0, 0.0, v, 0.0), np.array((x, 0.0))
        nav.slam.tracker.carried_now = [W + rng.normal(0.0, 1.5, 2)]
        seen = SimpleNamespace(kind=DRONE, lost=False, t=t, vel=np.array((2.4, 0.0)), at=lambda t, c=C: c)
        nav.slam.tracker.tracks = [seen]
        f = Frame(t=t, odom=np.zeros(3), gps=None, compass=None, lidar=r, angles=A, sem=None, carrying=False,
                  last_cmd=(0.0, 0.0, 0.0))
        want = (2.4 + 1.5 - 0.95 * v) / 0.56                     # comme Pair.help_step : 1,5 px/pas plus vite que lui
        v = 0.95 * v + 0.56 * nav.guard(f, want, 0.0, 0.0, W if taking else None)[0]
        x += v
        d = 2.4 * (t + 1) - x
        if solid and d < 25.0:                                             # contact : il me porte
            x, v = 2.4 * (t + 1) - 25.0, min(v, 2.4)
        best, room = min(best, d), min(room, 2.4 * (t + 1) + apart - x - 26.0)
    return best, room


def test_a_helper_touches_the_wounded_it_is_taking_but_not_its_carrier():
    """F02 graine 2 : l'aide restait à 36-39 px du blessé porté, la pince ne se fermait jamais."""
    assert min(_grab(False, s)[0] for s in range(4)) > 27.0
    for s in range(4):
        assert _grab(True, s)[0] < 26.0
        assert _grab(True, s, solid=False)[1] > 0.0              # le porteur, lui, compte toujours
