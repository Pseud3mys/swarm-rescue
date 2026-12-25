"""Forces entre drones et murs vus (agent_slam/forces.py) : particules qui glissent, priorité par la force de route."""
import math

import numpy as np

from swarm_rescue.solutions.agent_slam import forces as F
from swarm_rescue.solutions.agent_slam.base import Navigator
from swarm_rescue.solutions.agent_slam.config import CARRIER_LEVER, DRONE_R, WOUNDED_R
from swarm_rescue.solutions.agent_slam.slam import Frame, Pose

E = np.array((1.0, 0.0))


def _disks(pos, sens, carry):
    pos = np.asarray(pos, float)
    return [(pos, DRONE_R)] + ([(pos + CARRIER_LEVER * sens * E, WOUNDED_R)] if carry else [])


def _walls(w, pos):
    x = np.arange(pos[0] - 60, pos[0] + 60, 4.0)
    return np.vstack([np.column_stack((x, np.full(len(x), s * w / 2))) for s in (-1, 1)])


def _meet(a, b, width, n=400, y=(0.0, 0.0)):
    """Deux drones face à face dans un couloir ; a, b : rôles. -> (pas de passage de chacun ou None, écart le plus petit)."""
    P = [np.array((-100.0, y[0])), np.array((100.0, y[1]))]
    V, S, roles = [np.zeros(2), np.zeros(2)], (1.0, -1.0), (a, b)
    done, gap = [None, None], 1e9
    for t in range(n):
        D = [_disks(P[i], S[i], roles[i] == "porteur") for i in (0, 1)]
        gap = min(gap, min(float(np.linalg.norm(p - q)) - r - s for p, r in D[0] for q, s in D[1]))
        new = []
        for i in (0, 1):
            vmax = 3.4 if roles[i] == "porteur" else 8.0
            v, _, _ = F.glide(E * S[i] * vmax, V[i], F.drive(roles[i]), D[i], [[D[1 - i], V[1 - i]]], _walls(width, P[i]))
            dv = v - V[i]
            m = float(np.linalg.norm(dv))
            new.append(V[i] + dv * min(1.0, (0.18 if roles[i] == "porteur" else 0.5) / max(m, 1e-9)))
        for i in (0, 1):
            V[i] = new[i]
            P[i] = P[i] + V[i]
            if done[i] is None and P[i][0] * S[i] > 100.0:
                done[i] = t
        if None not in done:
            break
    return done, gap


def test_equal_forces_head_on_slide_past_each_other():
    done, gap = _meet("explore", "explore", 84.0)
    assert None not in done and max(done) < 100 and gap > -2.0


def test_two_carriers_head_on_slide_past_each_other():
    done, gap = _meet("porteur", "porteur", 90.0)
    assert None not in done and gap > -2.0


def test_both_turn_the_same_way_around_the_contact():
    a, _, _ = F.glide(3 * E, np.zeros(2), 1.0, _disks((0, 0), 1, False), [[_disks((38, 0), -1, False), np.zeros(2)]])
    b, _, _ = F.glide(-3 * E, np.zeros(2), 1.0, _disks((38, 0), -1, False), [[_disks((0, 0), 1, False), np.zeros(2)]])
    assert a[1] < -0.3 and b[1] > 0.3                      # chacun à sa droite


def test_the_weaker_one_backs_up_the_stronger_one_goes_on():
    """Écart où un porteur avance encore : l'explorateur en face recule, sans savoir qui il a devant lui."""
    gap = 5.0
    me, other = _disks((0, 0), 1, False), [(np.array((2 * DRONE_R + gap, 0.0)), DRONE_R)]
    v = {k: F.glide(3 * E, np.zeros(2), F.drive(k), me, [[other, np.zeros(2)]])[0][0] for k in ("explore", "blesse", "porteur")}
    assert v["explore"] < 0 < v["porteur"] and v["explore"] < v["blesse"] < v["porteur"]


def test_priority_order_and_nearest_carrier_first():
    d = [F.drive(k) for k in ("repos", "explore", "blesse", "porteur", "binome")]
    assert d == sorted(d) and len(set(d)) == len(d)
    assert F.drive("porteur", 50.0) > F.drive("porteur", 600.0) >= F.drive("porteur")
    assert F.drive("explore", 50.0) == F.drive("explore")


def test_behind_a_slower_drone_i_do_not_push():
    v, _, _ = F.glide(8 * E, 2 * E, 1.0, _disks((0, 0), 1, False), [[_disks((36, 0), 1, False), 2 * E]])
    assert v[0] < 2.5


def test_parked_neighbours_do_not_move_and_a_passer_pushes_a_parked_drone():
    me = _disks((0, 0), 1, False)
    v, _, _ = F.glide(np.zeros(2), np.zeros(2), F.drive("repos"), me, [[[(np.array((40.0, 0.0)), DRONE_R)], np.zeros(2)]])
    assert np.allclose(v, 0.0)
    v, _, _ = F.glide(np.zeros(2), np.zeros(2), F.drive("repos"), me, [[[(np.array((34.0, 0.0)), DRONE_R)], -E]])
    assert v[0] < -0.5


def test_a_seen_wall_deflects_a_wrong_route():
    """Position fausse : la route entre dans le vrai mur. La marche suit le mur et s'en écarte, elle ne s'arrête pas."""
    want = 3.4 * np.array((math.cos(-0.7), math.sin(-0.7)))
    x = np.arange(-60.0, 60.0, 4.0)
    wall = np.column_stack((x, np.full(len(x), -16.0)))
    v, _, _ = F.glide(want, np.zeros(2), F.drive("porteur"), _disks((0, 0), 1, False), [], wall)
    assert v[0] > 1.0 and v[1] >= 0.0


def test_far_from_everything_nothing_changes():
    want = np.array((5.0, 1.0))
    v, lost, _ = F.glide(want, want, 1.0, _disks((0, 0), 1, False), [[_disks((0, 90), 1, False), 5 * E]], _walls(120.0, (0, 0)))
    assert np.allclose(v, want) and lost == 0.0


def test_a_carried_wounded_rounds_the_tip_of_a_wall():
    """F03 graine 7 : le blessé bute au bout d'un mur que la route (position fausse) traverse au bord. Il en fait le tour."""
    tip = np.array([(x, y) for x in np.arange(0.0, 32.0, 4.0) for y in (-2.0, 2.0)])
    P, V, B = np.array((-120.0, 0.0)), np.zeros(2), np.zeros(2)
    for t in range(400):
        want = np.array((3.4, 0.25 * (B[1] - P[1])))
        near = tip[np.linalg.norm(tip - P, axis=1) < 80.0]
        v, _, shift = F.glide(want, V, F.drive("porteur"), _disks(P, 1, True), [], near, E)
        B = F.bend(B, shift)
        dv = v - V
        V = V + dv * min(1.0, 0.18 / max(float(np.linalg.norm(dv)), 1e-9))
        P = P + V
        if P[0] > 60.0:
            break
    assert P[0] > 60.0 and t < 300


def test_the_bend_is_bounded_and_forgotten():
    b = np.zeros(2)
    for _ in range(100):
        b = F.bend(b, np.array((0.0, 1.0)))
    assert abs(b[1] - F.BEND_MAX) < 1e-6
    for _ in range(300):
        b = F.bend(b, None)
    assert np.linalg.norm(b) < 0.5


def test_a_wrong_route_beside_a_wall_still_advances():
    """F03 graine 2 : la route, calculée 25 px trop bas, vise le mur en biais. Le porteur longe le vrai mur."""
    rng = np.random.default_rng(0)
    P, V, B, mem = np.array((0.0, 30.0)), np.zeros(2), np.zeros(2), []
    for _ in range(200):
        way = np.array((40.0, 1.0 - (P[1] - B[1])))         # vers ma voie (25 px trop bas), 40 px plus loin
        way = way / np.linalg.norm(way)
        x = np.arange(P[0] - 60.0, P[0] + 60.0, 4.0)
        mem = (mem + [np.column_stack((x, rng.normal(0.0, 2.5, len(x))))])[-5:]
        v, _, shift = F.glide(3.4 * way, V, F.drive("porteur"), _disks(P, -1, True), [], np.vstack(mem), way)
        B = F.bend(B, shift)
        dv = v - V
        V = V + dv * min(1.0, 0.18 / max(float(np.linalg.norm(dv)), 1e-9))
        P = P + V
        assert P[1] > DRONE_R
    assert P[0] > 400.0


def test_a_carrier_on_its_route_feels_the_seen_walls():
    """Le porteur passe toujours les rayons du centre de secours à ignorer (même vides) : les murs doivent rester vus."""
    ang = np.linspace(-math.pi, math.pi, 181)
    with np.errstate(divide="ignore"):
        r = np.where(np.sin(ang) > 1e-3, 18.0 / np.sin(ang), np.inf)       # un mur à 18 px à ma gauche
    nav = Navigator((800, 600), controller="pilotes")
    nav.pose, nav.pos = Pose(0.0, 0.0, 0.0, 0.0, 0.0), np.zeros(2)
    nav.path = np.array(((0.0, 0.0), (300.0, 0.0)))
    f = Frame(t=10, odom=None, gps=None, compass=None, lidar=np.minimum(r, 300.0), angles=ang, sem=None, carrying=True,
              last_cmd=(0.0, 0.0, 0.0))
    want = np.array((3.0, 0.0))
    seen = nav._forces(f, nav.pose, np.zeros(2), want, np.zeros(181, bool), True)[0]
    assert seen[1] < -0.5
    nav._walls = []
    hidden = nav._forces(f, nav.pose, np.zeros(2), want, r < 150.0, True)[0]       # rayons sur le centre : pas un mur
    assert abs(hidden[1]) < 1e-9
