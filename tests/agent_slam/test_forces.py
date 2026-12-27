"""Forces entre drones et murs vus (agent_slam/forces.py) : particules qui glissent, priorité par la force de route."""
import math

import numpy as np

from swarm_rescue.solutions.agent_slam import forces as F
from swarm_rescue.solutions.agent_slam.base import Navigator
from swarm_rescue.solutions.agent_slam.config import CARRIER_LEVER, DRONE_R, WOUNDED_R
from swarm_rescue.solutions.agent_slam.motion import safety, wall_faces
from swarm_rescue.solutions.agent_slam.pilots import face_motion, lane, turn_err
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


def test_the_one_behind_brakes_in_time():
    """M02 : en convoi, celui de devant s'arrête ; celui de derrière freinait à l'écart seul, trop tard, et le touchait."""
    P, V = np.array((-90.0, 0.0)), np.array((4.0, 0.0))
    for _ in range(60):
        v, _, _ = F.glide(4.0 * E, V, 1.0, _disks(P, 1, False), [[_disks((0, 0), 1, False), np.zeros(2)]], _walls(56.0, P))
        dv = v - V
        V = V + dv * min(1.0, 0.55 / max(float(np.linalg.norm(dv)), 1e-9))
        P = P + V
        assert float(np.linalg.norm(P)) > 2 * DRONE_R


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
        B = F.bend(B, shift, E)
        dv = v - V
        V = V + dv * min(1.0, 0.18 / max(float(np.linalg.norm(dv)), 1e-9))
        P = P + V
        if P[0] > 60.0:
            break
    assert P[0] > 60.0 and t < 300


def test_the_bend_is_bounded_and_forgotten():
    b = np.zeros(2)
    for _ in range(100):
        b = F.bend(b, np.array((0.0, 1.0)), E)
    assert abs(b[1] - F.BEND_MAX) < 1e-6
    for _ in range(300):
        b = F.bend(b, None, E)
    assert np.linalg.norm(b) < 0.5


def test_the_bend_is_sideways_only():
    """Au tournant, l'écart pris le long du mur précédent tombe ; l'écart de côté reste."""
    b = F.bend(np.array((-20.0, 8.0)), np.zeros(2), E)
    assert np.allclose(b, (0.0, 8.0))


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
        B = F.bend(B, shift, way)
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
    hidden = nav._forces(f, nav.pose, np.zeros(2), want, r < 150.0, True)[0]       # rayons sur le centre : pas un mur
    assert abs(hidden[1]) < 1e-9


def _corridor(width, carrying, n=140):
    """Un drone seul, tout droit dans un couloir, lidar bruité comme dans le jeu. -> vitesse moyenne une fois lancé."""
    rng = np.random.default_rng(0)
    ang = np.linspace(-math.pi, math.pi, 181)
    nav = Navigator((4000, 800), controller="pilotes")
    p, v, out = np.array((-900.0, 0.0)), np.zeros(2), []
    path = np.array(((-900.0, 0.0), (900.0, 0.0)))
    s = np.sin(ang)
    for t in range(1, n):
        with np.errstate(divide="ignore"):
            r = np.where(s > 1e-3, (width / 2 - p[1]) / s, np.where(s < -1e-3, (-width / 2 - p[1]) / s, np.inf))
        r = np.minimum(r, 300.0) + rng.normal(0.0, 2.5, 181)
        nav.pose, nav.pos, nav.path = Pose(p[0], p[1], 0.0, v[0], v[1]), p.copy(), path
        f = Frame(t=t, odom=None, gps=None, compass=None, lidar=r, angles=ang, sem=None, carrying=carrying,
                  last_cmd=(0.0, 0.0, 0.0))
        u = nav.guard(f, *nav.command(f), 0.0)[:2]
        v = 0.95 * v + (0.18 if carrying else 0.55) * np.array(u)
        p = p + v
        assert abs(p[1]) < width / 2 - DRONE_R + 1.0
        out.append(v[0])
    return float(np.mean(out[60:]))


def test_a_lone_drone_runs_at_full_speed_in_a_corridor():
    """Les rayons rasants d'un mur longé ne sont pas des obstacles devant (avant : 8,0 px/pas sur 11 dans 84 px)."""
    assert _corridor(84.0, False) > 10.0


def test_a_passage_as_wide_as_the_drone_does_not_take_the_thrust():
    """Couloir du haut de F01 : le bruit d'un rayon ne doit pas faire corriger de côté sans arrêt (avant : 5,8)."""
    assert _corridor(44.0, False) > 7.0


def test_a_wall_is_one_straight_line_and_its_tip_is_not():
    rng = np.random.default_rng(1)
    x = np.linspace(-60.0, 140.0, 80)
    faces = wall_faces(np.column_stack((x, 21.0 + rng.normal(0.0, 2.5, 80))), 95.0)
    assert len(faces) == 1
    n, dist, on = faces[0]
    assert n[1] > 0.99 and abs(dist - 21.0) < 1.0 and on.sum() > 70
    x = np.linspace(40.0, 140.0, 40)                       # le mur commence plus loin : pas de face à côté de moi
    assert wall_faces(np.column_stack((x, 21.0 + rng.normal(0.0, 2.5, 40))), 95.0) == []


def test_what_a_wall_refuses_goes_to_the_way_forward():
    """La poussée demandée vers le mur est retirée avant de borner la commande : l'avance garde le reste."""
    ang = np.linspace(-math.pi, math.pi, 181)
    with np.errstate(divide="ignore"):
        r = np.minimum(np.where(np.sin(ang) > 1e-3, 18.0 / np.sin(ang), np.inf), 300.0)
    u = safety(np.array((0.9, 4.0)), np.array((3.0, 0.0)), r, ang, None, True)
    assert u[0] > 0.8 and u[1] < 0.5


def _rays(p, walls, ang):
    """Distances lidar exactes depuis p, murs = segments."""
    D, r = np.column_stack((np.cos(ang), np.sin(ang))), np.full(len(ang), 300.0)
    for a, b in walls:
        e, w = np.subtract(b, a), np.subtract(a, p)
        with np.errstate(divide="ignore", invalid="ignore"):
            den = D[:, 0] * e[1] - D[:, 1] * e[0]
            t, s = (w[0] * e[1] - w[1] * e[0]) / den, (w[0] * D[:, 1] - w[1] * D[:, 0]) / den
        ok = (t > 0) & (s >= 0) & (s <= 1) & (t < r)
        r[ok] = t[ok]
    return r


def _enter(start, bias, bend, seed, n=150):
    """Couloir de 43 px au bout d'un mur : le drone part de l'autre côté du mur, position fausse de `bias`, route écartée
    de `bend`. -> pas où il est 100 px dans le couloir, ou None."""
    walls = [((-120, 43), (400, 43)), ((0, 0), (400, 0)), ((0, 0), (0, -6)), ((0, -6), (400, -6)), ((-120, 43), (-120, -200))]
    rng, ang = np.random.default_rng(seed), np.linspace(-math.pi, math.pi, 181)
    nav = Navigator((4000, 1600), controller="pilotes")
    nav.bend = np.array(bend, float)
    p, v = np.array(start, float), np.zeros(2)
    for t in range(1, n):
        q = p + bias
        if t % 5 == 1:                                      # la route repart de ma position, comme en partie
            way = [(-26, -20), (-24, 12), (-8, 21), (300, 21)]
            if q[1] > 2:
                way = way[2:] if q[0] < -8 else [(q[0] + 4, 21), (300, 21)]
            elif q[0] < -20:
                way = way[1:]
            nav.path = np.array([q] + way, float)
        r = np.minimum(_rays(p, walls, ang), 300.0) + rng.normal(0.0, 2.5, len(ang))
        nav.pose, nav.pos = Pose(q[0], q[1], 0.0, v[0], v[1]), q.copy()
        f = Frame(t=t, odom=None, gps=None, compass=None, lidar=r, angles=ang, sem=None, carrying=False, last_cmd=(0.0, 0.0, 0.0))
        v = 0.95 * v + 0.55 * np.array(nav.guard(f, *nav.command(f), 0.0)[:2])
        p = p + v
        if p[0] > 100.0 and p[1] > 0.0:
            return t
    return None


def test_the_lane_leaves_out_the_way_back_to_it():
    """Le raccord de ma position vers la voie, refait à chaque calcul, n'est pas la route ; un vrai bout de route, si."""
    assert np.allclose(lane([(0, 10), (4, 0), (100, 0)]), [(0, 0), (4, 0), (100, 0)])
    corner = [(0, 60), (4, 0), (100, 0)]
    assert np.allclose(lane(corner), corner)


def test_a_drone_enters_a_narrow_corridor_round_the_end_of_a_wall():
    """F01 graine 7 : 500 pas perdus à l'entrée du couloir du haut. L'écart, gardé après le tournant, croyait le drone
    déjà de l'autre côté du mur. Même parti d'un écart de cette taille, il entre sans détour."""
    for start in ((18, -34), (40, -30), (-40, -80)):
        for bias in ((0, 0), (0, 5), (5, 5)):
            for bend in ((0, 0), (0, -20), (-20, -30)):
                t = _enter(start, bias, bend, seed=1)
                assert t is not None, (start, bias, bend)


def _toward_wall(room, v, theta=0.0):
    """Force d'un mur droit à `room` px devant moi, qui avance vers lui à `v` px/pas."""
    y = np.linspace(-60.0, 60.0, 41)
    W, _ = F.wall_push([(np.zeros(2), DRONE_R)], np.column_stack((np.full(len(y), room), y)), theta, (v, 0.0))
    return -float(W[0])


def test_i_brake_in_time_before_a_wall():
    """F01, couloir de droite : à l'écart seul, la force du mur venait dans les derniers pas. Lancé vers le mur, je la
    sens plus loin ; le long de lui, ou en m'en éloignant, rien ne change."""
    assert _toward_wall(28.0, 0.0) == 0.0 and _toward_wall(28.0, -4.0) == 0.0
    assert _toward_wall(28.0, 4.0) > 0.5
    y = np.linspace(-60.0, 60.0, 41)
    W, _ = F.wall_push([(np.zeros(2), DRONE_R)], np.column_stack((np.full(len(y), 28.0), y)), 0.0, (0.0, 8.0))
    assert np.allclose(W, 0.0)


def test_the_corners_of_my_body_count():
    """De biais, mes coins dépassent : le même mur me repousse plus fort."""
    assert F.body_reach(np.array((1.0, 0.0)), 0.0) == DRONE_R < 16.0 < F.body_reach(np.array((1.0, 0.0)), math.pi / 4)
    assert _toward_wall(20.0, 0.0, math.pi / 4) > 1.4 * _toward_wall(20.0, 0.0, 0.0)


def test_no_half_turn_without_a_wounded_to_take():
    """Une route qui repart en arrière ne fait pas tourner un drone seul ; pour prendre un blessé, le nez mène."""
    assert abs(face_motion((-3.0, 0.0), 0.0, nose=False)) < 1e-6
    assert abs(face_motion((-3.0, 0.0), 0.0)) > 0.5
    for a in np.linspace(-math.pi, math.pi, 50):
        assert abs(turn_err(a, 0.3, nose=False)) <= math.pi / 4 + 1e-9


# ------------------------------------------------------------------ file (forces.follow)
def _lane(starts, want, stop=(), n=400, width=90.0, y=-16.0):
    """Drones à vide dans un couloir, tous vers la droite. want : vitesse voulue ; stop : {drone: pas où il s'arrête pour de bon}.
    -> positions (n, drones, 2)."""
    P, V, H, stop = [np.array(p, float) for p in starts], [np.zeros(2) for _ in starts], [], dict(stop)
    for t in range(n):
        new = []
        for i, p in enumerate(P):
            w = want[i] if t < stop.get(i, n) else 0.0
            others = [[_disks(P[j], 1.0, False), V[j]] for j in range(len(P)) if j != i]
            v = np.array((w, 0.1 * (y - p[1]) if w else 0.0))
            if w:
                v = F.follow(v, p, np.array(((p[0], y), (p[0] + 400.0, y))), others)
            v, _, _ = F.glide(v, V[i], F.drive("explore" if w else "repos"), _disks(p, 1.0, False), others, _walls(width, p),
                              E if w else None)
            dv = v - V[i]
            new.append(V[i] + dv * min(1.0, 0.5 / max(float(np.linalg.norm(dv)), 1e-9)))
        V = new
        P = [p + v for p, v in zip(P, V)]
        H.append(np.array(P))
    return np.array(H)


def test_file_keeps_room_to_stop_and_order():
    """Trois drones qui se suivent : l'ordre reste, chacun à la distance où il peut s'arrêter si celui de devant meurt."""
    x = _lane([(0, -16), (45, -16), (-45, -16)], [8.0, 5.0, 8.0], n=250)[:, :, 0]
    gap = min((x[120:, 1] - x[120:, 0]).min(), (x[120:, 0] - x[120:, 2]).min())
    assert gap > 5.0 * F.FILE_T + 5.0 ** 2 / 1.1 + DRONE_R           # réaction, freinage, et mon corps devant lui


def test_file_side_by_side_only_one_gives_way():
    """Côte à côte (M02 graine 4, deux morts à 45 px) : un seul ralentit, d'un côté comme de l'autre."""
    for lat in (45.0, -45.0):
        x = _lane([(0, -lat / 2), (5, lat / 2)], [6.0, 6.0], n=200, width=120.0, y=0.0)[-1, :, 0]
        assert abs(x[0] - x[1]) > 80.0 and x.max() > 1100.0


def test_file_never_waits_behind_a_stopped_drone():
    """L'ancienne file attendait derrière un garé. Ici : la tête s'arrête, ou deux drones sont garés sur ma voie, je passe."""
    x = _lane([(0, -16), (90, -16)], [8.0, 6.0], {1: 80})[:, :, 0]
    assert (x[:, 0] > x[:, 1] + 30.0).any() and np.diff(x[60:, 0]).min() > 1.0
    x = _lane([(0, -16), (400, -16), (440, -16)], [8.0, 0.0, 0.0], {1: 0, 2: 0})[-1, :, 0]
    assert x[0] > 2500.0


def test_file_ignores_slow_oncoming_and_off_route():
    v, path = 8.0 * E, np.array(((0.0, 0.0), (300.0, 0.0)))
    for q, vo in (((60, 0), (0, 0)), ((60, 0), (1.7, 0)), ((60, 0), (-6, 0)), ((60, 60), (6, 0)), ((-60, 0), (6, 0))):
        assert np.allclose(F.follow(v, np.zeros(2), path, [[_disks(q, 1.0, False), np.array(vo, float)]]), v)
    carrier = [[_disks((60, 0), 1.0, True), 3.0 * E]]                # un porteur : à vide je le double, porteur je le suis
    assert np.allclose(F.follow(v, np.zeros(2), path, carrier), v)
    assert F.follow(3.5 * E, np.zeros(2), path, carrier, F.ACC_CARRY)[0] < 3.0
    slow = F.follow(v, np.zeros(2), path, [[_disks((60, 0), 1.0, False), np.array((6.0, 0.0))]])
    assert 3.0 - 1e-6 <= slow[0] < 6.0                              # jamais moins de la moitié de sa vitesse


def test_file_follows_the_route_around_a_corner():
    """Il a déjà tourné : ma route dit qu'il est devant moi, pas ma marche."""
    path = np.array(((0.0, 0.0), (50.0, 0.0), (50.0, 200.0)))
    v = F.follow(8.0 * E, np.zeros(2), path, [[_disks((50, 40), 1.0, False), np.array((0.0, 6.0))]])
    assert v[0] < 6.0


def test_file_sees_a_drone_joining_from_the_side():
    """M02 graine 4 : deux drones se rejoignent de biais devant la zone mortelle. Encore loin de ma route, il y sera bientôt."""
    path = np.array(((0.0, 0.0), (300.0, 0.0)))
    joins = [[_disks((55, 65), 1.0, False), np.array((6.0, -3.0))]]
    leaves = [[_disks((55, 65), 1.0, False), np.array((6.0, 3.0))]]
    assert F.follow(6.5 * E, np.zeros(2), path, joins)[0] < 6.0
    assert np.allclose(F.follow(6.5 * E, np.zeros(2), path, leaves), 6.5 * E)
