"""Recalage sur la carte d'un autre drone, sans GPS (slam_comm.cross_link) : incertitude juste selon les murs, et pose
corrigée. Plus les deux défauts réparés avec lui : seuil des boucles et longueur mesurée par l'odomètre."""
import math

import numpy as np

from swarm_rescue.solutions.agent_slam.config import Params
from swarm_rescue.solutions.agent_slam.net import Item
from swarm_rescue.solutions.agent_slam.predict import PoseEKF
from swarm_rescue.solutions.agent_slam.slam import Slam

ANGLES = np.linspace(-math.pi, math.pi, 181)


def _scan(x, y, walls):
    """Distance au premier mur ; walls = segments (x0, y0, x1, y1) parallèles aux axes."""
    r = np.full(len(ANGLES), 300.0)
    for i, a in enumerate(ANGLES):
        c, s = math.cos(a), math.sin(a)
        for x0, y0, x1, y1 in walls:
            if x0 == x1 and abs(c) > 1e-9:
                d = (x0 - x) / c
                ok = y0 <= y + d * s <= y1
            elif y0 == y1 and abs(s) > 1e-9:
                d = (y0 - y) / s
                ok = x0 <= x + d * c <= x1
            else:
                continue
            if ok and 0 < d < r[i]:
                r[i] = d
    return r


COULOIR = [(-900, -60, 900, -60), (-900, 60, 900, 60)]
PIECE = [(-120, -100, 130, -100), (-120, 110, 130, 110), (-120, -100, -120, 110), (130, -100, 130, 110)]


def _slam(walls, dx=0.0):
    """Un drone qui a vu les murs depuis quelques points, et se croit décalé de dx."""
    s = Slam((1700, 1100), Params())
    for k, x in enumerate(range(-40, 41, 10)):
        s.submaps.insert(k, x + dx, 0.0, 0.0, _scan(x, 0.0, walls), ANGLES, None)
    sm = s.submaps.all[0]
    pose = np.array(sm.anchor, float)
    sm.node = s.graph.add_node(0, pose, pose)
    s.submaps.reference().field.get(s.submaps.reference().grid)
    return s


def _link(walls, dx):
    a, b = _slam(walls), _slam(walls, dx)
    a.submaps.all[0].pos_var = 16.0
    b.pos_var = 400.0
    sub = next(o for o in a.comm_out(10, neighbors=True) if o[1][0] == "sub")
    b.comm_in(Item(0, "carte", sub[1], 1, sub[2], 10))
    return b, b.cross_link(20)


def test_room_corrects_pose():
    b, ok = _link(PIECE, 18.0)
    assert ok
    node, tgt, info = b.graph.priors[0]
    assert abs(tgt[0] - (b.graph.nodes[node].x[0] - 18.0)) < 3.0 and abs(tgt[1]) < 3.0
    assert b.pos_var < 100.0                          # je me sais mieux placé
    assert math.sqrt(np.linalg.inv(info)[0, 0]) < 9.0


def test_uncertainty_follows_walls():
    """Deux murs parallèles : précis en travers, flou dans l'axe. Aucune règle propre aux couloirs."""
    b, ok = _link(COULOIR, 0.0)
    assert ok
    C = np.linalg.inv(b.graph.priors[0][2])
    assert math.sqrt(C[0, 0]) > 2.0 * math.sqrt(C[1, 1])


def test_no_link_with_gps_or_from_worse_drone():
    a, b = _slam(PIECE), _slam(PIECE)
    sub = next(o for o in a.comm_out(10, neighbors=True) if o[1][0] == "sub")
    b.comm_in(Item(0, "carte", sub[1], 1, sub[2], 10))        # qualité inconnue : jamais utilisée
    b.pos_var = 400.0
    assert not b.cross_link(20)
    b.remote[(0, 0)]["pos_var"] = 16.0
    b.pos_var = b.p.pos_var_gps
    assert not b.cross_link(40)


def test_loop_threshold_above_floor():
    """Le seuil d'une boucle se compare à l'incertitude sans son plancher : sinon aucune n'est jamais acceptée."""
    s = _slam(PIECE)
    sm = s.submaps.all[0]
    s.submaps.all = [sm] + [sm] * 5
    sm.finished = True
    s._loop_submaps.append(sm)
    k = s.graph.add_node(100, np.zeros(3), np.array((5.0, 0.0, 0.0)))
    r = _scan(0.0, 0.0, PIECE)
    pts = np.stack((r * np.cos(ANGLES), r * np.sin(ANGLES)), 1)[:-1]
    assert s._try_loop(k, pts)


def test_odometer_length_unbiased():
    """Angle bruité de 8° à chaque pas : la longueur parcourue reste juste."""
    p = Params()
    ekf = PoseEKF(p)
    ekf.update_gps(np.zeros(2), 0.0)
    rng = np.random.default_rng(0)
    for _ in range(4000):
        ekf.predict((4.0, rng.normal(0.0, p.odom_sigma_alpha), 0.0), False, False, (4.0 * (1 - p.drag) / p.accel_per_cmd, 0.0))
        ekf.x[2] = 0.0
    assert abs(ekf.x[0] / 16000.0 - 1.0) < 0.004


def test_own_matching_does_not_hold_back_in_corridor():
    """Dans un couloir, le recalage du scan ne ramène pas en arrière un drone que l'odomètre a vu avancer ; en travers,
    il le recale toujours."""
    for walls, garde in ((COULOIR, True), (PIECE, False)):
        s = _slam(walls)
        s.submaps.all[1:] = []
        e = s.ekf
        e.update_gps(np.zeros(2), 0.0)
        e.x[:3] = (12.0, 6.0, 0.0)
        e.P[:2, :2] = 9.0 * np.eye(2)
        r = _scan(0.0, 0.0, walls)
        pts = np.stack((r * np.cos(ANGLES), r * np.sin(ANGLES)), 1)[(r < 290) & (r > 20)][::2]
        assert s._frontend(pts, False)
        assert e.x[1] < 4.0
        assert (e.x[0] > 10.0) == garde
