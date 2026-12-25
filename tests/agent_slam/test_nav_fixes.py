"""Étape 2 (docs/AUDIT_UNIFICATION_AGENT_SLAM.md § 10) : correctifs conduite, route et trafic."""
import math
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam import avoid
from swarm_rescue.solutions.agent_slam.brains.enchere import EnchereBrain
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


def test_explore_mission_never_stops_behind_a_wall():
    """Couloir ouvert à l'ouest seulement, point à explorer au fond : la route entre dans le couloir au lieu de s'arrêter
    au plus près derrière le mur, d'où le drone ne voit rien (F01 graine 2)."""
    walls = box(1500, 480)
    walls[int(150 / RES):, int(378 / RES):int(390 / RES)] = True    # couloir y > 390, entrée x < 150
    P = planner_from(walls)
    P.plan(np.array((1300.0, 200.0)), False)
    ends = []

    class Body:
        blacklist = []

        def set_mission(self, kind, target, radius=60.0, sight=False):
            found = P.nearest_reachable(target, radius, sight=sight)
            if found is not None:
                ends.append(P.center(*found[1]))
            return found is not None

    EnchereBrain.execute_task(SimpleNamespace(), Body(), 0, ("f", 0, np.array((1300.0, 420.0))), None)
    assert ends and ends[0][1] > 390.0


# ---------------------------------------------------------------------------------------------- trafic
def test_follow_file_stays_behind_slower_leader():
    pos, want = np.zeros(2), np.array((3.0, 0.0))
    leader = (np.array((40.0, 0.0)), np.array((1.0, 0.0)), None, 0)     # devant, dans ma file, plus lent
    v, who = avoid.follow_file(pos, want, [leader], t=0)
    assert who is not None and 0.0 <= v[0] < want[0]
    side = (np.array((40.0, 80.0)), np.array((1.0, 0.0)), None, 0)      # hors de ma file : aucun effet
    v, who = avoid.follow_file(pos, want, [side], t=0)
    assert who is None and np.allclose(v, want)
