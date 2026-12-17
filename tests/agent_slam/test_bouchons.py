"""perf/slam/bouchons.py : bouchon lu dans une boîte noire construite à la main (sans simulation)."""
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "perf", "slam"))

import bouchons  # noqa: E402


def _write(path, steps=80):
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(dict(type="tete", carte="X", graine=1)) + "\n")
        for t in range(steps):
            moving = t < 20                                  # D0 porteur avance 20 pas puis bute
            x0 = -100.0 + 3.0 * min(t, 20)
            dr = [[0, x0, 0.0, 0.0, False, 40, True],      # porteur, blessé 16 px devant lui
                  [1, -10.0, 0.0, 3.14, False, 40, False],  # à vide, arrêté en face, veut avancer
                  [2, 400.0, 0.0, 0.0, False, 40, False]]   # loin, libre
            wo = [[x0 + 16.0, 0.0, True]]
            ag = {"0": dict(k="rescue", b="wounded", g=[-500, 0], tr=[3.0, 3.0 if moving else 0.0, 1.0, 1.0,
                                                                         "" if moving else "B", [-10.0, 0.0]]),
                  "1": dict(k="explore", b="explore", g=[-500, 0], tr=[5.0, 5.0, 1.0, 1.0, "", None]),
                  "2": dict(k="idle", b="idle", g=None, tr=[0.0, 0.0, 0.0, 0.0, "", None])}
            f.write(json.dumps(dict(t=t, dr=dr, wo=wo, ag=ag)) + "\n")


def test_face_to_face_with_carrier_is_a_jam(tmp_path):
    p = str(tmp_path / "x.bb.jsonl")
    _write(p)
    R = bouchons.analyse(p)
    eps = [e for e in R["episodes"] if e["len"] >= 15]
    assert len(eps) == 1
    e = eps[0]
    assert set(e["slow"]) == {0, 1}                          # D2, loin et sans envie d'avancer : hors bouchon
    assert e["links"][(0, 1)] > 0 and e["links"][(1, 0)] > 0  # face à face : chacun bloque l'autre
    assert R["c_dw"] > 0                                     # D1 contre le blessé porté de D0 : contact sans pv
    assert e["cause_c"]["B"] > 0                             # le porteur est retenu par la règle B
    assert e["cause_e"]["poussée"] > 0                       # D1 commande plein, au contact, n'avance pas


# ---------------------------------------------------------------------------------- règle Q « file » (avoid.follow_file)
import numpy as np  # noqa: E402

from swarm_rescue.solutions.agent_slam.avoid import follow_file  # noqa: E402


def test_file_follows_a_slow_drone_going_my_way():
    want = np.array((3.0, 0.0))
    out, who = follow_file(np.zeros(2), want, [((50.0, 0.0), (0.5, 0.0), None, -10 ** 9)], t=100)
    assert who is not None and np.linalg.norm(out) < 1.0


def test_file_ignores_head_on_and_unknown_stopped():
    want = np.array((3.0, 0.0))
    for v, h in (((-2.0, 0.0), None), ((0.0, 0.0), None), ((0.0, 0.0), (-1.0, 0.0))):
        out, who = follow_file(np.zeros(2), want, [((40.0, 0.0), v, h, 90)], t=100)
        assert who is None and np.allclose(out, want)


def test_file_queues_behind_a_stopped_drone_that_was_going_my_way():
    want = np.array((3.0, 0.0))
    out, who = follow_file(np.zeros(2), want, [((40.0, 0.0), (0.0, 0.0), (1.0, 0.0), 90)], t=100)
    assert who is not None and np.linalg.norm(out) < 0.1
    out, who = follow_file(np.zeros(2), want, [((40.0, 0.0), (0.0, 0.0), (1.0, 0.0), 90)], t=1000)   # trop vieux
    assert who is None


def test_file_trusts_remembered_heading_when_leader_is_pushed_or_turning(monkeypatch):
    import swarm_rescue.solutions.agent_slam.avoid as A
    monkeypatch.setattr(A, "LEAD_V", 0.8)                 # essai SLAM_LEAD_V=0.8
    """Porteur coincé qui tourne sur place (vitesse vue de travers, < 0,8) : on reste en file derrière lui."""
    want = np.array((3.0, 0.0))
    out, who = follow_file(np.zeros(2), want, [((40.0, 0.0), (0.0, 0.6), (1.0, 0.0), 90)], t=100)
    assert who is not None and np.linalg.norm(out) < 0.5


def test_give_way_does_not_overtake_in_a_one_drone_passage(monkeypatch):
    import swarm_rescue.solutions.agent_slam.avoid as A
    monkeypatch.setattr(A, "GW_NARROW", True)            # essai SLAM_GW_NARROW=1
    from swarm_rescue.solutions.agent_slam.avoid import give_way
    want = np.array((3.0, 0.0))
    narrow = lambda p: 20.0                               # noqa: E731 : couloir à un drone partout
    out = give_way(np.zeros(2), want, want, [((10.0, 5.0), (0.0, 0.0))], narrow)
    assert abs(out[1]) < 0.5 and out[0] < 3.0           # pas d'écart de côté pour passer, freine


def test_file_side_by_side_does_not_deadlock(monkeypatch):
    import swarm_rescue.solutions.agent_slam.avoid as A
    monkeypatch.setattr(A, "BEHIND_D", 12.0)             # essai SLAM_BEHIND_D=12
    """Deux drones arrêtés côte à côte, même sens retenu : au plus un des deux attend l'autre."""
    a, b = np.zeros(2), np.array((8.0, 20.0))
    h = (1.0, 0.0)
    _, wa = follow_file(a, np.array((3.0, 1.5)), [(b, (0.0, 0.0), h, 90)], t=100)
    _, wb = follow_file(b, np.array((3.0, -1.5)), [(a, (0.0, 0.0), h, 90)], t=100)
    assert wa is None or wb is None
