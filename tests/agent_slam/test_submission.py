"""Ce que joue la soumission : agent_slam, au temps réel ; l'ancien agent reste là (à garder, Alexandre, 24/12/2026)."""
from types import SimpleNamespace

from swarm_rescue.solutions.agent_slam.drone import SlamDrone
from swarm_rescue.solutions.drone import SwarmDrone
from swarm_rescue.solutions.my_drone_eval import MyDroneEval


def _budget(cls):
    d = SimpleNamespace(size_area=(800, 600), BRAIN=None, USE_WALLTIME=cls.USE_WALLTIME, _t_limit=5000,
                        _wall_limit=1000, identifier=0)
    return SlamDrone._make_brain(d).budget


def test_submission_plays_agent_slam_and_keeps_the_old_agent():
    assert issubclass(MyDroneEval, SlamDrone)
    assert SwarmDrone.__module__ == "swarm_rescue.solutions.drone"


def test_submission_watches_real_time_but_benches_do_not(monkeypatch):
    monkeypatch.delenv("SLAM_WALLTIME", raising=False)
    assert _budget(MyDroneEval).use_walltime and _budget(MyDroneEval).wall_limit == 1000
    assert not _budget(SlamDrone).use_walltime


def test_a_dead_drone_stops_computing():
    """Mort, `control` n'est plus appelé mais `define_message_for_all` l'est encore : une seule lecture de trop."""
    n = []
    d = SimpleNamespace(_brain=SimpleNamespace(sense=lambda f, got: n.append(1)), _frame=None, _t=5, _ms_sense=0.0,
                        _read_frame=lambda: SimpleNamespace(comm_ok=False), communicator_is_disabled=lambda: True)
    for _ in range(4):
        SlamDrone.define_message_for_all(d)
    assert len(n) == 1
