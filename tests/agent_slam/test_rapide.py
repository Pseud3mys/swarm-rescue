"""Banc rapide (perf/slam/rapide.py) : ses rayons donnent les mesures du simulateur, et la partie se déroule."""
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "perf"), os.path.join(ROOT, "perf", "slam")]


@pytest.fixture
def loop(monkeypatch):
    monkeypatch.setenv("SWARM_RESCUE_ALLOW_TRUE_STATE", "1")
    from rapide import Boucle

    from swarm_rescue.maps.map_medium_02 import MapMedium02
    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.solutions.agent_slam.drone import SlamDrone
    try:
        m = MapMedium02(drone_type=SlamDrone, zones_config=(ZoneType.NO_COM_ZONE,), seed=3)
    except Exception as e:                                # machine sans contexte OpenGL
        pytest.skip(f"pas de fenêtre : {e}")
    b = Boucle(m, 25)
    yield b
    b.pg.window.close()


def test_rays_match_the_simulator(loop):
    rays = loop.pg._ray_compute
    rays.real._use_shader = False                         # le calcul de référence du simulateur (numpy)
    mine, gap, uid = rays.update_sensors, [], []

    def both():
        rays.real.update_sensors()
        ref = [s._hitpoints.copy() for s in rays.sensors]
        mine()
        for s, h in zip(rays.sensors, ref):
            gap.append(np.abs(s._hitpoints[:, 9] - h[:, 9]))
            uid.append(s._hitpoints[:, 8] == h[:, 8])

    rays.update_sensors = both
    loop.run()
    gap, uid = np.concatenate(gap), np.concatenate(uid)
    assert len(gap) > 20 * len(loop.drones) * (181 + 35)
    assert (gap > 3.0).mean() < 0.03                      # il reste des rayons qui frôlent un bras de drone
    assert uid.mean() > 0.97


def test_the_round_ends_and_drones_move(loop):
    p0 = [d.true_position().copy() for d in loop.drones]
    loop.run()
    assert loop._terminate
    assert max(np.linalg.norm(d.true_position() - p) for d, p in zip(loop.drones, p0)) > 20.0
