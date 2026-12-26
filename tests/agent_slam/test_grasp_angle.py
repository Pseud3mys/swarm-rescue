"""Saisie d'un blessé (handling.Hand) : l'angle du blessé tenu."""
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam.handling import Hand


def test_held_angle_is_the_ray_that_closed_the_grasper_not_the_lagging_track():
    """La piste met le blessé 0,8 rad à gauche ; les rayons qui ont fermé la pince le voyaient droit devant."""
    nav = SimpleNamespace(pos=np.zeros(2), pose=SimpleNamespace(theta=0.3), load=None)
    h = Hand(nav)
    h.track = SimpleNamespace(at=lambda t: 28.0 * np.array((np.cos(1.1), np.sin(1.1))))
    h._ray = (99, 0.35)
    h._grasped(SimpleNamespace(t=100))
    assert abs(h.off - 0.05) < 1e-6
    h._ray = (60, 0.35)                                     # rayon trop vieux : la piste
    h._grasped(SimpleNamespace(t=100))
    assert abs(h.off - 0.8) < 1e-6
