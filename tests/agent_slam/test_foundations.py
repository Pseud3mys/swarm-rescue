"""Étape 1 (docs/AUDIT_UNIFICATION_AGENT_SLAM.md § 10) : table physique unique, Pose 100 % monde, clip [-1, 1]."""
import math

import numpy as np
import pytest

from swarm_rescue.solutions.agent_slam import config, control, curve, motion, pilots, route
from swarm_rescue.solutions.agent_slam.base import Navigator
from swarm_rescue.solutions.agent_slam.schema import Pose
from swarm_rescue.solutions.agent_slam.slam import Frame, Slam


def test_physics_table_single_source():
    assert config.ACC_CARRY == 0.18 and config.V_MAX_CARRY == 3.6
    for mod in (motion, pilots, curve, control):
        assert mod.ACC == config.ACC and mod.ACC_CARRY == config.ACC_CARRY and mod.DRAG == config.DRAG
        assert mod.V_MAX == config.V_MAX and mod.V_MAX_CARRY == config.V_MAX_CARRY
    assert motion.BODY == route.BODY == config.DRONE_R
    assert route.BODY_R == config.WOUNDED_R
    assert pilots.SAFE == control.SAFE == curve.SAFE == config.SAFE_R == config.DRONE_R + 4.0
    p = config.Params()
    assert (p.accel_per_cmd, p.accel_per_cmd_carry, p.drag, p.robot_radius) == (
        config.ACC, config.ACC_CARRY, config.DRAG, config.DRONE_R)


class _FixedEKF:
    """Filtre figé : pose locale et vitesse locale connues."""
    initialized = True
    stats = {"odo_shock": 0, "rot_shock": 0, "rot_drift": 0}

    def __init__(self, pose):
        self._pose = pose

    def predict(self, *a, **k):
        pass

    def update_gps(self, *a, **k):
        pass

    def update_compass(self, *a, **k):
        pass

    def pose(self):
        return self._pose


def test_slam_step_returns_world_velocity():
    s = Slam((800, 600))
    loc = Pose(10.0, -5.0, 0.3, 4.0, 1.0, np.eye(3) * 0.01, True)
    s.ekf = _FixedEKF(loc)
    s._last_node_t = s._last_opt_t = s._last_loop_t = 100        # ni nœud, ni optimisation ce pas
    a = 0.7
    s.T_gl = np.array((3.0, 2.0, a))
    f = Frame(t=100, odom=np.zeros(3), gps=np.array((10.0, -5.0)), compass=0.3, lidar=None,
              angles=np.zeros(181), sem=None, carrying=False, last_cmd=(0.0, 0.0, 0.0))
    out = s.step(f)
    # ancienne formule de base.py (rotation par T_gl[2] côté appelant)
    vx = math.cos(a) * loc.vx - math.sin(a) * loc.vy
    vy = math.sin(a) * loc.vx + math.cos(a) * loc.vy
    assert out.vx == pytest.approx(vx, abs=1e-12) and out.vy == pytest.approx(vy, abs=1e-12)
    assert out.theta == pytest.approx(0.3 + a)


def _nav(controller):
    nav = Navigator((800, 600), controller=controller)
    nav.pose = Pose(0.0, 0.0, math.radians(45.0), 10.5, 3.0)
    nav.pos = np.array((0.0, 0.0))
    nav.path = np.array(((0.0, 0.0), (60.0, 80.0), (200.0, 80.0)))
    nav.gap = nav.avoid = False
    return nav


def _frame(rng):
    ang = np.linspace(-math.pi, math.pi, 181)
    return Frame(t=10, odom=None, gps=None, compass=None, lidar=rng.uniform(25.0, 300.0, 181), angles=ang,
                 sem=None, carrying=False, last_cmd=(0.0, 0.0, 0.0))


@pytest.mark.parametrize("controller", ["pilotes", "ancien", "courbe", "mpc"])
def test_command_clipped_for_every_controller(controller):
    rng = np.random.default_rng(0)
    nav = _nav(controller)
    for _ in range(10):
        th = rng.uniform(-math.pi, math.pi)
        nav.pose = Pose(0.0, 0.0, th, *rng.uniform(-11.0, 11.0, 2))
        fwd, lat = nav.command(_frame(rng))
        assert abs(fwd) <= 1.0 and abs(lat) <= 1.0


def test_command_clip_wraps_inner_output(monkeypatch):
    nav = _nav("mpc")
    monkeypatch.setattr(nav, "_command", lambda f, want=None, ignore=None, file=True: (1.0000004, -1.3))
    assert nav.command(None) == (1.0, -1.0)
