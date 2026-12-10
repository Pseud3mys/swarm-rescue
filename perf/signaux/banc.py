"""Banc d'essai des signaux sans radio : boucle de simulation sans fenêtre et drones scriptés.

Chaque drone de test reçoit un « script » (objet avec une méthode step(d) -> commande) qui ne lit que les capteurs
autorisés (GPS, boussole, odomètre, lidar, sémantique) : la vérité terrain ne sert qu'au banc pour juger le résultat.

    from banc import Banc, ScriptDrone, goto
"""
from __future__ import annotations

import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.join(ROOT, "perf"))

import numpy as np  # noqa: E402

from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract  # noqa: E402
from swarm_rescue.simulation.elements.normal_wall import NormalWall  # noqa: E402
from swarm_rescue.simulation.elements.rescue_center import RescueCenter  # noqa: E402
from swarm_rescue.simulation.elements.sensor_disablers import NoComZone  # noqa: E402
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson  # noqa: E402
from swarm_rescue.simulation.gui_map.closed_playground import ClosedPlayground  # noqa: E402

_WIN = None


def _window():
    """Une seule fenêtre cachée pour tous les bancs (la fenêtre 1 x 1 créée par défaut plante sous Windows)."""
    global _WIN
    if _WIN is None:
        import arcade
        _WIN = arcade.Window(width=400, height=300, visible=False)
    return _WIN


IDLE = {"forward": 0.0, "lateral": 0.0, "rotation": 0.0, "grasper": 0}


class ScriptDrone(DroneAbstract):
    """Drone piloté par self.script (None : immobile). Pas de radio : define_message_for_all renvoie None."""

    script = None

    def define_message_for_all(self):
        return None

    def control(self):
        if self.script is None:
            return dict(IDLE)
        return self.script.step(self)


def pose(d):
    """(x, y, cap) mesurés (GPS + boussole)."""
    p = d.measured_gps_position()
    return float(p[0]), float(p[1]), float(d.measured_compass_angle())


def goto(d, target, speed=1.0, grasp=0, face=None, tol=4.0):
    """Commande vers target (monde) : P sur la position dans le repère du drone, cap tourné vers face (angle monde)
    si donné. Renvoie (commande, distance)."""
    x, y, th = pose(d)
    dx, dy = target[0] - x, target[1] - y
    dist = math.hypot(dx, dy)
    c, s = math.cos(-th), math.sin(-th)
    fx, fy = c * dx - s * dy, s * dx + c * dy
    g = min(1.0, dist / 40.0) * speed
    n = max(math.hypot(fx, fy), 1e-6)
    fwd, lat = (fx / n * g, fy / n * g) if dist > tol else (0.0, 0.0)
    rot = 0.0
    if face is not None:
        e = (face - th + math.pi) % (2 * math.pi) - math.pi
        rot = max(-1.0, min(1.0, 2.0 * e))
    return {"forward": fwd, "lateral": lat, "rotation": rot, "grasper": grasp}, dist


def brake(d, grasp=0):
    """Freine (vitesse mesurée -> commande opposée)."""
    v = d.measured_velocity()
    _, _, th = pose(d)
    c, s = math.cos(-th), math.sin(-th)
    fx, fy = c * v[0] - s * v[1], s * v[0] + c * v[1]
    return {"forward": float(np.clip(-fx / 3.0, -1, 1)), "lateral": float(np.clip(-fy / 3.0, -1, 1)),
            "rotation": 0.0, "grasper": grasp}


class Banc:
    """Arène fermée sans radio nulle part (une zone sans communication la couvre), murs donnés en segments,
    blessés, drones scriptés."""

    def __init__(self, size=(800, 500), walls=(), wounded=(), drones=(), rescue=None, nocom=True, seed=7):
        self.pg = ClosedPlayground(size=size, seed=seed, window=_window())
        if rescue is not None:
            (w, h), (cx, cy) = rescue
            self.rescue = RescueCenter(size=(w, h))
            self.pg.add(self.rescue, ((cx, cy), 0))
        else:
            self.rescue = None
        for a, b in walls:
            wall = NormalWall(pos_start=a, pos_end=b)
            self.pg.add(wall, wall.wall_coordinates)
        if nocom:
            self.nocom = NoComZone(size=size)
            self.pg.add(self.nocom, ((0, 0), 0))
        self.wounded = []
        for xy in wounded:
            wp = WoundedPerson(rescue_center=self.rescue)
            self.pg.add(wp, (tuple(xy), 0))
            self.wounded.append(wp)
        self.drones = []
        for i, (xy, th) in enumerate(drones):
            d = ScriptDrone(identifier=i)
            self.pg.add(d, (tuple(xy), th))
            self.drones.append(d)
        self.t = 0
        self.pg.step()                                     # premier pas : capteurs remplis
        self.t = 1

    def step(self, n=1, on_step=None):
        for _ in range(n):
            cmds = {}
            for d in self.drones:
                if d.is_dead:
                    cmds[d] = {}
                    continue
                d.elapsed_timestep = self.t
                with d.participant_code():
                    cmds[d] = d.control()
            self.pg.step(all_commands=cmds)
            self.t += 1
            if on_step is not None:
                on_step(self)

    def truth(self, d):
        p = d.true_position()
        return float(p[0]), float(p[1])

    def close(self):
        self.pg.close_window()


def box(x0, y0, x1, y1):
    """Quatre segments d'un rectangle."""
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
