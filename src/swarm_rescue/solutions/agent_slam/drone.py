"""Seul fichier de agent_slam qui touche au simulateur : capteurs -> Frame -> agent (body.py) -> commande.

Ordre d'un pas dans le simulateur (docs/radio.md, § 2) : define_message_for_all de tous, puis control de tous. Le
SLAM se fait donc dans define_message_for_all, pour que le paquet parte avec la pose du pas ; le cerveau et la
commande dans control. Les capteurs donnent les mêmes valeurs dans les deux.

Cerveau : variable d'environnement SLAM_BRAIN (brains/__init__.py), sinon celui par défaut.
"""
from __future__ import annotations

import os
import time

import numpy as np

from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract

from . import brains
from .body import Body
from .slam import Frame

N_SEM = 35


def _kind(entity_type) -> int:
    name = str(getattr(entity_type, "name", entity_type)).upper()
    return 1 if "WOUND" in name else 2 if "RESCUE" in name else 3 if "DRONE" in name else 0


class SlamDrone(DroneAbstract):
    BRAIN = os.environ.get("SLAM_BRAIN") or None
    USE_WALLTIME = None               # fin de partie au temps réel : None = SLAM_WALLTIME (bancs) ; MyDroneEval : True

    def __init__(self, identifier=None, misc_data=None, **kwargs):
        super().__init__(identifier=identifier, misc_data=misc_data, **kwargs)
        self._brain = None
        self._t = 0
        self._frame = None
        self._last_cmd = (0.0, 0.0, 0.0)
        self._t_limit = getattr(misc_data, "max_timestep_limit", None)
        self._wall_limit = getattr(misc_data, "max_walltime_limit", None)
        self.ms: list = []            # ms de calcul de l'agent par pas (les deux moitiés), pour les bancs
        self._ms_sense = 0.0

    def _make_brain(self):
        return Body(self.size_area, brains.make(self.BRAIN), t_limit=self._t_limit, me=int(self.identifier or 0),
                    wall_limit=self._wall_limit, use_walltime=self.USE_WALLTIME)

    def _read_frame(self) -> Frame:
        sem = np.zeros((N_SEM, 4), np.float32)
        for i, d in enumerate((self.semantic_values() or [])[:N_SEM]):
            sem[i] = (_kind(d.entity_type), d.distance, d.angle, float(bool(d.grasped)))
        g, c = self.measured_gps_position(), self.measured_compass_angle()
        return Frame(
            t=self._t,
            odom=None if self.odometer_is_disabled() else np.array(self.odometer_values(), float),
            gps=None if g is None else np.array(g, float),
            compass=None if c is None else float(c),
            lidar=None if self.lidar_is_disabled() else np.array(self.lidar_values(), float),
            angles=np.array(self.lidar_rays_angles(), float),
            sem=sem,
            carrying=len(self.grasped_wounded_persons()) > 0,
            last_cmd=self._last_cmd,
            comm_ok=not self.communicator_is_disabled(),
            in_return=bool(getattr(self, "is_inside_return_area", False)),
            wall_s=getattr(self, "elapsed_walltime", None),
        )

    def define_message_for_all(self):
        if self._brain is None or not hasattr(self._brain, "sense"):
            return None                                   # premier pas : l'agent naît dans control
        if self._frame is not None:                       # control n'a pas été appelé au pas précédent : je suis mort
            return None                                   # (is_dead n'est pas dans PARTICIPANT_API ; santé non nulle
                                                          # pour un mort de KillZone)
        t0 = time.perf_counter()
        self._frame = self._read_frame()
        got = [m for _, m in self.communicator.received_messages] if not self.communicator_is_disabled() else []
        self._brain.sense(self._frame, got)
        pk = self._brain.radio_out(self._t) if self._frame.comm_ok and hasattr(self._brain, "radio_out") else None
        self._ms_sense = 1e3 * (time.perf_counter() - t0)
        return pk

    def control(self):
        t0 = time.perf_counter()
        if self._brain is None:
            self._brain = self._make_brain()
        f = self._frame if self._frame is not None and self._frame.t == self._t else self._read_frame()
        self._frame = None
        self._t += 1
        fwd, lat, rot, grasp = self._brain.step(f)
        self._last_cmd = (fwd, lat, rot)
        self.ms.append(self._ms_sense + 1e3 * (time.perf_counter() - t0))
        self._ms_sense = 0.0
        def clip(v):                                        # le simulateur refuse |commande| > 1 (même d'un arrondi)
            return float(min(max(v, -1.0), 1.0))
        return {"forward": clip(fwd), "lateral": clip(lat), "rotation": clip(rot), "grasper": grasp}
