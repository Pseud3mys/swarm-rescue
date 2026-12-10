"""Seul fichier de agent_slam qui touche au simulateur : capteurs -> Frame -> Brain -> commande."""
from __future__ import annotations

import numpy as np

from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract

from .brain import Brain
from .slam import Frame

N_SEM = 35


def _kind(entity_type) -> int:
    name = str(getattr(entity_type, "name", entity_type)).upper()
    return 1 if "WOUND" in name else 2 if "RESCUE" in name else 3 if "DRONE" in name else 0


class SlamDrone(DroneAbstract):
    def __init__(self, identifier=None, misc_data=None, **kwargs):
        super().__init__(identifier=identifier, misc_data=misc_data, **kwargs)
        self._brain = None
        self._t = 0
        self._last_cmd = (0.0, 0.0, 0.0)
        self._t_limit = getattr(misc_data, "max_timestep_limit", None)

    def define_message_for_all(self):
        return None

    def control(self):
        if self._brain is None:
            self._brain = Brain(self.size_area, t_limit=self._t_limit)
        sem = np.zeros((N_SEM, 4), np.float32)
        for i, d in enumerate((self.semantic_values() or [])[:N_SEM]):
            sem[i] = (_kind(d.entity_type), d.distance, d.angle, float(bool(d.grasped)))
        g, c = self.measured_gps_position(), self.measured_compass_angle()
        frame = Frame(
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
        )
        self._t += 1
        fwd, lat, rot, grasp = self._brain.step(frame)
        self._last_cmd = (fwd, lat, rot)
        return {"forward": fwd, "lateral": lat, "rotation": rot, "grasper": grasp}
