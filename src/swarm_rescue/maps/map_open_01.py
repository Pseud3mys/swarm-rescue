"""Carte ouverte (sans murs intérieurs), 28 blessés, zone sans radio à l'ouest et zone mortelle au nord-est.

Reconstruite à partir d'une capture de la page des résultats de la compétition (carte « without difficult zones » et
« with a No Communication zone and a Kill Zone ») : échelle déduite de l'espacement des drones au départ (40 px), positions
à quelques pixels près. Limites de la page des résultats : 2700 pas, 540 s (moyenne de 3 parties).
"""
import math
import pathlib
import sys
from typing import List, Type, Optional

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract
from swarm_rescue.simulation.drone.drone_motionless import DroneMotionless
from swarm_rescue.simulation.elements.rescue_center import RescueCenter
from swarm_rescue.simulation.elements.return_area import ReturnArea
from swarm_rescue.simulation.elements.sensor_disablers import ZoneType, NoComZone, NoGpsZone, KillZone
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson
from swarm_rescue.simulation.gui_map.closed_playground import ClosedPlayground
from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
from swarm_rescue.simulation.gui_map.map_abstract import MapAbstract
from swarm_rescue.simulation.reporting.evaluation import ZonesConfig
from swarm_rescue.simulation.utils.misc_data import MiscData


class MapOpen01(MapAbstract):

    def __init__(self,
                 drone_type: Type[DroneAbstract],
                 zones_config: ZonesConfig = (),
                 use_shaders: Optional[bool] = None,
                 seed: Optional[int] = None):
        super().__init__(drone_type, zones_config, seed=seed)
        self._max_timestep_limit = 2700  # site de la compétition (évaluation du 29/01/2026) : 2700 pas
        self._max_walltime_limit = 540   # In seconds (5 pas/s au moins)

        # PARAMETERS MAP
        self._size_area = (1060, 400)

        self._return_area = ReturnArea(size=(220, 151))
        self._return_area_pos = ((355, -120), 0)

        self._rescue_center = RescueCenter(size=(63, 151))
        self._rescue_center_pos = ((496, -120), 0)

        self._no_com_zone = NoComZone(size=(548, 309))
        self._no_com_zone_pos = ((-246, 35), 0)

        self._no_gps_zone = NoGpsZone(size=(1, 1))      # pas de zone sans GPS sur cette carte
        self._no_gps_zone_pos = ((0, 0), 0)

        self._kill_zone = KillZone(size=(88, 87))
        self._kill_zone_pos = ((294, 88), 0)

        self._wounded_persons_pos = [
            # dans la zone sans radio (ouest)
            (-465, 162), (-345, 167), (-275, 152), (-192, 139), (-500, 131), (-430, 110), (-356, 88), (-19, 60),
            (-490, 38), (-310, 42), (-145, -23), (-232, -91), (-136, -84), (-16, -84),
            # ailleurs
            (126, 165), (253, 169), (384, 177), (198, 60), (213, 68), (385, 69), (509, 85), (369, 48), (286, -27),
            (188, -77), (155, -111), (-505, -159), (-465, -175), (-5, -168)]

        self._number_wounded_persons = len(self._wounded_persons_pos)
        self._wounded_persons: List[WoundedPerson] = []

        # POSITIONS OF THE DRONES (dans la zone de retour, grille de 40 px comme les autres cartes)
        self._number_drones = 10
        start_area_drones = (382.0, -97.0)
        nb_per_side = math.ceil(math.sqrt(float(self._number_drones)))
        dist_inter_drone = 40.0
        sx = start_area_drones[0] - (nb_per_side - 1) * 0.5 * dist_inter_drone
        sy = start_area_drones[1] - (nb_per_side - 1) * 0.5 * dist_inter_drone
        self._drones_pos = []
        for i in range(self._number_drones):
            x = sx + (float(i) % nb_per_side) * dist_inter_drone
            y = sy + math.floor(float(i) / nb_per_side) * dist_inter_drone
            angle = self._rng.uniform(-math.pi, math.pi)
            self._drones_pos.append(((x, y), angle))

        self._drones: List[DroneAbstract] = []

        self._playground = ClosedPlayground(size=self._size_area, use_shaders=use_shaders, seed=self._seed)
        self._playground.add(self._return_area, self._return_area_pos)
        self._playground.add(self._rescue_center, self._rescue_center_pos)

        # DISABLER ZONES
        if ZoneType.NO_COM_ZONE in self._zones_config:
            self._playground.add(self._no_com_zone, self._no_com_zone_pos)
        if ZoneType.NO_GPS_ZONE in self._zones_config:
            self._playground.add(self._no_gps_zone, self._no_gps_zone_pos)
        if ZoneType.KILL_ZONE in self._zones_config:
            self._playground.add(self._kill_zone, self._kill_zone_pos)

        # POSITIONS OF THE WOUNDED PERSONS
        for i in range(self._number_wounded_persons):
            wounded_person = WoundedPerson(rescue_center=self._rescue_center)
            self._wounded_persons.append(wounded_person)
            self._playground.add(wounded_person, (self._wounded_persons_pos[i], 0))

        # POSITIONS OF THE DRONES
        misc_data = MiscData(size_area=self._size_area,
                             number_drones=self._number_drones,
                             max_timestep_limit=self._max_timestep_limit,
                             max_walltime_limit=self._max_walltime_limit)
        for i in range(self._number_drones):
            drone = drone_type(identifier=i, misc_data=misc_data)
            self._drones.append(drone)
            self._playground.add(drone, self._drones_pos[i])


if __name__ == '__main__':
    the_map = MapOpen01(drone_type=DroneMotionless, zones_config=(ZoneType.NO_COM_ZONE, ZoneType.KILL_ZONE))
    gui = GuiSR(the_map=the_map, use_mouse_measure=True)
    gui.run()
