"""Carte de test des portes (murs qui disparaissent), pas une carte de compétition.

Un hall central part de la base (ouest). Six pièces le bordent, avec 2 blessés chacune : une ouverte dès le départ
(témoin), cinq fermées par une porte qui disparaît à un pas donné. Les portes donnent toutes sur le hall : les drones
les voient fermées en passant, puis doivent s'apercevoir qu'elles se sont ouvertes.

    base | pièce ouverte | porte 300 | porte 600
         |============== hall =================
         | porte 150     | porte 450 | porte 1200 (tardive, la plus loin)

`misc_data.last_door_timestep` donne au drone le pas de la dernière porte qui peut s'ouvrir. C'est une hypothèse : le
format réel de cette information dans la compétition n'est pas connu (le simulateur 6.0.0 ne la fournit pas).
Pas de zones spéciales : `zones_config` est ignoré.
"""
import math
import pathlib
import sys
from typing import List, Type, Optional

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract
from swarm_rescue.simulation.drone.drone_motionless import DroneMotionless
from swarm_rescue.simulation.elements.disappearing_wall import DisappearingWall
from swarm_rescue.simulation.elements.normal_wall import NormalWall
from swarm_rescue.simulation.elements.rescue_center import RescueCenter
from swarm_rescue.simulation.elements.return_area import ReturnArea
from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson
from swarm_rescue.simulation.gui_map.closed_playground import ClosedPlayground
from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
from swarm_rescue.simulation.gui_map.map_abstract import MapAbstract
from swarm_rescue.simulation.reporting.evaluation import ZonesConfig
from swarm_rescue.simulation.utils.misc_data import MiscData

HALF_W, HALF_H = 550, 375       # la carte fait 1100 x 750
HALL = 100                      # le hall est la bande |y| < HALL
ROOMS_X = (-300, -20, 260, HALF_W)   # cloisons entre les trois colonnes de pièces
DOOR = 100                      # px : largeur d'une porte (ouverture réelle : DOOR - épaisseur des murs)

# (côté : +1 haut / -1 bas, colonne, pas d'ouverture ; None = ouverte dès le départ)
ROOMS = [(+1, 0, None), (-1, 0, 150), (+1, 1, 300), (-1, 1, 450), (+1, 2, 600), (-1, 2, 1200)]


class MapDoors01(MapAbstract):

    def __init__(self,
                 drone_type: Type[DroneAbstract],
                 zones_config: ZonesConfig = (),
                 use_shaders: Optional[bool] = None,
                 seed: Optional[int] = None):
        super().__init__(drone_type, zones_config, seed=seed)
        self._max_timestep_limit = 2000
        self._max_walltime_limit = 400
        self._size_area = (2 * HALF_W, 2 * HALF_H)

        self._return_area = ReturnArea(size=(200, 200))
        self._return_area_pos = ((-420, 0), 0)
        self._rescue_center = RescueCenter(size=(50, 160))
        self._rescue_center_pos = ((-522, 0), 0)

        # deux blessés par pièce, au fond (loin de la porte)
        self._wounded_persons_pos = []
        for side, col, _ in ROOMS:
            x0, x1 = ROOMS_X[col], ROOMS_X[col + 1]
            self._wounded_persons_pos += [(x0 + 70, side * (HALF_H - 60)), (x1 - 70, side * (HALF_H - 60))]
        self._number_wounded_persons = len(self._wounded_persons_pos)
        self._wounded_persons: List[WoundedPerson] = []

        self._number_drones = 10
        start = (-400.0, 0.0)
        nb_per_side = math.ceil(math.sqrt(float(self._number_drones)))
        dist_inter_drone = 40.0
        sx = start[0] - (nb_per_side - 1) * 0.5 * dist_inter_drone
        sy = start[1] - (nb_per_side - 1) * 0.5 * dist_inter_drone
        self._drones_pos = []
        for i in range(self._number_drones):
            x = sx + (float(i) % nb_per_side) * dist_inter_drone
            y = sy + math.floor(float(i) / nb_per_side) * dist_inter_drone
            self._drones_pos.append(((x, y), self._rng.uniform(-math.pi, math.pi)))
        self._drones: List[DroneAbstract] = []

        self._playground = ClosedPlayground(size=self._size_area, use_shaders=use_shaders, seed=self._seed)
        self._playground.add(self._return_area, self._return_area_pos)
        self._playground.add(self._rescue_center, self._rescue_center_pos)

        # cloisons verticales entre pièces (et entre la zone de base et la première colonne)
        for x in ROOMS_X[:-1]:
            for side in (+1, -1):
                self._add_wall((x, side * HALL), (x, side * HALF_H))

        # murs du hall, percés d'une ouverture au milieu de chaque pièce ; `doors` : (début, fin, pas d'ouverture)
        self.doors = []
        for side, col, opens_at in ROOMS:
            x0, x1 = ROOMS_X[col], ROOMS_X[col + 1]
            y, mid = side * HALL, (x0 + x1) / 2
            a, b = (mid - DOOR / 2, y), (mid + DOOR / 2, y)
            self._add_wall((x0, y), a)
            self._add_wall(b, (x1, y))
            if opens_at is not None:
                door = DisappearingWall(pos_start=a, pos_end=b, disappear_after_timesteps=opens_at)
                self._playground.add(door, door.wall_coordinates)
                self.doors.append((a, b, opens_at))
        self.last_door_timestep = max(d[2] for d in self.doors)

        for i in range(self._number_wounded_persons):
            wounded_person = WoundedPerson(rescue_center=self._rescue_center)
            self._wounded_persons.append(wounded_person)
            self._playground.add(wounded_person, (self._wounded_persons_pos[i], 0))

        misc_data = MiscData(size_area=self._size_area,
                             number_drones=self._number_drones,
                             max_timestep_limit=self._max_timestep_limit,
                             max_walltime_limit=self._max_walltime_limit)
        misc_data.last_door_timestep = self.last_door_timestep
        for i in range(self._number_drones):
            drone = drone_type(identifier=i, misc_data=misc_data)
            self._drones.append(drone)
            self._playground.add(drone, self._drones_pos[i])

    def _add_wall(self, start, end):
        wall = NormalWall(pos_start=start, pos_end=end)
        self._playground.add(wall, wall.wall_coordinates)


if __name__ == '__main__':
    the_map = MapDoors01(drone_type=DroneMotionless, zones_config=(ZoneType.NO_COM_ZONE,))
    gui = GuiSR(the_map=the_map, use_mouse_measure=True)
    gui.run()
