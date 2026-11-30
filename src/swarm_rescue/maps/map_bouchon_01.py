"""Carte de test des collisions et des bouchons (pas une carte de compétition) : petite, deux couloirs de la largeur de
ceux des finales 2025-26 (environ 88 px, comme le couloir est de la carte 01 et ceux de la carte 02), des blessés juste
après les couloirs. Les premiers porteurs reviennent par les couloirs pendant que les autres partent encore explorer :
croisements, files, face-à-face dans les premières centaines de pas.

    base (ouest) | couloir HAUT en créneaux (sans GPS en option)| grande pièce (est) : blessés près des sorties,
                 | couloir BAS   (zone sans radio en option)  | puis plus loin
Zones : NO_COM_ZONE sur le couloir bas, NO_GPS_ZONE sur le couloir haut, KILL_ZONE absente (coin, 1 px).
"""
import math
import pathlib
import sys
from typing import List, Type, Optional

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract
from swarm_rescue.simulation.drone.drone_motionless import DroneMotionless
from swarm_rescue.simulation.elements.normal_wall import NormalBox
from swarm_rescue.simulation.elements.rescue_center import RescueCenter
from swarm_rescue.simulation.elements.return_area import ReturnArea
from swarm_rescue.simulation.elements.sensor_disablers import ZoneType, NoComZone, NoGpsZone, KillZone
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson
from swarm_rescue.simulation.gui_map.closed_playground import ClosedPlayground
from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
from swarm_rescue.simulation.gui_map.map_abstract import MapAbstract
from swarm_rescue.simulation.reporting.evaluation import ZonesConfig
from swarm_rescue.simulation.utils.misc_data import MiscData

CORRIDOR = 88          # px : largeur des couloirs (carte 01, couloir est : murs à x = 756 et 843)
HALF_H = 280           # la carte fait 1000 x 560
# couloir HAUT en créneaux : ligne médiane en marches carrées (paliers et montées de STEP px), même largeur CORRIDOR
# partout, virages à angle droit. Bas des créneaux à y = ZIG_LOW, haut à y = ZIG_LOW + STEP.
STEP = 110
ZIG_LOW = 40
ZIG_PATH = [(-200, ZIG_LOW), (-110, ZIG_LOW), (-110, ZIG_LOW + STEP), (0, ZIG_LOW + STEP), (0, ZIG_LOW),
            (110, ZIG_LOW), (110, ZIG_LOW + STEP), (200, ZIG_LOW + STEP)]


def solid_boxes(x0, x1, y0, y1, path, width):
    """Boîtes pleines qui remplissent le rectangle [x0, x1] x [y0, y1] SAUF le couloir de largeur `width` autour de la
    ligne brisée `path` (segments horizontaux ou verticaux). Retour : [(x gauche, x droite, y bas, y haut)]. Découpe par
    bandes horizontales entre les bords des tronçons, puis fusion des bandes identiques (peu de boîtes)."""
    h = width / 2
    rects = [(min(a[0], b[0]) - h, max(a[0], b[0]) + h, min(a[1], b[1]) - h, max(a[1], b[1]) + h)
             for a, b in zip(path, path[1:])]
    ys = sorted({y0, y1} | {v for r in rects for v in (r[2], r[3]) if y0 < v < y1})
    out = []
    for ya, yb in zip(ys, ys[1:]):
        ym = (ya + yb) / 2
        free = sorted((r[0], r[1]) for r in rects if r[2] < ym < r[3])
        cur, row = x0, []
        for a, b in free:
            if a > cur:
                row.append((cur, min(a, x1)))
            cur = max(cur, b)
        if cur < x1:
            row.append((cur, x1))
        for xa, xb in row:
            prev = next((k for k, o in enumerate(out) if o[0] == xa and o[1] == xb and o[3] == ya), None)
            if prev is not None:                    # même boîte que la bande du dessous : on l'allonge
                out[prev] = (xa, xb, out[prev][2], yb)
            else:
                out.append((xa, xb, ya, yb))
    return [o for o in out if o[1] - o[0] >= 2 and o[3] - o[2] >= 2]


class MapBouchon01(MapAbstract):

    def __init__(self,
                 drone_type: Type[DroneAbstract],
                 zones_config: ZonesConfig = (),
                 use_shaders: Optional[bool] = None,
                 seed: Optional[int] = None):
        super().__init__(drone_type, zones_config, seed=seed)
        self._max_timestep_limit = 2000
        self._max_walltime_limit = 400

        self._size_area = (1000, 2 * HALF_H)

        self._return_area = ReturnArea(size=(200, 240))
        self._return_area_pos = ((-360, 0), 0)
        self._rescue_center = RescueCenter(size=(50, 160))
        self._rescue_center_pos = ((-470, 0), 0)

        # couloirs de x = -200 à x = 200 : haut en créneaux (ZIG_PATH), bas droit, y dans [-208, -120]
        y_in, y_out = 120, 120 + CORRIDOR
        self._no_gps_zone = NoGpsZone(size=(400, STEP + CORRIDOR + 12))
        self._no_gps_zone_pos = ((0, ZIG_LOW + STEP / 2), 0)
        self._no_com_zone = NoComZone(size=(400, CORRIDOR + 12))
        self._no_com_zone_pos = ((0, -(y_in + y_out) / 2), 0)
        self._kill_zone = KillZone(size=(1, 1))
        self._kill_zone_pos = ((495, 275), 0)

        self._wounded_persons_pos = [
            # juste après les sorties des couloirs : premiers porteurs très tôt
            (240, 240), (250, 165), (265, 100), (240, -240), (250, -165), (265, -100),
            # milieu de la pièce est
            (330, 0), (350, 200), (350, -200),
            # fond de la pièce
            (470, 250), (470, -250), (470, 0), (420, 120), (420, -120)]
        self._number_wounded_persons = len(self._wounded_persons_pos)
        self._wounded_persons: List[WoundedPerson] = []

        self._number_drones = 10
        start = (-340.0, 0.0)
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

        # bloc central (x de -200 à 200) : plein, sauf le couloir haut en créneaux (au-dessus de y = -y_in) et le
        # couloir bas droit (y dans [-y_out, -y_in])
        for xa, xb, ya, yb in solid_boxes(-200, 200, -y_in, HALF_H, ZIG_PATH, CORRIDOR):
            box = NormalBox(up_left_point=(xa, yb), width=xb - xa, height=yb - ya)
            self._playground.add(box, box.wall_coordinates)
        box = NormalBox(up_left_point=(-200, -y_out), width=400, height=HALF_H - y_out)            # au-dessous du bas
        self._playground.add(box, box.wall_coordinates)

        if ZoneType.NO_COM_ZONE in self._zones_config:
            self._playground.add(self._no_com_zone, self._no_com_zone_pos)
        if ZoneType.NO_GPS_ZONE in self._zones_config:
            self._playground.add(self._no_gps_zone, self._no_gps_zone_pos)
        if ZoneType.KILL_ZONE in self._zones_config:
            self._playground.add(self._kill_zone, self._kill_zone_pos)

        for i in range(self._number_wounded_persons):
            wounded_person = WoundedPerson(rescue_center=self._rescue_center)
            self._wounded_persons.append(wounded_person)
            self._playground.add(wounded_person, (self._wounded_persons_pos[i], 0))

        misc_data = MiscData(size_area=self._size_area,
                             number_drones=self._number_drones,
                             max_timestep_limit=self._max_timestep_limit,
                             max_walltime_limit=self._max_walltime_limit)
        for i in range(self._number_drones):
            drone = drone_type(identifier=i, misc_data=misc_data)
            self._drones.append(drone)
            self._playground.add(drone, self._drones_pos[i])


if __name__ == '__main__':
    the_map = MapBouchon01(drone_type=DroneMotionless, zones_config=(ZoneType.NO_COM_ZONE, ZoneType.NO_GPS_ZONE))
    gui = GuiSR(the_map=the_map, use_mouse_measure=True)
    gui.run()
