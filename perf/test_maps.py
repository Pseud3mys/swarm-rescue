"""Cartes de test dérivées des cartes du dépôt (utilisables par --map dans les scripts perf/)."""
from __future__ import annotations

import math

from swarm_rescue.maps.map_medium_02 import MapMedium02
from swarm_rescue.simulation.elements.normal_wall import NormalBox
from swarm_rescue.simulation.elements.rescue_center import RescueCenter
from swarm_rescue.simulation.elements.return_area import ReturnArea
from swarm_rescue.simulation.elements.sensor_disablers import NoComZone
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson
from swarm_rescue.simulation.gui_map.closed_playground import ClosedPlayground
from swarm_rescue.simulation.gui_map.map_abstract import MapAbstract as _MapAbstract
from swarm_rescue.simulation.utils.misc_data import MiscData


class MapMedium02NoCom(MapMedium02):
    """MapMedium02 SANS radio nulle part : une zone sans communication couvre toute l'arène (évitement et coordination
    par les seuls capteurs)."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._test_nocom = NoComZone(size=self._size_area)
        self._test_nocom_pos = ((0, 0), 0)
        self._playground.add(self._test_nocom, self._test_nocom_pos)


class MapMedium02NoComWest(MapMedium02):
    """MapMedium02, zone sans communication sur toute l'arène SAUF la bande est (base et zone de retour, x > 300) :
    les drones explorent sans radio et ne la retrouvent qu'en revenant vers la base."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        w, h = self._size_area
        x0 = -w / 2
        self._test_nocom = NoComZone(size=(300 - x0, h))
        self._test_nocom_pos = (((x0 + 300) / 2, 0), 0)
        self._playground.add(self._test_nocom, self._test_nocom_pos)


class MapTraffic(_MapAbstract):
    """Banc de TRAFIC et de PORTAGE (petit, 1000 x 600) : base à l'est, 8 blessés à l'ouest, séparés par un bloc de murs
    de 200 px d'épaisseur percé de trois couloirs seulement (un de chaque classe de keypoints) :
      - en haut, côté base : 44 px, classe « un » (deux drones ne s'y croisent pas), y 200..244 ;
      - au milieu : 64 px, classe « deux » (pas de porteur face à un autre drone), y 20..84 ;
      - en bas, le plus loin de la base : 90 px, classe « large », y -190..-100.
    Tous les blessés reviennent par ces couloirs pendant que les explorateurs vont dans l'autre sens : le trafic arrive
    en quelques centaines de pas (sur MapFinal_2025_26_02, il faut plus de 1 000 pas). Le plus court vers la base est
    le plus étroit : on voit si les porteurs le prennent, s'y bloquent, ou font le détour. Pas de zones spéciales."""

    def __init__(self, drone_type, zones_config=(), use_shaders=None, seed=None):
        super().__init__(drone_type, zones_config, seed=seed)
        self._max_timestep_limit = 3000
        self._max_walltime_limit = 1000
        self._size_area = (1000, 600)
        # comme sur les cartes du dépôt : zone de retour collée au centre de secours, drones au départ DEDANS (leur
        # place de stationnement) ; les drones garés doivent laisser passer les porteurs (brain._park_spot)
        self._return_area = ReturnArea(size=(160, 170))
        self._return_area_pos = ((410, 105), 0)
        self._rescue_center = RescueCenter(size=(160, 100))
        self._rescue_center_pos = ((410, 245), 0)
        # zone à explorer à l'ouest : deux pièces à une porte (2 blessés chacune) + 4 blessés dans l'espace ouvert
        self._wounded_persons_pos = [(-450, 250), (-340, 200), (-450, -250), (-340, -220),
                                     (-200, 250), (-200, -250), (-450, 0), (-220, 40)]
        self._number_wounded_persons = len(self._wounded_persons_pos)
        self._wounded_persons = []
        self._number_drones = 10
        n, dd = 4, 40.0
        cx, cy = 410.0, 105.0
        self._drones_pos = []
        for i in range(self._number_drones):
            x = cx - (n - 1) * 0.5 * dd + (i % n) * dd
            y = cy - (n - 1) * 0.5 * dd + (i // n) * dd
            self._drones_pos.append(((x, y), self._rng.uniform(-math.pi, math.pi)))
        self._drones = []
        self._playground = ClosedPlayground(size=self._size_area, use_shaders=use_shaders, seed=self._seed)
        self._playground.add(self._return_area, self._return_area_pos)
        self._playground.add(self._rescue_center, self._rescue_center_pos)
        for ul, w, h in (((-100, 300), 200, 56),           # bloc central : au-dessus du couloir « un » (y 244..300)
                         ((-100, 200), 200, 116),          # entre « un » et « deux » (y 84..200)
                         ((-100, 20), 200, 120),           # entre « deux » et « large » (y -100..20)
                         ((-100, -190), 200, 110),         # sous « large » (y -300..-190)
                         ((-500, 125), 120, 10), ((-320, 125), 40, 10),      # pièce nord-ouest : porte x -380..-320
                         ((-290, 300), 10, 175),
                         ((-500, -115), 80, 10), ((-360, -115), 80, 10),     # pièce sud-ouest : porte x -420..-360
                         ((-290, -125), 10, 175)):
            box = NormalBox(up_left_point=ul, width=w, height=h)
            self._playground.add(box, box.wall_coordinates)
        for xy in self._wounded_persons_pos:
            wp = WoundedPerson(rescue_center=self._rescue_center)
            self._wounded_persons.append(wp)
            self._playground.add(wp, (xy, 0))
        misc = MiscData(size_area=self._size_area, number_drones=self._number_drones,
                        max_timestep_limit=self._max_timestep_limit, max_walltime_limit=self._max_walltime_limit)
        for i in range(self._number_drones):
            d = drone_type(identifier=i, misc_data=misc)
            self._drones.append(d)
            self._playground.add(d, self._drones_pos[i])
