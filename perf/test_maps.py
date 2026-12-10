"""Cartes de test dérivées des cartes du dépôt (utilisables par --map dans les scripts perf/)."""
from __future__ import annotations

import math

import numpy as np

from swarm_rescue.maps.map_medium_02 import MapMedium02
from swarm_rescue.simulation.elements.disappearing_wall import DisappearingWall
from swarm_rescue.simulation.elements.normal_wall import NormalBox, NormalWall
from swarm_rescue.simulation.elements.rescue_center import RescueCenter
from swarm_rescue.simulation.elements.return_area import ReturnArea
from swarm_rescue.simulation.elements.sensor_disablers import NoComZone
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson
from swarm_rescue.simulation.gui_map.closed_playground import ClosedPlayground
from swarm_rescue.simulation.gui_map.map_abstract import MapAbstract as _MapAbstract
from swarm_rescue.simulation.utils.misc_data import MiscData
from swarm_rescue.simulation.utils.pose import Pose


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


class _SmallMap(_MapAbstract):
    """Petite carte décrite par des attributs de classe : SIZE, RETURN / RESCUE (taille, centre), START (centre des départs),
    WOUNDED, et `walls(playground)`."""
    SIZE = (800, 600)
    RETURN = ((160, 170), (0, 0))
    RESCUE = ((86, 124), (0, 0))
    START, COLS = (0.0, 0.0), 4
    N = 10                                       # nombre de drones
    WOUNDED = []

    def walls(self, pg):
        pass

    def __init__(self, drone_type, zones_config=(), use_shaders=None, seed=None):
        super().__init__(drone_type, zones_config, seed=seed)
        self._max_timestep_limit, self._max_walltime_limit = 3000, 1000
        self._size_area = self.SIZE
        self._return_area, self._return_area_pos = ReturnArea(size=self.RETURN[0]), (self.RETURN[1], 0)
        self._rescue_center, self._rescue_center_pos = RescueCenter(size=self.RESCUE[0]), (self.RESCUE[1], 0)
        self._wounded_persons_pos = list(self.WOUNDED)
        self._number_wounded_persons = len(self.WOUNDED)
        self._number_drones, dd, n = self.N, 40.0, self.COLS
        rows = math.ceil(self._number_drones / n)
        self._drones_pos = [((self.START[0] + (i % n - (n - 1) / 2) * dd, self.START[1] + (i // n - (rows - 1) / 2) * dd),
                             self._rng.uniform(-math.pi, math.pi)) for i in range(self._number_drones)]
        self._playground = ClosedPlayground(size=self._size_area, use_shaders=use_shaders, seed=self._seed)
        self._playground.add(self._return_area, self._return_area_pos)
        self._playground.add(self._rescue_center, self._rescue_center_pos)
        self.walls(self._playground)
        self._wounded_persons, self._drones = [], []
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


class MapDepose01(_SmallMap):
    """Le centre de secours de MapFinal_2025_26_01 et ses vrais murs (fenêtre de 760 x 540 px autour de lui), blessés à
    l'est et au sud-ouest : les porteurs arrivent par les deux côtés où ils restaient bloqués ((43, 132) et (-85, -16) sur
    la vraie carte ; ici décalés de -OFF)."""
    OFF = (65, 30)
    SIZE = (760, 540)
    RETURN = ((114, 234), (-102 - 65, 88 - 30))
    RESCUE = ((86, 124), (-1 - 65, 36 - 30))
    START, COLS = (-101 - 65, 100 - 30), 2
    WOUNDED = [(x - 65, y - 30) for x, y in ((300, 165), (340, 60), (400, 230), (300, -60), (380, -180), (-260, 60),
                                             (-260, 200), (-280, -60), (130, 165))]

    def walls(self, pg):
        import re
        from pathlib import Path
        import swarm_rescue.maps as maps
        from swarm_rescue.simulation.elements.normal_wall import NormalWall
        txt = (Path(maps.__path__[0]) / "walls_final_2025_26_01.py").read_text()
        hx, hy = self.SIZE[0] / 2, self.SIZE[1] / 2
        for g in re.findall(r"pos_start=\((-?\d+), (-?\d+)\),\s*pos_end=\((-?\d+), (-?\d+)\)", txt):
            a = [int(g[0]) - self.OFF[0], int(g[1]) - self.OFF[1]]
            b = [int(g[2]) - self.OFF[0], int(g[3]) - self.OFF[1]]
            t0, t1 = 0.0, 1.0                              # découpe à la fenêtre (Liang-Barsky)
            dx, dy = b[0] - a[0], b[1] - a[1]
            for p, q in ((-dx, a[0] + hx), (dx, hx - a[0]), (-dy, a[1] + hy), (dy, hy - a[1])):
                if p == 0:
                    if q < 0:
                        t1 = -1.0
                elif p < 0:
                    t0 = max(t0, q / p)
                else:
                    t1 = min(t1, q / p)
            if t1 - t0 > 1e-6 and (t1 - t0) * math.hypot(dx, dy) > 6:
                w = NormalWall(pos_start=(a[0] + t0 * dx, a[1] + t0 * dy), pos_end=(a[0] + t1 * dx, a[1] + t1 * dy))
                pg.add(w, w.wall_coordinates)


class MapBlocs01(_SmallMap):
    """Exploration loin de la base, hors portée radio, et blocs creux à murs fins (intérieur inconnu à jamais, comme F02) :
    base à l'ouest, trois longs couloirs vers l'est (1 500 px), un fond à explorer au bout de chacun. Les drones sans tâche
    sont garés hors de portée des explorateurs : reprises de zones, frontières dans les blocs."""
    SIZE = (1600, 480)
    RETURN = ((170, 180), (-700, 0))
    RESCUE = ((60, 110), (-765, 170))
    START = (-690.0, 0.0)
    WOUNDED = [(740, 190), (740, -190), (300, 0)]

    def walls(self, pg):
        from swarm_rescue.simulation.elements.normal_wall import NormalWall

        def wall(a, b):
            w = NormalWall(pos_start=a, pos_end=b)
            pg.add(w, w.wall_coordinates)
        for x0 in (-480, -160, 160, 480):                  # blocs creux 220 x 110, murs fins
            for y0 in (-135, 25):
                x1, y1 = x0 + 220, y0 + 110
                wall((x0, y0), (x1, y0)); wall((x1, y0), (x1, y1)); wall((x1, y1), (x0, y1)); wall((x0, y1), (x0, y0))


class MapBlesse01(_SmallMap):
    """Blessés sur le passage des explorateurs : pièce ouest (base) | couloir de 60 px avec un blessé AU MILIEU (18 px de
    chaque côté : infranchissable sans le déplacer) | grande pièce est à explorer, avec un blessé au milieu d'un passage de
    150 px (contournable) et deux autres plus loin."""
    SIZE = (1200, 500)
    RETURN = ((170, 180), (-480, 0))
    RESCUE = ((60, 110), (-565, 160))
    START = (-470.0, 0.0)
    N = 2                                        # peu de drones : pas de renfort tout proche, pas de bouchon
    WOUNDED = [(-100, 0), (230, 0), (520, 180), (520, -180)]

    def walls(self, pg):
        for ul, w, h in (((-250, 250), 300, 220), ((-250, -30), 300, 220),          # couloir y -30..30, x -250..50
                         ((200, 250), 60, 175), ((200, -75), 60, 175)):             # passage y -75..75, x 200..260
            box = NormalBox(up_left_point=ul, width=w, height=h)
            pg.add(box, box.wall_coordinates)


class MapGrillage01(_SmallMap):
    """Banc de CARTE pour agent_slam (1100 x 750, base à l'est) : ce qui trompe le filtre des petits groupes.
      - une grille de barreaux (fentes de 18 px, infranchissables) et une rangée de poteaux de 16 px ;
      - des amas isolés de 8, 16, 24 et 32 px (vrais obstacles) ;
      - des blessés fixes et deux mobiles, seuls au milieu du vide ;
      - deux drones garés au loin (PARKED : video.py les garde), à prendre ni pour des murs ni pour des blessés ;
      - deux portes qui disparaissent (pas 700 et 1400)."""
    SIZE = (1100, 750)
    RETURN = ((160, 170), (450, 0))
    RESCUE = ((50, 160), (522, 0))
    START, COLS, N, PARKED = (420.0, 0.0), 2, 3, True
    WOUNDED = [(-480, 320), (-480, -320), (-260, 0), (60, 300), (200, -300), (-100, -120), (120, 80)]
    DOORS = [((-300, 190), (-300, 110), 700), ((-120, -200), (-30, -200), 1400)]

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        for w, path in zip(self._wounded_persons[-2:], ([(-100, 100)], [(320, 80)])):   # les deux derniers bougent
            w.add_pose_to_path(Pose(np.array(self._wounded_persons_pos[self._wounded_persons.index(w)], float)))
            for pt in path:
                w.add_pose_to_path(Pose(np.array(pt, float)))
        # les deux drones garés, loin de la base
        for d, pos in zip(self._drones[1:], ((-420, 60), (330, 300))):
            d.initial_coordinates = (pos, 0)
            d.move_to((pos, 0), allow_overlapping=True)

    def walls(self, pg):
        def wall(a, b):
            w = NormalWall(pos_start=a, pos_end=b)
            pg.add(w, w.wall_coordinates)

        def box(x, y, size):
            b = NormalBox(up_left_point=(x - size / 2, y + size / 2), width=size, height=size)
            pg.add(b, b.wall_coordinates)

        y = 375
        while y > 20:                                   # grille : barreaux de 50 px, fentes de 18 px
            wall((100, y), (100, max(y - 50, 20)))
            y -= 68
        for x in range(-260, 41, 50):                   # rangée de poteaux
            box(x, 250, 16)
        for x, size in ((-420, 8), (-340, 16), (-260, 24), (-180, 32)):
            box(x, -280, size)
        box(250, 150, 24)
        box(250, -120, 12)
        # pièce de l'ouest (porte 1) et pièce du sud (porte 2)
        wall((-300, 375), (-300, 190))
        wall((-300, 110), (-300, -60))
        wall((-300, -60), (-550, -60))
        wall((-250, -200), (-120, -200))
        wall((-30, -200), (100, -200))
        wall((100, -200), (100, -375))
        self.doors = []
        for a, b, t in self.DOORS:
            d = DisappearingWall(pos_start=a, pos_end=b, disappear_after_timesteps=t)
            pg.add(d, d.wall_coordinates)
            self.doors.append((a, b, t))

