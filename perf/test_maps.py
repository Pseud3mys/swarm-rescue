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
    PATHS = []                                   # PATHS[i] : points de passage du blessé i (mobile)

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
        for i, xy in enumerate(self._wounded_persons_pos):
            wp = WoundedPerson(rescue_center=self._rescue_center)
            if i < len(self.PATHS) and self.PATHS[i]:      # blessé mobile : allers-retours (comme les cartes du dépôt)
                wp.add_pose_to_path(Pose(np.array(xy, float)))
                for pt in self.PATHS[i]:
                    wp.add_pose_to_path(Pose(np.array(pt, float)))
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
                p0 = (a[0] + t0 * dx, a[1] + t0 * dy)
                p1 = (a[0] + t1 * dx, a[1] + t1 * dy)
                for q0, q1 in self._open(p0, p1):
                    w = NormalWall(pos_start=q0, pos_end=q1)
                    pg.add(w, w.wall_coordinates)

    GAP = None                                     # (x0, x1, y0, y1) : un mur vertical dans cette bande est percé

    def _open(self, p0, p1):
        if self.GAP is None or abs(p0[0] - p1[0]) > 1 or not self.GAP[0] <= p0[0] <= self.GAP[1]:
            return [(p0, p1)]
        lo, hi = sorted((p0[1], p1[1]))
        y0, y1 = self.GAP[2], self.GAP[3]
        out = [((p0[0], lo), (p0[0], min(hi, y0)))] if lo < y0 else []
        if hi > y1:
            out.append(((p0[0], max(lo, y1)), (p0[0], hi)))
        return [s for s in out if abs(s[1][1] - s[0][1]) > 6]


class MapDepose02(MapDepose01):
    """MapDepose01, la zone fermée derrière le centre (au sud et à l'est de ses murs) ouverte par une brèche dans le
    mur x = 150 (y -110..-30), deux blessés dedans dont un juste sous le centre : le porteur le rend-il à travers le
    mur arrière du centre ?"""
    GAP = (145, 160, -110, -30)
    WOUNDED = [(-60, -120), (60, -100)]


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


class MapKill01(_SmallMap):
    """Banc ZONE MORTELLE (1200 x 500) : base à l'ouest, deux couloirs de 140 px vers une pièce est (4 blessés), séparés
    par un bloc plein ; une zone mortelle barre le couloir du HAUT au milieu (x -40..80). Attendu : un ou deux morts au
    plus, la zone confirmée (rouge) et diffusée, puis tout le monde par le couloir du bas."""
    SIZE = (1200, 500)
    RETURN = ((170, 180), (-480, 0))
    RESCUE = ((60, 110), (-565, 160))
    START = (-470.0, 0.0)
    WOUNDED = [(420, 160), (420, -160), (520, 60), (520, -60)]

    def walls(self, pg):
        from swarm_rescue.simulation.elements.sensor_disablers import KillZone
        for ul, w, h in (((-300, 250), 600, 50), ((-300, 60), 600, 120), ((-300, -200), 600, 50)):
            box = NormalBox(up_left_point=ul, width=w, height=h)      # couloirs y 60..200 et y -200..-60, x -300..300
            pg.add(box, box.wall_coordinates)
        self._kill = KillZone(size=(120, 140))
        pg.add(self._kill, ((20, 130), 0))


class MapCouloir01(_SmallMap):
    """Banc COULOIR FIN (1200 x 400) : le couloir du haut à gauche de MapFinal_2025_26_01 (45 px de large, 700 px de
    long, y 100..145, x -300..400), seul passage de la pièce ouest (base) à la pièce est (2 blessés). Attendu : un
    explorateur y entre, va au bout, la pièce est est vue."""
    SIZE = (1200, 400)
    RETURN = ((170, 180), (-480, 0))
    RESCUE = ((60, 110), (-565, 100))
    START = (-470.0, -20.0)
    WOUNDED = [(500, 60), (520, -120)]

    def walls(self, pg):
        for ul, w, h in (((-300, 200), 700, 55), ((-300, 100), 700, 300)):
            box = NormalBox(up_left_point=ul, width=w, height=h)
            pg.add(box, box.wall_coordinates)


class MapCouloir02(MapCouloir01):
    """MapCouloir01 avec, comme sur MapFinal_2025_26_01, un blessé MOBILE qui fait des allers-retours dans le couloir fin
    (x -200..300) : il le bouche en partie. Attendu : il est sauvé, jamais oublié ; la pièce est est vue."""
    WOUNDED = [(-200, 122), (500, 60), (520, -120)]
    PATHS = [[(300, 122)]]


class MapKill02(MapKill01):
    """MapKill01 avec une zone SANS RADIO qui barre le couloir du BAS au milieu (x -40..80) : un drone qui y entre se
    tait aussi, mais ressort. Attendu : 1 mort au plus dans la zone mortelle (le suivant freine devant la bulle orange),
    la bulle du couloir du bas levée quand le drone ressort, tout le monde passe par le bas."""

    def walls(self, pg):
        super().walls(pg)
        self._nocom_b = NoComZone(size=(120, 140))
        pg.add(self._nocom_b, ((20, -130), 0))


class MapKill04(_SmallMap):
    """Banc ZONE MORTELLE COLLÉE À UNE ZONE SANS RADIO (1600 x 600), le cas de G01 en petit : base à l'ouest, deux
    couloirs de 120 px (400 px d'élan) vers une pièce est (4 blessés). Le couloir du HAUT traverse une zone SANS RADIO
    (x 100..260) puis, 15 px plus loin (x 275..395), une zone MORTELLE : les drones arrivent lancés, déjà muets, et
    meurent 10 px après la sortie de la zone sans radio, comme au trou ouest de G01 ; ceux qui suivent sont encore dans
    la zone sans radio quand ils voient l'épave. Le couloir du BAS est libre. Attendu : peu de morts, la zone confirmée
    (rouge) vite par un seul drone sans radio, puis tout le monde par le bas."""
    SIZE = (1600, 600)
    RETURN = ((170, 180), (-680, 0))
    RESCUE = ((60, 110), (-765, 160))
    START = (-670.0, 0.0)
    WOUNDED = [(600, 150), (600, -150), (700, 60), (700, -60)]

    def walls(self, pg):
        from swarm_rescue.simulation.elements.sensor_disablers import KillZone
        for ul, w, h in (((-300, 300), 800, 120), ((-300, 60), 800, 120), ((-300, -180), 800, 120)):
            box = NormalBox(up_left_point=ul, width=w, height=h)      # couloirs y 60..180 et y -180..-60, x -300..500
            pg.add(box, box.wall_coordinates)
        self._nocom_a = NoComZone(size=(160, 120))
        pg.add(self._nocom_a, ((180, 120), 0))
        self._kill = KillZone(size=(120, 120))
        pg.add(self._kill, ((335, 120), 0))


class MapKill03(_SmallMap):
    """Banc MORT SANS TÉMOIN (1400 x 600) : pièce ouest (base, 2 blessés), un long couloir de 100 px vers l'est
    (x -100..700, cul-de-sac), une zone mortelle au milieu du couloir (x 250..350). Le premier qui y entre est seul
    (personne ne l'entend se taire). Attendu : le suivant voit l'épave immobile, s'arrête, la confirme (rouge), ne
    meurt pas : 1 mort au plus."""
    SIZE = (1400, 600)
    RETURN = ((170, 180), (-580, 0))
    RESCUE = ((60, 110), (-665, 160))
    START = (-570.0, 0.0)
    WOUNDED = [(-300, 220), (-300, -220)]

    def walls(self, pg):
        from swarm_rescue.simulation.elements.sensor_disablers import KillZone
        for ul, w, h in (((-100, 300), 800, 250), ((-100, -50), 800, 250)):
            box = NormalBox(up_left_point=ul, width=w, height=h)      # couloir y -50..50, x -100..700
            pg.add(box, box.wall_coordinates)
        self._kill = KillZone(size=(100, 100))
        pg.add(self._kill, ((300, 0), 0))


class MapGrillage01(_SmallMap):
    """Banc de CARTE pour agent_slam (1100 x 750, base à l'est) : ce qui trompe le filtre des petits groupes.
      - une grille de barreaux (fentes de 18 px, infranchissables) et une rangée de poteaux de 16 px ;
      - des amas isolés de 8, 16, 24 et 32 px (vrais obstacles) ;
      - des blessés fixes et deux mobiles, seuls au milieu du vide ;
      - deux drones garés au loin (PARKED : video.py les garde), à prendre ni pour des murs ni pour des blessés ;
      - deux portes qui disparaissent (pas 400 et 800)."""
    SIZE = (1100, 750)
    RETURN = ((160, 170), (450, 0))
    RESCUE = ((50, 160), (522, 0))
    START, COLS, N, PARKED = (420.0, 0.0), 2, 3, True
    WOUNDED = [(-480, 320), (-480, -320), (-260, 0), (60, 300), (200, -300), (-100, -120), (120, 80)]
    DOORS = [((-300, 190), (-300, 110), 400), ((-120, -200), (-30, -200), 800)]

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

