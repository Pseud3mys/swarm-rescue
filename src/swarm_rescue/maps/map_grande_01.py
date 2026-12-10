"""Grande carte de test (pas une carte de compétition) : 3400 x 2200 px, 2 fois une finale dans chaque direction.

But : voir comment l'essaim se répartit entre plusieurs vraies grandes zones. Finit-il une zone avant de passer à la
suivante ? Ramène-t-il les blessés pendant qu'il explore ? Se sépare-t-il en groupes ? La carte doit être difficile
SANS zones spéciales : les difficultés viennent des murs.

    ┌────────────────────────────── NORD : trois halls ──────────────┬──────── EST ──────────────┐
    │ pièce cachée │  hall ouest (piliers) │ hall centre │ hall est  │ allée en cul-de-sac (fond) │
    │ (entrée en   │                       │ (blessé     │ (placard) │ entrepôt nord              │
    │  coin)       │                       │  mobile)    │           ├──── trou est ───────────── │
    ├──── goulot N ┴──┬────────────────────────────────────────────── atrium (blessé mobile) ─  │
    │ BASE  carrefour │ ══════════ couloir 100 px x 1600 px ══════════                           │
    ├──── goulot S ───┴──────────────────────────────────────────────┤ trou ouest │ trou est    │
    │ SUD : couloir dorsal, 16 pièces sur 3 rangées ; la rangée du fond  │ sud : deux moitiés  │
    │ ne s'atteint qu'en traversant une autre pièce (enfilade)          │ reliées par le bas │
    └──────────────────────────────────────────────────────────────────┴────────────────────────┘

- Trois zones de taille comparable (2,2 à 2,4 millions de px², plus qu'une finale entière), chacune reliée au
  carrefour de la base par UN passage : goulot nord, goulot sud (120 px), couloir est (100 px, 1600 px de long).
- Le carrefour a 3 blessés faciles ; les autres sont répartis entre les 3 zones (9, 9 et 10).
- Ce qui est difficile à trouver : pièce cachée au nord-ouest (entrée dans un coin), placard du hall est, pièces à
  écran (mur devant la porte), pièces en enfilade au sud, allée en cul-de-sac au nord de l'est (le blessé le plus loin,
  environ 4700 px de chemin depuis la base).
- Deux blessés mobiles (hall centre du nord, atrium de l'est).
- Zones (en option) : sans radio sur la fin du couloir et l'atrium de l'est (tout ce qui va à l'est ou en revient y
  passe) ; sans GPS sur les deux rangées du fond du sud ; zone mortelle juste derrière le trou ouest de l'atrium vers
  le sud (le trou est reste sûr : la moitié sud se fait par un seul côté).

Limites : 15 000 pas ; temps réel large (3600 s), la carte sert à observer, pas à mesurer la limite de 0,2 s par pas.
"""
import math
import pathlib
import sys
from typing import List, Type, Optional

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract
from swarm_rescue.simulation.drone.drone_motionless import DroneMotionless
from swarm_rescue.simulation.elements.normal_wall import NormalWall, NormalBox
from swarm_rescue.simulation.elements.rescue_center import RescueCenter
from swarm_rescue.simulation.elements.return_area import ReturnArea
from swarm_rescue.simulation.elements.sensor_disablers import ZoneType, NoComZone, NoGpsZone, KillZone
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson
from swarm_rescue.simulation.gui_map.closed_playground import ClosedPlayground
from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
from swarm_rescue.simulation.gui_map.map_abstract import MapAbstract
from swarm_rescue.simulation.reporting.evaluation import ZonesConfig
from swarm_rescue.simulation.utils.misc_data import MiscData
from swarm_rescue.simulation.utils.pose import Pose

HALF_W, HALF_H = 1700, 1100     # la carte fait 3400 x 2200
WALL = 8                        # épaisseur des murs intérieurs

# carrefour de la base : x dans [-1700, HUB_E], y dans [-HUB_H, HUB_H]
HUB_E, HUB_H = -900, 300
GOULOT = (-1200, -1080)         # trou des goulots nord et sud (x), dans les murs y = +-HUB_H
COULOIR = 50                    # couloir est : y dans [-COULOIR, COULOIR], de x = HUB_E à x = EST_O
EST_O = 700                     # bord ouest de la zone est

# nord
N_P1, N_P1_BAS = -300, 420      # cloison x = N_P1, du haut jusqu'à y = N_P1_BAS (passage en dessous)
N_P2, N_P2_HAUT = 250, 720      # cloison x = N_P2, du bas jusqu'à y = N_P2_HAUT (passage au-dessus)

# sud
DORSAL = (-420, -300)           # couloir dorsal : y dans [-420, -300]
RANG_AB = -760                  # mur entre la rangée A (contre le dorsal) et la rangée B (fond)
COLS = [-1700, -1300, -900, -500, -100, 300, 700]

# est
ATRIUM = 250                    # atrium : y dans [-ATRIUM, ATRIUM]
TROU_E = (1450, 1570)           # trou est de l'atrium (nord et sud)
TROU_O = (760, 880)             # trou ouest de l'atrium (sud seulement)
ALLEE = 900                     # mur de l'allée en cul-de-sac (nord), ouvert à l'est seulement
ALLEE_TROU = 1550


class BigClosedPlayground(ClosedPlayground):
    """Bords coupés en morceaux : un mur texturé doit faire moins de 2000 px (`ColorWall` découpe la texture dans une
    image de 2000 x 2000), et cette carte a des côtés de 3400 px. Les morceaux se chevauchent d'une épaisseur, sans
    fente entre eux."""

    PIECE = 1000

    def _walls_creation(self, border_thickness: int) -> None:
        w, h = self.size[0] / 2, self.size[1] / 2
        o = border_thickness / 2
        sides = [((-w + o, -h), (-w + o, h)), ((-w, h - o), (w, h - o)),
                 ((w - o, h), (w - o, -h)), ((w, -h + o), (-w, -h + o))]
        for (x0, y0), (x1, y1) in sides:
            length = math.hypot(x1 - x0, y1 - y0)
            n = math.ceil(length / self.PIECE)
            ux, uy = (x1 - x0) / length, (y1 - y0) / length
            for k in range(n):
                a = max(0.0, k * length / n - border_thickness)
                b = min(length, (k + 1) * length / n + border_thickness)
                wall = NormalWall(pos_start=(x0 + ux * a, y0 + uy * a), pos_end=(x0 + ux * b, y0 + uy * b),
                                  wall_thickness=border_thickness)
                self.add(wall, wall.wall_coordinates)


class MapGrande01(MapAbstract):

    def __init__(self,
                 drone_type: Type[DroneAbstract],
                 zones_config: ZonesConfig = (),
                 use_shaders: Optional[bool] = None,
                 seed: Optional[int] = None):
        super().__init__(drone_type, zones_config, seed=seed)
        self._max_timestep_limit = 15000
        self._max_walltime_limit = 3600

        self._size_area = (2 * HALF_W, 2 * HALF_H)

        self._return_area = ReturnArea(size=(260, 300))
        self._return_area_pos = ((-1460, 0), 0)
        self._rescue_center = RescueCenter(size=(70, 180))
        self._rescue_center_pos = ((-1640, 0), 0)

        self._no_com_zone = NoComZone(size=(1300, 2 * ATRIUM + 20))
        self._no_com_zone_pos = ((1050, 0), 0)
        self._no_gps_zone = NoGpsZone(size=(1200, 400))
        self._no_gps_zone_pos = ((-300, -900), 0)
        self._kill_zone = KillZone(size=(120, 110))
        self._kill_zone_pos = ((sum(TROU_O) / 2, -ATRIUM - 80), 0)

        self._wounded_persons_pos = [
            # carrefour : faciles
            (-950, 230), (-950, -230), (-1350, 250),
            # nord
            (-1640, 870),            # pièce cachée (entrée dans le coin haut)
            (-1250, 650), (-700, 1040), (-540, 560),
            (-200, 200),             # mobile, hall centre
            (-150, 980),
            (450, 150),              # hall est, en bas : on y arrive par le haut
            (380, 600),
            (650, 1050),             # placard du hall est
            # sud
            (-600, -100),            # pièce U1
            (100, -110),             # pièce U3, derrière l'écran
            (-1100, -700),           # pièce A2, derrière l'écran
            (-150, -700),            # A4
            (640, -700),             # A6
            (-1640, -1040),          # B1 (par A1)
            (-950, -1050),           # B2 (par A1 puis B1)
            (-840, -1040),           # B3 (par A3)
            (250, -1050),            # B5 (par A4 puis B4)
            # est
            (900, 150),              # mobile, atrium
            (800, 320), (1600, 550), (1300, 820),
            (760, 1020), (1100, 1040),   # allée en cul-de-sac : les plus loin
            (1000, -600), (780, -1050), (1640, -1040), (1450, -500)]
        self._wounded_persons_pos = self._blesses(self._wounded_persons_pos)
        self._wounded_persons_path = {
            7: [(100, 800)],
            21: [(1600, -150)],
        }
        self._number_wounded_persons = len(self._wounded_persons_pos)
        self._wounded_persons: List[WoundedPerson] = []

        self._number_drones = 10
        start = (-1460.0, 0.0)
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

        self._playground = BigClosedPlayground(size=self._size_area, use_shaders=use_shaders, seed=self._seed)
        self._playground.add(self._return_area, self._return_area_pos)
        self._playground.add(self._rescue_center, self._rescue_center_pos)

        self._add_walls()

        if ZoneType.NO_COM_ZONE in self._zones_config:
            self._playground.add(self._no_com_zone, self._no_com_zone_pos)
        if ZoneType.NO_GPS_ZONE in self._zones_config:
            self._playground.add(self._no_gps_zone, self._no_gps_zone_pos)
        if ZoneType.KILL_ZONE in self._zones_config:
            self._playground.add(self._kill_zone, self._kill_zone_pos)

        for i in range(self._number_wounded_persons):
            wounded_person = WoundedPerson(rescue_center=self._rescue_center)
            self._wounded_persons.append(wounded_person)
            init_pos = (self._wounded_persons_pos[i], 0)
            self._playground.add(wounded_person, init_pos)
            if i in self._wounded_persons_path:
                wounded_person.add_pose_to_path(Pose(np.array(init_pos[0])))
                for pt in self._wounded_persons_path[i]:
                    wounded_person.add_pose_to_path(Pose(np.array(list(pt))))

        misc_data = MiscData(size_area=self._size_area,
                             number_drones=self._number_drones,
                             max_timestep_limit=self._max_timestep_limit,
                             max_walltime_limit=self._max_walltime_limit)
        for i in range(self._number_drones):
            drone = drone_type(identifier=i, misc_data=misc_data)
            self._drones.append(drone)
            self._playground.add(drone, self._drones_pos[i])

    def _blesses(self, pos):
        """Positions des blessés ; MapGrande02 en regroupe en tas."""
        return pos

    # ----------------------------------------------------------------------------------------------- murs
    def _wall(self, a, b):
        wall = NormalWall(pos_start=a, pos_end=b, wall_thickness=WALL)
        self._playground.add(wall, wall.wall_coordinates)

    def _box(self, cx, cy, w, h):
        box = NormalBox(up_left_point=(cx - w / 2, cy + h / 2), width=w, height=h)
        self._playground.add(box, box.wall_coordinates)

    def _hwall(self, y, x0, x1, holes=()):
        """Mur horizontal de x0 à x1, percé des trous [(a, b)]."""
        cur = x0
        for a, b in sorted(holes):
            if a > cur:
                self._wall((cur, y), (a, y))
            cur = max(cur, b)
        if x1 > cur:
            self._wall((cur, y), (x1, y))

    def _vwall(self, x, y0, y1, holes=()):
        """Mur vertical de y0 à y1 (y0 < y1), percé des trous [(a, b)]."""
        cur = y0
        for a, b in sorted(holes):
            if a > cur:
                self._wall((x, cur), (x, a))
            cur = max(cur, b)
        if y1 > cur:
            self._wall((x, cur), (x, y1))

    def _add_walls(self):
        # ---- carrefour : murs nord et sud percés des goulots, mur est percé du couloir
        self._hwall(HUB_H, -HALF_W, HUB_E, [GOULOT])
        self._hwall(-HUB_H, -HALF_W, HUB_E, [GOULOT])
        self._vwall(HUB_E, -HUB_H, HUB_H, [(-COULOIR, COULOIR)])

        # ---- couloir est
        self._hwall(COULOIR, HUB_E, EST_O)
        self._hwall(-COULOIR, HUB_E, EST_O)

        # ---- séparation nord / est et sud / est (le couloir arrive dans l'atrium)
        self._vwall(EST_O, COULOIR, HALF_H)
        self._vwall(EST_O, -HALF_H, -COULOIR)

        # ---- nord : deux cloisons en chicane -> trois halls
        self._vwall(N_P1, N_P1_BAS, HALF_H)
        self._vwall(N_P2, COULOIR, N_P2_HAUT)
        # pièce cachée du coin nord-ouest : entrée en haut de son mur est, dans le coin
        self._hwall(820, -HALF_W, -1400)
        self._vwall(-1400, 820, 1000)
        # placard du hall est : entrée à l'ouest, en bas
        self._hwall(900, 500, EST_O)
        self._vwall(500, 1000, HALF_H)
        # piliers des halls
        for cx, cy in [(-1300, 500), (-900, 750), (-620, 500), (-600, 950), (-1050, 1000),
                       (-150, 700), (100, 350), (420, 850)]:
            self._box(cx, cy, 60, 60)

        # ---- sud : couloir dorsal, pièces du haut (U), rangée A, rangée B
        y_top, y_bot = DORSAL[1], DORSAL[0]
        # pièces U (x de -900 à 700, entre le dorsal et le couloir est) : portes sur y = -300
        self._hwall(y_top, HUB_E, EST_O, [(-880, -780), (-210, -110), (50, 150), (580, 680)])
        for x in (-500, -100, 300):
            self._vwall(x, y_top, -COULOIR)
        self._hwall(-200, 0, 200)                      # écran de U3, devant sa porte
        # rangée A : portes sur y = -420
        self._hwall(y_bot, -HALF_W, EST_O,
                    [(-1420, -1320), (-1150, -1050), (-880, -780), (-350, -250), (180, 280), (320, 420)])
        for x in COLS[1:-1]:
            self._vwall(x, RANG_AB, y_bot)
        self._hwall(-520, -1200, -1000)                # écran de A2
        # rangée B : on n'y entre que par certaines pièces A, ou par la pièce B voisine
        self._hwall(RANG_AB, -HALF_W, EST_O, [(-1680, -1580), (-620, -520), (-480, -380), (580, 680)])
        for x in COLS[1:-1]:
            holes = [(-1080, -980)] if x in (-1300, -100) else []
            self._vwall(x, -HALF_H, RANG_AB, holes)

        # ---- est : atrium, entrepôt nord et allée, moitiés sud
        self._hwall(ATRIUM, EST_O, HALF_W, [TROU_E])
        self._hwall(-ATRIUM, EST_O, HALF_W, [TROU_O, TROU_E])
        self._hwall(ALLEE, EST_O, ALLEE_TROU)          # allée : ouverte à l'est seulement
        self._vwall(1150, ATRIUM, 650)                 # entrepôt nord : moitié ouest par le haut
        self._vwall(1200, -800, -ATRIUM)               # sud : deux moitiés reliées par le bas
        for cx, cy in [(1350, 450), (900, 700), (1550, 750), (950, -450), (1450, -750), (900, -850)]:
            self._box(cx, cy, 70, 70)


if __name__ == '__main__':
    the_map = MapGrande01(drone_type=DroneMotionless,
                          zones_config=(ZoneType.NO_COM_ZONE, ZoneType.NO_GPS_ZONE, ZoneType.KILL_ZONE))
    gui = GuiSR(the_map=the_map, use_mouse_measure=True)
    gui.run()
