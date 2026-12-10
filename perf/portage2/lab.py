"""BANC DU PORTAGE A DEUX : un blessé tiré par 2 drones (ou plus) dans le vrai simulateur, sur des cartes de test faites
pour : couloir droit, couloir étroit, créneaux, épingle (demi-tour), coude, porte. La pose vraie du corps physique ne
sert qu'aux mesures et aux vidéos. But : trouver une méthode qui passe partout.

    python perf/portage2/lab.py --layout zig --n 2 --policy tandem
    python perf/portage2/lab.py --all --n 1 2 3          (tableau de toutes les cartes)
    python perf/portage2/lab.py --layout zig --seed 3 --video debug_export/portage2/videos/zig

Une partie : les drones partent près du blessé, le saisissent, le ramènent au centre de secours (ouest). Mesures :
pas du sauvetage, vie perdue, collisions drone-drone, écart maximal à l'axe du couloir.
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract  # noqa: E402
from swarm_rescue.simulation.elements.normal_wall import NormalBox  # noqa: E402
from swarm_rescue.simulation.elements.rescue_center import RescueCenter  # noqa: E402
from swarm_rescue.simulation.elements.return_area import ReturnArea  # noqa: E402
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson  # noqa: E402
from swarm_rescue.simulation.gui_map.closed_playground import ClosedPlayground  # noqa: E402
from swarm_rescue.simulation.gui_map.gui_sr import GuiSR  # noqa: E402
from swarm_rescue.simulation.gui_map.map_abstract import MapAbstract  # noqa: E402
from swarm_rescue.simulation.utils.misc_data import MiscData  # noqa: E402

HW, HH = 500, 280            # carte 1000 x 560, centrée


def rect(xa, xb, ya, yb):
    return (min(xa, xb), max(xa, xb), min(ya, yb), max(ya, yb))


def corridor(path, w):
    """Rectangles libres d'un couloir de largeur w le long d'une ligne brisée (segments horizontaux ou verticaux)."""
    h = w / 2
    return [(min(a[0], b[0]) - h, max(a[0], b[0]) + h, min(a[1], b[1]) - h, max(a[1], b[1]) + h)
            for a, b in zip(path, path[1:])]


def solid_from_free(free):
    """Boîtes qui remplissent la carte SAUF les rectangles libres (découpe en bandes horizontales, fusion)."""
    ys = sorted({-HH, HH} | {v for r in free for v in (r[2], r[3]) if -HH < v < HH})
    out = []
    for ya, yb in zip(ys, ys[1:]):
        ym = (ya + yb) / 2
        cur, row = -HW, []
        for a, b in sorted((r[0], r[1]) for r in free if r[2] < ym < r[3]):
            if a > cur:
                row.append((cur, min(a, HW)))
            cur = max(cur, b)
        if cur < HW:
            row.append((cur, HW))
        for xa, xb in row:
            k = next((i for i, o in enumerate(out) if o[0] == xa and o[1] == xb and o[3] == ya), None)
            if k is not None:
                out[k] = (xa, xb, out[k][2], yb)
            else:
                out.append((xa, xb, ya, yb))
    return [o for o in out if o[1] - o[0] >= 2 and o[3] - o[2] >= 2]


BASE = (-470.0, 0.0)          # centre de secours


def layouts(width: float):
    """Dictionnaire nom -> (rectangles libres, chemin de portage du blessé vers la base, position du blessé)."""
    L = {}
    room_w = rect(-500, -300, -200, 200)
    room_e = rect(300, 500, -200, 200)
    p = [(380, 0), (300, 0), (-300, 0), (-430, 0)]
    L["droit"] = ([room_w, room_e] + corridor([(-300, 0), (300, 0)], width), p, (380, 0))
    zig = [(-300, 0), (-150, 0), (-150, 110), (0, 110), (0, -110), (150, -110), (150, 0), (300, 0)]
    L["zig"] = ([room_w, room_e] + corridor(zig, width), [(380, 0)] + zig[::-1] + [(-430, 0)], (380, 0))
    # épingle : deux branches parallèles, demi-tour de 180 degrés (murs de séparation de 42 px)
    ra = rect(-500, -300, -270, -21)
    rb = rect(-500, -300, 21, 270)
    hp = [(-300, -65), (100, -65), (100, 65), (-300, 65)]
    L["epingle"] = ([ra, rb] + corridor(hp, width), [(-400, 130)] + hp[::-1] + [(-440, -75)], (-400, 130))
    # coude simple, angle droit, puis porte
    cb = [(-300, 0), (0, 0), (0, 150), (300, 150)]
    L["coude"] = ([room_w, rect(300, 500, -50, 250)] + corridor(cb, width), [(380, 150)] + cb[::-1] + [(-430, 0)],
                  (380, 150))
    # porte : mur mince en x = 0, ouverture de `width` ; grande salle de chaque côté
    free = [rect(-500, -4, -250, 250), rect(4, 500, -250, 250), rect(-6, 6, -width / 2, width / 2)]
    L["porte"] = (free, [(380, 0), (30, 0), (-30, 0), (-430, 0)], (380, 0))
    # pièce ouverte, dernière ligne légèrement courbe (deux virages de 35 degrés, sans mur) : le cas simple de fin de partie
    L["libre_s"] = ([rect(-500, 500, -270, 270)], [(380, 0), (120, 0), (-60, 90), (-240, 90), (-430, 0)], (380, 0))
    # même pièce, blessé plus à l'intérieur : place derrière lui pour un assistant qui rattrape
    L["libre_j"] = ([rect(-500, 500, -270, 270)], [(250, 0), (60, 0), (-120, 70), (-300, 70), (-430, 0)], (250, 0))
    L["libre"] = ([rect(-500, 500, -270, 270)], [(380, 0), (-430, 0)], (380, 0))
    return L


class LabMap(MapAbstract):
    def __init__(self, drone_type, layout, width, n_drones, starts, steps, seed=0):
        super().__init__(drone_type, (), seed=seed)
        self._max_timestep_limit = steps
        self._max_walltime_limit = 600
        self._size_area = (2 * HW, 2 * HH)
        free, self.path, wpos = layouts(width)[layout]
        self._return_area = ReturnArea(size=(200, 240))
        self._return_area_pos = ((-360, 0), 0)
        self._rescue_center = RescueCenter(size=(50, 160))
        self._rescue_center_pos = (BASE, 0)
        self._wounded_persons_pos = [wpos]
        self._number_wounded_persons = 1
        self._wounded_persons = []
        self._number_drones = n_drones
        self._drones_pos = starts
        self._drones = []
        self._playground = ClosedPlayground(size=self._size_area, use_shaders=False, seed=self._seed)
        self._playground.add(self._return_area, self._return_area_pos)
        self._playground.add(self._rescue_center, self._rescue_center_pos)
        if layout not in ("libre", "libre_j", "libre_s"):
            for xa, xb, ya, yb in solid_from_free(free):
                box = NormalBox(up_left_point=(xa, yb), width=xb - xa, height=yb - ya)
                self._playground.add(box, box.wall_coordinates)
        w = WoundedPerson(rescue_center=self._rescue_center)
        self._wounded_persons.append(w)
        self._playground.add(w, (wpos, 0))
        misc = MiscData(size_area=self._size_area, number_drones=n_drones, max_timestep_limit=steps,
                        max_walltime_limit=600)
        for i in range(n_drones):
            d = drone_type(identifier=i, misc_data=misc)
            self._drones.append(d)
            self._playground.add(d, self._drones_pos[i])


LAB = {"policy": None}


class LabDrone(DroneAbstract):
    """Drone de banc : toute la décision est dans LAB['policy'] (lit l'état vrai, hors de control())."""

    def __init__(self, identifier=None, misc_data=None, **kw):
        super().__init__(identifier=identifier, misc_data=misc_data, display_lidar_graph=False, **kw)

    cw = 0                      # chocs contre un mur (appels, avant délai de dégât)
    cd = 0                      # chocs contre un autre drone

    def collide_wall(self):
        self.cw += 1
        super().collide_wall()

    def collide_drone(self):
        self.cd += 1
        super().collide_drone()

    def define_message_for_all(self):
        pass

    def control(self):
        cmd = LAB["policy"].command(self)
        if LAB.get("rec") is not None:
            LAB["rec"].step(self, LAB["policy"])
        return cmd


def state(d):
    b = d.base._pm_body
    return np.array(b.position, float), float(b.angle), np.array(b.velocity, float)


def run(layout, width, n, policy_name, steps=1500, seed=0, video=None):
    import policies
    L = layouts(width)[layout]
    path, wpos = L[1], L[2]
    # départ : près du blessé, du côté de la base (les drones arrivent par la route de retour)
    d0 = np.array(path[1]) - np.array(path[0])
    u = d0 / (np.linalg.norm(d0) + 1e-9)
    starts = []
    nrm = np.array([-u[1], u[0]])
    front = policies.POLICIES[policy_name].starts == "front"
    for i in range(n):
        if front:                                           # tous devant, de part et d'autre de l'axe
            side = 1.0 if i % 2 == 0 else -1.0
            pos = np.array(wpos) + u * (60.0 + 40.0 * (i // 2)) + nrm * side * 45.0
        elif float(os.environ.get('JOIN', '0')) and i >= 1:  # assistant : loin derrière, il rattrape
            pos = np.array(wpos) - u * float(os.environ['JOIN'])
        else:
            sgn = 1.0 if i % 2 == 0 else -1.0               # pairs devant (côté chemin), impairs derrière
            pos = np.array(wpos) + u * sgn * (50.0 + 40.0 * (i // 2))
            if float(os.environ.get('JOIN', '0')):          # meneur seul : devant, il saisit tout de suite
                pos = np.array(wpos) + u * 50.0
        starts.append(((float(pos[0]), float(pos[1])), math.atan2(-u[1], -u[0])))
    import pyglet
    pyglet.options.dpi_scaling = "real"                    # APRÈS l'import d'arcade (sinon fenêtre 0 px, Windows)
    the_map = LabMap(LabDrone, layout, width, n, starts, steps, seed)
    kw = {k: float(v) for k, v in (s.split('=') for s in os.environ.get('POLKW', '').split(',') if s)}
    pol = policies.make(policy_name, the_map, path, **kw)
    pol.width = width
    LAB["policy"] = pol
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()
    LAB["rec"] = None
    if video:
        import render
        walls = [] if layout.startswith("libre") else solid_from_free(L[0])
        LAB["rec"] = render.Recorder(video, the_map, walls, layout, width, seed, path)
    gui.run()
    if LAB["rec"] is not None:
        LAB["rec"].close(pol)
    return pol.report(the_map, gui)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", default="droit")
    ap.add_argument("--width", type=float, default=88.0)
    ap.add_argument("--n", type=int, nargs="+", default=[2])
    ap.add_argument("--policy", default="tandem")
    ap.add_argument("--steps", type=int, default=1500)
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--video", help="chemin sans extension de la vidéo à écrire")
    a = ap.parse_args()
    names = list(layouts(a.width)) if a.all else [a.layout]
    for name in names:
        for n in a.n:
            r = run(name, a.width, n, a.policy, a.steps, a.seed, a.video)
            print(f"{name:8s} n={n} {a.policy}: {r}")
