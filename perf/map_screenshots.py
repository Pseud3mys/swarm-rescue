"""Capture de chaque carte au pas 0, avec TOUTES les zones spéciales (pas de communication, pas de GPS, zone mortelle),
pour voir à quoi ressemble chaque carte. Drones immobiles (aucun calcul de solution), sans fenêtre, ~2 s par carte.

    python perf/map_screenshots.py                     # toutes les cartes -> map_data/screenshots/<carte>.png
    python perf/map_screenshots.py MapMedium02 MapFinal_2023_24_01
    python perf/map_screenshots.py --no-zones          # sans les zones

Les images existantes de map_data/ (sources des outils de génération de cartes) ne sont pas touchées.
"""
from __future__ import annotations

import argparse
import importlib
import os
import pkgutil
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))


def all_maps():
    import swarm_rescue.maps as maps
    from swarm_rescue.simulation.gui_map.map_abstract import MapAbstract
    out = {}
    for m in pkgutil.iter_modules(maps.__path__):
        if not m.name.startswith("map_"):
            continue
        mod = importlib.import_module(f"swarm_rescue.maps.{m.name}")
        for name, obj in vars(mod).items():
            if isinstance(obj, type) and issubclass(obj, MapAbstract) and obj is not MapAbstract \
                    and obj.__module__ == mod.__name__:
                out[name] = obj
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("maps", nargs="*", help="noms de classes (défaut : toutes)")
    ap.add_argument("--no-zones", action="store_true")
    ap.add_argument("--out", default="map_data/screenshots")
    a = ap.parse_args()
    os.environ["SWARM_DEBUG"] = "0"
    os.chdir(ROOT)
    import cv2
    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.my_drone_motionless import MyDroneMotionless
    import pyglet
    pyglet.options.dpi_scaling = "real"                    # APRÈS l'import d'arcade (Windows HiDPI)

    os.makedirs(a.out, exist_ok=True)
    zones = () if a.no_zones else (ZoneType.NO_COM_ZONE, ZoneType.NO_GPS_ZONE, ZoneType.KILL_ZONE)
    maps = all_maps()
    names = a.maps or sorted(maps)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import test_maps                                       # cartes de test de perf/ : seulement si on les nomme
    maps.update({n: getattr(test_maps, n) for n in names if n not in maps and hasattr(test_maps, n)})
    for name in names:
        try:
            the_map = maps[name](drone_type=MyDroneMotionless, zones_config=zones, seed=0)
        except Exception as e:                             # carte qui n'accepte pas ces arguments (ex. aléatoire)
            print(f"{name}: ignorée ({e})")
            continue
        the_map._max_timestep_limit = 1
        gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
        gui.run()
        img = gui.last_image
        if img is None:
            print(f"{name}: pas d'image")
            continue
        img = cv2.normalize(src=img, dst=None, alpha=0, beta=255, norm_type=cv2.NORM_MINMAX, dtype=cv2.CV_8U)
        # portes (murs qui disparaissent) : identiques aux murs à l'écran, on les surligne avec leur pas d'ouverture
        w, h = the_map._size_area
        k = img.shape[1] / w
        for (x0, y0), (x1, y1), opens_at in getattr(the_map, "doors", ()):
            p0 = (int((x0 + w / 2) * k), int((h / 2 - y0) * k))
            p1 = (int((x1 + w / 2) * k), int((h / 2 - y1) * k))
            cv2.line(img, p0, p1, (0, 140, 255), 7)
            cv2.putText(img, f"porte {opens_at}", (p0[0] + 8, p0[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 90, 220), 2, cv2.LINE_AA)
        path = os.path.join(a.out, f"{name}.png")
        cv2.imwrite(path, img)
        print(f"{name}: {path} {img.shape[1]}x{img.shape[0]}")
        try:
            the_map.playground.cleanup()
        except Exception:
            pass


if __name__ == "__main__":
    main()
