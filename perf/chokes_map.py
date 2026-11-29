"""Goulots et points clés sur la VRAIE carte, sans simulation (calibrage de keypoints.chokepoints).

    python perf/chokes_map.py --map MapFinal_2025_26_02 --narrow 25 30 35 --out debug_export/chokes

La carte des murs du simulateur est découpée en cases de 8 px (comme la carte d'occupation des drones : case occupée si
un pixel de mur y tombe), puis passée à la MÊME fonction que les drones (keypoints.chokepoints). Sortie : liste des
goulots (largeur, entrées) et une image par seuil (cases étroites en violet, entrées en rouge).
"""
from __future__ import annotations

import argparse
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


class TruthGrid:
    """Carte d'occupation minimale (même interface que gridmap pour keypoints) tirée de l'image des murs."""

    def __init__(self, wall_img: np.ndarray, res: float = 8.0):
        from swarm_rescue.solutions.swarm.gridmap import FREE_THR, OCC_THR
        H, W = wall_img.shape                                   # image : lignes = y vers le bas
        self.res = res
        self.half = np.array((W / 2.0, H / 2.0))
        nx, ny = int(np.ceil(W / res)), int(np.ceil(H / res))
        self.w0, self.h0 = nx, ny
        pad =np.zeros((ny * int(res), nx * int(res)), bool)
        pad[:H, :W] = wall_img
        cells = pad.reshape(ny, int(res), nx, int(res)).any(axis=(1, 3))   # [ligne image, colonne]
        occ = cells[::-1, :].T                                  # -> [ix (x), iy (y vers le haut)]
        self._view = np.where(occ, OCC_THR + 20, FREE_THR - 20).astype(np.int16)

    def view(self):
        return self._view

    def world_to_cell(self, xy):
        idx = np.floor((np.asarray(xy, float).reshape(-1, 2) + self.half) / self.res).astype(int)
        return (np.clip(idx[:, 0], 0, self.w0 - 1), np.clip(idx[:, 1], 0, self.h0 - 1))

    def cell_to_world(self, ix, iy):
        c = np.stack((np.asarray(ix), np.asarray(iy)), axis=-1).astype(float)
        return (c + 0.5) * self.res - self.half


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapFinal_2025_26_02")
    ap.add_argument("--narrow", type=float, nargs="+", default=[25.0, 30.0, 35.0])
    ap.add_argument("--out", default="debug_export/chokes")
    a = ap.parse_args()
    import cv2
    os.environ["SWARM_DEBUG"] = "0"
    os.chdir(ROOT)
    from bench import find_map
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.my_drone_motionless import MyDroneMotionless
    import pyglet
    pyglet.options.dpi_scaling = "real"
    m = find_map(a.map)(drone_type=MyDroneMotionless, zones_config=(), seed=0)
    m._max_timestep_limit = 1
    GuiSR(the_map=m, draw_interactive=False, headless=True).run()
    img = m.explored_map._map_playground
    img = img[..., 0] if img.ndim == 3 else img
    wall = img < 128
    from swarm_rescue.solutions.swarm import keypoints
    g = TruthGrid(wall)
    os.makedirs(a.out, exist_ok=True)
    for nar_px in a.narrow:
        nar, chokes, topo = keypoints.chokepoints(g, narrow_px=nar_px, wide_px=nar_px + 10.0)
        cnt = {k: sum(c.cls == k for c in chokes) for k in ("un", "deux", "large")}
        print(f"\n== {len(topo.regions)} régions, {len(topo.links)} interfaces ; passages : {cnt['un']} « un » "
              f"(< {2 * nar_px:.0f} px), {cnt['deux']} « deux » (< {2 * nar_px + 20:.0f} px), {cnt['large']} larges")
        for c in sorted(chokes, key=lambda c: c.width):
            print(f"   [{c.cls}] {c.kind} {c.id} largeur {c.width:.0f} px milieu {c.pos} entrées {c.entrances}")
        # image : x vers la droite, y vers le haut -> lignes = y inversé
        vis = cv2.cvtColor(np.where(wall, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
        zc = np.kron(nar.T[::-1, :], np.ones((int(g.res), int(g.res)), np.int8))[:wall.shape[0], :wall.shape[1]]
        for k, bgr in ((3, (200, 235, 200)), (2, (240, 225, 170)), (1, (235, 180, 210))):   # large, deux, un
            vis[zc == k] = bgr
        col = {"un": (0, 0, 220), "deux": (0, 150, 255), "large": (0, 170, 0)}     # BGR : rouge, orange, vert

        def px(xy):
            return int(xy[0] + g.half[0]), int(g.half[1] - xy[1])
        for c in chokes:                                    # carré = porte, losange = couloir ; points = entrées
            x, y = px(c.pos)
            if c.kind == "porte":
                cv2.rectangle(vis, (x - 8, y - 8), (x + 8, y + 8), col[c.cls], 3)
            else:
                cv2.polylines(vis, [np.array([(x, y - 11), (x + 11, y), (x, y + 11), (x - 11, y)])], True,
                              col[c.cls], 3)
            for e in c.entrances:
                cv2.circle(vis, px(e), 4, col[c.cls], -1)
        p = os.path.join(a.out, f"goulots_{a.map}_{int(nar_px)}.png")
        cv2.imwrite(p, vis)
        print("   image :", p)


if __name__ == "__main__":
    main()
