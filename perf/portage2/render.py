"""Vidéo d'une partie du banc : vue de dessus dessinée à partir de la vérité du simulateur (affichage seulement)."""
from __future__ import annotations

import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from video import open_video  # noqa: E402

W, H, TOP = 1000, 560, 60
TITLES = {"droit": "Straight corridor", "libre_s": "Open room, two soft bends", "coude": "90 degree corner",
          "zig": "Zigzag", "epingle": "U-turn", "porte": "Door", "libre": "Open room",
          "libre_j": "Second drone joins on the way"}
COLORS = [(200, 110, 30), (40, 140, 40), (150, 60, 150), (30, 150, 200)]      # BGR


def px(p):
    return int(round(p[0] + W / 2)), int(round(H / 2 - p[1] + TOP))


def radius(entity):
    bb = [s.bb for s in entity._pm_shapes] if hasattr(entity, "_pm_shapes") else [s.bb for s in entity._pm_body.shapes]
    return max((b.right - b.left) / 2 for b in bb)


class Recorder:
    def __init__(self, stem, the_map, walls, layout, width, seed, path):
        os.makedirs(os.path.dirname(os.path.abspath(stem)), exist_ok=True)
        self.out = open_video(stem, (W, H + TOP), fps=30)
        self.map = the_map
        self.w = the_map._wounded_persons[0]
        self.title = TITLES.get(layout, layout)
        if layout in ("droit", "zig", "epingle", "coude", "porte"):
            self.title += f", {width:.0f} px"
        self.seed = seed
        self.bg = np.full((H + TOP, W, 3), 245, np.uint8)
        for xa, xb, ya, yb in walls:
            cv2.rectangle(self.bg, px((xa, yb)), px((xb, ya)), (110, 110, 110), -1)
        cv2.rectangle(self.bg, px((-495, 80)), px((-445, -80)), (120, 200, 250), -1)       # centre de secours
        cv2.putText(self.bg, "BASE", px((-490, -95)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (40, 120, 200), 1, cv2.LINE_AA)
        for a, b in zip(path, path[1:]):                                                   # route prévue, en tirets
            a, b = np.array(a, float), np.array(b, float)
            n = max(1, int(np.hypot(*(b - a)) // 16))
            for i in range(n):
                cv2.line(self.bg, px(a + (b - a) * i / n), px(a + (b - a) * (i + 0.5) / n), (190, 190, 190), 1, cv2.LINE_AA)
        self.last = None
        self.after = 0

    def step(self, d, pol):
        """Appelé par chaque drone ; une image par pas, au tour du dernier drone."""
        if d.identifier != len(self.map._drones) - 1 or self.after > 20:
            return
        if pol.t_rescue is not None:
            self.after += 1
        img = self.bg.copy()
        gone = self.w.removed
        if not gone:
            wp = tuple(self.w._pm_body.position)
        for x in self.map._drones:
            b = x.base._pm_body
            p, th = tuple(b.position), float(b.angle)
            col = COLORS[x.identifier % len(COLORS)]
            if x.grasped_wounded_persons() and not gone:
                cv2.line(img, px(p), px(wp), col, 3, cv2.LINE_AA)
            cv2.circle(img, px(p), 13, col, -1, cv2.LINE_AA)
            cv2.line(img, px(p), px((p[0] + 13 * math.cos(th), p[1] + 13 * math.sin(th))), (255, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(img, str(x.identifier + 1), (px(p)[0] - 5, px(p)[1] - 17), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1,
                        cv2.LINE_AA)
        if not gone:
            cv2.circle(img, px(wp), 10, (40, 40, 220), -1, cv2.LINE_AA)
        self.last = img
        self.write(img, pol)

    def write(self, img, pol):
        img = img.copy()
        n = len(self.map._drones)
        cv2.putText(img, f"{self.title}  -  {n} drone{'s' if n > 1 else ''}  -  seed {self.seed}", (12, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (30, 30, 30), 2, cv2.LINE_AA)
        parts = []
        for x in self.map._drones:
            state = "holding" if x.grasped_wounded_persons() else ("let go" if x.identifier in pol.released else "free")
            parts.append(f"drone {x.identifier + 1}: {state}, health {x.drone_health:.0f}")
        done = "   -   RESCUED" if pol.t_rescue is not None else ""
        cv2.putText(img, f"step {pol.t}     " + "     ".join(parts) + done, (12, 49), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (60, 60, 60), 1, cv2.LINE_AA)
        self.out.write(img)

    def close(self, pol):
        if self.last is not None:
            for _ in range(45):                                # image finale tenue 1,5 s
                self.write(self.last, pol)
        self.out.release()
