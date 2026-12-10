"""Les vidéos du portage à deux : une par situation, chacune sur un seed différent (autant de mesures en plus).
Les parties sont jouées l'une après l'autre.   python perf/portage2/make_videos.py [noms...]"""
from __future__ import annotations

import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(os.path.dirname(HERE)), "debug_export", "portage2", "videos")
CASES = {  # nom : (carte, largeur, seed, variables d'environnement)
    "1_straight": ("droit", 88, 1, {}),
    "2_soft_bends": ("libre_s", 88, 2, {}),
    "3_corner": ("coude", 88, 3, {}),
    "4_zigzag": ("zig", 88, 4, {}),
    "5_u_turn": ("epingle", 88, 5, {}),
    "6_join": ("libre_j", 88, 6, {"JOIN": "200"}),
    "7_narrow_straight": ("droit", 48, 7, {}),
}

if __name__ == "__main__":
    for name, (layout, width, seed, env) in CASES.items():
        if sys.argv[1:] and name not in sys.argv[1:]:
            continue
        r = subprocess.run([sys.executable, "-u", os.path.join(HERE, "lab.py"), "--layout", layout, "--width", str(width),
                            "--steps", "800", "--seed", str(seed), "--video", os.path.join(OUT, name)],
                           env={**os.environ, **env}, capture_output=True, text=True)
        line = next((x for x in r.stdout.splitlines() if "arrivee" in x), None)
        print(f"{name} seed={seed}: {line or r.stderr[-800:]}", flush=True)
