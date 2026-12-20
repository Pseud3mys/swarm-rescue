"""Portages d'une ou plusieurs parties agent_slam, lus dans les boîtes noires (bb.jsonl) : durée saisi -> déposé de
chaque portage, somme, dernier dépôt. Sert à comparer deux réglages (SLAM_CARRY_SIDE=devant / auto) sur M02, F02...

    python perf/portage2/outils/portages.py debug_export/slam/m02_s7_devant.bb.jsonl debug_export/slam/m02_s7_auto.bb.jsonl
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from fin_partie import carries, load  # noqa: E402

for p in sys.argv[1:]:
    head, rows = load(p)
    C = carries(rows)
    d = [t1 - t0 for _, t0, t1, _ in C]
    print(f"{os.path.basename(p)} : {len(C)} portages, somme {sum(d)} pas, moyenne {sum(d) / max(len(d), 1):.0f}, "
          f"dernier dépôt {max((t1 for _, _, t1, _ in C), default=None)} ; durées {d}")
