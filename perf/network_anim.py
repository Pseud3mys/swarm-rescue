"""Topologie du réseau radio au fil d'une partie (journal de perf/record_debug.py, trace tous les 10 pas).

    python perf/network_anim.py debug_export/stage_full/log_vcarry_seed7.json --map MapFinal_2023_24_01 --out reseau.avi

Radio du simulateur : lien si distance < 250 px (les murs ne coupent pas). Sorties :
  - tableau par tranche de 250 pas : réseaux, drones isolés, plus grand réseau, degré moyen, durée moyenne d'isolement ;
  - animation (une image par échantillon) sur la capture de la carte (map_data/screenshots/<carte>.png) : drones colorés
    par réseau, liens radio, isolés en rouge, lettre de la mission.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RANGE = 250.0
LETTER = {"EXPLORE": "M", "FOLLOW": "S", "VERIFY": "V", "RELAY": "R", "GOTO_WOUNDED": "B", "CARRY": "P", "DROP": "D", "RETURN": "H",
          "IDLE": "I", "RECEIVE": "T"}


def components(pos):
    ids = list(pos)
    adj = {i: [j for j in ids if j != i and math.dist(pos[i], pos[j]) < RANGE] for i in ids}
    seen, comps = set(), []
    for i in ids:
        if i in seen:
            continue
        st, c = [i], set()
        while st:
            u = st.pop()
            if u in c:
                continue
            c.add(u)
            st += adj[u]
        seen |= c
        comps.append(c)
    return adj, comps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--map", default="MapFinal_2023_24_01")
    ap.add_argument("--out", default="")
    ap.add_argument("--bin", type=int, default=250)
    ap.add_argument("--steps-per-s", type=float, default=120.0,
                    help="pas de simulation par seconde de vidéo (120 = vidéo de debug enregistrée avec --every 4)")
    a = ap.parse_args()
    d = json.load(open(a.log))
    frames = collections.defaultdict(dict)
    for t, dr, x, y, v, kind, tg, carry in d["trace"]:
        frames[t][dr] = (x, y, kind, carry)
    stats = collections.defaultdict(list)
    iso_since, iso_runs = {}, []
    for t in sorted(frames):
        pos = {k: (v[0], v[1]) for k, v in frames[t].items()}
        adj, comps = components(pos)
        iso = [i for i in pos if not adj[i]]
        b = t // a.bin
        stats[b].append((len(comps), len(iso), max(len(c) for c in comps), sum(len(v) for v in adj.values()) / len(pos)))
        for i in pos:
            if i in iso and i not in iso_since:
                iso_since[i] = t
            elif i not in iso and i in iso_since:
                iso_runs.append((iso_since.pop(i), t - iso_since[i] if i in iso_since else 0))
    print(f"| pas | réseaux | isolés | plus grand réseau | degré moyen |")
    print("|---|---|---|---|---|")
    for b in sorted(stats):
        s = stats[b]
        n = len(s)
        print(f"| {b * a.bin}-{(b + 1) * a.bin} | {sum(x[0] for x in s) / n:.1f} | {sum(x[1] for x in s) / n:.1f} | "
              f"{sum(x[2] for x in s) / n:.1f} | {sum(x[3] for x in s) / n:.1f} |")
    if not a.out:
        return
    import cv2
    import numpy as np
    import sys
    sys.path.insert(0, os.path.join(ROOT, "src"))
    from swarm_rescue.solutions.debug_view import _ROLE           # mêmes couleurs / lettres que l'écran de debug
    from swarm_rescue.solutions.swarm.schema import MissionKind
    role = {k.name: (v[0], v[1]) for k, v in _ROLE.items()}
    bg = cv2.imread(os.path.join(ROOT, "map_data", "screenshots", f"{a.map}.png"))
    bg = (bg * 0.35 + 165).astype(np.uint8)
    H, W = bg.shape[:2]
    pal = [(40, 160, 40), (220, 90, 30), (200, 60, 200), (30, 140, 220), (0, 170, 170), (120, 80, 200), (60, 60, 160),
           (150, 150, 0), (90, 60, 30), (0, 110, 255)]
    step = (sorted(frames)[1] - sorted(frames)[0]) if len(frames) > 1 else 10
    vw = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*"MJPG"), max(1, round(a.steps_per_s / step)), (W, H))
    for t in sorted(frames):
        img = bg.copy()
        pos = {k: (v[0], v[1]) for k, v in frames[t].items()}
        adj, comps = components(pos)
        comps.sort(key=lambda c: (-len(c), min(c)))
        ccol = {i: pal[k % len(pal)] for k, c in enumerate(comps) for i in c}
        px = {i: (int(p[0] + W / 2), int(H / 2 - p[1])) for i, p in pos.items()}
        for i, js in adj.items():
            for j in js:
                if i < j:
                    cv2.line(img, px[i], px[j], ccol[i], 3)
        n_iso = 0
        for i, (x, y, kind, carry) in frames[t].items():
            letter, rgb = role.get(kind, ("?", (120, 120, 120)))
            bgr = (rgb[2], rgb[1], rgb[0])
            if not adj[i]:
                n_iso += 1
                cv2.circle(img, px[i], 17, (0, 0, 0), 3)                    # isolé : anneau noir épais
            cv2.circle(img, px[i], int(RANGE), ccol[i] if adj[i] else (90, 90, 90), 1)
            cv2.circle(img, px[i], 11 if carry else 8, bgr, -1)
            cv2.putText(img, f"{i}{letter}", (px[i][0] + 12, px[i][1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, bgr, 2)
        cv2.rectangle(img, (0, 0), (W, 34), (255, 255, 255), -1)
        cv2.putText(img, f"pas {t}   reseaux {len(comps)}   isoles {n_iso}   plus grand {len(comps[0])}",
                    (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 180), 2)
        cv2.putText(img, "couleur du drone = mission (comme le debug) ; trait = lien radio, couleur = reseau ; "
                    "anneau noir = isole ; gros point = porte un blesse", (10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 0, 0), 1)
        vw.write(img)
    vw.release()
    print("animation :", a.out)


if __name__ == "__main__":
    main()
