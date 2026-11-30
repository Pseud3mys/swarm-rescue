"""Vidéo de debug reconstruite APRÈS COUP depuis la boîte noire (bb_*.npz de perf/record_debug.py --bb), sans simulation.

    python perf/replay_bb.py debug_export/<dossier>/bb_<tag>_seed<s>.npz --map MapFinal_2025_26_02 [--t0 2000 --t1 3000]
           [--every 2] [--scale 0.8] [--out replay.avi]

Fond : capture de la carte (map_data/screenshots/<carte>.png). Par drone : vraie position (disque coloré), position
estimée (cercle) et l'erreur entre les deux, trait vers sa cible, lettre de la mission, manœuvre en cours (esquive,
file, attente-passage, dégagement), blessé porté (point jaune), lidar (quand enregistré), liaisons radio réelles
(< 250 px). À droite : points de santé perdus par drone (mort : gris) et total. Rien des cartes internes ni des routes
(pas dans la boîte noire).
"""
from __future__ import annotations

import argparse
import math
import os

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LETTER = {"EXPLORE": "E", "FOLLOW": "S", "RELAY": "R", "GOTO_WOUNDED": "B", "CARRY": "P", "DROP": "D", "RETURN": "H",
          "IDLE": "I", "RECEIVE": "T"}
CTL_COL = {"esquive": (0, 140, 255), "esquive-autre-côté": (0, 140, 255), "recul": (0, 200, 255), "file": (200, 0, 200),
           "attente-passage": (200, 0, 200), "dégagement": (0, 0, 255), "bloqué": (0, 0, 0)}
PALETTE = [(31, 119, 180), (255, 127, 14), (44, 160, 44), (214, 39, 40), (148, 103, 189), (140, 86, 75),
           (227, 119, 194), (127, 127, 127), (188, 189, 34), (23, 190, 207)]


def col(name, z, i):
    v = z[name + "__vocab"]
    k = int(z[name][i])
    return str(v[k]) if 0 <= k < len(v) else ""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("--map", required=True)
    ap.add_argument("--t0", type=int, default=0)
    ap.add_argument("--t1", type=int, default=10 ** 9)
    ap.add_argument("--every", type=int, default=2)
    ap.add_argument("--scale", type=float, default=0.8)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    z = np.load(a.npz)
    bg0 = cv2.imread(os.path.join(ROOT, "map_data", "screenshots", f"{a.map}.png"))
    H, W = bg0.shape[:2]
    bg0 = cv2.addWeighted(bg0, 0.55, np.full_like(bg0, 255), 0.45, 0)
    T, D = z["t"].astype(int), z["drone"].astype(int)
    n = int(D.max()) + 1
    idx = {}
    for i, (t, d) in enumerate(zip(T, D)):
        idx[(t, d)] = i
    lid_t = {int(t): k for k, t in enumerate(z["lidar_t"])} if "lidar_t" in z.files else {}
    h0 = {d: float(z["health"][idx[(int(T.min()), d)]]) for d in range(n) if (int(T.min()), d) in idx}
    px = lambda x, y: (int(round(x + W / 2)), int(round(H / 2 - y)))
    out = a.out or a.npz.replace(".npz", f"_replay_{a.t0}.avi")
    vw, panel_w = None, 260
    for t in range(max(a.t0, int(T.min())), min(a.t1, int(T.max())) + 1, a.every):
        img = bg0.copy()
        rows = {d: idx[(t, d)] for d in range(n) if (t, d) in idx}
        alive = {d: i for d, i in rows.items() if not z["dead"][i] and np.isfinite(z["true_x"][i])}
        P = {d: (float(z["true_x"][i]), float(z["true_y"][i])) for d, i in alive.items()}
        for d1 in P:                                           # liaisons radio réelles
            for d2 in P:
                if d1 < d2 and math.dist(P[d1], P[d2]) < 250:
                    cv2.line(img, px(*P[d1]), px(*P[d2]), (210, 210, 210), 1)
        k = lid_t.get(t)
        for d, i in alive.items():
            c = PALETTE[d % len(PALETTE)]
            tx, ty = P[d]
            if k is not None:                                  # lidar : 181 rayons de -pi à pi (repère drone)
                r = z["lidar"][k, d].astype(float)
                th = float(z["true_th"][i])
                for j in range(0, r.size, 3):
                    if np.isfinite(r[j]):
                        ang = th - math.pi + 2 * math.pi * j / (r.size - 1)
                        cv2.circle(img, px(tx + r[j] * math.cos(ang), ty + r[j] * math.sin(ang)), 1, c, -1)
            if np.isfinite(z["est_x"][i]):
                ex, ey = float(z["est_x"][i]), float(z["est_y"][i])
                cv2.line(img, px(tx, ty), px(ex, ey), (0, 0, 255), 1)
                cv2.circle(img, px(ex, ey), 11, c, 1)
            if np.isfinite(z["tgt_x"][i]):
                cv2.line(img, px(tx, ty), px(float(z["tgt_x"][i]), float(z["tgt_y"][i])), c, 1, cv2.LINE_AA)
            cv2.circle(img, px(tx, ty), 10, c, -1)
            ctl = col("ctl", z, i)
            if ctl in CTL_COL:
                cv2.circle(img, px(tx, ty), 15, CTL_COL[ctl], 2)
            if z["carry"][i] > 0:
                cv2.circle(img, px(tx, ty), 4, (0, 220, 255), -1)
            lab = f"{d}{LETTER.get(col('kind', z, i), '?')}"
            cv2.putText(img, lab, (px(tx, ty)[0] + 11, px(tx, ty)[1] - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        if a.scale != 1.0:
            img = cv2.resize(img, (int(W * a.scale), int(H * a.scale)))
        h, w = img.shape[:2]
        pan = np.full((h, panel_w, 3), 255, np.uint8)          # santé perdue par drone
        tot, bar_h = 0.0, max(min((h - 60) // max(n, 1), 28), 8)
        for d in range(n):
            i = rows.get(d)
            if i is None:
                continue
            dead = bool(z["dead"][i])
            lost = h0.get(d, 1.0) if dead else max(h0.get(d, 0.0) - float(z["health"][i]), 0.0)
            tot += 0 if dead else lost
            y = 40 + d * bar_h
            L = int((panel_w - 50) * lost / max(max(h0.values()), 1.0))
            cv2.rectangle(pan, (40, y), (40 + L, y + bar_h - 4), (150, 150, 150) if dead else (60, 60, 220), -1)
            cv2.putText(pan, f"D{d}", (5, y + bar_h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        cv2.putText(pan, f"sante perdue {tot:.0f}", (5, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1)
        frame = np.hstack([img, pan])
        cv2.putText(frame, f"t={t}", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 200), 2)
        if vw is None:
            vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"MJPG"), a.fps, (frame.shape[1], frame.shape[0]))
        vw.write(frame)
    if vw is not None:
        vw.release()
    print("vidéo :", out)


if __name__ == "__main__":
    main()
