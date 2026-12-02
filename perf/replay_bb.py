"""Vidéo de debug reconstruite APRÈS COUP depuis la boîte noire (bb_*.npz de perf/record_debug.py --bb), sans simulation.

    python perf/replay_bb.py debug_export/<dossier>/bb_<tag>_seed<s>.npz --map MapFinal_2025_26_02 [--t0 2000 --t1 3000]
           [--every 2] [--scale 0.8] [--out replay.mp4]

Mêmes conventions que l'écran de debug (solutions/debug_view.py : table _ROLE importée, pas recopiée) :
couleur et lettre = mission, anneau = pose estimée, point gris foncé = vraie position, trait rouge = erreur, × = cible,
vert = lien radio réel (< 250 px), X gris = drone mort. En plus : anneau épais = manœuvre en cours (esquive, file,
attente-passage, dégagement...), point jaune = blessé porté, points du lidar (quand enregistrés).
À droite, un titre par drone comme les petits panneaux du debug (lettre, mission, points de vie, erreur de pose,
manœuvre) et la santé perdue (barre) avec le total. Fond : capture de la carte (map_data/screenshots/<carte>.png).
Absent (pas dans la boîte noire) : cartes internes, routes, blessés crus, topologie.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import unicodedata

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from video import even, open_video  # noqa: E402
from swarm_rescue.solutions.debug_view import _DEAD, _ROLE  # noqa: E402  (conventions de l'écran de debug)

ROLE = {k.name: (letter, rgb[::-1], label) for k, (letter, rgb, label) in _ROLE.items()}   # RVB -> BGR (OpenCV)
DEAD = _DEAD[::-1]
TRUTH = (70, 70, 70)
RADIO = (120, 200, 120)
CTL_COL = {"esquive": (0, 140, 255), "esquive-autre-côté": (0, 140, 255), "recul": (0, 200, 255), "file": (200, 0, 200),
           "attente-passage": (200, 0, 200), "dégagement": (0, 0, 255), "bloqué": (0, 0, 0)}
FONT = cv2.FONT_HERSHEY_SIMPLEX
COLS = ["t", "drone", "dead", "true_x", "true_y", "true_th", "est_x", "est_y", "tgt_x", "tgt_y", "carry", "health",
        "kind", "ctl"]


def ascii_(s: str) -> str:
    """OpenCV n'écrit que l'ASCII : on retire les accents."""
    return unicodedata.normalize("NFKD", s).encode("ascii", "ignore").decode()


def text(img, s, org, color, size=0.5, bold=1):
    """Texte lisible sur le fond de carte : liseré blanc puis texte en couleur."""
    s = ascii_(s)
    cv2.putText(img, s, org, FONT, size, (255, 255, 255), bold + 3, cv2.LINE_AA)
    cv2.putText(img, s, org, FONT, size, color, bold, cv2.LINE_AA)


def legend(width: int) -> np.ndarray:
    """Légende (sous la liste des drones), générée depuis les mêmes tables que le dessin."""
    rows = [("Missions (couleur + lettre)", None)]
    rows += [(f"{letter}  {label}", ("dot", c)) for letter, c, label in ROLE.values()]
    rows += [("X  drone mort", ("cross", DEAD)), ("Symboles", None),
             ("anneau = pose estimee", ("ring", (30, 100, 235))), ("point gris = vraie position", ("dot", TRUTH)),
             ("trait rouge = erreur de pose", ("line", (0, 0, 255))), ("croix = cible", ("cross", (30, 100, 235))),
             ("trait vert = lien radio (< 250 px)", ("line", RADIO)), ("point jaune = blesse porte", ("dot", (0, 220, 255))),
             ("points = lidar", ("dot", (30, 100, 235))), ("Manoeuvre (anneau epais)", None)]
    seen = set()
    for k, c in CTL_COL.items():
        if c not in seen or k == "file":
            rows.append((k, ("thick", c)))
            seen.add(c)
    rows.append(("barre rouge = sante perdue", ("bar", (60, 60, 220))))
    lh = 20
    img = np.full((lh * len(rows) + 10, width, 3), 255, np.uint8)
    for j, (s, sym) in enumerate(rows):
        y = 16 + j * lh
        if sym is None:
            cv2.putText(img, ascii_(s), (5, y), FONT, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
            continue
        kind, c = sym
        cx = 16
        if kind == "dot":
            cv2.circle(img, (cx, y - 5), 5, c, -1)
        elif kind == "ring":
            cv2.circle(img, (cx, y - 5), 7, c, 2)
        elif kind == "thick":
            cv2.circle(img, (cx, y - 5), 7, c, 3)
        elif kind == "cross":
            cv2.drawMarker(img, (cx, y - 5), c, cv2.MARKER_TILTED_CROSS, 11, 2)
        elif kind == "line":
            cv2.line(img, (cx - 8, y - 5), (cx + 8, y - 5), c, 2)
        elif kind == "bar":
            cv2.rectangle(img, (cx - 8, y - 8), (cx + 8, y - 3), c, -1)
        cv2.putText(img, ascii_(s), (34, y), FONT, 0.45, (40, 40, 40), 1, cv2.LINE_AA)
    return img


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
    f = np.load(a.npz)
    # f[...] sur un .npz relit et décompresse la colonne à CHAQUE accès : on charge une fois les colonnes utiles
    z = {k: f[k] for k in COLS}
    kind_v, ctl_v = [str(s) for s in f["kind__vocab"]], [str(s) for s in f["ctl__vocab"]]
    lidar = f["lidar"] if "lidar" in f.files else None
    lid_t = {int(t): k for k, t in enumerate(f["lidar_t"])} if "lidar_t" in f.files else {}

    bg0 = cv2.imread(os.path.join(ROOT, "map_data", "screenshots", f"{a.map}.png"))
    H, W = bg0.shape[:2]
    bg0 = cv2.addWeighted(bg0, 0.55, np.full_like(bg0, 255), 0.45, 0)
    T, D = z["t"].astype(int), z["drone"].astype(int)
    n = int(D.max()) + 1
    idx = {(int(t), int(d)): i for i, (t, d) in enumerate(zip(T, D))}
    t_first = int(T.min())
    h0 = {d: float(z["health"][idx[(t_first, d)]]) for d in range(n) if (t_first, d) in idx}
    hmax = max(max(h0.values()), 1.0)

    def px(x, y):
        return int(round(x + W / 2)), int(round(H / 2 - y))

    def name(vocab, k):
        k = int(k)
        return vocab[k] if 0 <= k < len(vocab) else ""

    out = a.out or a.npz.replace(".npz", "_replay.mp4")
    vw, panel_w = None, 360
    leg = legend(panel_w)
    for t in range(max(a.t0, t_first), min(a.t1, int(T.max())) + 1, a.every):
        img = bg0.copy()
        rows = {d: idx[(t, d)] for d in range(n) if (t, d) in idx}
        alive = {d: i for d, i in rows.items() if not z["dead"][i] and np.isfinite(z["true_x"][i])}
        P = {d: (float(z["true_x"][i]), float(z["true_y"][i])) for d, i in alive.items()}
        ds = list(P)
        for j, d1 in enumerate(ds):                            # liens radio réels
            for d2 in ds[j + 1:]:
                if math.dist(P[d1], P[d2]) < 250:
                    cv2.line(img, px(*P[d1]), px(*P[d2]), RADIO, 1)
        k = lid_t.get(t)
        for d, i in alive.items():
            letter, c, _ = ROLE.get(name(kind_v, z["kind"][i]), ("?", TRUTH, ""))
            tx, ty = P[d]
            p = px(tx, ty)
            if k is not None and lidar is not None:            # lidar : 181 rayons de -pi à pi (repère drone)
                r = lidar[k, d].astype(float)
                ang = float(z["true_th"][i]) - math.pi + 2 * math.pi * np.arange(r.size) / (r.size - 1)
                ok = np.isfinite(r)
                xs = np.round(tx + r[ok] * np.cos(ang[ok]) + W / 2).astype(int)
                ys = np.round(H / 2 - (ty + r[ok] * np.sin(ang[ok]))).astype(int)
                ok = (xs >= 0) & (xs < W) & (ys >= 0) & (ys < H)
                img[ys[ok], xs[ok]] = c
            if np.isfinite(z["tgt_x"][i]):                     # cible : trait fin et croix
                g = px(float(z["tgt_x"][i]), float(z["tgt_y"][i]))
                cv2.line(img, p, g, c, 1, cv2.LINE_AA)
                cv2.drawMarker(img, g, c, cv2.MARKER_TILTED_CROSS, 9, 2)
            ctl = name(ctl_v, z["ctl"][i])
            if ctl in CTL_COL:                                 # manœuvre en cours
                cv2.circle(img, p, 16, CTL_COL[ctl], 3)
            if np.isfinite(z["est_x"][i]):                     # pose estimée (anneau couleur mission) et erreur
                e = px(float(z["est_x"][i]), float(z["est_y"][i]))
                cv2.line(img, p, e, (0, 0, 255), 1)
                cv2.circle(img, e, 10, c, 2)
            cv2.circle(img, p, 3, TRUTH, -1)
            if z["carry"][i] > 0:
                cv2.circle(img, p, 5, (0, 220, 255), -1)
            text(img, f"{d}{letter}", (p[0] + 11, p[1] - 9), c, 0.55, 2)
        for d, i in rows.items():                              # drones morts : X gris à la dernière position connue
            if z["dead"][i] and np.isfinite(z["true_x"][i]):
                cv2.drawMarker(img, px(float(z["true_x"][i]), float(z["true_y"][i])), DEAD,
                               cv2.MARKER_TILTED_CROSS, 14, 2)
        if a.scale != 1.0:
            img = cv2.resize(img, (int(W * a.scale), int(H * a.scale)), interpolation=cv2.INTER_AREA)
        line_h = 40
        pan = np.full((40 + n * line_h, panel_w, 3), 255, np.uint8)   # titres des drones (comme les petits panneaux)
        tot = 0.0
        for d in range(n):
            i = rows.get(d)
            if i is None:
                continue
            y = 40 + d * line_h
            dead = bool(z["dead"][i])
            lost = h0.get(d, 0.0) if dead else max(h0.get(d, 0.0) - float(z["health"][i]), 0.0)
            tot += lost
            if dead:
                letter, c, label, txt2 = "X", DEAD, "MORT", ""
            else:
                letter, c, label = ROLE.get(name(kind_v, z["kind"][i]), ("?", TRUTH, "?"))
                err = math.hypot(float(z["est_x"][i]) - float(z["true_x"][i]),
                                 float(z["est_y"][i]) - float(z["true_y"][i]))
                ctl = name(ctl_v, z["ctl"][i])
                txt2 = f"pv {float(z['health'][i]):.0f}  err {err:.0f}px" + (f"  {ctl}" if ctl in CTL_COL else "")
            cv2.putText(pan, ascii_(f"D{d} {letter} {label}"), (5, y), FONT, 0.5, c, 2, cv2.LINE_AA)
            L = int((panel_w - 10) * lost / hmax)              # santé perdue
            cv2.rectangle(pan, (5, y + 4), (5 + L, y + 8), (150, 150, 150) if dead else (60, 60, 220), -1)
            if txt2:
                cv2.putText(pan, ascii_(txt2), (5, y + 24), FONT, 0.45, (60, 60, 60), 1, cv2.LINE_AA)
        cv2.putText(pan, f"t={t}  sante perdue {tot:.0f}", (5, 22), FONT, 0.6, (0, 0, 200), 2, cv2.LINE_AA)
        side = np.vstack([pan, leg])
        hh = max(img.shape[0], side.shape[0])                  # même hauteur : on complète en blanc
        pad = lambda m: np.vstack([m, np.full((hh - m.shape[0], m.shape[1], 3), 255, np.uint8)])
        frame = np.ascontiguousarray(even(np.hstack([pad(img), pad(side)])))
        if vw is None:
            vw = open_video(os.path.splitext(out)[0], (frame.shape[1], frame.shape[0]), a.fps)
        vw.write(frame)
    if vw is not None:
        vw.release()
    print("vidéo :", out)


if __name__ == "__main__":
    main()
