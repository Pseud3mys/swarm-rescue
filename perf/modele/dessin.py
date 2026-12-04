"""Vidéo d'une partie du modèle, aux couleurs et lettres de mission de l'écran de debug (navette : N, violet)."""
from __future__ import annotations

import os

import cv2
import numpy as np

import modele  # noqa: F401
from reference import RES, marks


def video(ar, rec, r, out, title):
    """Vidéo : mêmes couleurs et lettres de mission que le debug (debug_view._ROLE via replay_bb)."""
    from replay_bb import DEAD, ROLE, text
    role = lambda k: ROLE.get(k, ("N", (200, 0, 200), "navette"))
    from video import even, open_video
    H, W = ar.opaque.shape
    side, top = 330, 46
    bg = np.full((H, W, 3), 255, np.uint8)
    bg[ar.opaque] = (60, 60, 60)
    cells = np.zeros(ar.nx * ar.ny, bool)
    vw = None
    for f in rec:
        img = bg.copy()
        world = np.unpackbits(f["world"])[:cells.size].astype(bool).reshape(ar.nx, ar.ny).T
        own = np.unpackbits(f["own"])[:cells.size].astype(bool).reshape(ar.nx, ar.ny).T
        big = lambda m: cv2.resize(m.astype(np.uint8), (ar.nx * RES, ar.ny * RES), interpolation=cv2.INTER_NEAREST) > 0
        a = img[:ar.ny * RES, :ar.nx * RES]
        free = ~ar.opaque[:ar.ny * RES, :ar.nx * RES]
        a[free & ~big(world)] = (205, 205, 205)             # personne ne l'a vu
        a[free & big(own)] = (200, 235, 255)                # un seul drone le sait
        if ar.kill:
            x, y = ar.kill[0] + ar.off[0], ar.off[1] - ar.kill[1]
            text(img, "zone mortelle", (int(x) - 50, int(y)), (0, 0, 220))
        for q, (_, c, xy) in enumerate(ar.wounded):
            if q not in f["taken"]:
                o = (int(xy[0] + ar.off[0]), int(ar.off[1] - xy[1]))
                cv2.circle(img, o, 9, (0, 200, 255) if q in f["found"] else (170, 170, 170), -1)
                cv2.circle(img, o, 9, (0, 0, 0), 1)
        P = [tuple(int(x) for x in ar.px[c]) for c in f["pos"]]
        for i in range(len(f["pos"])):
            for j in range(i):
                if f["A"][i, j]:
                    cv2.line(img, P[i], P[j], (120, 200, 120), 1, cv2.LINE_AA)
        for i in range(len(f["pos"])):
            if f["kind"][i] == "DEAD":
                continue
            letter, col, _ = role(f["kind"][i])
            cv2.polylines(img, [f["path"][i].astype(np.int32)], False, col, 2, cv2.LINE_AA)
            cv2.drawMarker(img, tuple(int(x) for x in f["path"][i][-1]), col, cv2.MARKER_TILTED_CROSS, 12, 2)
        for i in range(len(f["pos"])):
            if f["kind"][i] == "DEAD":
                cv2.drawMarker(img, P[i], DEAD, cv2.MARKER_TILTED_CROSS, 16, 3)
                text(img, f"{i}X", (P[i][0] + 12, P[i][1] - 8), DEAD, 0.55)
                continue
            letter, col, _ = role(f["kind"][i])
            cv2.circle(img, P[i], 12, col, -1, cv2.LINE_AA)
            if f["kind"][i] == "CARRY":
                cv2.circle(img, P[i], 5, (0, 255, 255), -1)
            text(img, f"{i}{letter}", (P[i][0] + 12, P[i][1] - 8), col, 0.55)
        pan = np.full((H + top, W + side, 3), 245, np.uint8)
        pan[top:, :W] = img
        pan[:top, :] = (40, 40, 160)
        text(pan, f"MODELE (PAS UNE SIMULATION) : {title}", (10, 30), (40, 40, 160), 0.65)
        y = top + 26
        for s in (f"pas {f['t']}", f"sauves {f['saved']}/{len(ar.wounded)}, trouves {len(f['found'])}", f"explore {100 * (world.T.ravel() & ar.reach).sum() / ar.reach.sum():.0f} %"):
            text(pan, s, (W + 10, y), (0, 0, 0), 0.6)
            y += 26
        for i in range(len(f["pos"])):
            letter, col, lab = ("X", DEAD, "MORT") if f["kind"][i] == "DEAD" else role(f["kind"][i])
            text(pan, f"{i} {letter} {lab}"[:34], (W + 10, y), col, 0.5)
            y += 22
        y += 10
        for s, c in (("gris : jamais vu", (120, 120, 120)), ("creme : vu par un seul drone", (60, 140, 190)), ("jaune : blesse trouve", (0, 150, 200)),
                     ("rond gris : pas encore trouve", (130, 130, 130)), ("vert : lien radio", (60, 150, 60)), ("trait : chemin, croix : cible", (0, 0, 0))):
            text(pan, s, (W + 10, y), c, 0.45)
            y += 20
        pan = even(pan)
        if vw is None:
            os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
            vw = open_video(os.path.splitext(out)[0], (pan.shape[1], pan.shape[0]), 20)
        vw.write(np.ascontiguousarray(pan))
    vw.release()
    print(f"{title} : sauvés {marks(r['saved'].values())}, dernier pas {r['end']}, répartition du temps {r['share']}\nécrit {out}")
