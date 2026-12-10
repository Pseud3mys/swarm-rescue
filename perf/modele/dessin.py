"""Vidéo d'une partie du modèle, aux couleurs et lettres de mission de l'écran de debug (navette : N, violet)."""
from __future__ import annotations

import os

import cv2
import numpy as np

import modele  # noqa: F401
from reference import RES, marks


JAUNE, ORANGE, GRIS = (0, 200, 255), (0, 110, 245), (170, 170, 170)


def tas(items, d=14):
    """Regroupe [(position, nb de drones qui savent)] à moins de d px (ronds qui se recouvriraient) :
    [(position du premier, nb de blessés, le moins su du tas)]."""
    out = []
    for o, n in items:
        for k, (o2, m, n2) in enumerate(out):
            if abs(o[0] - o2[0]) < d and abs(o[1] - o2[1]) < d:
                out[k] = (o2, m + 1, min(n, n2))
                break
        else:
            out.append((o, 1, n))
    return out


def rond(img, o, m, c):
    """Un rond ; s'il y a plusieurs blessés au même endroit, un peu plus gros avec leur nombre dessus."""
    r = 9 if m == 1 else 12
    cv2.circle(img, o, r, c, -1, cv2.LINE_AA)
    cv2.circle(img, o, r, (0, 0, 0), 1, cv2.LINE_AA)
    if m > 1:
        s = str(m)
        (tw, th), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
        cv2.putText(img, s, (o[0] - tw // 2, o[1] + th // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)


def blesses(img, ar, f):
    """Blessés libres à leur VRAIE place (déplacés par les déposes des relais) : jaune si au moins 2 drones vivants le
    savent là, orange si un seul, gris si personne. En pâle, là où des drones le croient encore et où il n'est plus
    (déposé ailleurs, ou déjà pris). Plusieurs blessés au même endroit : un rond avec leur nombre, couleur du moins su.
    Images du modèle oracle (sans W ni crus) : tout est su de tous."""
    W0 = [c for _, c, _ in ar.wounded]
    W, crus = f.get("W", W0), f.get("crus")
    px = lambda q, c: ((int(ar.wounded[q][2][0] + ar.off[0]), int(ar.off[1] - ar.wounded[q][2][1])) if c == W0[q]
                       else tuple(int(x) for x in ar.px[c]))
    col = lambda n: JAUNE if n >= 2 else ORANGE if n == 1 else GRIS
    pale = img.copy()
    crus_ici = [(px(q, c), n) for q, cs in (crus or {}).items() for c, n in cs.items()
                if q in f["taken"] or c != W[q]]
    for o, m, n in tas(crus_ici):
        rond(pale, o, m, col(n))
    cv2.addWeighted(pale, 0.35, img, 0.65, 0, dst=img)
    vrais = [(px(q, W[q]), (crus or {}).get(q, {}).get(W[q], 0) if crus is not None else (2 if q in f["found"] else 0))
             for q in range(len(W)) if q not in f["taken"]]
    for o, m, n in tas(vrais):
        rond(img, o, m, col(n))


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
        blesses(img, ar, f)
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
            if f["kind"][i] in ("CARRY", "PORTE"):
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
        for s, c in (("gris : jamais vu", (120, 120, 120)), ("creme : vu par un seul drone", (60, 140, 190)),
                     ("rond jaune : blesse su de 2 drones +", (0, 150, 200)), ("rond orange : su d'un seul drone", ORANGE),
                     ("rond gris : personne ne le sait la", (130, 130, 130)),
                     ("pale : cru la, n'y est plus", (90, 90, 90)), ("chiffre : blesses au meme endroit", (0, 0, 0)),
                     ("vert : lien radio", (60, 150, 60)), ("trait : chemin, croix : cible", (0, 0, 0))):
            text(pan, s, (W + 10, y), c, 0.45)
            y += 20
        pan = even(pan)
        if vw is None:
            os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
            vw = open_video(os.path.splitext(out)[0], (pan.shape[1], pan.shape[0]), 20)
        vw.write(np.ascontiguousarray(pan))
    vw.release()
    print(f"{title} : sauvés {marks(r['saved'].values())}, dernier pas {r['end']}, répartition du temps {r['share']}\nécrit {out}")
