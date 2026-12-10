"""Postes (postes.py) sur les cartes du dépôt : liste par carte (json), comptes, cartes annotées.

    python perf/signaux/audit_sites.py [carte ...]      # sans argument : 2025-26, Medium, Intermediate, Grande
Sorties : perf/signaux/cartes_spots/<carte>.json et .png (orientation du jeu).
"""
from __future__ import annotations

import json
import os
import sys

import cv2
import numpy as np

from audit_cartes import DroneMotionless, NormalBox, NormalWall, WoundedPerson, ROOT  # noqa: F401
from postes import Carte, detect

sys.path.insert(0, os.path.join(ROOT, "perf"))
from map_screenshots import all_maps  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cartes_spots")
DEFAUT = ("MapFinal_2025_26", "MapMedium", "MapIntermediate", "MapGrande")
# BGR, une couleur par classe (nom)
COL = {"droite près": (60, 60, 230), "droite loin": (40, 150, 255), "gauche près": (200, 120, 20), "gauche loin": (200, 200, 40),
       "mur droit près": (60, 60, 230), "mur droit loin": (40, 150, 255), "mur gauche près": (200, 120, 20),
       "mur gauche loin": (200, 200, 40), "jambage droit": (60, 60, 230), "jambage gauche": (200, 120, 20),
       "bout": (60, 180, 60), "bout droite": (60, 180, 60), "bout gauche": (130, 90, 20), "haut": (180, 60, 180), "bas": (60, 180, 60), "gauche": (200, 120, 20), "droite": (60, 60, 230)}
LETTRE = {"porte": "P", "couloir": "C", "fin de mur": "F", "angle extérieur": "E", "angle intérieur": "I", "carré": "Q"}


def vraie_carte(name):
    """(Carte au px depuis les murs vrais, base, blessés naturels, grandeurs du monde)."""
    m = all_maps()[name](drone_type=DroneMotionless, zones_config=())
    pg = m._playground
    W, H = pg.size
    pad = 60
    occ = np.zeros((int(H) + 2 * pad, int(W) + 2 * pad), np.uint8)
    off = np.array([W / 2 + pad, H / 2 + pad])
    for sh in pg.space.shapes:
        if isinstance(pg.get_entity_from_shape(sh), (NormalWall, NormalBox)) and hasattr(sh, "get_vertices"):
            pts = np.array([sh.body.local_to_world(v) for v in sh.get_vertices()]) + off
            cv2.fillPoly(occ, [np.round(pts).astype(np.int32)], 1)
    free = np.zeros(occ.shape, bool)
    free[pad:-pad, pad:-pad] = True
    free &= occ == 0
    nat = [tuple(float(v) for v in w.true_position()) for w in pg.elements if isinstance(w, WoundedPerson)]
    base = next((tuple(float(v) for v in e.position) for e in pg.elements if type(e).__name__ == "RescueCenter"), None)
    return Carte(occ, free, off), base, nat


def annoter(c, sites, nat, path):
    img = cv2.cvtColor((1 - c.occ) * 235 + 20, cv2.COLOR_GRAY2BGR).astype(np.uint8)
    H = img.shape[0]
    img = cv2.flip(img, 0)                                         # raster y vers le haut -> image comme le jeu

    def px(x, y):
        return int(round(x + c.off[0])), int(H - 1 - round(y + c.off[1]))
    for s in sites:
        for cl in s["classes"]:
            nm, p = cl["nom"], px(cl["x"], cl["y"])
            col = COL.get(nm) or COL[("droite " if nm.startswith("droit") else "gauche ") + nm.split()[-1]]
            cv2.circle(img, p, 12, col, -1)
            if "côté" in nm:                                  # faces d'une porte : b = côté base, f = côté fond
                cv2.putText(img, "b" if "base" in nm else "f", (p[0] - 4, p[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                            (255, 255, 255), 1)
        a = px(s["x"], s["y"])
        cv2.putText(img, f"{LETTRE[s['contexte']]}{'p' if s['passage'] else ''}{s['n_classes']}", (a[0] - 10, a[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 0, 0), 1)
    for x, y in nat:
        cv2.circle(img, px(x, y), 13, (0, 0, 0), 2)
    y = 20
    for name in ("droite près", "droite loin", "gauche près", "gauche loin", "bout", "haut"):
        cv2.circle(img, (16, y), 8, COL[name], -1)
        cv2.putText(img, name + (" (ou mur / jambage)" if name.endswith("près") else ""), (30, y + 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
        y += 22
    cv2.putText(img, "F fin de mur (Fp : aussi jambage d un passage), E angle ext, I angle int, Q carre + nombre de classes ; "
                     "cercle noir = blesse de la carte", (10, y + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    cv2.imwrite(path, img)


def main():
    names = sys.argv[1:] or [n for n in sorted(all_maps()) if n.startswith(DEFAUT)]
    os.makedirs(OUT, exist_ok=True)
    for name in names:
        c, base, nat = vraie_carte(name)
        S = detect(c, base_xy=base, naturels=nat)
        with open(os.path.join(OUT, f"{name}.json"), "w", encoding="utf8") as f:
            json.dump(dict(carte=name, base=base, sites=S), f, ensure_ascii=False, indent=0)
        annoter(c, S, nat, os.path.join(OUT, f"{name}.png"))
        tab = {}
        for s in S:
            tab.setdefault(s["contexte"], {}).setdefault(s["n_classes"], 0)
            tab[s["contexte"]][s["n_classes"]] += 1
        print(f"{name:22s} {len(S):3d} sites | " + " | ".join(
            f"{k}: " + ", ".join(f"{v} à {n} cl" for n, v in sorted(t.items())) for k, t in tab.items()), flush=True)


if __name__ == "__main__":
    main()
