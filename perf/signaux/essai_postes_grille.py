"""Postes détectés sur les cartes SAUVEGARDÉES de l'agent (grille 8 px, vraies parties bruitées, record_debug --bb-map)
comparés aux postes de la vraie carte.

    python perf/signaux/essai_postes_grille.py CARTE fichier.npz [fichier.npz ...]
"""
from __future__ import annotations

import sys

import numpy as np

from audit_sites import vraie_carte
from postes import compare, depuis_grille, detect


def main():
    name, files = sys.argv[1], sys.argv[2:]
    c, base, _ = vraie_carte(name)
    H, W = c.occ.shape
    half = ((W - 120) / 2, (H - 120) / 2)
    ref = detect(c, base_xy=base)
    for f in files:
        view = np.load(f, allow_pickle=True)["map_d0"][-1]
        g = depuis_grille(view, 8, half)
        found = detect(g, base_xy=base)
        free = float((view <= -3).sum() * 64) / float(c.free.sum())
        r = compare(ref, found, tol=32.0)
        par = {}
        for s in found:
            m = any(q["contexte"] == s["contexte"] and abs(q["x"] - s["x"]) <= 32 and abs(q["y"] - s["y"]) <= 32 for q in ref)
            t = par.setdefault(s["contexte"], [0, 0])
            t[0] += m
            t[1] += 1
        print(f"{f.split('bb_')[-1]:34s} libre vu {free:.0%} | {r} | par contexte (justes/trouvés) {par}")


if __name__ == "__main__":
    main()
