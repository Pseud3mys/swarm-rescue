"""Comparaison de façons de construire la carte depuis la grille de l'agent, sur les parties sauvegardées : part des bouts de
mur vrais retrouvés (sommets convexes vrais retrouvés aussi)."""
import sys
import cv2
import numpy as np
from scipy import ndimage as ndi
from audit_sites import vraie_carte
from postes import Carte, contours, vertices

D = "../../debug_export"
PARTIES = [("MapFinal_2025_26_02", f"{D}/opp_cost_r250_2026-12-09/bb_F02_r250_opp_s7_seed7.npz"),
           ("MapFinal_2025_26_02", f"{D}/opp_cost_r250_2026-12-09/bb_F02_r250_opp_s11_seed11.npz"),
           ("MapIntermediate01", f"{D}/intermediaire1_explo_2026-12-08/bb_nogps_seed1.npz"),
           ("MapIntermediate01", f"{D}/intermediaire1_explo_2026-12-08/bb_none_seed1.npz")]


def masque(view, mode):
    v = view.T
    occ = v >= 5
    free = v <= -3
    if mode == "occ":
        return cv2.morphologyEx(occ.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)), free
    f = cv2.medianBlur((free & ~occ).astype(np.uint8), 3)
    if mode == "pas_libre":
        return (1 - f).astype(np.uint8), f > 0
    if mode == "pas_libre_ferme":
        f = cv2.morphologyEx(f, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) & (~occ).astype(np.uint8)
        return (1 - f).astype(np.uint8), f > 0
    if mode == "signe":                                        # vue lissée : la face est au passage libre / occupé
        s = cv2.GaussianBlur(np.clip(v, -20, 20).astype(np.float32), (0, 0), 0.7)
        return (s > -2).astype(np.uint8), s < -2
    raise ValueError(mode)


def coins(c, eps):
    out = []
    for P in contours(c, eps):
        out += [(v["V"], v["convex"]) for v in vertices(P, c) if not v["flat"] and min(v["la"], v["lb"]) >= 20]
    return out


def main():
    modes = sys.argv[1:] or ["occ", "pas_libre", "pas_libre_ferme", "signe"]
    tot = {}
    for name, f in PARTIES:
        c, base, _ = vraie_carte(name)
        H, W = c.occ.shape
        view = np.load(f)["map_d0"][-1]
        ref = [V - c.off for V, conv in coins(c, 2.0) if conv]
        for m in modes:
            occ, free = masque(view, m)
            for eps in (6.0, 10.0, 14.0):
                k = np.ones((8, 8), np.uint8)
                pad = 60
                g = Carte(np.pad(np.kron(occ, k), pad), np.pad(np.kron(free.astype(np.uint8), k), pad),
                          np.array([(W - 120) / 2, (H - 120) / 2]) + pad, grid=True)
                got = [V - g.off for V, conv in coins(g, eps) if conv]
                hit = sum(any(np.hypot(*(a - b)) <= 24 for b in got) for a in ref)
                ok = sum(any(np.hypot(*(a - b)) <= 24 for a in ref) for b in got)
                t = tot.setdefault((m, eps), [0, 0, 0, 0])
                t[0] += hit; t[1] += len(ref); t[2] += ok; t[3] += len(got)
    for (m, eps), (h, r, ok, g) in tot.items():
        print(f"{m:16s} eps {eps:4.1f} : coins retrouvés {h}/{r} ({h / r:.0%}), coins trouvés qui sont vrais {ok}/{g} ({ok / max(g, 1):.0%})")


if __name__ == "__main__":
    main()
