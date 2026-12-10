"""Murs de la grille de l'agent par DROITES MOYENNES : les faces (frontière libre / occupé) à angle droit, puis les angles
comme rencontres d'extrémités. Évite les contours dentelés (murs 2-3 fois trop épais sur la grille).

    python faces_grille.py          # score sur les parties sauvegardées (coins vrais retrouvés / coins justes)
"""
from __future__ import annotations

import numpy as np

RES = 8.0
NORMALES = ((0, 1), (0, -1), (1, 0), (-1, 0))                     # (nx, ny), monde, y vers le haut


def faces(view, min_cells=4, gap=2):
    """[(nx, ny, position du plan, a0, a1)] en px depuis le coin bas-gauche. view : [ix, iy], log-odds."""
    v = np.asarray(view)
    occ, free = v >= 5, v <= -3
    out = []
    for nx, ny in NORMALES:
        axis = 0 if nx else 1                                    # axe de la normale dans view
        sg = nx or ny
        near1 = np.roll(free, -sg, axis=axis)
        near2 = np.roll(free, -2 * sg, axis=axis) & ~np.roll(occ, -sg, axis=axis)
        M = occ & (near1 | near2)                                # cases occupées qui touchent le libre de ce côté
        if nx:
            M = M                                                # [plan, long]
        else:
            M = M.T
        M = M.copy()
        while True:
            score = M.sum(1) + np.r_[M[1:].sum(1), 0] + np.r_[0, M[:-1].sum(1)]
            score = np.where(M.sum(1) > 0, score + 2 * M.sum(1), 0)
            r = int(np.argmax(score))
            if M[r].sum() == 0:
                break
            band = M[max(r - 1, 0):r + 2]
            along = np.nonzero(band.any(0))[0]
            runs = np.split(along, np.nonzero(np.diff(along) > gap + 1)[0] + 1) if len(along) else []
            for run in runs:
                if len(run) < min_cells:
                    continue
                rows, cols = np.nonzero(band[:, run])
                plane = max(r - 1, 0) + float(rows.mean())
                pos = (plane + (1.0 if sg > 0 else 0.0)) * RES
                out.append((nx, ny, pos, float(run[0]) * RES, float(run[-1] + 1) * RES))
            M[max(r - 1, 0):r + 2, :] = False
    return out


def coins(F, tol=22.0):
    """[(x, y, convexe, face horizontale, face verticale)] : extrémités de faces perpendiculaires qui se rencontrent."""
    H = [f for f in F if f[1] != 0]                              # horizontales : plan y, longueur en x
    V = [f for f in F if f[0] != 0]                              # verticales : plan x, longueur en y
    out = []
    for h in H:
        _, ny, y, x0, x1 = h
        for sx, xe in ((-1, x0), (1, x1)):
            best = None
            for f in V:
                nx, _, x, y0, y1 = f
                for sy, ye in ((-1, y0), (1, y1)):
                    d = max(abs(xe - x), abs(ye - y))
                    if d <= tol and (best is None or d < best[0]):
                        if nx == sx and ny == sy:
                            best = (d, x, y, True, h, f)
                        elif nx == -sx and ny == -sy:
                            best = (d, x, y, False, h, f)
            if best:
                out.append(best[1:])
    return out


def main():
    from audit_sites import vraie_carte
    from postes import contours, vertices
    from variantes_grille import PARTIES, masque  # noqa: F401
    tot = [0, 0, 0, 0]
    for name, f in PARTIES:
        c, _, _ = vraie_carte(name)
        view = np.load(f)["map_d0"][-1]
        H, W = c.occ.shape
        half = np.array([(W - 120) / 2, (H - 120) / 2])
        ref = []
        for P in contours(c, 2.0):
            for v in vertices(P, c):
                if not v["flat"] and min(v["la"], v["lb"]) >= 40 and (abs(v["a"][0]) > 0.97 or abs(v["a"][1]) > 0.97):
                    p = v["V"] - c.off
                    ix, iy = ((p + half) // RES).astype(int)
                    if (view[max(ix - 4, 0):ix + 5, max(iy - 4, 0):iy + 5] <= -3).mean() > 0.2:      # coin vu
                        ref.append((p, v["convex"]))
        got = [(np.array([x, y]) - half, conv) for x, y, conv, _, _ in coins(faces(view))]
        hit = sum(any(k == conv and np.hypot(*(p - q)) <= 24 for q, k in got) for p, conv in ref)
        ok = sum(any(k == conv and np.hypot(*(p - q)) <= 24 for p, conv in ref) for q, k in got)
        for i, val in enumerate((hit, len(ref), ok, len(got))):
            tot[i] += val
        print(f"{f.split('bb_')[-1]:34s} coins vus retrouvés {hit}/{len(ref)}, justes {ok}/{len(got)}", flush=True)
    h, r, ok, g = tot
    print(f"TOTAL droites : retrouvés {h}/{r} ({h / r:.0%}), justes {ok}/{g} ({ok / max(g, 1):.0%})")


if __name__ == "__main__":
    main()
