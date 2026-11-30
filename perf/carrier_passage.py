"""Comment les autres laissent passer un porteur ? Depuis la boîte noire d'une partie.

    python perf/carrier_passage.py debug_export/<dossier>/bb_<tag>.npz [--x0 740 --x1 860]

Pour chaque rencontre porteur / autre drone (l'autre passe à moins de 80 px du porteur), on mesure, séparément avec et
sans radio (radio de l'autre au plus près) :
  - écart au plus près entre les deux (px) : centre à centre ; le porteur traîne son blessé derrière lui ;
  - de combien l'autre s'est écarté : distance entre sa position quand le porteur était à 80 px et sa position au plus
    près, et son écart latéral à la trajectoire du porteur à ce moment ;
  - mode de l'autre au plus près (esquive, rangé, route…), et nombre de drones à moins de 60 px du porteur ;
  - vitesse du porteur au plus près (un porteur ralenti = passage mal libéré).
Option --x0 / --x1 : ne garder que les rencontres dont le porteur est dans cette bande de x (un couloir).
"""
import argparse
import collections

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bb")
    ap.add_argument("--x0", type=float, default=-1e9)
    ap.add_argument("--x1", type=float, default=1e9)
    a = ap.parse_args()
    b = np.load(a.bb, allow_pickle=True)
    dr, t = b["drone"].astype(int), b["t"].astype(int)
    X, Y, VX, VY = b["true_x"], b["true_y"], b["vx"], b["vy"]
    ctlv = [str(v) for v in b["ctl__vocab"]]
    n = int(dr.max()) + 1
    T = int(t.max()) + 1
    P = np.full((T, n, 2), np.nan)
    V = np.full((T, n, 2), np.nan)
    C = np.zeros((T, n), bool)
    R = np.zeros((T, n), bool)
    M = np.full((T, n), -1, int)
    P[t, dr] = np.stack([X, Y], 1)
    V[t, dr] = np.stack([VX, VY], 1)
    C[t, dr] = b["carry"] > 0
    R[t, dr] = b["comm"] > 0.5
    M[t, dr] = b["ctl"]
    out = {True: [], False: []}
    for c in range(n):
        for o in range(n):
            if o == c:
                continue
            d = np.linalg.norm(P[:, c] - P[:, o], axis=1)
            near = C[:, c] & ~C[:, o] & (d < 80)
            ts = np.where(near)[0]
            if ts.size == 0:
                continue
            # rencontres = suites de pas consécutifs (trou > 30 pas : nouvelle rencontre)
            cuts = np.split(ts, np.where(np.diff(ts) > 30)[0] + 1)
            for seg in cuts:
                k = seg[np.nanargmin(d[seg])]
                if not (a.x0 <= P[k, c, 0] <= a.x1):
                    continue
                k0 = seg[0]
                v = V[k, c]
                sv = float(np.linalg.norm(v))
                u = v / sv if sv > 0.2 else None
                rel = P[k, o] - P[k, c]
                lat = abs(float(rel[0] * u[1] - rel[1] * u[0])) if u is not None else float("nan")
                moved = float(np.linalg.norm(P[k, o] - P[k0, o]))
                crowd = int(np.sum(np.linalg.norm(P[k] - P[k, c], axis=1) < 60)) - 1
                mo = ctlv[M[k, o]] if M[k, o] >= 0 else "route"
                out[bool(R[k, o])].append((float(d[k]), lat, moved, mo, crowd, sv, k, c, o))
    for radio in (True, False):
        rows = out[radio]
        print(f"{'AVEC' if radio else 'SANS'} radio : {len(rows)} rencontres porteur / autre")
        if not rows:
            continue
        arr = np.array([r[:3] for r in rows], float)
        print(f"   écart au plus près : médiane {np.nanmedian(arr[:, 0]):.0f} px, < 35 px (contact) "
              f"{int((arr[:, 0] < 35).sum())}")
        print(f"   écart latéral à sa trajectoire : médiane {np.nanmedian(arr[:, 1]):.0f} px ; l'autre s'est déplacé "
              f"de {np.nanmedian(arr[:, 2]):.0f} px (médiane) depuis que le porteur était à 80 px")
        print(f"   mode de l'autre au plus près : {dict(collections.Counter(r[3] for r in rows).most_common(5))}")
        print(f"   drones autour du porteur (< 60 px) : {dict(collections.Counter(min(r[4], 4) for r in rows))}"
              f" (4 = 4 et plus)")
        sp = np.array([r[5] for r in rows])
        print(f"   vitesse du porteur au plus près : médiane {np.median(sp):.1f} px/pas, < 1 px/pas {int((sp < 1).sum())}")


if __name__ == "__main__":
    main()
