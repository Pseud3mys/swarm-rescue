"""Rejoue hors ligne la logique des zones sans radio (solutions/swarm/zones.py) sur une boîte noire.

    python perf/nocom_offline.py debug_export/<dossier>/bb_<tag>.npz [--every 50] [--lease 10] [--depth 200]

Reconstruit depuis la boîte noire (vraies positions, radio coupée ou non) ce que l'essaim publierait : portes (perte et
retour de la radio, orientées vers l'intérieur), liens (porte d'entrée, porte de sortie de chaque passage), et l'état
de chaque drone au dernier pas où il avait la radio. Diffusion supposée parfaite (borne haute). Affiche, au fil de la
partie, les zones trouvées et les drones comptés dedans / en route, comparés aux drones vraiment sans radio.
"""
from __future__ import annotations

import argparse
import os
import sys
from types import SimpleNamespace

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
from swarm_rescue.solutions.swarm import zones  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("--every", type=int, default=50)
    ap.add_argument("--lease", type=int, default=10)
    ap.add_argument("--depth", type=float, default=200.0)
    a = ap.parse_args()
    f = np.load(a.npz)
    T, D = f["t"].astype(int), f["drone"].astype(int)
    n, t0 = int(D.max()) + 1, int(T.min())
    nt = int(T.max()) - t0 + 1

    def col(k):
        out = np.full((nt, n), np.nan)
        out[T - t0, D] = f[k].astype(float)
        return out

    X, Y, CM, H = col("true_x"), col("true_y"), col("comm"), col("health")
    TX, TY = col("tgt_x"), col("tgt_y")
    gates, links = [], []                  # (pas d'apparition, porte) ; (pas, (entrée, sortie))
    for d in range(n):
        entry = None
        for i in range(10, nt):
            if not (np.isfinite(CM[i, d]) and np.isfinite(CM[i - 1, d])) or CM[i, d] == CM[i - 1, d]:
                continue
            u = np.array((X[i, d] - X[i - 10, d], Y[i, d] - Y[i - 10, d]))
            if not np.isfinite(u).all() or np.linalg.norm(u) < 5.0:
                continue
            u = u / np.linalg.norm(u) * (1 if CM[i, d] == 0 else -1)      # vers l'intérieur
            g = (float(X[i - 1, d]), float(Y[i - 1, d]), float(u[0]), float(u[1]))
            gates.append((i, g))
            if CM[i, d] == 0:
                entry = zones.gate_id(g)
            elif entry is not None:
                if zones.gate_id(g) != entry:
                    links.append((i, (entry, zones.gate_id(g))))
                entry = None
    errs = []
    for i in range(0, nt, a.every):
        ag = []
        for d in range(n):
            ok = np.nonzero(CM[:i + 1, d] == 1)[0]
            if not len(ok) or not np.isfinite(H[i, d]):
                continue
            j = int(ok[-1])
            v = (X[j, d] - X[max(j - 5, 0), d]) / 5.0, (Y[j, d] - Y[max(j - 5, 0), d]) / 5.0
            tgt = (TX[j, d], TY[j, d]) if np.isfinite(TX[j, d]) else None
            ag.append(SimpleNamespace(origin=d, t=j + t0, pos=(X[j, d], Y[j, d]), vel=v, health=H[i, d],
                                      mission=SimpleNamespace(target=tgt)))
        zs = zones.group_gates([g for k, g in gates if k <= i], [l for k, l in links if k <= i])
        zones.count_drones(zs, ag, i + t0, a.lease, a.depth)
        truth = int(np.nansum(CM[i] == 0))
        counted = len(set().union(*[z.inside for z in zs.values()])) if zs else 0
        errs.append(counted - truth)
        desc = " ; ".join(f"{z.zid[1:]}: {len(z.gates)} portes, dedans {sorted(z.inside)}, en route {sorted(z.heading)}"
                          for z in zs.values() if z.count)
        print(f"t={i + t0:5d} sans radio (vrai) {truth} | comptés dedans {counted} | {len(zs)} zones | {desc}")
    e = np.array(errs)
    print(f"écart compté - vrai : moyenne {e.mean():+.2f}, |écart| moyen {np.abs(e).mean():.2f}, max {e.max():+d} / {e.min():+d}")


if __name__ == "__main__":
    main()
