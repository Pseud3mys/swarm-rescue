"""Erreur de position (estimée - vraie), sans vidéo, et son lien avec les chocs (journal de perf/record_debug.py).

    python perf/pose_errors.py debug_export/<dossier>/log_<tag>_seed<s>.json

- erreur médiane / p90 / max, avec et sans GPS, en portant ou non ;
- par drone : erreur max et quand ;
- épisodes d'erreur > 15 px : début, durée, pic, GPS ou non, et chocs (pertes de santé) dans les 20 pas avant le
  début -> l'erreur suit-elle les chocs ?
"""
from __future__ import annotations

import argparse
import collections
import json

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--thr", type=float, default=15.0)
    a = ap.parse_args()
    d = json.load(open(a.log))
    P = d.get("pose", [])
    if not P:
        print("pas de série 'pose' (journal antérieur)")
        return
    def stats(rows):
        e = np.array([r[2] for r in rows]) if rows else np.zeros(1)
        return f"n={len(rows):5d} médiane {np.median(e):5.1f} p90 {np.percentile(e, 90):5.1f} max {e.max():6.1f}"
    print("tout         ", stats(P))
    print("avec GPS     ", stats([r for r in P if r[4]]))
    print("sans GPS     ", stats([r for r in P if not r[4]]))
    print("en portant   ", stats([r for r in P if r[5]]))
    by = collections.defaultdict(list)
    for r in P:
        by[r[1]].append(r)
    print("\npar drone (max) :", {k: (max(v, key=lambda r: r[2])[2], max(v, key=lambda r: r[2])[0]) for k, v in sorted(by.items())})
    hits = collections.defaultdict(list)
    for t, dr, loss, dmin, wall, carry, kind, nocom in d.get("hits", []):
        hits[dr].append((t, loss, "drone" if dmin < 35 else ("mur" if 0 <= wall < 20 else "autre")))
    print(f"\népisodes d'erreur > {a.thr} px :")
    n_ep, n_hit = 0, 0
    for dr, rows in sorted(by.items()):
        ep = None
        for t, _, e, sg, gps, carry in rows + [(10 ** 9, dr, 0.0, 0.0, True, False)]:
            if e > a.thr and ep is None:
                ep = [t, t, e, gps, sg]
            elif e > a.thr:
                ep[1], ep[2] = t, max(ep[2], e)
            elif ep is not None:
                h = [x for x in hits[dr] if ep[0] - 20 <= x[0] <= ep[0]]
                n_ep += 1
                n_hit += bool(h)
                print(f"  D{dr} t={ep[0]}-{ep[1]} pic {ep[2]:.0f} px, sigma {ep[4]:.0f}, {'GPS' if ep[3] else 'SANS GPS'}"
                      f", chocs juste avant : {[(x[0], x[2], x[1]) for x in h] or 'aucun'}")
                ep = None
    if n_ep:
        print(f"\n{n_hit}/{n_ep} épisodes précédés d'un choc (20 pas)")


if __name__ == "__main__":
    main()
