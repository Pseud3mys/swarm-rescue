"""Contexte de chaque choc (perte d'un point de vie), depuis la boîte noire et le journal d'une partie.

    python perf/hits_context.py debug_export/<dossier>/log_<tag>.json

Pour chaque choc : mode du contrôleur, voisin le plus proche (vraies positions), mur le plus proche (lidar), vitesse.
Classement :
  - « contre un drone » : un autre drone à moins de 35 px (contact) ;
  - « mur, voisin proche » : un drone à moins de 80 px (gêne, esquive) ;
  - « mur seul » : personne à moins de 80 px (frottement de mur sans voisin) ;
et, pour les chocs contre un drone, le délai entre la première réaction (mode autre que « route ») et le choc.
Plus les chocs des drones garés près de la base (relais / retour à moins de 150 px du centre de secours).
"""
import collections
import json
import os
import sys

import numpy as np


def main():
    lp = sys.argv[1]
    d = json.load(open(lp))
    bp = lp.replace("log_", "bb_").replace(".json", ".npz")
    b = np.load(bp, allow_pickle=True)
    dr, t = b["drone"], b["t"]
    X, Y = b["true_x"], b["true_y"]
    voc = [str(v) for v in b["ctl__vocab"]]
    idx = {(int(tt), int(dd)): i for i, (tt, dd) in enumerate(zip(t, dr))}
    rc = None
    for c in d.get("carry_log", []):
        pass
    # centre de secours approché : moyenne des positions des porteurs au moment de la dépose
    drops = [(r[3][0], r[3][1]) for r in d["missions"] if r[2] == "DROP"]
    if drops:
        rc = np.mean(np.array(drops, float), axis=0)
    cls = collections.Counter()
    by_mode = collections.defaultdict(collections.Counter)
    delays, base_hits = [], collections.Counter()
    for h in d["hits"]:
        tt, me, role, mode = h[0], h[1], h[6], h[-1]
        i = idx.get((tt, me))
        if i is None:
            continue
        same_t = np.where(t == tt)[0]
        others = [j for j in same_t if dr[j] != me and not b["dead"][j]]
        dn = min((float(np.hypot(X[j] - X[i], Y[j] - Y[i])) for j in others), default=1e9)
        c = "contre un drone" if dn < 35 else ("mur, voisin proche" if dn < 80 else "mur seul")
        cls[c] += 1
        by_mode[c][mode] += 1
        if c == "contre un drone":
            k = 0                                   # pas depuis la première réaction (mode autre que route)
            while k < 60:
                ii = idx.get((tt - k - 1, me))
                if ii is None or b["ctl"][ii] < 0 or voc[b["ctl"][ii]] == "route":
                    break
                k += 1
            delays.append(k)
        if rc is not None and role in ("IDLE", "RELAY", "VERIFY", "RETURN") and float(np.hypot(X[i] - rc[0], Y[i] - rc[1])) < 150:
            base_hits[c] += 1
    n = sum(cls.values())
    print(f"{os.path.basename(lp)} : {n} chocs")
    for c, k in cls.most_common():
        print(f"  {c:20s} {k:4d} ({100 * k / max(n, 1):3.0f} %)  modes {dict(by_mode[c].most_common(4))}")
    if delays:
        dl = np.array(delays)
        print(f"  contre un drone : en réaction depuis 0 pas (aucune réaction) {int((dl == 0).sum())}, 1-5 pas "
              f"{int(((dl > 0) & (dl <= 5)).sum())}, > 5 pas {int((dl > 5).sum())}")
    print(f"  relais / retour près de la base (< 150 px) : {sum(base_hits.values())} {dict(base_hits)}")


if __name__ == "__main__":
    main()
