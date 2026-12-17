"""Mesure de bouchon sur une boîte noire (swarm_bench.py --bb) : les porteurs avancent-ils ?

    python perf/slam/porteurs_lents.py PARTIE.bb.jsonl[.gz] [AUTRE ...]

Une ligne par partie : pas-porteur (un drone qui porte, à plus de 120 px du centre de secours), part de ceux où il a avancé
de moins de 0,8 px/pas sur 20 pas (« lents »), vitesse moyenne, points de vie perdus en chocs, dernier pas. À lire en
comparant des parties de la même carte ET de plusieurs graines : une seule partie ne dit rien (le jeu est chaotique, voir
docs/BUGS_OUVERTS.md, § H bis : F02 va de 900 à 5 000 pas lents selon la partie). Compléter avec `bb.py` pour savoir qui est autour.
Pour voir la règle de bouchon qui agit pas à pas sur un drone : SLAM_TRACE=drone:pas0:pas1 (avoid.TRACE).
"""
from __future__ import annotations

import gzip
import json
import sys

import numpy as np

SLOW_V = 0.8            # px/pas moyens sur WINDOW pas : en dessous, le porteur est « lent »
WINDOW = 20
FAR = 120.0             # px du centre de secours (la zone de retour ralentit tout le monde, hors sujet ici)


def read(path):
    op = gzip.open if path.endswith(".gz") else open
    with op(path, "rt") as f:
        f.readline()
        return [r for r in (json.loads(line) for line in f) if "dr" in r]


def measure(path):
    rows = read(path)
    ids = sorted({d[0] for d in rows[0]["dr"]})
    by = {i: [next(x for x in r["dr"] if x[0] == i) for r in rows] for i in ids}
    P = {i: np.array([[d[1], d[2]] for d in v]) for i, v in by.items()}
    drops = [e[2] for r in rows for a in r.get("ag", {}).values() for e in a.get("ev") or [] if e[1] == "dépose"]
    centre = np.mean(np.array(drops), 0) if drops else np.zeros(2)
    n = slow = 0
    speeds = []
    for i in ids:
        for k in range(WINDOW, len(rows)):
            if by[i][k][6] and by[i][k - WINDOW][6] and not by[i][k][4] and np.linalg.norm(P[i][k] - centre) > FAR:
                v = float(np.linalg.norm(P[i][k] - P[i][k - WINDOW])) / WINDOW
                n += 1
                slow += v < SLOW_V
                speeds.append(v)
    chocs = sum(int((np.diff([d[5] for d in v]) < 0).sum()) for v in by.values())
    return n, slow, float(np.mean(speeds)) if speeds else 0.0, chocs, int(rows[-1]["t"])


def main():
    for p in sys.argv[1:]:
        n, slow, v, chocs, t = measure(p)
        print(f"{p.split('/')[-1]:36s} pas-porteur {n:6d}  lents {slow:5d} ({100 * slow / max(n, 1):4.1f} %)  "
              f"vitesse moy {v:4.2f} px/pas  chocs (pv) {chocs}  fin {t}")


if __name__ == "__main__":
    main()
