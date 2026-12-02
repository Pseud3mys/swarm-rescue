"""Budget de temps d'une partie, par rôle, comparé à l'optimum sur la vraie carte (journal de perf/record_debug.py).

    python perf/time_budget.py debug_export/<dossier>/log_<tag>_seed<s>.json --map MapFinal_2025_26_02 --base -770 416

Par rôle (exploration, aller chercher, portage, attente, retour) : temps (pas-drone), chemin parcouru, vitesse, part
à l'arrêt (< 1 px/pas). Trace échantillonnée tous les 10 pas : chemins un peu sous-estimés dans les virages.
Optimum : plus court chemin dans les couloirs de la VRAIE carte (dégagement >= 15 px : un drone passe), à v_cruise
pour aller chercher un blessé, à v_carry pour le porter jusqu'au centre de secours (--base). Écart = temps perdu
(détours, files, chocs, hésitations). L'exploration n'a pas d'optimum simple : on donne sa vitesse et son temps arrêté.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

ROLE = {"EXPLORE": "exploration", "VERIFY": "attente (relais, base, vérif.)", "GOTO_WOUNDED": "aller chercher", "DROP": "portage",
        "CARRY": "portage", "RELAY": "attente (relais, base, vérif.)", "IDLE": "attente (relais, base, vérif.)",
        "RETURN": "retour fin de partie"}


def geodesic_from(free_clear, src_rc, step=4):
    """Distance géodésique (px) depuis src (ligne, colonne de l'image) sur la grille sous-échantillonnée."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import dijkstra
    g = free_clear[::step, ::step]
    H, W = g.shape
    idx = -np.ones(g.shape, int)
    idx[g] = np.arange(int(g.sum()))
    rows, cols, w = [], [], []
    for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):    # chaque case et sa voisine (r + dr, c + dc)
        c0, c1 = max(0, -dc), W - max(0, dc)
        a, b = g[0:H - dr, c0:c1], g[dr:H, c0 + dc:c1 + dc]
        ia, ib = idx[0:H - dr, c0:c1], idx[dr:H, c0 + dc:c1 + dc]
        m = a & b
        rows += list(ia[m]); cols += list(ib[m]); w += [math.hypot(dr, dc) * step] * int(m.sum())
    n = int(g.sum())
    A = coo_matrix((w + w, (rows + cols, cols + rows)), shape=(n, n)).tocsr()
    sr, sc = src_rc[0] // step, src_rc[1] // step
    # source : case libre la plus proche
    ys, xs = np.nonzero(g)
    k = int(np.argmin((ys - sr) ** 2 + (xs - sc) ** 2))
    dist = dijkstra(A, indices=k)
    out = np.full(g.shape, np.inf)
    out[g] = dist
    return out, step


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--map", default="MapFinal_2025_26_02")
    ap.add_argument("--base", type=float, nargs=2, default=(-770.0, 416.0), help="centre de secours (px, monde)")
    ap.add_argument("--v-cruise", type=float, default=4.0)
    ap.add_argument("--v-carry", type=float, default=3.2)
    a = ap.parse_args()
    log = os.path.abspath(a.log)
    from opportunity import truth_clearance
    clear, shape = truth_clearance(a.map)
    H, W = shape
    free_clear = clear >= 15.0

    def rc(xy):
        return (int(np.clip(H / 2 - xy[1], 0, H - 1)), int(np.clip(xy[0] + W / 2, 0, W - 1)))

    d = json.load(open(log))
    tr = collections.defaultdict(list)
    for r in d["trace"]:
        tr[r[1]].append(r)
    steps = d["summary"]["steps"]
    n_drones = len(tr)

    # ---- temps, chemin, vitesse par rôle
    T, D, slow = collections.Counter(), collections.Counter(), collections.Counter()
    for dr, L in tr.items():
        for r0, r1 in zip(L, L[1:]):
            role = "portage" if r0[7] else ROLE.get(r0[5], r0[5])
            dt = r1[0] - r0[0]
            T[role] += dt
            D[role] += math.dist(r0[2:4], r1[2:4])
            if r0[4] < 1.0:
                slow[role] += dt
    tot = sum(T.values())
    print(f"partie : {d['summary']['rescued']}/{d['summary']['total']} sauvés en {steps} pas, {n_drones} drones "
          f"({tot} pas-drone vivants échantillonnés)\n")
    print("| rôle | temps (pas-drone) | part | chemin (px) | vitesse moy. (px/pas) | à l'arrêt (< 1 px/pas) |")
    print("|---|---|---|---|---|---|")
    for role in sorted(T, key=lambda k: -T[k]):
        print(f"| {role} | {T[role]} | {100 * T[role] / tot:.0f} % | {D[role]:.0f} | {D[role] / max(T[role], 1):.2f} "
              f"| {100 * slow[role] / max(T[role], 1):.0f} % |")

    # ---- missions « aller chercher » puis portage, contre l'optimum
    dist_base, st = geodesic_from(free_clear, rc(a.base))

    def geo_to_base(xy):
        r, c = rc(xy)
        return float(dist_base[r // st, c // st])

    rows = []
    for dr, L in tr.items():
        i = 0
        while i < len(L):
            if L[i][5] == "GOTO_WOUNDED" and not L[i][7]:
                j = i
                while j < len(L) and L[j][5] == "GOTO_WOUNDED" and not L[j][7]:
                    j += 1
                if j < len(L) and L[j][7]:                     # suivi d'une prise
                    k = j
                    while k < len(L) and L[k][7]:
                        k += 1
                    k = min(k, len(L) - 1)
                    start, pick, end = L[i], L[j], L[k]
                    dist_s, _ = geodesic_from(free_clear, rc(start[2:4]))
                    pr, pc = rc(pick[2:4])
                    g_go = float(dist_s[pr // st, pc // st])
                    g_carry = geo_to_base(pick[2:4])
                    rows.append((dr, start[0], pick[0] - start[0], g_go / a.v_cruise, end[0] - pick[0],
                                 g_carry / a.v_carry, g_carry, end[0] >= steps - 10))
                    i = k
                    continue
            i += 1
    print("\n| drone | début | aller : réel / optimal (pas) | portage : réel / optimal (pas) | chemin optimal portage (px) |")
    print("|---|---|---|---|---|")
    sg = sgo = sc = sco = 0.0
    for dr, t0, go, go_opt, car, car_opt, gc, cut in sorted(rows, key=lambda x: x[1]):
        print(f"| D{dr} | {t0} | {go} / {go_opt:.0f} | {car}{' (coupé)' if cut else ''} / {car_opt:.0f} | {gc:.0f} |")
        if math.isfinite(go_opt) and math.isfinite(car_opt):
            sg += go; sgo += go_opt; sc += car; sco += car_opt
    print(f"\ntotal aller chercher : {sg:.0f} pas-drone réels pour {sgo:.0f} optimaux (x{sg / max(sgo, 1):.1f}, "
          f"{sg - sgo:.0f} perdus)")
    print(f"total portage : {sc:.0f} pas-drone réels pour {sco:.0f} optimaux (x{sc / max(sco, 1):.1f}, {sc - sco:.0f} perdus)")
    att = sum(v for k, v in T.items() if k.startswith("attente"))
    print(f"attente : {att} pas-drone ({100 * att / tot:.0f} %) ; exploration à l'arrêt : {slow['exploration']} pas-drone")


if __name__ == "__main__":
    main()
