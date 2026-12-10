"""Banc de la com de bas niveau (agent_slam, étape 4c) : rejoue une partie à plusieurs drones.

    python perf/slam/multi_bench.py debug_export/slam/m02x10.npz
    python perf/slam/multi_bench.py debug_export/slam/m02x10.npz --ids 0 1 2 --steps 800

Chaque drone a son SLAM et sa com. La radio est celle de la partie enregistrée (record.py --drones N) : un paquet
construit au pas k par un drone est lu au pas k+1 (--delay) par ceux qui ont réellement reçu un message de lui à ce pas.
--ids : seulement ces drones (essais en conditions contrôlées à 2 ou 3).

Mesures, par drone, en fin de partie :
  - carte de ce drone seul (ses sous-cartes) contre carte avec celles reçues : murs justes / faux, écart au vrai mur,
    cases murs, cases connues ;
  - octets par paquet (moyen, max), délai entre la publication d'une sous-carte et sa réception ;
  - ms par pas : com (paquet, réception, pose des données reçues) et carte globale (tous les --period pas).
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.dirname(os.path.abspath(__file__))]

from replay import frames, grid_metrics, load_multi  # noqa: E402
from swarm_rescue.solutions.agent_slam.comm_map import Comm  # noqa: E402
from swarm_rescue.solutions.agent_slam.config import Params  # noqa: E402
from swarm_rescue.solutions.agent_slam.gridmap import Grid  # noqa: E402
from swarm_rescue.solutions.agent_slam.slam import Slam, _used_box  # noqa: E402


def own_map(s: Slam) -> Grid:
    """Carte de ce drone avec ses seules sous-cartes (référence « seul »)."""
    saved = s._sum
    s._sum = np.zeros_like(saved)
    for sm in s.submaps.all:
        box = _used_box(sm.grid.L)
        if box is not None:
            s._plaque(sm.grid.L, sm.grid.origin, s._correction(sm), box, 0.5)
    g = Grid(s.grid.origin, s.grid.shape, s.p)
    np.clip(s._sum, s.p.lo_min, s.p.lo_max, out=g.L)
    s._sum = saved
    return g


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("--ids", type=int, nargs="*")
    ap.add_argument("--steps", type=int, default=0)
    ap.add_argument("--period", type=int, default=40)
    ap.add_argument("--budget", type=int, default=0)
    ap.add_argument("--watch", type=int, help="drone suivi (banc prison) : ce qu'il sait de la carte des autres, au fil du temps")
    ap.add_argument("--delay", type=int, default=1, help="pas entre fabrication et lecture (1 : define_message_for_all)")
    a = ap.parse_args()
    p = Params()
    Ds = load_multi(a.npz, a.steps)
    if a.ids:
        Ds = [D for D in Ds if D["id"] in a.ids]
    ids = [D["id"] for D in Ds]
    print(f"=== {os.path.basename(a.npz)} ({Ds[0]['map']} {Ds[0]['zones']}) drones {ids}, "
          f"{max(len(D['t']) for D in Ds)} pas")
    size = tuple(int(v) for v in Ds[0]["size"])
    S = {D["id"]: Slam(size, p) for D in Ds}
    C = {D["id"]: Comm(D["id"], budget=a.budget or p.comm_budget) for D in Ds}
    gens = {D["id"]: frames(D) for D in Ds}
    n = {D["id"]: len(D["t"]) for D in Ds}
    heard = {D["id"]: D["heard"] for D in Ds}
    sent: dict = {}
    t_pub: dict = {}
    delays = []
    tcomm = {i: 0.0 for i in ids}
    trend = {i: [] for i in ids}
    T = max(n.values())
    watch_rows, recv_kind = [], {}
    t0 = time.time()
    for k in range(T):
        out = []
        for i in ids:
            if k >= n[i]:
                continue
            S[i].step(next(gens[i]))
            tc = time.perf_counter()
            for st, key, data, sz in S[i].comm_out(k, C[i].neighbors(k)):
                C[i].publish(st, key, data, sz)
                if key[0] == "sub":
                    t_pub.setdefault((i, key), k)
            pk = [P for (snd, P) in sent.get(k - a.delay, ()) if (int(heard[i][k]) >> snd) & 1]
            C[i].ingest(pk, k)
            for it in C[i].take_new():
                S[i].comm_in(it)
                if i == a.watch:
                    c = recv_kind.setdefault(it.key[0], [0, 0])
                    c[0] += 1
                    c[1] += it.size
                if it.key[0] == "sub" and (it.origin, it.key) in t_pub:
                    delays.append(k - t_pub[(it.origin, it.key)])
            out.append((i, C[i].build(k)))
            tcomm[i] += 1e3 * (time.perf_counter() - tc)
            if k % a.period == 0 and k > 0:
                tr = time.perf_counter()
                S[i].render_map()
                trend[i].append(1e3 * (time.perf_counter() - tr))
        if a.watch is not None and k % 100 == 0 and k > 0 and k < n[a.watch]:
            gI = S[a.watch].render_map()
            kI = np.abs(gI.L) > 0.5
            oI = cv2.dilate((gI.L > p.lo_occ).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
            row = [k]
            for j in ids:
                if j == a.watch or k >= n[j]:
                    continue
                gJ = own_map(S[j])
                kJ = np.abs(gJ.L) > 0.5
                oJ = gJ.L > p.lo_occ
                row.append((j, kJ.sum(), (kJ & kI).sum() / max(kJ.sum(), 1), (oJ & oI).sum() / max(oJ.sum(), 1)))
            watch_rows.append(row)
        sent[k] = out
        sent.pop(k - a.delay - 1, None)
    print(f"rejeu {time.time() - t0:.0f} s")
    print("drone | seul : justes / fausses / écart / cases murs / connues | avec la com : idem | reçues | paquet moyen / max (o) | com ms/pas | carte ms (médiane)")
    for i in ids:
        s = S[i]
        D = next(D for D in Ds if D["id"] == i)
        g1 = own_map(s)
        m1 = grid_metrics(D, g1, p)
        g = s.render_map()
        m = grid_metrics(D, g, p)
        st = C[i].stats
        print(f"{i:5d} | {100 * m1['justes']:.0f} % / {100 * m1['fausses']:.1f} % / {m1['ecart']:.1f} / {m1['cases']} / "
              f"{m1['connu']} | {100 * m['justes']:.0f} % / {100 * m['fausses']:.1f} % / {m['ecart']:.1f} / {m['cases']} / "
              f"{m['connu']} | {len(s.remote)} | {st['octets'] / max(st['paquets'], 1):.0f} / {st['max']} | "
              f"{tcomm[i] / n[i]:.2f} | {np.median(trend[i]) if trend[i] else 0:.0f}")
    if a.watch is not None:
        print(f"drone {a.watch} suivi : ce qu'il connaît de la carte de chaque autre drone (cases connues de l'autre, part qu'il en "
              f"connaît, part de ses murs retrouvés à 3 px près)")
        for row in watch_rows:
            print(f"   pas {row[0]:5d} : " + " ; ".join(f"drone {j} {int(nk)} cases, connues {100 * fk:.0f} %, murs {100 * fw:.0f} %"
                                                    for j, nk, fk, fw in row[1:]))
        print("   reçu : " + ", ".join(f"{k} {c[0]} ({c[1] / 1e3:.0f} ko)" for k, c in recv_kind.items()))
    if delays:
        print(f"délai publication -> réception d'une sous-carte : médiane {np.median(delays):.0f} pas, "
              f"p95 {np.percentile(delays, 95):.0f}, max {max(delays)} ({len(delays)} réceptions)")


if __name__ == "__main__":
    main()
