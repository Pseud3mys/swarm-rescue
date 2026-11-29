"""Rapport d'une ou plusieurs parties à partir des journaux de perf/record_debug.py (log_<tag>_seed<N>.json).

    python perf/report_run.py debug_export/videos_final2023/log_*_seed7.json > rapport.md

Par partie : fin (pas), sauvetages (si le journal a un résumé), temps passé par mission (drone-pas), changements de
mission, allers-retours A -> B -> A (< 60 pas), missions tenues moins de 15 pas, cellules libres écrites dans un mur.
Par drone : changements et part du temps en exploration / attente.
"""
from __future__ import annotations

import collections
import json
import math
import os
import sys


def analyse(path):
    d = json.load(open(path))
    miss = d["missions"]
    summ = d.get("summary", {})
    end = summ.get("steps") or max(x[0] for x in miss)
    death = _deaths(summ)
    by = collections.defaultdict(list)
    for t, dr, kind, tg, pos in miss:
        by[dr].append((t, kind, tg))
    time_kind = collections.Counter()
    per_drone = {}
    flips = short = 0
    for dr, L in by.items():
        tk = collections.Counter()
        for i, (t, kind, tg) in enumerate(L):
            t2 = L[i + 1][0] if i + 1 < len(L) else death.get(dr, end)   # un drone mort s'arrête là
            tk[kind] += max(0, min(t2, death.get(dr, end)) - t)
            if i + 1 < len(L) and t2 - t < 15:
                short += 1
            if i + 2 < len(L) and L[i + 2][0] - t < 60 and L[i + 2][1] == kind and \
                    ((tg is None and L[i + 2][2] is None) or (tg and L[i + 2][2] and math.dist(tg, L[i + 2][2]) < 40)):
                flips += 1
        time_kind.update(tk)
        tot = max(sum(tk.values()), 1)
        per_drone[dr] = (len(L) - 1, round(100 * tk["EXPLORE"] / tot), round(100 * (tk["RELAY"] + tk["IDLE"]) / tot),
                         round(100 * (tk["GOTO_WOUNDED"] + tk["CARRY"] + tk["DROP"]) / tot))
    return dict(name=os.path.basename(path)[4:-5], end=end, summary=summ, changes=len(miss), flips=flips, short=short,
                time_kind=time_kind, per_drone=per_drone, wall=len(d.get("wall_events", [])))


def _deaths(summ) -> dict:
    """Drone -> pas de sa mort (zone mortelle : l'épave reste, record_debug la compte dans dead_list)."""
    return {r[1]: r[0] for r in summ.get("dead_list", []) if len(r) >= 5}


def windows(path, size=500):
    """Par tranche de `size` pas : drones moyens par mission (vivants seulement), changements de mission."""
    d = json.load(open(path))
    miss = d["missions"]
    end = d.get("summary", {}).get("steps") or max(x[0] for x in miss)
    death = _deaths(d.get("summary", {}))
    by = collections.defaultdict(list)
    for t, dr, kind, tg, pos in miss:
        by[dr].append((t, kind))
    rows = []
    for w0 in range(0, end, size):
        w1 = min(w0 + size, end)
        occ = collections.Counter()
        for dr, L in by.items():
            for i, (t, kind) in enumerate(L):
                t2 = min(L[i + 1][0] if i + 1 < len(L) else end, death.get(dr, end))
                occ[kind] += max(0, min(t2, w1) - max(t, w0))
        n = max(w1 - w0, 1)
        ch = sum(1 for x in miss if w0 <= x[0] < w1)
        resc = sum(1 for r in d.get("summary", {}).get("rescues", []) if w0 <= r < w1)
        rows.append((w0, w1, {k: round(v / n, 1) for k, v in occ.items()}, ch, resc))
    return rows


def main():
    runs = [analyse(p) for p in sys.argv[1:]]
    print("# Rapport des parties\n")
    print("| partie | fin (pas) | sauvés | changements | allers-retours | missions < 15 pas | libres dans un mur |")
    print("|---|---|---|---|---|---|---|")
    for r in runs:
        s = r["summary"]
        resc = f"{s['rescued']}/{s['total']}" if s else "—"
        print(f"| {r['name']} | {r['end']} | {resc} | {r['changes']} | {r['flips']} | {r['short']} | {r['wall']} |")
    kinds = sorted({k for r in runs for k in r["time_kind"]})
    print("\n## Temps passé par mission (% des drone-pas)\n")
    print("| partie | " + " | ".join(kinds) + " |")
    print("|---|" + "---|" * len(kinds))
    for r in runs:
        tot = max(sum(r["time_kind"].values()), 1)
        print(f"| {r['name']} | " + " | ".join(f"{100 * r['time_kind'][k] / tot:.0f}" for k in kinds) + " |")
    for r in runs:
        if r["summary"].get("rescues"):
            print(f"\n{r['name']} : sauvetages aux pas {r['summary']['rescues']}")
    print("\n## Par étape (tranches de 500 pas) : drones en moyenne par mission, changements, sauvetages\n")
    for p_ in sys.argv[1:]:
        print(f"**{os.path.basename(p_)[4:-5]}**\n")
        print("| pas | EXPLORE | GOTO+CARRY+DROP | FOLLOW | RELAY/base | changements | sauvés |")
        print("|---|---|---|---|---|---|---|")
        for w0, w1, occ, ch, resc in windows(p_):
            busy = round(occ.get("GOTO_WOUNDED", 0) + occ.get("CARRY", 0) + occ.get("DROP", 0), 1)
            wait = round(occ.get("RELAY", 0) + occ.get("IDLE", 0), 1)
            print(f"| {w0}-{w1} | {occ.get('EXPLORE', 0)} | {busy} | {occ.get('FOLLOW', 0)} | {wait} | {ch} | {resc} |")
        print()
    print("\n## Par drone : changements / % exploration / % attente (relais, base, sans tâche) / % blessés\n")
    ids = sorted({d for r in runs for d in r["per_drone"]})
    print("| drone | " + " | ".join(r["name"] for r in runs) + " |")
    print("|---|" + "---|" * len(runs))
    for d in ids:
        print(f"| D{d} | " + " | ".join("{} / {}% / {}% / {}%".format(*r["per_drone"][d]) if d in r["per_drone"] else "—"
                                      for r in runs) + " |")


if __name__ == "__main__":
    main()
