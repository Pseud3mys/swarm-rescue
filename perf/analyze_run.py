"""Analyses systémiques d'une partie enregistrée par perf/record_debug.py (journal avec `trace` et `wounded`).

    python perf/analyze_run.py %USERPROFILE%/swarm_debug/runs/log_tasks_seed7.json [autres journaux ...]

1. Embouteillages : drones quasi immobiles (< 0,5 px/pas) alors qu'ils ont une mission de déplacement (pas relais /
   base / sans tâche), regroupés par case de 100 px : les endroits où ça bloque.
2. Blessés orphelins : blessés libres connus de l'essaim que personne ne vise (cible à < 60 px) ; durée max.
3. Début de partie : changements de mission dans les 300 premiers pas.
3bis. Clignotements rapides (A -> B -> A en < 10 pas, missions tenues <= 2 pas), au pas près.
4. Distance parcourue (tous drones) par blessé sauvé, et part de la distance faite en exploration.
"""
from __future__ import annotations

import collections
import json
import math
import os
import sys

MOVING = {"EXPLORE", "GOTO_WOUNDED", "CARRY", "DROP", "FOLLOW", "RECEIVE", "RETURN"}


def analyse(path, until=None):
    d = json.load(open(path))
    tr, wd, miss, summ = d.get("trace", []), d.get("wounded", []), d["missions"], d.get("summary", {})
    if until:                                          # même fenêtre qu'une partie arrêtée plus tôt
        tr = [x for x in tr if x[0] < until]
        wd = [x for x in wd if x[0] < until]
        miss = [x for x in miss if x[0] < until]
        summ = dict(summ, rescues=[r for r in summ.get("rescues", []) if r < until])
        summ["rescued"] = len(summ["rescues"])
    out = {"name": os.path.basename(path)[4:-5]}
    # 1. embouteillages
    stuck, moving = collections.Counter(), 0
    for t, dr, x, y, v, kind, tg, carry in tr:
        if kind in MOVING:
            moving += 1
            if v < 0.5:
                stuck[(int(x // 100) * 100, int(y // 100) * 100)] += 1
    out["stuck_pct"] = round(100 * sum(stuck.values()) / max(moving, 1), 1)
    out["stuck_spots"] = stuck.most_common(5)
    # 2. blessés orphelins
    by_t = collections.defaultdict(list)
    for t, dr, x, y, v, kind, tg, carry in tr:
        if kind in ("GOTO_WOUNDED", "DROP", "CARRY") and tg:
            by_t[t].append(tg)
    orphan = collections.Counter()
    longest = collections.Counter()
    for t, known in wd:
        for w in known:
            key = (round(w[0] / 40), round(w[1] / 40))
            if not any(math.dist(w, g) < 60 for g in by_t.get(t, [])):
                orphan[key] += 10
                longest[key] = max(longest[key], orphan[key])
            else:
                orphan[key] = 0
    out["orphans"] = sorted(((k[0] * 40, k[1] * 40), v) for k, v in longest.items() if v >= 200)
    # 3bis. clignotements rapides (journal des missions : CHAQUE changement, au pas près)
    by = collections.defaultdict(list)
    for x in miss:
        by[x[1]].append(x)
    fast, tiny, who = 0, 0, collections.Counter()
    for dr, L in by.items():
        for i in range(len(L) - 1):
            if L[i + 1][0] - L[i][0] <= 2:
                tiny += 1
            if i + 2 < len(L) and L[i + 2][0] - L[i][0] < 10 and L[i + 2][2] == L[i][2]:
                fast += 1
                who[dr] += 1
    out["flicker"] = (fast, tiny, who.most_common(3))
    # 3. début de partie
    out["start_changes"] = sum(1 for x in miss if x[0] < 300)
    # 4. distance par sauvetage
    last, dist, dist_exp = {}, 0.0, 0.0
    for t, dr, x, y, v, kind, tg, carry in tr:
        if dr in last:
            step = math.dist(last[dr], (x, y))
            dist += step
            if kind == "EXPLORE":
                dist_exp += step
        last[dr] = (x, y)
    resc = max(summ.get("rescued", 0), 1)
    out["dist_per_rescue"] = round(dist / resc)
    out["explore_dist_pct"] = round(100 * dist_exp / max(dist, 1))
    out["summary"] = {k: summ.get(k) for k in ("rescued", "total", "explo")} | {"last": (summ.get("rescues") or [None])[-1]}
    if until:
        out["summary"]["fenetre"] = until
    return out


def main():
    args = sys.argv[1:]
    until = None
    if args and args[0].startswith("--until="):
        until = int(args.pop(0).split("=")[1])
    for p in args:
        r = analyse(p, until)
        print(f"## {r['name']}  {r['summary']}")
        print(f"- immobiles avec une mission de déplacement : {r['stuck_pct']} % des drone-pas ; "
              f"endroits (case 100 px, échantillons /10 pas) : {r['stuck_spots']}")
        print(f"- blessés orphelins >= 200 pas (position, durée max) : {r['orphans']}")
        print(f"- clignotements A->B->A en < 10 pas : {r['flicker'][0]} ; missions tenues <= 2 pas : {r['flicker'][1]} ; "
              f"drones les plus touchés : {r['flicker'][2]}")
        print(f"- changements de mission dans les 300 premiers pas : {r['start_changes']}")
        print(f"- distance parcourue par sauvetage : {r['dist_per_rescue']} px ; part en exploration : "
              f"{r['explore_dist_pct']} %\n")


if __name__ == "__main__":
    main()
