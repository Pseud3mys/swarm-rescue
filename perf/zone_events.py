"""Zones spéciales, sans vidéo : chronologie des événements et bilan par mort (journal de perf/record_debug.py).

    python perf/zone_events.py debug_export/<dossier>/log_<tag>_seed<s>.json [--all]

Bilan :
- morts réels (pas, drone, lieu) ; pour chacun : premier suspect (qui, quand), vérificateur(s) ("v"), confirmation
  (zone mortelle déduite), et AUTRES morts à moins de 150 px ensuite (objectif : au plus un mort par zone) ;
- zone sans radio : radio perdue / retrouvée, demi-tours ("out" puis "tell"), points d'entrée publiés ;
- suspects non résolus par des morts : fausses alertes (drone vivant), avec leur durée.
--all : la chronologie complète des changements d'état (suspects, zones, entrées, demi-tours, tâches "v", radio).
"""
from __future__ import annotations

import argparse
import collections
import json
import math


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--all", action="store_true")
    a = ap.parse_args()
    d = json.load(open(a.log))
    s, ev = d["summary"], d.get("zone_events", [])
    print(f"partie : {s['rescued']}/{s['total']} sauvés, {s['steps']} pas, explo {s['explo']} %, "
          f"morts {s.get('dead')}, santé des vivants {s.get('health_alive')}")
    dead = s.get("dead_list", [])
    sus_t, kill_t, ver = {}, {}, {}
    comm_lost, probes = [], []
    for t, me, x, y, ch in ev:
        for o in ch.get("sus", ()):
            sus_t.setdefault(o, (t, me))
        for o in ch.get("kills", ()):
            kill_t.setdefault(o, (t, me))
        if ch.get("task"):
            ver.setdefault(ch["task"][1], []).append((t, me))
        if ch.get("comm") is False:
            comm_lost.append((t, me, x, y))
        if ch.get("probe") is True:
            probes.append((t, me, x, y))
    print(f"\nradio perdue : {len(comm_lost)} fois ; demi-tours (zone nouvelle) : {len(probes)}")
    for t, me, x, y in probes:
        print(f"  t={t} D{me} en ({x}, {y})")
    print("\nmorts :")
    for td, me, x, y, kind in dead:
        later = [(t2, m2) for t2, m2, x2, y2, _ in dead if t2 > td and math.hypot(x2 - x, y2 - y) < 150]
        st, kt = sus_t.get(me), kill_t.get(me)
        print(f"  D{me} mort t={td} en ({x}, {y}) [{kind}] : suspect "
              f"{'jamais' if st is None else f't={st[0]} par D{st[1]} (+{st[0] - td})'} ; vérif "
              f"{ver.get(me, 'aucune')} ; zone {'jamais' if kt is None else f't={kt[0]} par D{kt[1]} (+{kt[0] - td})'}"
              f" ; morts suivants à < 150 px : {later or 'aucun'}")
    dead_ids = {r[1] for r in dead}
    fa = {o: v for o, v in sus_t.items() if o not in dead_ids}
    fk = {o: v for o, v in kill_t.items() if o not in dead_ids}
    print(f"\nsuspects de drones vivants (fausses alertes) : {len(fa)} {fa}")
    print(f"zones mortelles sur drones vivants : {len(fk)} {fk}")
    # zones provisoires (épave possible / suspect) : combien de temps chaque drone en a, et où elles apparaissent
    steps, last, first = collections.Counter(), {}, {}
    for t, me, x, y, ch in ev:
        if "prov" in ch:
            if last.get(me, (0, 0))[1] > 0:
                steps[me] += t - last[me][0]
            last[me] = (t, ch["prov"])
            if ch["prov"] > 0:
                first.setdefault(me, (t, x, y))
    for me, (t0, n) in last.items():
        if n > 0:
            steps[me] += s["steps"] - t0
    print(f"pas avec des zones provisoires, par drone : {dict(steps)}")
    print(f"premières apparitions (pas, x, y) : {dict(sorted(first.items()))}")
    if a.all:
        print("\nchronologie :")
        for t, me, x, y, ch in ev:
            print(f"  t={t} D{me} ({x}, {y}) {ch}")


if __name__ == "__main__":
    main()
