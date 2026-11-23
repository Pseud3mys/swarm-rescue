"""Hésitations : à partir du journal missions (t, drone, kind, target, true_pos) de record_debug.py.
Aller-retour = le drone revient à une (mission, cible) qu'il avait quittée moins de 60 pas avant."""
import json
import math
import sys
from collections import Counter, defaultdict

log = json.load(open(sys.argv[1]))["missions"]
by = defaultdict(list)
for t, d, k, tg, pos in log:
    by[d].append((t, k, tg, pos))


def same(a, b):
    return a[1] == b[1] and ((a[2] is None and b[2] is None) or
                             (a[2] is not None and b[2] is not None and math.hypot(a[2][0] - b[2][0], a[2][1] - b[2][1]) < 40))


trans, flips, short = Counter(), [], Counter()
for d, L in by.items():
    for i in range(1, len(L)):
        a, b = L[i - 1], L[i]
        kind_change = a[1] != b[1]
        trans[(a[1], b[1]) if kind_change else (a[1], "nouvelle cible")] += 1
        if i + 1 < len(L) and L[i + 1][0] - a[0] < 60 and same(L[i + 1], a):
            flips.append((a[0], d, a[1], a[2], "->", b[1], b[2], "->", "retour t=%d" % L[i + 1][0]))
        if i + 1 < len(L) and L[i + 1][0] - b[0] < 15:
            short[(b[1])] += 1
print("changements par drone :", {d: len(L) - 1 for d, L in sorted(by.items())}, "total", sum(len(L) - 1 for L in by.values()))
print("transitions les plus fréquentes :")
for k, n in trans.most_common(12):
    print("  ", n, k)
print("missions tenues < 15 pas :", dict(short))
print("allers-retours (A -> B -> A en < 60 pas) :", len(flips))
for f in flips[:25]:
    print("  ", f)
