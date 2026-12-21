"""Vérité : épisodes d'immobilité des vivants hors base (ancre = début ; fin quand on s'en écarte de plus de R),
séparés selon la radio du drone immobile (une balise le prouverait vivant)."""
import gzip, json, math, sys, collections
import numpy as np
def rd(p):
    op = gzip.open if p.endswith('.gz') else open
    out = []
    with op(p, 'rt') as f:
        for l in f:
            try: out.append(json.loads(l))
            except Exception: break
    return [s for s in out if 't' in s]
res = collections.defaultdict(list)
for p in sys.argv[1:]:
    S = rd(p)
    pos = collections.defaultdict(list)
    for s in S:
        for d in s['dr']:
            a = s['ag'].get(str(d[0]), {})
            pos[d[0]].append((s['t'], d[1], d[2], d[4], bool(a.get('radio')), a.get('k')))
    base = np.mean([[v[0][1], v[0][2]] for v in pos.values()], 0)
    for R in (2, 4, 6, 8, 12):
        for k, v in pos.items():
            i = 0
            while i < len(v):
                if v[i][3]: break
                j = i
                while j + 1 < len(v) and not v[j+1][3] and math.hypot(v[j+1][1]-v[i][1], v[j+1][2]-v[i][2]) <= R: j += 1
                if math.hypot(v[i][1]-base[0], v[i][2]-base[1]) > 150:
                    nor = sum(1 for x in v[i:j+1] if not x[4])
                    res[(R, 'sans radio' if nor > (j-i+1)/2 else 'radio')].append((j-i+1, p.split('/')[-1], k, v[i][0], collections.Counter(x[5] for x in v[i:j+1]).most_common(1)[0][0]))
                i = j + 1
for (R, kind), L in sorted(res.items()):
    n = np.array([x[0] for x in L])
    top = sorted(L, reverse=True)[:3]
    print(f"R={R:2d} px {kind:10s}: épisodes >=20 pas {(n>=20).sum():3d}, >=30 {(n>=30).sum():3d}, >=40 {(n>=40).sum():3d}, >=60 {(n>=60).sum():3d}, max {n.max()} ; plus longs {[(x[0], x[1][:6], 'D%d'%x[2], x[3], x[4]) for x in top]}")
