import json, sys, math, collections
for p in sys.argv[1:]:
    M = collections.defaultdict(int); G = {}
    for l in open(p):
        s = json.loads(l)
        if 't' not in s: continue
        tr = {d[0]: d for d in s['dr']}
        for o, a in s['ag'].items():
            for w in a.get('zw', []):
                b = min(((math.hypot(d[1]-w[0], d[2]-w[1]), k) for k, d in tr.items() if k != int(o)), default=(1e9, None))
                if b[0] < 40 and tr[b[1]][4]:
                    key = (int(o), b[1]); M[key] = max(M[key], w[2]); G[key] = G.get(key, 0) | w[5]
    print(p.split('/')[-1], sorted(((v, k, G[k]) for k, v in M.items()), reverse=True)[:10])
