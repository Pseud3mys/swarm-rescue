"""python immobiles.py PARTIE.bb.jsonl ... : vivants SANS radio restés à R px de leur point de départ, durée max, missions."""
import json, sys, math, collections
R = 8.0
for p in sys.argv[1:]:
    st = {}; eps = []
    for l in open(p):
        s = json.loads(l)
        if 't' not in s: continue
        t = s['t']
        for d in s['dr']:
            i = d[0]; a = s['ag'].get(str(i), {})
            ok = (not d[4]) and (a.get('radio') is False) and not d[7]
            e = st.get(i)
            if e and (not ok or math.hypot(d[1]-e['x'], d[2]-e['y']) > R):
                if e['t1'] - e['t0'] >= 30: eps.append((e['t1']-e['t0'], i, e['t0'], e['k'], round(e['x']), round(e['y'])))
                e = st[i] = None
            if ok and e is None:
                st[i] = dict(t0=t, t1=t, x=d[1], y=d[2], k=collections.Counter())
            elif ok:
                e['t1'] = t; e['k'][str(a.get('k'))] += 1
    eps.sort(reverse=True)
    print(p.split('/')[-1], 'épisodes >=30 pas:', len(eps), '>=40:', sum(e[0]>=40 for e in eps), '>=60:', sum(e[0]>=60 for e in eps), '>=90:', sum(e[0]>=90 for e in eps))
    for e in eps[:8]: print('   ', e[0], 'D%d' % e[1], 't0', e[2], dict(e[3].most_common(2)), e[4:])
